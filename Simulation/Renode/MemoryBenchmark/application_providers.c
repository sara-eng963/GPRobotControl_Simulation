/* Hardware boundary providers ONLY. Actual control, CANopen, F/T, validation,
 * NOR driver and playback routines are linked unchanged into this ARM image.
 * Both cores' service tasks share one Cortex-M7 kernel for this experiment. */
#include "application.h"
#include "../../../ServoDrive/AvatarM/Sim/avatar_m_node_sim.h"
#include "../../../ServoDrive/AvatarM/avatar_m_pdo.h"
#include "../../../Simulation/Tests/w25q_nor_model.h"
#include "../../../Simulation/Renode/Storage/qspi_nor_validated_storage.h"
#include "../../../HandGuiding/Tests/p05_mock_ft_protocol.h"
#include <string.h>
#include <math.h>
#include "../../../ControlCore/Kinematics/control_fk.h"
#include "../../../ControlCore/Trajectory/circular_path.h"

volatile uint32_t membench_application[MB_WORDS] = {[MB_MAGIC]=0x4150504D, [MB_VERSION]=1};
SupervisorTaskConfig mb_config;
ValidatedTrajectory mb_artifact;
HandGuidingDryRunState mb_guidance;
volatile bool mb_operator_pressed, mb_ft_stopped, mb_estop;
static RobotConfig robot;
static AvatarMPositionScale scales[6];
static CanopenMaster master;
static CanBackend backend;
static AvatarMNodeSim nodes[6];
static CanFrame rx[64];
static uint32_t rx_head, rx_tail, previous_tick, safety_sequence, producer_timestamp;
static FtSerialPort *serial;
static uint32_t ft_sequence;
static Model nor;
static QspiNorValidatedStorage storage;
static PathValidationStorage physical_storage;
static PvExecutionSample first_sample;
static bool cached;
#define STORAGE_SAMPLES MEMBENCH_STORAGE_SAMPLES
_Static_assert(sizeof(PvExecutionSample)==24U,"external slot sample format");
#define SLOT_SIZE ((((4096U+STORAGE_SAMPLES*24U)+4095U)/4096U)*4096U)
/* External device bytes live in Renode's external memory, NOT MCU .bss. */
#define NOR_BYTES ((uint8_t *)(uintptr_t)0x90000000)
static HomingConfig homing;
static TeachingConfig teaching;
static PathValidationConfig validation;
static PathValidationWorkspace workspace;
/* Guard only the benchmark-owned workspace supplied to real algorithms. */
static struct { uint32_t lo; Vec3 data[512]; uint32_t hi; } raw_guard={.lo=MB_STRESS_GUARD,.hi=MB_STRESS_GUARD}, arc_guard={.lo=MB_STRESS_GUARD,.hi=MB_STRESS_GUARD};
static struct { uint32_t lo; real_t data[512]; uint32_t hi; } length_guard={.lo=MB_STRESS_GUARD,.hi=MB_STRESS_GUARD}, arc_length_guard={.lo=MB_STRESS_GUARD,.hi=MB_STRESS_GUARD};
#define raw raw_guard.data
#define arc arc_guard.data
#define lengths length_guard.data
#define arc_lengths arc_length_guard.data
static volatile unsigned active_fault;
static volatile uint32_t active_read_batch;
volatile int32_t mb_c_heap_current;
static ADLSInfo ik_scratch;
static TaughtProgram worker_program;
static ValidationM7Client client;
static PathValidationStorage proxy;
static TrajectoryExecutionBinding binding;
static ApproachConfig approach;
static ApproachServices approach_services;
static PathExecutionConfig execution;
static PathExecutionServices physical_execution;
static PausedServices paused;
static FaultServices faults;
static EmergencyStopServices emergency;

void mb_fail(uint32_t line)
{
    membench_application[MB_FAILURE_LINE]=line;
    membench_application[MB_FAILURE_CALLER]=(uint32_t)__builtin_return_address(0);
    membench_application[MB_STATUS]=2;
    taskDISABLE_INTERRUPTS();
    for (;;) { __asm volatile("nop"); }
}

static void enqueue(const CanFrame *f)
{
    if (active_fault==MF_HEARTBEAT && f->id>=0x701 && f->id<=0x706) {
        ++membench_stress[MS_HEARTBEAT_DROPS]; return;
    }
    if (active_fault==MF_FEEDBACK && f->id>=0x481 && f->id<=0x486) {
        ++membench_stress[MS_FEEDBACK_DROPS]; return;
    }
    /* Like a finite hardware FIFO, discard arriving frames when fault service
     * has stopped normal CAN polling. Overflow during normal work still fails. */
    if (rx_tail-rx_head==64 && (membench_application[MB_PHASE]==MB_FAULTS ||
        (MEMBENCH_FAULT_MODE!=0 && (membench_application[MB_LAST_STATE]==ROBOT_STATE_FAULT ||
                                   membench_application[MB_LAST_STATE]==ROBOT_STATE_EMERGENCY_STOP)))) return;
    MB_ASSERT(rx_tail-rx_head < 64);
    rx[rx_tail++ % 64]=*f;
}
static void feedback(unsigned i)
{
    CanFrame frame;
    MB_ASSERT(avatar_m_build_tpdo4((uint8_t)(i+1), nodes[i].actual_position, nodes[i].statusword, &frame));
    enqueue(&frame);
}
static CanBackendResult send_frame(void *unused, const CanFrame *f)
{
    (void)unused;
    if (f->id >= 0x501 && f->id <= 0x506) ++membench_application[MB_CAN_TARGETS];
    if (f->id == 0x80) ++membench_application[MB_CAN_SYNCS];
    for (unsigned i=0;i<6;i++) {
        CanFrame reply;
        const AvatarMNodeResult result=avatar_m_node_process_frame(&nodes[i],f,&reply);
        MB_ASSERT(result != AVATAR_M_NODE_INVALID_FRAME);
        if (result == AVATAR_M_NODE_RESPONSE) enqueue(&reply);
        if (f->id == 0 && (f->data[1] == 0 || f->data[1] == i+1)) {
            CanFrame heartbeat={.id=0x701+i, .dlc=1};
            heartbeat.data[0]=f->data[0]==1 ? 5 : (f->data[0]==0x82 || f->data[0]==0x81 ? 0 : 0x7F);
            enqueue(&heartbeat);
        }
        if (f->id==0x80 && nodes[i].active_target_valid) {
            /* Explicit deterministic perfect-following device, not mechanics. */
            avatar_m_node_set_actual_position(&nodes[i],nodes[i].active_target_position);
            feedback(i);
        }
    }
    return CAN_BACKEND_OK;
}
static CanBackendResult receive_frame(void *unused, CanFrame *f)
{
    (void)unused;
    if (rx_head==rx_tail) return CAN_BACKEND_WOULD_BLOCK;
    *f=rx[rx_head++ % 64];
    return CAN_BACKEND_OK;
}
static void close_bus(void *unused) { (void)unused; }
static uint32_t now_us(void *unused) { (void)unused; return xTaskGetTickCount()*1000U; }
static void board_post(const SupervisorMessage *message)
{
    const bool ok=supervisor_task_post(message,0);
    MB_ASSERT(ok || membench_application[MB_MAX_SUPERVISOR_QUEUE]==32);
    mb_stress_observe();
}
static bool inputs(void *unused, SupervisorInputSnapshot *out)
{
    (void)unused;
    const uint32_t now=xTaskGetTickCount();
    producer_timestamp=now;
    *out=(SupervisorInputSnapshot){.timestamp_ms=now, .valid=true};
    out->asserted[SUP_IO_ESTOP]=mb_estop;
    ++membench_application[MB_SUPERVISOR_CYCLES];
    for (unsigned i=0;i<6;i++) {
        CanFrame heartbeat;
        if (avatar_m_node_tick_ms(&nodes[i],now-previous_tick,&heartbeat)) enqueue(&heartbeat);
        feedback(i);
    }
    previous_tick=now;
    /* Explicit synthetic safety producer; real production verifier stays
     * mandatory and all sequencing/freshness checks still execute. */
    SupervisorMessage message={.type=SUPERVISOR_MESSAGE_SAFETY};
    message.data.safety=(RobotSafetySnapshot){.statusValid=true,.motionPermitted=!mb_estop,
        .drivesReady=true,.communicationHealthy=true,.estopActive=mb_estop,.timestampMs=now};
    board_post(&message);
    message.type=SUPERVISOR_MESSAGE_TEACHING_RUNTIME;
    message.data.teaching_runtime=(TeachingRuntimeInputs){.timestamp_ms=now,
        .calibration_version=1,.active_frame_id=1,.active_tool_id=1,
        .robot_motion_settled=true,.manual_guidance_active=true,
        .motion_permitted=!mb_estop,.robot_homed=true};
    board_post(&message);
    message.type=SUPERVISOR_MESSAGE_APPROACH_CONTROL;
    message.data.approach_control=(ApproachControlInputs){.motion_permission=!mb_estop};
    board_post(&message);
    return true;
}
static bool outputs(void *unused, const SupervisorOutputSnapshot *out)
{ (void)unused; (void)out; return true; }
static bool verify(void *unused, const RobotSafetySnapshot *sample, uint32_t *session, uint32_t *sequence)
{
    (void)unused;
    *session=77; *sequence=++safety_sequence;
    return sample->timestampMs==producer_timestamp;
}
static bool issue(void *unused, uint32_t *session) { (void)unused; *session=745; return true; }
static bool board(void *unused, DriveRestartBoardSample *out)
{
    (void)unused;
    *out=(DriveRestartBoardSample){.valid=true,.operator_pressed=mb_operator_pressed,
        .board_ready=true,.reset_reviewed=true,.ipc_session_fresh=true,
        .old_commands_discarded=true,.feedback_revalidated=true};
    return true;
}
static bool stop(bool *stopped, void *unused) { (void)unused; *stopped=true; return true; }
static bool safe(void *unused) { (void)unused; ++membench_application[MB_SAFE_OUTPUT_CALLS]; return true; }
static bool wire(bool enable, void *unused) { (void)unused; (void)enable; return true; }
static bool prepare(void *unused) { (void)unused; return true; }
static StateStepResult retract(void *unused) { (void)unused; return STATE_STEP_COMPLETE; }
static bool read_first(uint32_t index, PvExecutionSample *out, void *unused)
{ (void)unused; if (!cached || index) return false; *out=first_sample; return true; }
static bool collision(const JointVector *q, void *unused) { (void)q; (void)unused; return true; }
static bool validation_idle(void *unused)
{ (void)unused; return validation_m4_idle((const ValidationShared *)(uintptr_t)SRAM4_VALIDATION_BASE); }

static bool storage_begin(void *unused)
{ (void)unused; cached=false; return physical_storage.begin(physical_storage.context); }
static bool storage_write(uint32_t index,const PvExecutionSample *sample,void *unused)
{
    (void)unused;
    if (active_fault==MF_STORAGE_WRITE && index>=64U) return false;
    const bool ok=physical_storage.write_sample(index,sample,physical_storage.context);
    mb_stress_observe();
    if (index % 64 == 0) membench_checkpoint(MP_STORAGE);
    if (ok) ++membench_application[MB_STORAGE_WRITES];
    return ok;
}
static bool storage_commit(const ValidatedTrajectory *meta,void *unused)
{
    (void)unused;
    const bool ok=physical_storage.commit(meta,physical_storage.context);
    membench_checkpoint(MP_STORAGE);
    if (ok) ++membench_application[MB_STORAGE_COMMITS];
    return ok;
}
static void storage_abort(void *unused) { (void)unused; physical_storage.abort(physical_storage.context); }
bool board_m4_supply_validation_backend(PathValidationStorage *out)
{
    *out=(PathValidationStorage){.begin=storage_begin,.write_sample=storage_write,
        .commit=storage_commit,.abort=storage_abort,.capacity_samples=STORAGE_SAMPLES};
    return true;
}
static bool metadata(ValidatedTrajectory *out,void *unused)
{
    (void)unused;
    if (!storage.committed || !storage.readback_verified) return false;
    *out=storage.metadata;
    return true;
}
static bool read_samples(uint32_t first,TrajectorySample *out,uint32_t count,void *unused)
{
    (void)unused;
#if defined(MEMBENCH_INJECT_READ_FAILURE)
    (void)first; (void)out; (void)count;
    membench_application[MB_STORAGE_READ_FAULT_INJECTED]=1;
    return false; /* negative image only: real reader failure path */
#endif
    const bool ok=qspi_nor_validated_storage_read_samples(first,(PvExecutionSample *)out,count,&storage);
    if (ok) {
        membench_application[MB_STORAGE_READS]+=count;
        active_read_batch=count; /* actual successfully filled production read buffer */
        mb_stress_observe();
        active_read_batch=0;
    }
    return ok;
}
bool board_m4_supply_trajectory_reader(CommittedTrajectoryReader *out)
{
    *out=(CommittedTrajectoryReader){.read_metadata=metadata,.read_samples=read_samples,.capacity_samples=STORAGE_SAMPLES};
    return true;
}
bool mb_cache_first_sample(void)
{
    cached=qspi_nor_validated_storage_read_sample(0,&first_sample,&storage);
    return cached;
}
bool board_supply_ft_serial_config(FtBoardSerialConfig *out)
{
    *out=(FtBoardSerialConfig){.decoder=mock_protocol(),.monotonic_us=now_us,
        .link_timeout_us=5000,.fragment_timeout_us=1500,.max_sample_age_us=3000};
    return true;
}
bool __wrap_ft_uart2_dma_start(FtSerialPort *port,FtUart2NowUs clock,void *context)
{ (void)clock; (void)context; serial=port; return true; }
bool __wrap_ft_uart2_dma_service(void)
{
    if (mb_ft_stopped) return false;
    uint8_t frame[PACKET_LEN];
    unsigned burst=1;
#if defined(MEMBENCH_STRESS_OVERLAP)
    burst=3; /* 102 valid wire bytes, within the unchanged 128-byte service budget. */
#endif
    if (active_fault!=MF_FT_TIMEOUT) for(unsigned i=0;i<burst;i++) {
        packet(frame,++ft_sequence,1500);
        if (!ft_serial_isr_receive(serial,frame,sizeof(frame),now_us(NULL))) return false;
    }
    mb_stress_observe();
    (void)ft_serial_poll(serial,now_us(NULL),128);
    membench_stress[MS_FT_TIMEOUTS]=serial->diagnostics.link_timeouts;
    membench_application[MB_FT_FRAMES]=serial->diagnostics.frames_accepted;
    return true;
}
void __wrap_ft_uart2_dma_stop(void) { mb_ft_stopped=true; }
void mb_ft_capacity(void)
{
    uint8_t bytes[64]={0};
    /* Fill the actual FT_RX ring at the ISR/provider boundary. Preserve its
     * one task-owned decoder/consumer; never parse from this scenario task. */
    taskENTER_CRITICAL();
    uint32_t depth=atomic_load(&serial->write_cursor)-atomic_load(&serial->read_cursor);
    while (depth<FT_SERIAL_RING_SIZE) {
        const uint32_t count=FT_SERIAL_RING_SIZE-depth < 64 ? FT_SERIAL_RING_SIZE-depth : 64;
        MB_ASSERT(ft_serial_isr_receive(serial,bytes,count,now_us(NULL)));
        depth+=count;
    }
    MB_ASSERT(!ft_serial_isr_receive(serial,bytes,1,now_us(NULL)));
    membench_application[MB_MAX_FT_RING]=atomic_load(&serial->write_cursor)-atomic_load(&serial->read_cursor);
    MB_ASSERT(membench_application[MB_MAX_FT_RING]==FT_SERIAL_RING_SIZE);
    MB_ASSERT(atomic_load(&serial->overflow_events)>=1);
    taskEXIT_CRITICAL();
}
void mb_set_manual_pose(unsigned endpoint)
{
    const double initial[6]={.2,-1.,1.2,-1.,
#if defined(MEMBENCH_STRESS_IK)
        .01,
#else
        1.,
#endif
        .5};
    taskENTER_CRITICAL();
    for (unsigned i=0;i<6;i++) {
        int32_t units;
        MB_ASSERT(avatar_m_joint_rad_to_position_units(&scales[i],initial[i]+(i==0 ? .02*endpoint : (i==1 && endpoint==2 ? .025 : 0)),&units));
        avatar_m_node_set_actual_position(&nodes[i],units);
        nodes[i].active_target_valid=false;
    }
    taskEXIT_CRITICAL();
}
void membench_application_switch(void)
{
    const ValidationShared *v=(const ValidationShared *)(uintptr_t)SRAM4_VALIDATION_BASE;
    const TrajectoryShared *t=(const TrajectoryShared *)(uintptr_t)SRAM4_TRAJECTORY_BASE;
    if (v->magic==VALIDATION_MAGIC) {
        const uint32_t depth=v->head-v->tail;
        if (depth>membench_application[MB_MAX_VALIDATION_QUEUE]) membench_application[MB_MAX_VALIDATION_QUEUE]=depth;
    }
    if (t->magic==TRAJECTORY_MAGIC) {
        const uint32_t depth=t->written-t->consumed;
        if (depth>membench_application[MB_MAX_TRAJECTORY_RING]) membench_application[MB_MAX_TRAJECTORY_RING]=depth;
    }
}

/* Observation-only wrappers retain the real implementation and return value. */
StateStepResult __real_state_path_validation_step(PathValidationState *,uint16_t,PathValidationOutputs *);
StateStepResult __wrap_state_path_validation_step(PathValidationState *s,uint16_t budget,PathValidationOutputs *out)
{
    StateStepResult result=__real_state_path_validation_step(s,budget,out);
    /* Includes real trajectory generation/IK and validation, not separate
     * exclusive phases. Lifetime stack values retain earlier call depth. */
    static unsigned checkpoint_calls;
    if (++checkpoint_calls % 64 == 0 || result!=STATE_STEP_RUNNING) {
        membench_checkpoint(MP_IK);
        membench_checkpoint(MP_VALIDATE);
    }
    return result;
}
bool __real_generate_line_waypoints(Vec3,Vec3,size_t,Vec3 *);
bool __wrap_generate_line_waypoints(Vec3 start,Vec3 end,size_t count,Vec3 *out)
{
    const bool ok=__real_generate_line_waypoints(start,end,count,out);
    membench_checkpoint(MP_IK);
    if (ok && count>membench_application[MB_MAX_RAW_GEOMETRY])
        membench_application[MB_MAX_RAW_GEOMETRY]=count;
    return ok;
}
bool __real_generate_arc_waypoints(Vec3,Vec3,Vec3,size_t,Vec3 *,CircularPathInfo *);
bool __wrap_generate_arc_waypoints(Vec3 start,Vec3 mid,Vec3 end,size_t count,
                                    Vec3 *out,CircularPathInfo *info)
{
    const bool ok=__real_generate_arc_waypoints(start,mid,end,count,out,info);
    membench_checkpoint(MP_IK);
    if (ok && count>membench_application[MB_MAX_RAW_GEOMETRY])
        membench_application[MB_MAX_RAW_GEOMETRY]=count;
    return ok;
}
TrajectoryReadResult __real_trajectory_m7_take(TrajectoryConsumer *,uint32_t,TrajectorySample *);
TrajectoryReadResult __wrap_trajectory_m7_take(TrajectoryConsumer *c,uint32_t index,TrajectorySample *out)
{
    const TrajectoryReadResult result=__real_trajectory_m7_take(c,index,out);
    if (result==TRAJECTORY_READ_OK) ++membench_application[MB_PLAYBACK_SAMPLES];
    return result;
}
TrajectoryReadResult __real_trajectory_m7_skip(TrajectoryConsumer *,uint32_t,uint32_t);
TrajectoryReadResult __wrap_trajectory_m7_skip(TrajectoryConsumer *c,uint32_t index,uint32_t count)
{
    const TrajectoryReadResult result=__real_trajectory_m7_skip(c,index,count);
    if (result==TRAJECTORY_READ_OK) membench_application[MB_SKIPPED_PLAYBACK_SAMPLES]+=count;
    return result;
}
/* Count successful real stream samples independently of artifact metadata. */
bool __real_single_line_stream_next(SingleLineStream *,SingleLineStreamSample *);
bool __wrap_single_line_stream_next(SingleLineStream *s,SingleLineStreamSample *out)
{
    const bool ok=__real_single_line_stream_next(s,out);
    if(ok) ++membench_stress[MS_GENERATED];
    return ok;
}
bool __real_single_circular_stream_next(SingleCircularStream *,SingleCircularStreamSample *);
bool __wrap_single_circular_stream_next(SingleCircularStream *s,SingleCircularStreamSample *out)
{
    const bool ok=__real_single_circular_stream_next(s,out);
    if(ok) ++membench_stress[MS_GENERATED];
    return ok;
}
void *__real__sbrk(ptrdiff_t);
void *__wrap__sbrk(ptrdiff_t increment)
{
    static ptrdiff_t current;
    void *result=__real__sbrk(increment);
    if (result!=(void *)-1) {
        current+=increment;
        mb_c_heap_current=(int32_t)current;
        if (current>(ptrdiff_t)membench_application[MB_C_HEAP_GROWTH])
            membench_application[MB_C_HEAP_GROWTH]=current;
    }
    return result;
}
void mb_providers_initialize(void)
{
    robot_config_init_ur5(&robot);
    robot.configuration.homeDefined=true;
    const double initial[6]={.2,-1.,1.2,-1.,1.,.5};
    for (unsigned i=0;i<6;i++) {
        robot.configuration.home[i]=initial[i];
        MB_ASSERT(avatar_m_position_scale_default(&scales[i],50));
        MB_ASSERT(avatar_m_node_init(&nodes[i],i+1));
    }
#if defined(MEMBENCH_STRESS_IK)
    /* Explicit near wrist-singular virtual configuration, not different IK. */
    robot.configuration.home[4]=0.01;
#endif
    mb_set_manual_pose(0);
    backend=(CanBackend){.send=send_frame,.receive=receive_frame,.close=close_bus};
    const CanopenMasterConfig mc={.backend=&backend,.node_ids={1,2,3,4,5,6},.node_count=6,
        .heartbeat_timeout_ms=300,.sdo_timeout_ms=100};
    MB_ASSERT(canopen_master_init(&master,&mc));
    w25_model_init(&nor,NOR_BYTES,2*SLOT_SIZE);
    nor.suppress_event_trace=true;
    const W25Q512JVBus bus={w25_model_command,w25_model_time,w25_model_idle,&nor};
    MB_ASSERT(qspi_nor_validated_storage_set_bus(&bus));
    MB_ASSERT(qspi_nor_validated_storage_init(&storage,0,STORAGE_SAMPLES));
    qspi_nor_validated_storage_bind(&storage,&physical_storage);
    membench_stress[MS_SAMPLE_BYTES]=sizeof(PvExecutionSample);
    membench_stress[MS_SLOT_BYTES]=storage.slot_bytes;
    membench_stress[MS_DRIVER_CAP]=(W25Q512JV_SIZE_BYTES/2U-W25Q512JV_SECTOR_BYTES)/sizeof(PvExecutionSample);
    MB_ASSERT(2U*storage.slot_bytes<=W25Q512JV_SIZE_BYTES);
    homing=(HomingConfig){.duration=.02,.dt=.002,.positionTolerance=.001,.requiredStableCycles=2,.maxVerificationCycles=100};
    teaching=(TeachingConfig){.default_speed_mps=.010f,.minimum_speed_mps=.001f,.maximum_speed_mps=.1f,
        .speed_low_mps=.005f,.speed_medium_mps=.010f,.speed_high_mps=.025f,
        .duplicate_position_tolerance_m=.001f,.duplicate_orientation_tolerance_rad=.01f,
        .minimum_point_separation_m=.002f,.collinearity_epsilon_m2=1e-10f};
    validation=(PathValidationConfig){.default_tcp_speed_mps=.01,.max_tcp_speed_mps=.1,
        .max_tcp_acceleration_mps2=.25,.max_tcp_jerk_mps3=1.,.minimum_segment_length_m=.002,
        .maximum_fk_position_error_m=.002,.maximum_fk_orientation_error_rad=.02,
        .minimum_singularity_sigma=0,.maximum_joint_step_rad=.2,
        .maximum_position_quantization_error_rad=.001,.geometry_points_per_segment=512,.arc_length_spacing_m=.005};
#if defined(MEMBENCH_STRESS_LONG_LINE) || defined(MEMBENCH_STRESS_CAPACITY)
    double qa[6]={.2,-1,1.2,-1,1,.5}, qb[6]={.22,-1,1.2,-1,1,.5};
    double ta[4][4],tb[4][4];
    control_fk(&robot,qa,ta); control_fk(&robot,qb,tb);
    double distance=0;
    for (unsigned i=0;i<3;i++) distance+=(ta[i][3]-tb[i][3])*(ta[i][3]-tb[i][3]);
    double speed=sqrt(distance)/18.0; /* legacy long-line: ~9000 samples */
#if defined(MEMBENCH_STRESS_CAPACITY)
    /* Input selection only. All actual samples still traverse production IK,
     * numerical validation, asynchronous storage and CRC-checked playback.
     * Leave 256 samples for S-curve ramps/float endpoint quantization; assert
     * the actual result lies in the final 512 entries of the configured slot. */
    speed=sqrt(distance)/((STORAGE_SAMPLES-256U)*PATH_VALIDATION_SAMPLE_PERIOD_S);
#endif
    teaching.minimum_speed_mps=.000001f;
    teaching.default_speed_mps=(float)speed;
    validation.default_tcp_speed_mps=speed;
#endif
    adls_default_parameters(&validation.ik_parameters);
    workspace=(PathValidationWorkspace){.geometry_capacity=512,.raw_geometry=raw,.arc_geometry=arc,
        .l_original=lengths,.l_arc=arc_lengths,.ik_scratch=&ik_scratch};
    validation_m7_init(&client,(ValidationShared *)(uintptr_t)SRAM4_VALIDATION_BASE);
    proxy=validation_m7_storage(&client,STORAGE_SAMPLES);
    approach=(ApproachConfig){.duration_safety_factor=1.2,.minimum_leg_duration_s=.02,
        .maximum_leg_duration_s=10,.final_position_tolerance_rad=.005,.following_error_limit_rad=.1,
        .required_stable_cycles=2,.maximum_verification_cycles=100,.validation_samples_per_step=64,
        .require_collision_check=true};
    approach_services=(ApproachServices){.read_validated_sample=read_first,.collision_free=collision,
        .controlled_stop=stop,.controlled_stop_timeout_ms=20};
    execution=(PathExecutionConfig){.controlled_stop_timeout_ms=20,.clearance_stable_cycles=2};
    physical_execution=(PathExecutionServices){.set_wire_feed_enabled=wire,.prepare_retraction=prepare,
        .step_retraction=retract,.clearance_verified=prepare,.controlled_stop=stop,.prefill_timeout_ms=100};
    MB_ASSERT(trajectory_execution_bind(&binding,(TrajectoryShared *)(uintptr_t)SRAM4_TRAJECTORY_BASE,
                                       &mb_artifact,&physical_execution));
    MB_ASSERT(trajectory_execution_attach_playback(&binding,(ValidationShared *)(uintptr_t)SRAM4_VALIDATION_BASE));
    paused=(PausedServices){.command_hold=stop,.wire_feed_off=safe};
    faults=(FaultServices){.force_safe_outputs=safe};
    emergency=(EmergencyStopServices){.force_safe_outputs=safe};
    HandGuidingDryRunConfig gc={.max_sensor_age_us=3000,.max_feedback_age_us=10000,
        .max_runtime_age_ms=20,.max_safety_age_ms=20,.require_new_feedback=true,
        .read_sample=application_ft_service_read};
    gc.pipeline_config.sensor.geometry_verified=true;
    gc.pipeline_config.sensor.flange_T_sensor.rotation_wxyz[0]=1;
    gc.pipeline_config.sensor.sensor_T_grip.rotation_wxyz[0]=1;
    gc.pipeline_config.bias.valid=true;
    gc.pipeline_config.require_new_sample=true;
    gc.pipeline_config.mapper.model_verified=true;
    gc.pipeline_config.mapper.damping_lambda=.02;
    gc.pipeline_config.mapper.minimum_sigma=1e-10;
    gc.pipeline_config.mapper.maximum_step_s=.004;
    gc.pipeline_config.admittance.maximum_step_s=.004;
    for (unsigned i=0;i<6;i++) {
        gc.pipeline_config.admittance.virtual_mass[i]=2;
        gc.pipeline_config.admittance.damping[i]=4;
        gc.pipeline_config.admittance.speed_limit[i]=.5;
        gc.pipeline_config.admittance.acceleration_limit[i]=10;
        gc.pipeline_config.mapper.joint_acceleration_limit[i]=100;
        gc.pipeline_config.mapper.tracking_error_limit[i]=.2;
    }
    MB_ASSERT(hand_guiding_dry_run_init(&mb_guidance,&gc));
    mb_config=(SupervisorTaskConfig){.canopen_master=&master,.avatar_position_scales=scales,.robot=&robot,
        .homing_config=&homing,.teaching_config=&teaching,.validation_config=&validation,
        .validation_workspace=&workspace,.validation_storage=&proxy,.validated_trajectory=&mb_artifact,
        .validation_run_in_worker=true,.validation_worker_priority=2,.validation_worker_program=&worker_program,
        .validation_sample_budget=64,.first_program_id=1,.period_ticks=2,
        .ipc=(IpcShared *)(uintptr_t)SRAM4_IPC_BASE,.validation_enter_ready=validation_idle,
        .approach_config=&approach,.approach_services=&approach_services,
        .path_execution_config=&execution,.path_execution_services=&binding.services,
        .paused_services=&paused,.fault_services=&faults,.emergency_stop_services=&emergency,
        .io={.read_inputs=inputs,.write_outputs=outputs},.drive_restart_board={.read=board},
        .reset_diagnostics={.captured=true,.cause=RESET_CAUSE_POWER_ON},
        .safety_evidence={.verify=verify,.max_age_ms=100},.ipc_session={.issue=issue},
        .guidance_dry_run=hand_guiding_dry_run_port(&mb_guidance)};
    previous_tick=xTaskGetTickCount();
}

void mb_arm_fault(unsigned mode)
{
    MB_ASSERT(mode==MEMBENCH_FAULT_MODE && mode!=MF_NONE && active_fault==MF_NONE);
    membench_stress[MS_INJECT_TICK]=xTaskGetTickCount();
    active_fault=mode;
    membench_checkpoint(MP_FAULT);
}
void mb_stress_guards(void)
{
    MB_ASSERT(membench_stress[MS_GUARD]==MB_STRESS_GUARD && membench_stress[MB_STRESS_WORDS-1]==MB_STRESS_GUARD);
    MB_ASSERT(raw_guard.lo==MB_STRESS_GUARD && raw_guard.hi==MB_STRESS_GUARD);
    MB_ASSERT(arc_guard.lo==MB_STRESS_GUARD && arc_guard.hi==MB_STRESS_GUARD);
    MB_ASSERT(length_guard.lo==MB_STRESS_GUARD && length_guard.hi==MB_STRESS_GUARD);
    MB_ASSERT(arc_length_guard.lo==MB_STRESS_GUARD && arc_length_guard.hi==MB_STRESS_GUARD);
}
extern volatile uint32_t membench_phases[404];
/* TASK CONTEXT ONLY: never invoke queue/task APIs from the PendSV trace hook. */
void mb_stress_observe(void)
{
    if (!membench_application[MB_PHASE]) return;
    taskENTER_CRITICAL();
    const ValidationShared *v=(const ValidationShared *)(uintptr_t)SRAM4_VALIDATION_BASE;
    const TrajectoryShared *t=(const TrajectoryShared *)(uintptr_t)SRAM4_TRAJECTORY_BASE;
    const uint32_t vd=v->magic==VALIDATION_MAGIC ? v->head-v->tail : 0;
    const uint32_t td=t->magic==TRAJECTORY_MAGIC ? t->written-t->consumed : 0;
    const uint32_t fd=serial ? atomic_load(&serial->write_cursor)-atomic_load(&serial->read_cursor) : 0;
    QueueHandle_t queue=supervisor_task_queue();
    const uint32_t qd=queue ? uxQueueMessagesWaiting(queue) : 0;
    const uint32_t cd=rx_tail-rx_head;
    MB_ASSERT(vd<=VALIDATION_QUEUE_CAPACITY && td<=TRAJECTORY_CAPACITY && fd<=FT_SERIAL_RING_SIZE);
    MB_ASSERT(qd<=32 && storage.page_used<=256 && cd<=64 && active_read_batch<=TRAJECTORY_BATCH);
    unsigned p=membench_application[MB_PHASE];
    unsigned slot=p==MB_STARTUP ? MP_STARTUP : p==MB_IDLE ? MP_IDLE : p==MB_TEACHING ? MP_TEACH :
        p==MB_VALIDATION ? MP_VALIDATE : p==MB_PLAYBACK ? MP_PLAYBACK : p==MB_CAPACITY ? MP_CAPACITY :
        p==MB_FAULTS ? MP_FAULT : MP_PAUSE;
    if (active_fault) slot=MP_FAULT;
    volatile uint32_t *r=&membench_stress[20+MB_STRESS_CYCLES*48+slot*16];
    const uint32_t score=vd*1024/VALIDATION_QUEUE_CAPACITY+td*1024/TRAJECTORY_CAPACITY+
        fd*1024/FT_SERIAL_RING_SIZE+qd*1024/32+storage.page_used*1024/256;
    if (!r[0] || score>r[15]) {
        r[1]=xTaskGetTickCount(); r[2]=slot; r[3]=vd; r[4]=td; r[5]=fd; r[6]=qd;
        r[7]=storage.page_used; r[8]=active_read_batch; r[9]=uxTaskGetNumberOfTasks();
        r[10]=xPortGetFreeHeapSize(); r[11]=xPortGetMinimumEverFreeHeapSize();
        r[12]=membench_phases[4+slot*40+6]; r[13]=membench_phases[4+slot*40+7];
        r[14]=membench_application[MB_C_HEAP_GROWTH]; r[15]=score;
    }
    const uint32_t occupancy[6]={vd,td,fd,qd,storage.page_used,active_read_batch};
    for(unsigned i=0;i<6;i++) if(occupancy[i]>membench_stress[MB_STRESS_WORDS-7+i])
        membench_stress[MB_STRESS_WORDS-7+i]=occupancy[i];
    ++r[0]; ++membench_stress[MS_OBSERVATIONS];
    taskEXIT_CRITICAL();
}
