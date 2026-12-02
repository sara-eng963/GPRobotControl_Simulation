/* Real FreeRTOS workload driver. No mocked queues, scheduler, longjmp, private
 * Supervisor state injection, or replacement numerical algorithms. */
#include "application.h"
#include <string.h>

static StaticTask_t scenario_tcb, peer_tcb;
static StackType_t scenario_stack[4096], peer_stack[512];
static SupervisorDiagnostics diagnostics;
static TaskHandle_t peer_handle;
static void expected_fault(unsigned mode);

static void inspect(void)
{
    mb_stress_observe();
    MB_ASSERT(supervisor_task_get_diagnostics(&diagnostics));
    const uint32_t state=diagnostics.machine.activeState;
    static TickType_t last_memory_tick;
    if (xTaskGetTickCount()-last_memory_tick>=25) {
        unsigned p=membench_application[MB_PHASE];
        unsigned slot=p==MB_STARTUP ? (state==ROBOT_STATE_HOMING ? MP_IDLE : MP_STARTUP) :
            p==MB_IDLE ? MP_IDLE : p==MB_TEACHING ? MP_TEACH :
            p==MB_VALIDATION ? MP_VALIDATE : p==MB_PLAYBACK ? MP_PLAYBACK :
            p==MB_CAPACITY ? MP_CAPACITY : p==MB_FAULTS ? MP_FAULT : MP_PAUSE;
        membench_checkpoint(slot);
        last_memory_tick=xTaskGetTickCount();
    }
    if (membench_application[MB_LAST_STATE]!=state) ++membench_application[MB_TRANSITIONS];
    membench_application[MB_LAST_STATE]=state;
    membench_application[MB_LAST_BOOT_PHASE]=diagnostics.boot.phase;
    membench_application[MB_LAST_FAULT]=diagnostics.machine.activeFaultCode;
    membench_application[MB_LAST_VALIDATION_RESULT]=diagnostics.validation.report.result;
    membench_application[MB_LAST_VALIDATION_ERROR]=diagnostics.validation.report.error;
    membench_application[MB_LAST_EXECUTION_ERROR]=diagnostics.execution.error;
    membench_application[MB_LAST_EXECUTION_PHASE]=diagnostics.execution.phase;
    membench_application[MB_GUIDANCE_OK]=diagnostics.guidance_dry_run_ok_cycles;
    if (diagnostics.segment_count>membench_application[MB_MAX_PROGRAM_SEGMENTS])
        membench_application[MB_MAX_PROGRAM_SEGMENTS]=diagnostics.segment_count;
    SupervisionProgressSample sample;
    if (application_ipc_service_get_progress(&sample)) membench_application[MB_PEER_PROGRESS]=sample.sequence;
}
static void phase(unsigned id)
{
    unsigned previous=membench_application[MB_PHASE];
    if (previous) membench_checkpoint(previous==MB_STARTUP ? MP_STARTUP :
        previous==MB_IDLE ? MP_IDLE : previous==MB_TEACHING ? MP_TEACH :
        previous==MB_VALIDATION ? MP_VALIDATE : previous==MB_PLAYBACK ? MP_PLAYBACK :
        previous==MB_CAPACITY ? MP_CAPACITY : previous==MB_FAULTS ? MP_FAULT : MP_PAUSE);
    membench_application[MB_PHASE]=id;
    membench_application[MB_PHASE_TICK]=xTaskGetTickCount();
}
static void pass(unsigned id) { membench_application[MB_COMPLETED] |= 1U << id; }
static void wait_state(RobotStateId desired, uint32_t limit)
{
    membench_application[MB_WAITING_STATE]=desired;
    const TickType_t start=xTaskGetTickCount();
    for (;;) {
        inspect();
        if (diagnostics.machine.activeState==desired) return;
        MB_ASSERT(xTaskGetTickCount()-start<limit);
        MB_ASSERT(diagnostics.machine.activeState!=ROBOT_STATE_FAULT &&
                  diagnostics.machine.activeState!=ROBOT_STATE_EMERGENCY_STOP);
        vTaskDelay(2);
    }
}
static void hmi(SupervisorHmiCommand command)
{
    const TickType_t start=xTaskGetTickCount();
    ApplicationControllerStatus status;
    MB_ASSERT(application_ipc_service_read_status(&status,100));
    const uint32_t before=status.last_hmi_received_sequence;
    for (;;) {
        /* Queue acceptance is not M7 acceptance. Retry an unacknowledged
         * operator request with varying phase against the 10ms status cycle.
         * The real peer's challenge/session checks are never bypassed. */
        if (application_ipc_service_submit_hmi(command)) vTaskDelay(13);
        else vTaskDelay(2);
        if (application_ipc_service_read_status(&status,100) &&
            status.last_hmi_received_sequence!=before) break;
        MB_ASSERT(xTaskGetTickCount()-start<500);
    }
    inspect();
}
static void wait_points(unsigned count)
{
    const TickType_t start=xTaskGetTickCount();
    do { vTaskDelay(2); inspect(); MB_ASSERT(xTaskGetTickCount()-start<100); }
    while (diagnostics.captured_points<count);
}
static void teach_segment(unsigned *endpoint)
{
    hmi(SUP_HMI_LINE);
    wait_state(ROBOT_STATE_TEACHING,100);
    if (!diagnostics.captured_points) { hmi(SUP_HMI_RECORD); wait_points(1); }
    *endpoint ^= 1;
    mb_set_manual_pose(*endpoint);
    vTaskDelay(20);
    hmi(SUP_HMI_RECORD);
    wait_points(2);
}
static void peer(void *unused)
{
    (void)unused;
    application_ipc_service_run();
}
static void playback(bool production, bool pause)
{
    MB_ASSERT(mb_cache_first_sample());
    hmi(production ? SUP_HMI_START_REPLAY : SUP_HMI_VALIDATE_PREVIEW);
    wait_state(ROBOT_STATE_PATH_EXECUTION,5000);
    if (MEMBENCH_FAULT_MODE==MF_FEEDBACK) expected_fault(MF_FEEDBACK);
    if (pause) {
        vTaskDelay(30);
        hmi(SUP_HMI_PAUSE);
        wait_state(ROBOT_STATE_PAUSED,100);
        membench_checkpoint(MP_PAUSE);
        vTaskDelay(20);
        hmi(SUP_HMI_RESUME);
        wait_state(ROBOT_STATE_PATH_EXECUTION,100);
        membench_checkpoint(MP_PAUSE);
    }
    const TickType_t start=xTaskGetTickCount();
    while (diagnostics.machine.activeState!=ROBOT_STATE_IDLE) {
        vTaskDelay(2); inspect();
        MB_ASSERT(xTaskGetTickCount()-start<(uint32_t)(mb_artifact.sample_count*2U+60000U));
        MB_ASSERT(diagnostics.machine.activeState!=ROBOT_STATE_FAULT);
    }
    MB_ASSERT(diagnostics.machine.validatedTrajectoryAvailable);
    MB_ASSERT(diagnostics.machine.previewAccepted);
    ++membench_application[MB_PLAYBACKS];
    membench_application[MB_EXPECTED_PLAYBACK_SAMPLES]+=mb_artifact.sample_count;
    MB_ASSERT(membench_application[MB_PLAYBACK_SAMPLES]+membench_application[MB_SKIPPED_PLAYBACK_SAMPLES]
                ==membench_application[MB_EXPECTED_PLAYBACK_SAMPLES]);
}
void mb_scenario(void *unused)
{
    (void)unused;
    phase(MB_STARTUP);
    mb_providers_initialize();
    MB_ASSERT(application_validation_service_start());
    MB_ASSERT(application_ipc_service_initialize());
    MB_ASSERT(application_ft_service_start());
    peer_handle=xTaskCreateStatic(peer,"M4IPC",512,NULL,5,peer_stack,&peer_tcb);
    MB_ASSERT(peer_handle);
    MB_ASSERT(supervisor_task_init(&mb_config));
    MB_ASSERT(supervisor_task_start(9));
    const TickType_t start=xTaskGetTickCount();
    do {
        vTaskDelay(2); inspect();
        MB_ASSERT(xTaskGetTickCount()-start<3000);
        MB_ASSERT(diagnostics.machine.activeState!=ROBOT_STATE_FAULT);
    } while (diagnostics.boot.phase!=BOOT_PHASE_WAIT_AUTHORIZATION);
    vTaskDelay(10); /* observe released approval after valid startup evidence */
    mb_operator_pressed=true;
    wait_state(ROBOT_STATE_IDLE,1000);
    MB_ASSERT(membench_application[MB_CAN_SYNCS]>20);
    pass(MB_STARTUP);
    phase(MB_IDLE);
    const uint32_t held=membench_application[MB_CAN_SYNCS];
    vTaskDelay(40); inspect();
    MB_ASSERT(diagnostics.machine.activeState==ROBOT_STATE_IDLE);
    MB_ASSERT(membench_application[MB_CAN_SYNCS]>held);
    pass(MB_IDLE);
    membench_application[MB_HEAP_AT_START]=xPortGetFreeHeapSize();
    membench_application[MB_TASK_COUNT]=uxTaskGetNumberOfTasks();
    if (MEMBENCH_FAULT_MODE==MF_HEARTBEAT || MEMBENCH_FAULT_MODE==MF_IPC)
        expected_fault(MEMBENCH_FAULT_MODE);
    unsigned endpoint=0;
    for (unsigned round=0;round<MEMBENCH_REPETITIONS;round++) {
        mb_stress_cycle_begin(round);
        phase(MB_TEACHING);
#if defined(MEMBENCH_STRESS_ARC)
        hmi(SUP_HMI_ARC);
        wait_state(ROBOT_STATE_TEACHING,100);
        mb_set_manual_pose(0); vTaskDelay(20); hmi(SUP_HMI_RECORD); wait_points(1);
        mb_set_manual_pose(1); vTaskDelay(20); hmi(SUP_HMI_RECORD); wait_points(2);
        mb_set_manual_pose(2); vTaskDelay(20); hmi(SUP_HMI_RECORD); wait_points(3);
        endpoint=0;
#else
        teach_segment(&endpoint);
#endif
        MB_ASSERT(diagnostics.segment_count==1);
        vTaskDelay(60); inspect();
        MB_ASSERT(membench_application[MB_FT_FRAMES]>0);
        MB_ASSERT(diagnostics.guidance_dry_run_ok_cycles>0);
        pass(MB_TEACHING);
        if (MEMBENCH_FAULT_MODE==MF_FT_TIMEOUT) expected_fault(MF_FT_TIMEOUT);
        phase(MB_VALIDATION);
        if (MEMBENCH_FAULT_MODE==MF_STORAGE_WRITE) mb_arm_fault(MF_STORAGE_WRITE);
        hmi(SUP_HMI_VALIDATE_PREVIEW);
        wait_state(ROBOT_STATE_IDLE,MEMBENCH_STORAGE_SAMPLES*4U+60000U);
        if (MEMBENCH_FAULT_MODE==MF_STORAGE_WRITE) {
            MB_ASSERT(diagnostics.validation.report.result==PV_RESULT_INVALID);
            MB_ASSERT(diagnostics.validation.report.error==PV_ERR_STORAGE);
            MB_ASSERT(!diagnostics.machine.validatedTrajectoryAvailable);
            MB_ASSERT(membench_application[MB_STORAGE_WRITES]==64 && membench_application[MB_STORAGE_COMMITS]==0);
            mb_fault_finish(ROBOT_STATE_IDLE,PV_ERR_STORAGE);
        }
        MB_ASSERT(diagnostics.machine.validatedTrajectoryAvailable);
        MB_ASSERT(diagnostics.validation.report.result==PV_RESULT_VALID);
        MB_ASSERT(mb_artifact.sample_count>=TRAJECTORY_CAPACITY);
#if defined(MEMBENCH_STRESS_LONG_LINE)
        MB_ASSERT(mb_artifact.sample_count>=8500 && mb_artifact.sample_count<=10000);
#endif
#if defined(MEMBENCH_STRESS_CAPACITY)
        MB_ASSERT(mb_artifact.sample_count>=MEMBENCH_STORAGE_SAMPLES-512U && mb_artifact.sample_count<=MEMBENCH_STORAGE_SAMPLES);
#endif
        ++membench_application[MB_VALIDATIONS];
        membench_application[MB_VALIDATED_SAMPLES]+=mb_artifact.sample_count;
        pass(MB_VALIDATION);
        phase(MB_PLAYBACK);
        playback(false,round==0);
        if (round==0) playback(true,false);
        pass(MB_PLAYBACK);
        const uint32_t cycle_samples=mb_artifact.sample_count;
        hmi(SUP_HMI_RESET);
        MB_ASSERT(!diagnostics.machine.validatedTrajectoryAvailable);
        if (round<2) membench_application[round==0 ? MB_HEAP_AFTER_FIRST : MB_HEAP_AFTER_SECOND]=xPortGetFreeHeapSize();
        mb_stress_cycle_end(round,cycle_samples);
        MB_ASSERT(xPortGetFreeHeapSize()==membench_application[MB_HEAP_AT_START]);
    }
    phase(MB_TRANSITIONS_PHASE);
    MB_ASSERT(membench_application[MB_TRANSITIONS]>=15);
    pass(MB_TRANSITIONS_PHASE);
    phase(MB_CAPACITY);
    for (unsigned i=0;i<TEACHING_MAX_SEGMENTS;i++) {
        teach_segment(&endpoint);
        MB_ASSERT(diagnostics.segment_count==i+1);
    }
    membench_application[MB_MAX_PROGRAM_SEGMENTS]=diagnostics.segment_count;
    hmi(SUP_HMI_LINE);
    MB_ASSERT(diagnostics.segment_count==TEACHING_MAX_SEGMENTS);
    endpoint ^= 1;
    mb_set_manual_pose(endpoint);
    vTaskDelay(20);
    hmi(SUP_HMI_RECORD);
    MB_ASSERT(diagnostics.segment_count==TEACHING_MAX_SEGMENTS);
    MB_ASSERT(diagnostics.teaching.error==TEACH_ERR_SEGMENT_CAPACITY);
    mb_ft_capacity();
    MB_ASSERT(membench_application[MB_MAX_RAW_GEOMETRY]==512);
    MB_ASSERT(membench_application[MB_MAX_TRAJECTORY_RING]==TRAJECTORY_CAPACITY);
    MB_ASSERT(membench_application[MB_MAX_VALIDATION_QUEUE]==VALIDATION_QUEUE_CAPACITY);
    /* Final capacity stress intentionally exercises the production overload
     * fault, after the positive operation cycles completed. */
    taskENTER_CRITICAL();
    SupervisorMessage message={.type=SUPERVISOR_MESSAGE_GUIDED_TARGET};
    unsigned sent=0;
    while (supervisor_task_post(&message,0)) ++sent;
    membench_application[MB_MAX_SUPERVISOR_QUEUE]=sent;
    MB_ASSERT(sent==32);
    taskEXIT_CRITICAL();
    pass(MB_CAPACITY);
    phase(MB_FAULTS);
    vTaskDelay(10); inspect();
    MB_ASSERT(diagnostics.machine.activeState==ROBOT_STATE_FAULT);
    MB_ASSERT(membench_application[MB_SAFE_OUTPUT_CALLS]>0);
    const uint32_t stopped=membench_application[MB_CAN_TARGETS];
    MB_ASSERT(supervisor_task_post_hmi(SUP_HMI_RESUME,0));
    vTaskDelay(10); inspect();
    MB_ASSERT(diagnostics.machine.activeState==ROBOT_STATE_FAULT);
    MB_ASSERT(membench_application[MB_CAN_TARGETS]==stopped);
    membench_application[MB_RESTART_DENIED]=1;
    vTaskDelay(10);
    FtSensorSample sample;
    MB_ASSERT(mb_ft_stopped);
    MB_ASSERT(!application_ft_service_read(NULL,&sample));
    membench_application[MB_FT_FAULT_VERIFIED]=1;
    mb_estop=true;
    vTaskDelay(10); inspect();
    MB_ASSERT(diagnostics.machine.activeState==ROBOT_STATE_EMERGENCY_STOP);
    MB_ASSERT(membench_application[MB_CAN_TARGETS]==stopped);
    pass(MB_FAULTS);
    membench_checkpoint(MP_FAULT);
    mb_stress_guards();
    membench_application[MB_STATUS]=1;
    for (;;) vTaskDelay(100);
}
/* Each image injects one provider/service loss; no private Supervisor mutation. */
static void expected_fault(unsigned mode)
{
    const uint32_t rejected=diagnostics.guidance_dry_run_rejected_cycles;
    const uint32_t timeouts=membench_stress[MS_FT_TIMEOUTS];
    mb_arm_fault(mode);
    if(mode==MF_IPC) vTaskSuspend(peer_handle); /* this service only, not a core crash */
    const TickType_t start=xTaskGetTickCount();
    if(mode==MF_FT_TIMEOUT) {
        vTaskDelay(30); inspect();
        FtSensorSample sample;
        MB_ASSERT(!application_ft_service_read(NULL,&sample));
        MB_ASSERT(membench_stress[MS_FT_TIMEOUTS]>timeouts);
        MB_ASSERT(diagnostics.guidance_dry_run_rejected_cycles>rejected);
        /* Observation-only guidance rejects stale samples; no global fault is
         * promised by this production service. Verify the actual policy. */
        MB_ASSERT(diagnostics.machine.activeState==ROBOT_STATE_TEACHING);
        MB_ASSERT(diagnostics.machine.activeFaultCode==0);
        mb_fault_finish(ROBOT_STATE_TEACHING,0);
    }
    do {
        vTaskDelay(2); inspect();
        MB_ASSERT(xTaskGetTickCount()-start<3000);
        MB_ASSERT(diagnostics.machine.activeState!=ROBOT_STATE_EMERGENCY_STOP);
    } while(diagnostics.machine.activeState!=ROBOT_STATE_FAULT);
    const uint32_t detail=diagnostics.machine.activeFaultCode & 0xFFFFU;
    if(mode==MF_HEARTBEAT) MB_ASSERT(detail==0xE111U || detail==0xE0B1U);
    else if(mode==MF_IPC) MB_ASSERT(detail==0xE018U);
    else {
        MB_ASSERT(mode==MF_FEEDBACK);
        MB_ASSERT(diagnostics.execution.error==PATH_EXEC_ERR_CYCLIC_FEEDBACK);
        MB_ASSERT(detail==PATH_EXEC_ERR_CYCLIC_FEEDBACK);
    }
    vTaskDelay(20); inspect();
    MB_ASSERT(membench_application[MB_SAFE_OUTPUT_CALLS]>0);
    const uint32_t stopped=membench_application[MB_CAN_TARGETS];
    MB_ASSERT(supervisor_task_post_hmi(SUP_HMI_RESUME,0));
    vTaskDelay(20); inspect();
    MB_ASSERT(diagnostics.machine.activeState==ROBOT_STATE_FAULT);
    MB_ASSERT(membench_application[MB_CAN_TARGETS]==stopped);
    membench_application[MB_RESTART_DENIED]=1;
    mb_fault_finish(ROBOT_STATE_FAULT,diagnostics.machine.activeFaultCode);
}

void membench_application_start(void)
{
    /* Test device bytes are outside MCU SRAM. Add a single explicit MPU region
     * for this virtual NOR backing store; preserve all production MPU regions. */
    MPU_Region_InitTypeDef region={.Enable=MPU_REGION_ENABLE,.Number=MPU_REGION_NUMBER2,
        .BaseAddress=0x90000000,.Size=MPU_REGION_SIZE_64MB,.AccessPermission=MPU_REGION_FULL_ACCESS,
        .DisableExec=MPU_INSTRUCTION_ACCESS_DISABLE,.TypeExtField=MPU_TEX_LEVEL1};
    HAL_MPU_Disable();
    HAL_MPU_ConfigRegion(&region);
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
    MB_ASSERT(xTaskCreateStatic(mb_scenario,"BenchScenario",4096,NULL,3,scenario_stack,&scenario_tcb));
}
