/* Execute the exact production wrapper, including private worker ownership.
 * Including this TU exposes private state without adding a firmware test API.
 * Only scheduling/IPC are mocked. --wrap supplies a numerical batch seam for
 * precise preemption at RUNNING/COMPLETE/FAILED publication boundaries; the
 * separate production validation fixture executes the real numerical engine.
 * These tests do not establish physical stopping or real-time deadlines.
 */
#ifndef ALIGNMENT_SUPERVISOR_SOURCE
#define ALIGNMENT_SUPERVISOR_SOURCE "supervisor_task.c"
#endif
#include ALIGNMENT_SUPERVISOR_SOURCE
#include "fake_joint_drive.h"
#include "../../ServoDrive/CiA402/cia402.h"
#include <setjmp.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); \
} } while (0)

static SupervisorTaskContext ctx;
static CanopenMaster master;
static FakeDrive drive;
static RobotConfig robot;
static AvatarMPositionScale scales[ROBOT_DOF];
static TeachingConfig teaching_config;
static TaughtProgram frozen_program;
static ValidatedTrajectory trajectory;
static ApproachConfig approach_config;
static ApproachServices approach_services;
static PathExecutionConfig execution_config;
static PathExecutionServices execution_services;
static HomingConfig homing_config;
static PausedServices paused_services;
static FaultServices fault_services;
static EmergencyStopServices emergency_services;
static unsigned critical_depth, stop_calls, off_calls, abort_calls, batches;
static bool stopped, stop_ok;
static TickType_t now_tick;
static jmp_buf worker_exit;
static bool in_worker, cancel_in_batch, cancel_at_delay;
static StateStepResult batch_result;

void alignment_enter_critical(void) { ++critical_depth; }
void alignment_exit_critical(void) { CHECK(critical_depth > 0); --critical_depth; }
TickType_t xTaskGetTickCount(void) { return now_tick; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return &ctx; }

/* All unused RTOS functions are discarded with --gc-sections. */
bool ipc_valid(const IpcShared *ipc) { return ipc != NULL; }
static IpcMessage p03_last_m7_status;
bool ipc_m7_send(IpcShared *ipc, const IpcMessage *msg)
{ (void)ipc; p03_last_m7_status = *msg; return true; }
static IpcMessage p03_ipc_frames[16];
static unsigned p03_ipc_read, p03_ipc_write;
static void p03_ipc_push(IpcMessage msg)
{
    if (p03_ipc_write < 16U) p03_ipc_frames[p03_ipc_write++] = msg;
}
bool ipc_m7_receive(IpcShared *ipc, IpcMessage *msg)
{
    (void)ipc;
    if (p03_ipc_read >= p03_ipc_write) return false;
    *msg = p03_ipc_frames[p03_ipc_read++];
    return true;
}

static bool owner(void *unused) { (void)unused; return true; }

/* These source-level Supervisor fixtures route drive I/O through FakeDrive.
 * Supply a valid, explicitly queue-only backend descriptor for the master
 * permission gate. It must not simulate successful CAN transmission. */
static CanBackendResult alignment_unused_send(void *unused, const CanFrame *frame)
{ (void)unused; (void)frame; return CAN_BACKEND_ERROR; }
static CanBackendResult alignment_unused_receive(void *unused, CanFrame *frame)
{ (void)unused; (void)frame; return CAN_BACKEND_WOULD_BLOCK; }
static CanBackend alignment_unused_backend = {
    .send = alignment_unused_send, .receive = alignment_unused_receive,
    .confirmed_cycle_required = false
};
static bool stop(bool *out, void *unused)
{ (void)unused; ++stop_calls; *out = stopped; return stop_ok; }
static bool relay(bool enabled, void *unused)
{ (void)unused; CHECK(!enabled); ++off_calls; return true; }
static bool safe(void *unused) { (void)unused; ++off_calls; return true; }
static bool read_sample(uint32_t index, PvExecutionSample *out, void *unused)
{ (void)unused; memset(out, 0, sizeof(*out)); (void)index; return true; }
static bool yes(void *unused) { (void)unused; return true; }
static StateStepResult complete(void *unused) { (void)unused; return STATE_STEP_COMPLETE; }

static uint32_t p03_fixture_sequence;
static bool p03_fixture_verify(void *unused,
    const RobotSafetySnapshot *s, uint32_t *session, uint32_t *sequence)
{
    (void)unused; (void)s;
    *session = 51U; *sequence = ++p03_fixture_sequence;
    return true;
}
static void setup(RobotStateId state)
{
    memset(&ctx, 0, sizeof(ctx));
    memset(&master, 0, sizeof(master));
    memset(&trajectory, 0, sizeof(trajectory));
    memset(&frozen_program, 0, sizeof(frozen_program));
    memset(&g_timing, 0, sizeof(g_timing));
    p03_ipc_read = p03_ipc_write = 0U;
    state_machine_init(&ctx.machine);
    state_machine_enable_unified_execution(&ctx.machine);
    ctx.machine.activeState = state;
    ctx.entered_state = state;
    ctx.machine.safety = (RobotSafetySnapshot){.statusValid=true, .motionPermitted=true,
        .drivesReady=true, .communicationHealthy=true};
    fake_joint_drive_reset(&drive);
    ctx.joint_drive = fake_joint_drive_make_port(&drive);
    master.owner_check = owner;
    master.backend = &alignment_unused_backend;
    master.drive_command_permission = true;
    ctx.restart_gate.authorized = true;
    teaching_config = (TeachingConfig){
        .default_speed_mps=0.010F, .minimum_speed_mps=0.001F,
        .maximum_speed_mps=0.1F, .speed_low_mps=0.005F,
        .speed_medium_mps=0.010F, .speed_high_mps=0.025F,
        .duplicate_position_tolerance_m=0.001F,
        .duplicate_orientation_tolerance_rad=0.01F,
        .minimum_point_separation_m=0.002F, .collinearity_epsilon_m2=1e-10F
    };
    execution_config = (PathExecutionConfig){.controlled_stop_timeout_ms=20U,
                                            .clearance_stable_cycles=1U};
    execution_services = (PathExecutionServices){.read_sample=read_sample,
        .set_wire_feed_enabled=relay, .controlled_stop=stop,
        .prepare_retraction=yes, .step_retraction=complete, .clearance_verified=yes};
    approach_services = (ApproachServices){.read_validated_sample=read_sample,
        .controlled_stop=stop, .controlled_stop_timeout_ms=20U};
    fault_services = (FaultServices){.force_safe_outputs=safe};
    emergency_services = (EmergencyStopServices){.force_safe_outputs=safe};
    paused_services = (PausedServices){.command_hold=stop, .wire_feed_off=safe};
    ctx.config = (SupervisorTaskConfig){.canopen_master=&master,
        .robot=&robot, .avatar_position_scales=scales,
        .teaching_config=&teaching_config, .validated_trajectory=&trajectory,
        .validation_worker_program=&frozen_program, .validation_sample_budget=1U,
        .path_execution_config=&execution_config, .path_execution_services=&execution_services,
        .approach_config=&approach_config, .approach_services=&approach_services,
        .homing_config=&homing_config, .paused_services=&paused_services,
        .fault_services=&fault_services, .emergency_stop_services=&emergency_services};
    ctx.config.safety_evidence = (RuntimeSafetyPort){
        .verify=p03_fixture_verify, .max_age_ms=100U };
    p03_fixture_sequence = 0U;
    state_teaching_enter(&ctx.teaching, &teaching_config, 42U);
    ctx.submitted_program.program_id = 42U;
    frozen_program.program_id = 42U;
    ctx.machine.recordedProgramAvailable = true;
    ctx.machine.validatedTrajectoryAvailable = true;
    ctx.machine.previewAccepted = true;
    ctx.machine.executionMode = ROBOT_EXECUTION_PREVIEW;
    ctx.approach_outputs.report.samples_sent = 9U;
    ctx.path_execution_outputs.sample_index = 9U;
    now_tick=0U; stop_calls=off_calls=abort_calls=batches=0U;
    stopped=false; stop_ok=true; cancel_in_batch=cancel_at_delay=in_worker=false;
    critical_depth=0U;
}

static void policy(SupervisorEventType type)
{
    SupervisorEvent event = make_result_event(type, ctx.machine.activeState,
        ROBOT_FAULT_SEVERITY_NONE, 0U);
    handle_policy_event(&ctx, &event);
}

static void check_revoked(void)
{
    CHECK(!master.drive_command_permission && ctx.restart_gate.inhibited);
}

static void check_retained(void)
{
    CHECK(ctx.machine.recordedProgramAvailable && ctx.machine.validatedTrajectoryAvailable);
    CHECK(ctx.submitted_program.program_id == 42U);
    CHECK(ctx.path_execution_outputs.sample_index == 9U ||
          ctx.machine.activeState == ROBOT_STATE_PATH_EXECUTION);
}

static void check_cleared(void)
{
    CHECK(ctx.machine.activeState == ROBOT_STATE_IDLE);
    CHECK(!ctx.machine.recordedProgramAvailable && !ctx.machine.validatedTrajectoryAvailable);
    CHECK(!ctx.machine.previewAccepted && ctx.machine.executionMode == ROBOT_EXECUTION_NONE);
    CHECK(ctx.submitted_program.program_id == 0U);
    CHECK(ctx.teaching.draft.segment_count == 0U);
    CHECK(ctx.approach_outputs.report.samples_sent == 0U);
    CHECK(ctx.path_execution_outputs.sample_index == 0U);
}

static void test_hmi_and_homing(void)
{
    setup(ROBOT_STATE_TEACHING);
    const SupervisorHmiCommand commands[] = {SUP_HMI_SPEED_HIGH, SUP_HMI_SPEED_LOW,
                                            SUP_HMI_SPEED_MEDIUM};
    const TeachingEvent events[] = {TEACH_EVENT_SPEED_HIGH, TEACH_EVENT_SPEED_LOW,
                                    TEACH_EVENT_SPEED_MEDIUM};
    for (unsigned i=0; i<3U; ++i) {
        handle_hmi_command(&ctx, commands[i]);
        CHECK(ctx.pending_teaching_event == events[i]);
    }
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    check_cleared();
    setup(ROBOT_STATE_IDLE);
    for (unsigned i=0; i<3U; ++i) {
        handle_hmi_command(&ctx, (SupervisorHmiCommand)i);
        CHECK(ctx.machine.activeState == ROBOT_STATE_IDLE);
        CHECK(ctx.machine.validatedTrajectoryAvailable && ctx.machine.previewAccepted);
    }
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    check_cleared();
    setup(ROBOT_STATE_HOMING);
    ctx.homing.phase=HOMING_PHASE_EXECUTE_TRAJECTORY;
    ctx.homing.samplesSent=17U;
    ctx.homing.lastCommandMs=100U;
    const HomingState saved=ctx.homing;
    handle_hmi_command(&ctx, SUP_HMI_PAUSE);
    CHECK(ctx.machine.activeState == ROBOT_STATE_PAUSED);
    handle_hmi_command(&ctx, SUP_HMI_RESUME);
    CHECK(ctx.machine.activeState == ROBOT_STATE_PAUSED); /* Hold not confirmed. */
    ctx.paused.hold_established=true;
    handle_hmi_command(&ctx, SUP_HMI_RESUME);
    CHECK(ctx.machine.activeState == ROBOT_STATE_HOMING);
    CHECK(memcmp(&saved, &ctx.homing, sizeof(saved)) == 0);
    puts("PASS: production HMI presets, protected path, RESET, Homing hold/resume");
}

static void prepare_execution(void)
{
    trajectory.sample_count=1000U;
    trajectory.sample_period_us=2000U;
    ctx.path_execution.request.trajectory=&trajectory;
    ctx.path_execution.command_period_ms=2U;
    ctx.path_execution.initialized=true;
    ctx.path_execution.drive=ctx.joint_drive;
    ctx.path_execution.services=execution_services;
    ctx.path_execution.config=execution_config;
    ctx.path_execution.phase=PATH_EXEC_PHASE_FOLLOW_TRAJECTORY;
    ctx.path_execution.result=PATH_EXEC_RESULT_RUNNING;
    ctx.path_execution_inputs.motion_permission=true;
}

static void test_pending_reset_completion(void)
{
    for (unsigned reset=0U; reset<2U; ++reset) {
        setup(ROBOT_STATE_PATH_EXECUTION);
        prepare_execution();
        ctx.machine.previewAccepted=false;
        /* Real terminal latch: this step returns RUNNING even though the
         * module result becomes COMPLETE. Messages are drained next tick. */
        ctx.path_execution.phase=PATH_EXEC_PHASE_VERIFY_CLEARANCE;
        run_active_state(&ctx);
        CHECK(ctx.machine.activeState==ROBOT_STATE_PATH_EXECUTION);
        CHECK(ctx.path_execution.result==PATH_EXEC_RESULT_COMPLETE);
        const SupervisorMessage completion={.type=SUPERVISOR_MESSAGE_EVENT,
            .data.event={.type=SUPERVISOR_EVENT_STATE_COMPLETE,
                         .sourceState=ROBOT_STATE_PATH_EXECUTION}};
        if (!reset) {
            handle_message(&ctx, &completion);
            CHECK(ctx.machine.activeState==ROBOT_STATE_IDLE && ctx.machine.previewAccepted);
            continue;
        }
        const SupervisorMessage request={.type=SUPERVISOR_MESSAGE_HMI_COMMAND,
                                         .data.hmi_command=SUP_HMI_RESET};
        handle_message(&ctx, &request);
        const uint32_t rejections=ctx.machine.rejectedEventCount;
        handle_message(&ctx, &completion);
        CHECK(ctx.machine.activeState==ROBOT_STATE_PATH_EXECUTION);
        CHECK(ctx.path_execution_inputs.reset_requested && !ctx.machine.previewAccepted);
        CHECK(ctx.machine.rejectedEventCount==rejections+1U);
        CHECK(ctx.submitted_program.program_id==42U);
        run_active_state(&ctx);
        CHECK(ctx.path_execution.phase==PATH_EXEC_PHASE_CONTROLLED_STOP);
        CHECK(ctx.path_execution.result==PATH_EXEC_RESULT_RUNNING);
        CHECK(!ctx.path_execution_inputs.reset_requested);
        /* The request flag is now consumed; its old terminal result must
         * not authorize another queued completion while stopping. */
        handle_message(&ctx, &completion);
        CHECK(ctx.machine.activeState==ROBOT_STATE_PATH_EXECUTION);
        CHECK(ctx.machine.rejectedEventCount==rejections+2U);
        now_tick=1U; run_active_state(&ctx);
        CHECK(ctx.machine.activeState==ROBOT_STATE_PATH_EXECUTION && stop_calls==1U);
        CHECK(ctx.submitted_program.program_id==42U && !ctx.machine.previewAccepted);
        stopped=true; run_active_state(&ctx); run_active_state(&ctx);
        check_cleared();
    }
    puts("PASS: actual message routing preserves RESET before/after stop entry; ordinary completion works");
}

static void test_homing_long_pause(void)
{
    /* Resume 250 ms after the last command, beyond Homing's unchanged
     * 100-ms cyclic-feedback timeout. Exercise real steps and trajectory. */
    for (unsigned mode=0U; mode<6U; ++mode) {
        setup(ROBOT_STATE_HOMING);
        robot_config_init_ur5(&robot);
        robot.configuration.homeDefined=true;
        for (unsigned i=0; i<ROBOT_DOF; ++i) robot.configuration.home[i]=0.015;
        homing_config=(HomingConfig){.duration=0.05, .dt=0.002,
            .positionTolerance=0.001, .requiredStableCycles=2U, .maxVerificationCycles=10U};
        state_homing_enter(&ctx.homing);
        for (now_tick=0U; now_tick<4U; ++now_tick) run_active_state(&ctx);
        CHECK(ctx.machine.activeState==ROBOT_STATE_HOMING && ctx.homing.awaitingFeedback);
        CHECK(drive.commands==1U && ctx.homing.samplesSent==1U);
        const HomingState saved=ctx.homing;
        JointTrajectory next=ctx.homing.trajectory;
        JointTrajectorySample expected;
        CHECK(joint_trajectory_next(&next, &expected));
        handle_hmi_command(&ctx, SUP_HMI_PAUSE);
        run_active_state(&ctx); /* wire off */
        stopped=true; ++now_tick; run_active_state(&ctx); /* confirmed hold */
        CHECK(ctx.paused.hold_established);
        now_tick=253U; run_active_state(&ctx);
        CHECK(drive.commands==1U && memcmp(&saved, &ctx.homing, sizeof(saved))==0);
        if (mode!=0U) {
            for (unsigned i=0; i<ROBOT_DOF; ++i) {
                ++drive.sequence[i];
                drive.axis[i].timestamp_us=UINT64_C(253000);
                if (mode==1U || (mode==4U && i==4U))
                    drive.axis[i].timestamp_us=UINT64_C(5000); /* feedback from early in pause */
                if (mode==5U && i==4U)
                    drive.axis[i].timestamp_us=UINT64_C(254000); /* future timestamp */
            }
            if (mode==3U) drive.axis[2].feedback_valid=false;
        }
        handle_hmi_command(&ctx, SUP_HMI_RESUME);
        CHECK(ctx.machine.activeState==ROBOT_STATE_HOMING);
        CHECK(memcmp(&saved, &ctx.homing, sizeof(saved))==0);
        run_active_state(&ctx);
        if (mode==2U) {
            CHECK(ctx.machine.activeState==ROBOT_STATE_HOMING && drive.commands==2U);
            CHECK(ctx.homing.samplesSent==saved.samplesSent+1U);
            CHECK(joint_trajectory_samples_generated(&ctx.homing.trajectory)==
                  joint_trajectory_samples_generated(&saved.trajectory)+1U);
            for (unsigned i=0; i<ROBOT_DOF; ++i) {
                int32_t units;
                CHECK(avatar_m_joint_rad_to_position_units(&scales[i], expected.q.q[i], &units));
                CHECK(drive.last_targets[i]==units);
            }
            run_active_state(&ctx); /* same time: no catch-up command */
            CHECK(drive.commands==2U && ctx.homing.samplesSent==saved.samplesSent+1U);
        } else {
            CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT && drive.commands==1U);
            CHECK(ctx.homing.samplesSent==saved.samplesSent);
            CHECK(joint_trajectory_samples_generated(&ctx.homing.trajectory)==
                  joint_trajectory_samples_generated(&saved.trajectory));
            CHECK(ctx.homing.error==(mode==3U ? HOMING_ERROR_POSITION_FEEDBACK
                                             : HOMING_ERROR_CYCLIC_FEEDBACK));
            check_revoked();
        }
    }
    puts("PASS: long Homing pause retains cursor; resume needs valid current feedback on every axis");
}

static void test_homing_pause_without_pending_feedback(void)
{
    for (unsigned verify=0U; verify<2U; ++verify)
    for (unsigned fresh=0U; fresh<2U; ++fresh) {
        setup(ROBOT_STATE_HOMING);
        robot_config_init_ur5(&robot);
        robot.configuration.homeDefined=true;
        for (unsigned i=0; i<ROBOT_DOF; ++i) robot.configuration.home[i]=0.015;
        homing_config=(HomingConfig){.duration=0.05, .dt=0.002,
            .positionTolerance=0.001, .requiredStableCycles=2U, .maxVerificationCycles=10U};
        state_homing_enter(&ctx.homing);
        for (now_tick=0U; now_tick<3U; ++now_tick) run_active_state(&ctx);
        if (verify) {
            drive.auto_feedback=true;
            while (now_tick<500U && ctx.homing.phase!=HOMING_PHASE_VERIFY_HOME) {
                run_active_state(&ctx); ++now_tick;
            }
            CHECK(ctx.homing.phase==HOMING_PHASE_VERIFY_HOME);
            drive.auto_feedback=false;
        }
        CHECK(!ctx.homing.awaitingFeedback);
        const HomingState saved=ctx.homing;
        const unsigned commands=drive.commands;
        JointTrajectory next=ctx.homing.trajectory;
        JointTrajectorySample expected;
        if (!verify) CHECK(joint_trajectory_next(&next, &expected));
        handle_hmi_command(&ctx, SUP_HMI_PAUSE);
        run_active_state(&ctx);
        stopped=true; ++now_tick; run_active_state(&ctx);
        CHECK(ctx.paused.hold_established);
        now_tick+=250U;
        if (fresh) for (unsigned i=0; i<ROBOT_DOF; ++i) {
            ++drive.sequence[i];
            drive.axis[i].timestamp_us=(uint64_t)now_tick*1000U;
        }
        handle_hmi_command(&ctx, SUP_HMI_RESUME);
        CHECK(memcmp(&saved, &ctx.homing, sizeof(saved))==0);
        run_active_state(&ctx);
        if (fresh) {
            CHECK(ctx.machine.activeState==ROBOT_STATE_HOMING && drive.commands==commands+1U);
            CHECK(ctx.homing.samplesSent==saved.samplesSent+(verify ? 0U : 1U));
            for (unsigned i=0; i<ROBOT_DOF; ++i) {
                int32_t units;
                CHECK(avatar_m_joint_rad_to_position_units(&scales[i],
                    verify ? saved.qHome.q[i] : expected.q.q[i], &units));
                CHECK(drive.last_targets[i]==units);
            }
        } else {
            CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT && drive.commands==commands);
            CHECK(ctx.homing.error==HOMING_ERROR_CYCLIC_FEEDBACK);
            CHECK(ctx.homing.samplesSent==saved.samplesSent);
            check_revoked();
        }
    }
    puts("PASS: long pause before first Homing sample or verification hold also requires fresh feedback");
}

static void test_path_reset(void)
{
    setup(ROBOT_STATE_PATH_EXECUTION);
    prepare_execution();
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    check_retained();
    /* Later input snapshots and HOME must not erase the accepted RESET. */
    SupervisorMessage input={.type=SUPERVISOR_MESSAGE_PATH_EXECUTION_INPUTS};
    handle_message(&ctx, &input);
    handle_hmi_command(&ctx, SUP_HMI_HOME);
    handle_hmi_command(&ctx, SUP_HMI_PAUSE);
    CHECK(ctx.machine.activeState == ROBOT_STATE_PATH_EXECUTION);
    CHECK(ctx.path_execution_inputs.reset_requested);
    run_active_state(&ctx);
    CHECK(ctx.path_execution.phase == PATH_EXEC_PHASE_CONTROLLED_STOP);
    check_retained();
    policy(SUPERVISOR_EVENT_STATE_ABORTED_RESET);
    policy(SUPERVISOR_EVENT_STATE_COMPLETE);
    CHECK(ctx.machine.activeState == ROBOT_STATE_PATH_EXECUTION);
    check_retained();
    for (now_tick=1U; now_tick<5U; ++now_tick) {
        handle_hmi_command(&ctx, SUP_HMI_PAUSE);
        run_active_state(&ctx);
        CHECK(ctx.machine.activeState == ROBOT_STATE_PATH_EXECUTION);
        check_retained();
    }
    CHECK(stop_calls == 4U && off_calls > 0U && drive.commands == 0U);
    stopped=true;
    run_active_state(&ctx);
    run_active_state(&ctx); /* Terminal result consumption if needed. */
    check_cleared();

    setup(ROBOT_STATE_PATH_EXECUTION);
    prepare_execution();
    handle_hmi_command(&ctx, SUP_HMI_HOME);
    run_active_state(&ctx);
    const uint32_t deadline_start=ctx.path_execution.phase_started_ms;
    now_tick=3U;
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    run_active_state(&ctx);
    CHECK(ctx.path_execution.abort_reason == PATH_EXEC_ABORT_RESET);
    CHECK(ctx.path_execution.phase_started_ms == deadline_start);
    stopped=true;
    run_active_state(&ctx); run_active_state(&ctx);
    check_cleared();

    setup(ROBOT_STATE_PATH_EXECUTION);
    prepare_execution();
    handle_hmi_command(&ctx, SUP_HMI_RESET); run_active_state(&ctx);
    now_tick=20U;
    run_active_state(&ctx);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    check_revoked();
    CHECK(ctx.submitted_program.program_id == 42U); /* Failure isn't RESET completion. */
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(!master.drive_command_permission);
    puts("PASS: production RESET waits for stop; HOME upgrade, timeout and revocation");
}

static void test_approach_reset(void)
{
    setup(ROBOT_STATE_APPROACH);
    ctx.approach.initialized=true;
    ctx.approach.drive=ctx.joint_drive;
    ctx.approach.position_scales=scales;
    ctx.approach.services=approach_services;
    ctx.approach.phase=APPROACH_PHASE_EXECUTE_LEG;
    ctx.approach.result=APPROACH_RESULT_RUNNING;
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    SupervisorMessage input={.type=SUPERVISOR_MESSAGE_APPROACH_CONTROL};
    handle_message(&ctx, &input);
    CHECK(ctx.approach_control.reset_requested);
    run_active_state(&ctx);
    CHECK(ctx.approach.phase == APPROACH_PHASE_CONTROLLED_STOP);
    check_retained();
    now_tick=2U; run_active_state(&ctx);
    CHECK(ctx.machine.activeState == ROBOT_STATE_APPROACH && stop_calls == 1U);
    check_retained();
    stopped=true; run_active_state(&ctx);
    check_cleared();

    setup(ROBOT_STATE_APPROACH);
    ctx.approach.initialized=true;
    ctx.approach.drive=ctx.joint_drive;
    ctx.approach.position_scales=scales;
    ctx.approach.services=approach_services;
    ctx.approach.phase=APPROACH_PHASE_EXECUTE_LEG;
    ctx.approach.result=APPROACH_RESULT_RUNNING;
    handle_hmi_command(&ctx, SUP_HMI_HOME); run_active_state(&ctx);
    now_tick=3U;
    handle_hmi_command(&ctx, SUP_HMI_RESET); run_active_state(&ctx);
    CHECK(ctx.approach.error == APPROACH_ERR_RESET_REQUESTED);
    CHECK(ctx.approach.stop_started_ms == 0U);
    now_tick=20U; run_active_state(&ctx);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(ctx.approach.error == APPROACH_ERR_STOP_TIMEOUT);
    CHECK(ctx.submitted_program.program_id == 42U);
    check_revoked();
    puts("PASS: production Approach does not acknowledge an incomplete stop");
}

static void worker_abort(void *unused)
{ (void)unused; CHECK(in_worker); ++abort_calls; }

StateStepResult __wrap_state_path_validation_step(PathValidationState *state,
    uint16_t budget, PathValidationOutputs *out)
{
    CHECK(in_worker && budget == 1U && state == &ctx.validation);
    ++batches;
    state->result = batch_result == STATE_STEP_COMPLETE ? PV_RESULT_VALID :
                    (batch_result == STATE_STEP_RUNNING ? PV_RESULT_RUNNING : PV_RESULT_INVALID);
    state->storage_open=batch_result == STATE_STEP_RUNNING;
    state->storage.abort=worker_abort;
    state->sample_index=123U;
    out->report.result=batch_result == STATE_STEP_COMPLETE ? PV_RESULT_VALID : PV_RESULT_RUNNING;
    out->trajectory_ready=batch_result == STATE_STEP_COMPLETE;
    if (cancel_in_batch) {
        const PathValidationState saved=*state;
        const TaughtProgram frozen=frozen_program;
        handle_hmi_command(&ctx, SUP_HMI_RESET); /* Higher-priority preemption. */
        CHECK(memcmp(state, &saved, sizeof(saved)) == 0);
        CHECK(memcmp(&frozen, &frozen_program, sizeof(frozen)) == 0);
        CHECK(ctx.validation_worker_state == VALIDATION_WORKER_RUNNING);
    }
    return batch_result;
}

void vTaskDelay(TickType_t ticks)
{
    CHECK(in_worker && ticks == 1U && critical_depth == 0U);
    if (cancel_at_delay && batches > 0U) {
        cancel_at_delay=false;
        handle_hmi_command(&ctx, SUP_HMI_RESET);
    }
    if (ctx.validation_worker_state == VALIDATION_WORKER_IDLE ||
        ctx.validation_worker_state == VALIDATION_WORKER_DONE)
        longjmp(worker_exit, 1);
    CHECK(++now_tick < 10U);
}

static void run_worker(void)
{
    in_worker=true;
    if (setjmp(worker_exit) == 0) validation_worker_entry(&ctx);
    in_worker=false;
    CHECK(critical_depth == 0U);
}

static void test_cancellation(void)
{
    const StateStepResult results[]={STATE_STEP_RUNNING, STATE_STEP_COMPLETE, STATE_STEP_FAILED};
    for (unsigned i=0; i<3U; ++i) {
        setup(ROBOT_STATE_PATH_VALIDATION);
        ctx.config.validation_run_in_worker=true;
        ctx.validation_worker_state=VALIDATION_WORKER_QUEUED;
        cancel_in_batch=true; batch_result=results[i];
        run_worker();
        CHECK(ctx.validation_worker_state == VALIDATION_WORKER_IDLE);
        CHECK(!ctx.validation_outputs.trajectory_ready);
        CHECK(ctx.validation_outputs.report.result == 0);
        CHECK(abort_calls == (results[i] == STATE_STEP_RUNNING ? 1U : 0U));
        CHECK(batches == 1U);
        check_cleared();
    }
    setup(ROBOT_STATE_PATH_VALIDATION);
    ctx.config.validation_run_in_worker=true;
    ctx.validation_worker_state=VALIDATION_WORKER_QUEUED;
    cancel_at_delay=true; batch_result=STATE_STEP_RUNNING;
    run_worker();
    CHECK(ctx.validation_worker_state == VALIDATION_WORKER_IDLE && abort_calls == 1U);
    CHECK(!ctx.validation_outputs.trajectory_ready);
    check_cleared();
    setup(ROBOT_STATE_PATH_VALIDATION);
    ctx.config.validation_run_in_worker=true;
    ctx.validation_worker_state=VALIDATION_WORKER_QUEUED;
    handle_hmi_command(&ctx, SUP_HMI_RESET);
    run_worker();
    CHECK(batches == 0U && abort_calls == 0U);
    CHECK(ctx.validation_worker_state == VALIDATION_WORKER_IDLE);

    setup(ROBOT_STATE_PATH_VALIDATION);
    ctx.config.validation_run_in_worker=true;
    ctx.validation_worker_state=VALIDATION_WORKER_QUEUED;
    ctx.machine.validatedTrajectoryAvailable=false;
    batch_result=STATE_STEP_COMPLETE;
    run_worker();
    CHECK(ctx.validation_worker_state == VALIDATION_WORKER_DONE);
    CHECK(ctx.validation_outputs.trajectory_ready && abort_calls == 0U);
    run_active_state(&ctx);
    CHECK(ctx.machine.activeState == ROBOT_STATE_IDLE);
    CHECK(ctx.machine.validatedTrajectoryAvailable && !ctx.machine.previewAccepted);
    puts("PASS: production worker cancellation before/between/during terminal and active batches");
}

static void test_completion_and_feedback(void)
{
    setup(ROBOT_STATE_PATH_EXECUTION);
    prepare_execution();
    ctx.path_execution.phase=PATH_EXEC_PHASE_COMPLETE;
    ctx.path_execution.result=PATH_EXEC_RESULT_COMPLETE;
    run_active_state(&ctx);
    CHECK(ctx.machine.activeState == ROBOT_STATE_IDLE && ctx.machine.previewAccepted);
    CHECK(ctx.machine.validatedTrajectoryAvailable);
    setup(ROBOT_STATE_PATH_EXECUTION);
    prepare_execution();
    ctx.path_execution.feedback_watch_started=true;
    ctx.path_execution.feedback_watch_started_us=0U;
    for (unsigned i=0; i<JOINT_DRIVE_AXES; ++i)
        ctx.path_execution.initial_tpdo_count[i]=drive.axis[i].sequence;
    stopped=true;
    now_tick=21U;
    run_active_state(&ctx);
    CHECK(ctx.path_execution.error == PATH_EXEC_ERR_CYCLIC_FEEDBACK);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT && drive.commands == 0U);
    check_revoked();
    puts("PASS: production path completion returns Idle; 21-ms stale feedback faults");
}

/* Real production queue-drain function with a finite FIFO scheduling seam. */
static SupervisorMessage p02_inbox[SUPERVISOR_MAX_MESSAGES_CYCLE * 8U];
static unsigned p02_read, p02_written;
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t ticks)
{
    (void)ticks;
    CHECK(q == (QueueHandle_t)&ctx);
    if (p02_read == p02_written) return 0;
    *(SupervisorMessage *)item = p02_inbox[p02_read++];
    return pdPASS;
}
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q)
{
    CHECK(q == (QueueHandle_t)&ctx);
    return (UBaseType_t)(p02_written - p02_read);
}
static void p02_enqueue(SupervisorMessage msg)
{
    CHECK(p02_written < sizeof(p02_inbox)/sizeof(p02_inbox[0]));
    p02_inbox[p02_written++] = msg;
}
static void p02_queue_reset(void)
{
    g_queue = (QueueHandle_t)&ctx;
    p02_read = p02_written = 0U;
}
static void p02_motion_ready_master(uint32_t now_ms)
{
    master.initialized = true;
    master.node_count = JOINT_DRIVE_AXES;
    master.heartbeat_timeout_ms = 300U;
    for (size_t i = 0U; i < JOINT_DRIVE_AXES; ++i) {
        master.drives[i].heartbeat_seen = true;
        master.drives[i].heartbeat_state =
            AVATAR_M_HEARTBEAT_STATE_OPERATIONAL;
        master.drives[i].feedback_valid = true;
        master.drives[i].cia402_state = CIA402_STATE_OPERATION_ENABLED;
        master.last_heartbeat_ms[i] = now_ms;
        master.heartbeat_timestamp_valid[i] = true;
    }
}
static bool p02_authorization_press;
static bool p02_board_read(void *unused, DriveRestartBoardSample *out)
{
    (void)unused;
    *out = (DriveRestartBoardSample){
        .valid = true, .board_ready = true, .reset_reviewed = true,
        .ipc_session_fresh = true, .old_commands_discarded = true,
        .feedback_revalidated = true,
        .operator_pressed = p02_authorization_press
    };
    return true;
}
static void p02_startup_setup(void)
{
    setup(ROBOT_STATE_BOOT);
    ctx.restart_gate = (DriveRestartGate){0};
    ctx.boot.phase = BOOT_PHASE_WAIT_AUTHORIZATION;
    ctx.boot.preenable_status_checked = true;
    ctx.config.ipc = (IpcShared *)&ctx; /* ipc_valid test seam */
    ctx.config.reset_diagnostics.captured = true;
    ctx.config.reset_diagnostics.cause = RESET_CAUSE_POWER_ON;
    ctx.config.drive_restart_board.read = p02_board_read;
    ctx.config.drive_restart_board.context = NULL;
    p02_authorization_press = false;
    p02_motion_ready_master(400U);
    /* Explicit test evidence, never the physical default. */
    now_tick = 400U;
    ctx.machine.safety.timestampMs = 400U;
    ctx.safety_evidence = (RuntimeSafetyEvidence){
        .accepted=true, .producer_session=51U, .last_sequence=1U,
        .last_source_ms=400U, .last_receipt_ms=400U };
    p03_fixture_sequence = 1U;
    ctx.peer_evidence = (RuntimePeerEvidence){
        .accepted=true, .expected_session=71U, .hello_seen=true,
        .last_sequence=1U, .have_sequence=true, .last_response_ms=400U,
        .last_accepted_challenge=1U };
    master.drive_command_permission = false;
}
static bool p02_invalid_board_read(void *unused, SupervisorInputSnapshot *out)
{
    (void)unused;
    out->valid = true;
    return false; /* acquisition return wins over stale out contents */
}
static bool p02_invalid_snapshot_read(void *unused, SupervisorInputSnapshot *out)
{
    (void)unused;
    out->valid = false;
    return true; /* transport success must not override invalid snapshot */
}
static void test_p02_authorization(void)
{
    p02_startup_setup();
    /* BOOT must not demand drivesReady before CiA-402 enables. */
    ctx.machine.safety.drivesReady = false;
    DriveRestartSystemSample sample = supervisor_restart_system_sample(&ctx,400U);
    CHECK(sample.communication_ready && sample.state_ready && sample.safety_valid);
    CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
        &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
    p02_authorization_press = true;
    CHECK(drive_restart_gate_tick(&ctx.restart_gate,
        &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
    CHECK(ctx.restart_gate.authorized);
    /* An authorized BOOT must tolerate not-yet-enabled drive readiness.
     * A fresh safety snapshot with drivesReady=false cannot force FAULT. */
    master.drive_command_permission = true;
    SupervisorMessage boot_safety = {0};
    boot_safety.type = SUPERVISOR_MESSAGE_SAFETY;
    boot_safety.data.safety = ctx.machine.safety;
    boot_safety.data.safety.timestampMs = 401U;
    now_tick = 401U;
    handle_message(&ctx, &boot_safety);
    CHECK(ctx.machine.activeState == ROBOT_STATE_BOOT);
    CHECK(ctx.restart_gate.authorized && master.drive_command_permission);
    /* Once BOOT ends, disabled/unready drives must NOT authorize motion. */
    ctx.machine.activeState = ROBOT_STATE_HOMING;
    sample = supervisor_restart_system_sample(&ctx,400U);
    CHECK(!sample.state_ready);
    CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
        &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
    CHECK(ctx.restart_gate.inhibited);

    for (unsigned field = 0U; field < 4U; ++field) {
        p02_startup_setup();
        switch (field) {
            case 0U: ctx.machine.safety.motionPermitted = false; break;
            case 1U: ctx.machine.safety.communicationHealthy = false; break;
            case 2U: ctx.machine.safety.statusValid = false; break;
            default: master.last_heartbeat_ms[3] = 99U; break;
        }
        sample = supervisor_restart_system_sample(&ctx,400U);
        CHECK(!sample.safety_valid || !sample.communication_ready);
        CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
            &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
        p02_authorization_press = true;
        CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
            &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
        CHECK(!ctx.restart_gate.authorized);
        CHECK(!master.drive_command_permission);
        /* A previously held button cannot authorize on signal recovery. */
        ctx.machine.safety = (RobotSafetySnapshot){.statusValid=true,
            .motionPermitted=true, .drivesReady=false, .communicationHealthy=true};
        master.last_heartbeat_ms[3] = 400U;
        sample = supervisor_restart_system_sample(&ctx,400U);
        CHECK(sample.communication_ready && sample.safety_valid);
        CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
            &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
        p02_authorization_press = false;
        CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
            &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
        p02_authorization_press = true;
        CHECK(drive_restart_gate_tick(&ctx.restart_gate,
            &ctx.config.reset_diagnostics, &ctx.config.drive_restart_board, &sample));
    }
    puts("PASS: P02 BOOT safety/heartbeat gate without drivesReady circularity");
}
static void test_p02_containment(void)
{
    setup(ROBOT_STATE_TEACHING);
    SupervisorMessage msg = {0};
    msg.type = SUPERVISOR_MESSAGE_SAFETY;
    msg.data.safety = ctx.machine.safety;
    msg.data.safety.communicationHealthy = false;
    handle_message(&ctx, &msg);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_TEACHING, 0xE013U));
    check_revoked();
    policy(SUPERVISOR_EVENT_RESET);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);

    msg.data.safety.estopActive = true;
    handle_message(&ctx, &msg);
    CHECK(ctx.machine.activeState == ROBOT_STATE_EMERGENCY_STOP);
    CHECK(ctx.machine.faultSeverity == ROBOT_FAULT_SEVERITY_EMERGENCY);
    check_revoked();

    setup(ROBOT_STATE_PATH_EXECUTION);
    now_tick = 20U;
    CHECK(supervisor_motion_containment_check(&ctx, now_tick, false));
    drive.axis[3].feedback_valid = false;
    CHECK(!supervisor_motion_containment_check(&ctx, now_tick, false));
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_PATH_EXECUTION, 0xE203U));
    check_revoked();
    drive.axis[3].feedback_valid = true;
    policy(SUPERVISOR_EVENT_RESET);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);

    /* 100 ms applies to active non-Path motion only. */
    setup(ROBOT_STATE_TEACHING);
    now_tick = 100U;
    CHECK(supervisor_motion_containment_check(&ctx, now_tick, true));
    now_tick = 101U;
    CHECK(!supervisor_motion_containment_check(&ctx, now_tick, true));
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_TEACHING, 0xE200U));
    check_revoked();

    /* Healthy paused/validation periods without SYNC do not require fresh TPDO. */
    for (unsigned i = 0U; i < 2U; ++i) {
        setup(i == 0U ? ROBOT_STATE_PAUSED : ROBOT_STATE_PATH_VALIDATION);
        now_tick = 501U;
        CHECK(supervisor_motion_containment_check(&ctx, now_tick, false));
        CHECK(ctx.machine.activeState != ROBOT_STATE_FAULT);
        CHECK(drive.polls == 1U);
    }
    setup(ROBOT_STATE_TEACHING);
    CHECK(supervisor_motion_containment_check(&ctx, 501U, false));
    CHECK(ctx.machine.activeState == ROBOT_STATE_TEACHING);
    /* Modulo uint32 milliseconds across wraparound on active motion. */
    setup(ROBOT_STATE_TEACHING);
    for (unsigned i = 0U; i < JOINT_DRIVE_AXES; ++i)
        drive.axis[i].timestamp_us =
            (uint64_t)(UINT32_MAX - 5U) * UINT64_C(1000);
    CHECK(supervisor_motion_containment_check(&ctx, 2U, true));

    /* PathExecution's original 20-ms watchdog receives queued TPDO in its
     * own poll, and still rejects 21-ms stale feedback afterward. */
    setup(ROBOT_STATE_PATH_EXECUTION);
    prepare_execution();
    ctx.path_execution.feedback_watch_started = true;
    ctx.path_execution.feedback_watch_started_us = 0U;
    for (unsigned i = 0U; i < JOINT_DRIVE_AXES; ++i)
        ctx.path_execution.initial_tpdo_count[i] = drive.sequence[i];
    drive.auto_feedback = true;
    drive.pending_feedback = true;
    now_tick = 20U;
    CHECK(supervisor_motion_containment_check(&ctx, now_tick, false));
    CHECK(drive.axis[0].timestamp_us == UINT64_C(20000));
    run_active_state(&ctx);
    CHECK(ctx.machine.activeState == ROBOT_STATE_PATH_EXECUTION);
    CHECK(ctx.path_execution.error != PATH_EXEC_ERR_CYCLIC_FEEDBACK);
    /* Suppress subsequent synthetic responses: retained TPDO is now stale. */
    drive.auto_feedback = false;
    stopped = true; /* Simulate successful controlled-stop acknowledgment. */
    now_tick = 41U;
    run_active_state(&ctx);
    CHECK(ctx.path_execution.error == PATH_EXEC_ERR_CYCLIC_FEEDBACK);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    check_revoked();

    /* Physical hand-guiding has no commissioned target source. Even a
     * fully ready synthetic motor, manual-guidance flag and homing state
     * cannot grant access to an unauthenticated six-value envelope. */
    setup(ROBOT_STATE_TEACHING);
    p02_motion_ready_master(0U);
    ctx.teaching_runtime.manual_guidance_active = true;
    ctx.teaching_runtime.motion_permitted = true;
    ctx.teaching_runtime.robot_homed = true;
    ctx.teaching_runtime.timestamp_ms = 0U;
    msg = (SupervisorMessage){0};
    msg.type = SUPERVISOR_MESSAGE_GUIDED_TARGET;
    const uint32_t rejected_before = ctx.machine.rejectedEventCount;
    handle_message(&ctx, &msg);
    CHECK(drive.commands == 0U);
    CHECK(ctx.machine.rejectedEventCount == rejected_before + 1U);
    CHECK(ctx.machine.activeState == ROBOT_STATE_TEACHING);
    for (unsigned i = 0U; i < 5U; ++i) {
        ctx.teaching_runtime.manual_guidance_active = true;
        ctx.teaching_runtime.motion_permitted = true;
        ctx.teaching_runtime.robot_homed = true;
        ctx.teaching_runtime.timestamp_ms = 0U;
        ctx.machine.activeState = ROBOT_STATE_TEACHING;
        now_tick = 0U;
        if (i == 0U) ctx.teaching_runtime.manual_guidance_active = false;
        if (i == 1U) ctx.teaching_runtime.motion_permitted = false;
        if (i == 2U) ctx.teaching_runtime.robot_homed = false;
        if (i == 3U) now_tick = 1000U; /* stale runtime timestamp */
        if (i == 4U) ctx.machine.activeState = ROBOT_STATE_IDLE;
        handle_message(&ctx, &msg);
        CHECK(drive.commands == 0U);
    }

    setup(ROBOT_STATE_HOMING);
    drive.network_ok = false;
    CHECK(!supervisor_motion_containment_check(&ctx, 1U, false));
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_HOMING, 0xE111U));
    check_revoked();
    puts("PASS: P02 motion feedback/poll/revocation and Path 20-ms boundary");
}
static void p02_enqueue_noop_batch(unsigned count)
{
    for (unsigned i = 0U; i < count; ++i) {
        SupervisorMessage noop = {0};
        noop.type = SUPERVISOR_MESSAGE_TEACHING_RUNTIME;
        p02_enqueue(noop);
    }
}
static void test_p02_queue_and_board_failure(void)
{
    setup(ROBOT_STATE_TEACHING);
    p02_motion_ready_master(0U);
    p02_queue_reset();
    SupervisorMessage target = {0};
    target.type = SUPERVISOR_MESSAGE_GUIDED_TARGET;
    target.data.guided_target_units[0] = 42;
    SupervisorMessage unsafe = {0};
    unsafe.type = SUPERVISOR_MESSAGE_SAFETY;
    unsafe.data.safety = ctx.machine.safety;
    unsafe.data.safety.motionPermitted = false;
    p02_enqueue(target);
    p02_enqueue(unsafe);
    supervisor_process_message_batch(&ctx);
    CHECK(drive.commands == 0U);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    check_revoked();

    /* No active physical guidance: the drained, safe sole target is denied. */
    setup(ROBOT_STATE_TEACHING);
    p02_motion_ready_master(0U);
    p02_queue_reset();
    p02_enqueue(target);
    supervisor_process_message_batch(&ctx);
    CHECK(drive.commands == 0U);
    CHECK(ctx.machine.rejectedEventCount == 1U);

    /* Exactly a full 16-message batch with depth zero is NOT an overload. */
    setup(ROBOT_STATE_IDLE);
    p02_queue_reset();
    p02_enqueue_noop_batch(SUPERVISOR_MAX_MESSAGES_CYCLE);
    CHECK(supervisor_drain_messages(&ctx) == SUPERVISOR_DRAIN_COMPLETE);
    CHECK(uxQueueMessagesWaiting(g_queue) == 0U);
    CHECK(ctx.machine.activeState == ROBOT_STATE_IDLE);

    /* An unprocessed unsafe SAFETY entry behind a full batch never permits
     * continued motion. Overload faults before another active-state step. */
    setup(ROBOT_STATE_TEACHING);
    p02_motion_ready_master(0U);
    p02_queue_reset();
    p02_enqueue(target);
    p02_enqueue_noop_batch(SUPERVISOR_MAX_MESSAGES_CYCLE - 1U);
    p02_enqueue(unsafe);
    supervisor_process_message_batch(&ctx);
    CHECK(drive.commands == 0U);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_TEACHING, 0xE016U));
    check_revoked();
    run_active_state(&ctx);
    CHECK(off_calls > 0U);

    /* Sustained backlog while Approach/PathExecution have initiated their
     * controlled-stop phases must NEVER suspend the supervisor in a motion
     * state. The fail-closed response is FAULT and safe-output servicing,
     * not continued target dispatch or fake stop acknowledgement. */
    for (unsigned motion = 0U; motion < 2U; ++motion) {
        const RobotStateId state = motion == 0U
            ? ROBOT_STATE_APPROACH : ROBOT_STATE_PATH_EXECUTION;
        setup(state);
        if (motion == 0U) {
            ctx.approach.phase = APPROACH_PHASE_CONTROLLED_STOP;
            ctx.approach_control.reset_requested = true;
        } else {
            prepare_execution();
            ctx.path_execution.phase = PATH_EXEC_PHASE_CONTROLLED_STOP;
            ctx.path_execution_inputs.reset_requested = true;
        }
        p02_queue_reset();
        p02_enqueue_noop_batch(SUPERVISOR_MAX_MESSAGES_CYCLE * 2U);
        supervisor_process_message_batch(&ctx);
        CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
        CHECK(ctx.machine.activeFaultCode == state_error_code(state, 0xE016U));
        check_revoked();
        const unsigned prior_commands = drive.commands;
        run_active_state(&ctx);
        CHECK(off_calls > 0U);
        /* Fault servicing remains reachable with sustained queue overload. */
        for (unsigned cycle = 0U; cycle < 3U; ++cycle) {
            /* One batch arrives while another remains: sustained 32/32. */
            p02_enqueue_noop_batch(SUPERVISOR_MAX_MESSAGES_CYCLE);
            supervisor_process_message_batch(&ctx);
            run_active_state(&ctx);
            CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
            CHECK(drive.commands == prior_commands);
            CHECK(!master.drive_command_permission);
        }
        policy(SUPERVISOR_EVENT_RESET);
        CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    }

    /* Teaching Record is a purposeful early break: preserve the pending
     * event and execute TEACHING before dequeuing a second Record. */
    setup(ROBOT_STATE_TEACHING);
    p02_queue_reset();
    SupervisorMessage teach = {0};
    teach.type = SUPERVISOR_MESSAGE_TEACHING_EVENT;
    teach.data.teaching_event = TEACH_EVENT_RECORD_POINT;
    p02_enqueue(teach);
    p02_enqueue(teach);
    CHECK(supervisor_drain_messages(&ctx) == SUPERVISOR_DRAIN_TEACHING_EVENT);
    CHECK(uxQueueMessagesWaiting(g_queue) == 1U);
    CHECK(ctx.pending_teaching_event == TEACH_EVENT_RECORD_POINT);
    CHECK(ctx.machine.activeState == ROBOT_STATE_TEACHING);
    /* Do not consume the next record until the state step clears the slot. */
    run_active_state(&ctx); /* actual P01 Teaching handler consumes Record */
    CHECK(ctx.pending_teaching_event == TEACH_EVENT_NONE);
    CHECK(ctx.machine.activeState == ROBOT_STATE_TEACHING);
    CHECK(supervisor_drain_messages(&ctx) == SUPERVISOR_DRAIN_TEACHING_EVENT);
    CHECK(uxQueueMessagesWaiting(g_queue) == 0U);
    CHECK(ctx.machine.activeState == ROBOT_STATE_TEACHING);

    /* Raw board callback fails after authorization. The actual production
     * acquisition function must fault and revoke; status cannot be reused. */
    setup(ROBOT_STATE_TEACHING);
    ctx.config.io.read_inputs = p02_invalid_board_read;
    supervisor_sample_inputs(&ctx);
    CHECK(!ctx.gpio_inputs.valid);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_TEACHING, 0xE015U));
    check_revoked();
    setup(ROBOT_STATE_TEACHING);
    ctx.config.io.read_inputs = p02_invalid_snapshot_read;
    supervisor_sample_inputs(&ctx);
    CHECK(!ctx.gpio_inputs.valid);
    CHECK(ctx.machine.activeState == ROBOT_STATE_FAULT);
    CHECK(ctx.machine.activeFaultCode ==
          state_error_code(ROBOT_STATE_TEACHING, 0xE015U));
    check_revoked();
    puts("PASS: P02 adverse queued order, bounded overload, raw board failure");
}
/* P03: production CM7 pre-dispatch cycle, FIFO frames and C2B gate. */
static bool p03_good_board_inputs(void *unused,SupervisorInputSnapshot *out)
{
    (void)unused;
    *out=(SupervisorInputSnapshot){.valid=true};
    return true;
}
static void p03_prepare_pre_dispatch(void)
{
    ctx.config.io.read_inputs=p03_good_board_inputs;
    ctx.config.io.context=NULL;
    p02_queue_reset();
}

static void p03_ready_evidence(SupervisorTaskContext *c,uint32_t now)
{
    c->config.safety_evidence=(RuntimeSafetyPort){
        .verify=p03_fixture_verify,.max_age_ms=100U};
    c->machine.safety.timestampMs=now;
    c->safety_evidence=(RuntimeSafetyEvidence){.accepted=true,
        .producer_session=51U,.last_sequence=1U,
        .last_source_ms=now,.last_receipt_ms=now};
    c->peer_evidence=(RuntimePeerEvidence){.expected_session=71U,
        .hello_seen=true,.accepted=true,.last_sequence=10U,.have_sequence=true,
        .last_response_ms=now,.last_accepted_challenge=1U};
}
static IpcMessage p03_hello(uint32_t session)
{
    IpcMessage m={0};m.type=IPC_CM4_HELLO;m.sequence=1U;
    m.data[0]=session;m.data[1]=RUNTIME_PEER_PROTOCOL_VERSION;
    m.data[2]=1U;return m;
}
static IpcMessage p03_progress(uint32_t session,uint32_t seq,uint32_t challenge)
{
    IpcMessage m={0};m.type=IPC_CM4_PROGRESS;m.sequence=seq;
    m.data[0]=session;m.data[1]=RUNTIME_PEER_PROTOCOL_VERSION;
    m.data[2]=SUP_PROGRESS_SERVICE;m.data[3]=1U;
    m.data[4]=1U;m.data[5]=1U;m.data[6]=challenge;return m;
}
static void test_p03_fault_evidence(void)
{
    /* BOOT requires first accepted safety snapshot + HELLO + timely
     * post-work response to a CM7 issued challenge + physical release/press. */
    p02_startup_setup();
    /* P03 starts without the peer evidence seeded by the P02 fixture.
     * HELLO and fresh challenge completion must establish it anew. */
    ctx.peer_evidence=(RuntimePeerEvidence){.expected_session=71U};
    ctx.safety_evidence.accepted=false;
    DriveRestartSystemSample sample=supervisor_restart_system_sample(&ctx,400U);
    CHECK(!sample.safety_valid && !sample.ipc_valid);
    p03_ipc_push(p03_hello(71U));
    consume_m4_ipc(&ctx);
    CHECK(ctx.peer_evidence.hello_seen);
    CHECK(!runtime_peer_fresh(&ctx.peer_evidence,400U));
    now_tick=400U;
    publish_m7_ipc_status(&ctx);
    CHECK(ctx.peer_evidence.challenge_outstanding);
    const uint32_t challenge=ctx.peer_evidence.challenge_pending;
    CHECK(p03_last_m7_status.data[9]==challenge);
    CHECK(p03_last_m7_status.data[8]==RUNTIME_PEER_PROTOCOL_VERSION);
    p03_ipc_push(p03_progress(71U,2U,challenge));
    now_tick=402U;
    consume_m4_ipc(&ctx);
    CHECK(runtime_peer_fresh(&ctx.peer_evidence,402U));
    SupervisorMessage safety={0};safety.type=SUPERVISOR_MESSAGE_SAFETY;
    safety.data.safety=ctx.machine.safety;
    safety.data.safety.statusValid=true;
    safety.data.safety.motionPermitted=true;
    safety.data.safety.communicationHealthy=true;
    safety.data.safety.drivesReady=false;
    safety.data.safety.timestampMs=402U;
    handle_message(&ctx,&safety);
    CHECK(ctx.safety_evidence.accepted);
    sample=supervisor_restart_system_sample(&ctx,402U);
    CHECK(sample.safety_valid && sample.ipc_valid && sample.state_ready);
    p02_authorization_press=false;
    CHECK(!drive_restart_gate_tick(&ctx.restart_gate,
          &ctx.config.reset_diagnostics,&ctx.config.drive_restart_board,&sample));
    p02_authorization_press=true;
    CHECK(drive_restart_gate_tick(&ctx.restart_gate,
          &ctx.config.reset_diagnostics,&ctx.config.drive_restart_board,&sample));
    /* A HELLO in the same CM7 session means CM4 restarted. Even a high
     * progress sequence cannot outrun this explicit boot ordering fence. */
    p03_ipc_push(p03_hello(71U));
    consume_m4_ipc(&ctx);
    CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
    check_revoked();
    run_active_state(&ctx);
    CHECK(ctx.fault_response_step_ok);
    p03_ipc_push(p03_progress(71U,UINT32_MAX,challenge));
    consume_m4_ipc(&ctx);
    CHECK(ctx.restart_gate.inhibited && !master.drive_command_permission);
    policy(SUPERVISOR_EVENT_RESET);
    CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);

    for (unsigned i=0;i<2U;i++) {
        RobotStateId state=i==0U?ROBOT_STATE_APPROACH:ROBOT_STATE_PATH_EXECUTION;
        setup(state);
        p03_ready_evidence(&ctx,100U);
        p03_prepare_pre_dispatch();
        p02_motion_ready_master(100U);
        now_tick=100U;
        supervisor_pre_dispatch_cycle(&ctx);
        CHECK(ctx.machine.activeState==state);
        now_tick=201U;
        supervisor_pre_dispatch_cycle(&ctx);
        CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
        CHECK(ctx.machine.activeFaultCode==state_error_code(state,0xE017U));
        check_revoked();
        run_active_state(&ctx);
        CHECK(ctx.fault_response_step_ok);
        ctx.safety_evidence.last_source_ms=201U;
        ctx.safety_evidence.last_receipt_ms=201U;
        ctx.peer_evidence.last_response_ms=201U;
        supervisor_runtime_evidence_check(&ctx,202U);
        CHECK(ctx.restart_gate.inhibited);
    }
    for (unsigned i=0;i<2U;i++) {
        RobotStateId state=i==0U?ROBOT_STATE_APPROACH:ROBOT_STATE_PATH_EXECUTION;
        setup(state);
        p03_ready_evidence(&ctx,100U);
        ctx.peer_evidence.last_response_ms=49U;
        p03_prepare_pre_dispatch();
        p02_motion_ready_master(100U);
        now_tick=100U;
        supervisor_pre_dispatch_cycle(&ctx);
        CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
        CHECK(ctx.machine.activeFaultCode==state_error_code(state,0xE018U));
        check_revoked();
        run_active_state(&ctx);
        CHECK(ctx.fault_response_step_ok);
    }
    /* Delayed progress cannot renew authority after the challenge deadline. */
    setup(ROBOT_STATE_APPROACH);
    p03_ready_evidence(&ctx,100U);
    ctx.peer_evidence.challenge_pending=2U;
    ctx.peer_evidence.challenge_issued_ms=100U;
    ctx.peer_evidence.challenge_outstanding=true;
    p03_ipc_push(p03_progress(71U,11U,2U));
    p03_prepare_pre_dispatch();
    now_tick=131U;supervisor_pre_dispatch_cycle(&ctx);
    CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
    check_revoked();

    /* Wrong/old CM7 session HMI commands cannot become Supervisor events. */
    setup(ROBOT_STATE_IDLE);
    p03_ready_evidence(&ctx,400U);
    ctx.config.ipc=(IpcShared*)&ctx;
    IpcMessage cmd={0};cmd.type=IPC_HMI_COMMAND;cmd.sequence=1;
    cmd.data[0]=SUP_HMI_HOME;cmd.data[1]=70;cmd.data[2]=1;
    p03_ipc_push(cmd);
    now_tick=400U;consume_m4_ipc(&ctx);
    CHECK(ctx.last_m4_ipc_sequence==0U);
    cmd.data[1]=71;cmd.data[2]=0;
    p03_ipc_push(cmd);consume_m4_ipc(&ctx);
    CHECK(ctx.last_m4_ipc_sequence==0U);
    /* P02 backlog still revokes BEFORE any command dispatch in cycle path. */
    setup(ROBOT_STATE_TEACHING);
    p03_ready_evidence(&ctx,400U);
    p03_prepare_pre_dispatch();
    p02_enqueue_noop_batch(SUPERVISOR_MAX_MESSAGES_CYCLE+1U);
    now_tick=400U;
    supervisor_pre_dispatch_cycle(&ctx);
    CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
    CHECK(ctx.machine.activeFaultCode==
          state_error_code(ROBOT_STATE_TEACHING,0xE016U));
    check_revoked();
    run_active_state(&ctx);
    CHECK(ctx.fault_response_step_ok);
    puts("PASS: P03 production CM7 BOOT, expiry, HELLO reset, delayed progress, HMI replay");
}

/* Hardware audit F06: combine the real master health predicate with the
 * production Supervisor containment path. Fake port supplies polling and
 * feedback; inject decoded node state/timestamps, not on-wire CAN frames.
 * The separate master replay tests cover frame parsing. */
static bool f06_real_master_health(void *unused,uint32_t now_ms)
{
    (void)unused;
    return canopen_master_healthy(&master,now_ms);
}
static void test_f06_supervisor_containment(void)
{
    for(unsigned c=0;c<5U;++c){
        setup(ROBOT_STATE_PATH_EXECUTION);
        p02_motion_ready_master(100U);
        ctx.joint_drive.healthy=f06_real_master_health;
        now_tick=100U;
        CHECK(supervisor_motion_containment_check(&ctx,100U,false));
        CHECK(master.drive_command_permission && ctx.restart_gate.authorized);
        uint32_t failure_ms=101U;
        switch(c){
            case 0U:
                failure_ms=401U;
                /* Refresh the other nodes; only node 2 is silent. */
                p02_motion_ready_master(failure_ms);
                master.last_heartbeat_ms[1]=100U;
                break;
            case 1U:
                master.drives[1].heartbeat_state=AVATAR_M_HEARTBEAT_STATE_PRE_OPERATIONAL;
                break;
            case 2U:
                master.drives[1].heartbeat_state=AVATAR_M_HEARTBEAT_STATE_ALARM;
                break;
            case 3U:
                master.drives[1].heartbeat_state=AVATAR_M_HEARTBEAT_STATE_BOOTUP;
                break;
            default:
                master.drives[1].heartbeat_state=AVATAR_M_HEARTBEAT_STATE_UNKNOWN;
                break;
        }
        now_tick=failure_ms;
        CHECK(!supervisor_motion_containment_check(&ctx,failure_ms,false));
        CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
        CHECK(ctx.machine.activeFaultCode==
              state_error_code(ROBOT_STATE_PATH_EXECUTION,0xE111U));
        check_revoked();
        CHECK(drive.commands==0U);
        /* Fresh operational traffic alone is not restart authorization. */
        p02_motion_ready_master(failure_ms+1U);
        now_tick=failure_ms+1U;
        CHECK(canopen_master_healthy(&master,failure_ms+1U));
        CHECK(supervisor_motion_containment_check(&ctx,failure_ms+1U,false));
        CHECK(ctx.machine.activeState==ROBOT_STATE_FAULT);
        check_revoked();
        CHECK(drive.commands==0U);
        printf("F06_SUPERVISOR,case=%u,revoked=1,recovery_no_rearm=1\n",c);
    }
    puts("PASS: F06 Supervisor containment using real master health predicate");
}

static void test_can02_physical_lockout(void)
{
    const SupervisorEventType faults[]={SUPERVISOR_EVENT_FAULT_DETECTED,
        SUPERVISOR_EVENT_STATE_FAILED,SUPERVISOR_EVENT_PROTECTIVE_STOP_ASSERTED,
        SUPERVISOR_EVENT_ESTOP_ASSERTED};
    for (unsigned i=0;i<sizeof faults/sizeof faults[0];++i) {
        setup(ROBOT_STATE_IDLE);
        p02_motion_ready_master(100U);
        master.commissioning_hold=true;
        policy(faults[i]);
        CHECK(master.confirmed_cycle_fault && !master.drive_command_permission &&
              ctx.restart_gate.inhibited && !ctx.boot.drive_enable_authorized);
        const RobotStateId state=ctx.machine.activeState;
        const uint32_t rejects=ctx.machine.rejectedEventCount;
        policy(SUPERVISOR_EVENT_RESET);
        policy(SUPERVISOR_EVENT_HOME);
        CHECK(ctx.machine.activeState==state &&
              ctx.machine.rejectedEventCount==rejects+2U);
        p02_motion_ready_master(101U);
        CHECK(!supervisor_restart_system_sample(&ctx,101U).communication_ready);
        canopen_master_set_drive_permission(&master,true);
        CHECK(!master.drive_command_permission && master.confirmed_cycle_fault);
        canopen_master_clear_runtime(&master);
        CHECK(master.confirmed_cycle_fault && master.commissioning_hold);
    }
    puts("PASS: CAN02 physical Supervisor sticky lockout and reset/home rejection");
}

int main(void)
{
    robot_config_init_ur5(&robot);
    for (unsigned i=0; i<ROBOT_DOF; ++i)
        CHECK(avatar_m_position_scale_default(&scales[i], 50.0));
    CHECK(SUP_HMI_SPEED_LOW == 9 && SUP_HMI_SPEED_MEDIUM == 10 && SUP_HMI_SPEED_HIGH == 11);
    test_hmi_and_homing();
    test_pending_reset_completion();
    test_homing_long_pause();
    test_homing_pause_without_pending_feedback();
    test_path_reset();
    test_approach_reset();
    test_cancellation();
    test_completion_and_feedback();
    test_p02_authorization();
    test_p02_containment();
    test_p02_queue_and_board_failure();
    test_p03_fault_evidence();
    test_f06_supervisor_containment();
    test_can02_physical_lockout();
    puts("PASS: exact production Supervisor behavioral regressions (mock scheduling)");
    return 0;
}
