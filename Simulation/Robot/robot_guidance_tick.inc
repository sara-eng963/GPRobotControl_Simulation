/* Included by the runtime and its source-compiled rejection tests. Gate order,
 * warm-up, CAN call and E061 publication deliberately retain 15aa22e behavior. */
#include "robot_guidance_audit.h"
static RobotGuidanceFirstFailure robot_guidance_first_failure;
static uint64_t robot_guidance_successful_dispatches,robot_guidance_last_tick_us;
static RobotGuidanceCanTrace robot_guidance_can_trace;
static CanBackendSendFunction robot_guidance_upstream_send;

/* Transparent host-only transport measurement. No extra sends or retries. */
static CanBackendResult robot_guidance_audited_send(void *ctx,const CanFrame *frame)
{
    const CanBackendResult result=robot_guidance_upstream_send(ctx,frame);
    if (robot_guidance_can_trace.active) {
        ++robot_guidance_can_trace.attempts;
        if (frame->id==0x80U) ++robot_guidance_can_trace.sync_attempts;
        if (result==CAN_BACKEND_OK) ++robot_guidance_can_trace.accepted;
        else {
            robot_guidance_can_trace.failed_id=frame->id;
            robot_guidance_can_trace.failed_result=result;
        }
    }
    return result;
}

static bool robot_guidance_failure_snapshot(RobotGuidanceFirstFailure *out)
{
    taskENTER_CRITICAL();
    const bool have=robot_guidance_first_failure.captured;
    if (have) *out=robot_guidance_first_failure;
    taskEXIT_CRITICAL();
    return have;
}

static bool robot_guidance_tick(void *ctx,const SupervisorGuidanceDryRunCycle *cycle)
{
    (void)ctx;
    RobotGuidanceFirstFailure attempt={0};
    attempt.tick_mono_us=virtual_ft_monotonic_us();
    attempt.previous_tick_gap_us=robot_guidance_last_tick_us ?
        attempt.tick_mono_us-robot_guidance_last_tick_us : 0;
    robot_guidance_last_tick_us=attempt.tick_mono_us;
    attempt.successful_dispatches=robot_guidance_successful_dispatches;
    attempt.cycle=*cycle;
    attempt.gate_before=robot_guidance_gate;
    attempt.gate_limits=diagnostic_gate_limits;
    taskENTER_CRITICAL();
    attempt.input_before=virtual_ft_receiver.state;
    attempt.input_sample_mono_us=virtual_ft_monotonic_us();
    taskEXIT_CRITICAL();
    attempt.stage=ROBOT_GUIDANCE_READINESS;
    int32_t targets[6];
    bool ok=cycle->motion_permitted && cycle->robot_homed &&
        cycle->drives_ready && cycle->feedback_healthy && cycle->safety_valid &&
        !cycle->estop_active && !cycle->protective_stop_active && !cycle->global_fault_active;
    if (virtual_ft_mode) {
        SupervisorGuidanceCandidate candidate={0};
        if (ok) {
            attempt.stage=ROBOT_GUIDANCE_OBSERVER;
            attempt.observer_called=true;
            ok=robot_observer.tick(robot_observer.context,cycle);
            attempt.observer_failure=host_guidance_demo.last_failure;
        }
        bool present=false;
        if (ok) {
            attempt.stage=ROBOT_GUIDANCE_CANDIDATE_ABSENT;
            attempt.candidate_called=true;
            present=robot_observer.take_candidate(robot_observer.context,&candidate);
        }
        /* Preserve the existing first-cycle arm-without-candidate behavior. */
        if (ok && !present && !robot_guidance_gate.have_previous) return true;
        if (ok && present) {
            attempt.candidate=candidate;
            attempt.stage=ROBOT_GUIDANCE_GATE;
            attempt.gate_called=true;
            ok=hand_guiding_command_gate_validate(&robot_guidance_gate,
                &diagnostic_gate_limits,cycle,&candidate,targets);
        } else ok=false;
    } else {
        if (xQueueReceive(robot_guided_targets,robot_requested_targets,0)==pdPASS) robot_have_target=true;
        for (unsigned j=0;j<6;j++) {
            const int32_t actual=cycle->feedback[j].actual_position_units;
            int64_t step=robot_have_target ? (int64_t)robot_requested_targets[j]-actual : 0;
            if (step>2000) step=2000;
            if (step< -2000) step= -2000;
            targets[j]=actual+(int32_t)step;
        }
    }
    /* Capture CAN inputs before its validator can revoke permission. */
    attempt.can_initialized=can_boot_master.initialized;
    attempt.can_permitted=can_boot_master.drive_command_permission;
    attempt.can_nodes=can_boot_master.node_count;
    attempt.can_backend_valid=can_backend_valid(can_boot_master.backend);
    attempt.can_owner_allowed=!can_boot_master.owner_check ||
        can_boot_master.owner_check(can_boot_master.owner_check_context);
    bool sent=false;
    if (ok) {
        attempt.stage=ROBOT_GUIDANCE_CAN_DISPATCH;
        attempt.dispatch_called=true;
        memcpy(attempt.drives_before,can_boot_master.drives,sizeof(attempt.drives_before));
        memcpy(attempt.targets,targets,sizeof(attempt.targets));
        robot_guidance_can_trace=(RobotGuidanceCanTrace){.active=true};
        sent=canopen_master_send_target_cycle(&can_boot_master,targets,6U);
        robot_guidance_can_trace.active=false;
        attempt.transport=robot_guidance_can_trace;
    }
    if (!ok || !sent) {
        attempt.failure_mono_us=virtual_ft_monotonic_us();
        attempt.can_permission_after=can_boot_master.drive_command_permission;
        SupervisorMessage fault={.type=SUPERVISOR_MESSAGE_EVENT};
        fault.data.event.type=SUPERVISOR_EVENT_FAULT_DETECTED;
        fault.data.event.faultSeverity=ROBOT_FAULT_SEVERITY_RECOVERABLE;
        fault.data.event.faultCode=0xE061U;
        attempt.fault_posted=supervisor_task_post(&fault,0);
        taskENTER_CRITICAL();
        if (!robot_guidance_first_failure.captured) {
            attempt.captured=true;
            robot_guidance_first_failure=attempt;
        }
        taskEXIT_CRITICAL();
        return false;
    }
    ++robot_guidance_successful_dispatches;
    return true;
}
