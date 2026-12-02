/* Exercise the exact host callback with the real command gate and production
 * CAN coordinator. Only RTOS queue publication and observer/input are fakes. */
#include "../../Firmware/STM32H745/CM7/Application/StateMachine/supervisor_task.h"
#include "../Robot/robot_guidance_audit.h"
#include <assert.h>
#include <math.h>
#include <string.h>
#include <stdio.h>

/* Single-thread fixture only; runtime retains the real RTOS critical section. */
#undef taskENTER_CRITICAL
#undef taskEXIT_CRITICAL
#define taskENTER_CRITICAL() ((void)0)
#define taskEXIT_CRITICAL() ((void)0)
static QueueHandle_t robot_guided_targets;
static HandGuidingCommandGateState robot_guidance_gate;
static SupervisorGuidanceDryRunPort robot_observer;
static HandGuidingCommandGateConfig diagnostic_gate_limits;
static HostGuidanceDemo host_guidance_demo;
static VirtualFtReceiver virtual_ft_receiver;
static CanopenMaster can_boot_master;
static bool virtual_ft_mode=true,robot_have_target;
static int32_t robot_requested_targets[6];
static unsigned posts,frames,syncs,accepted_syncs,observer_calls,candidate_calls,fail_attempt;
static bool observer_ok,candidate_present,owner_ok,post_ok;
static CanBackendResult fail_result;
static SupervisorGuidanceCandidate produced;

bool supervisor_task_post(const SupervisorMessage *m,TickType_t wait)
{
    assert(wait==0 && m->type==SUPERVISOR_MESSAGE_EVENT);
    assert(m->data.event.type==SUPERVISOR_EVENT_FAULT_DETECTED);
    assert(m->data.event.faultCode==0xE061U);
    ++posts;return post_ok;
}
BaseType_t xQueueReceive(QueueHandle_t q,void *buffer,TickType_t wait)
{ (void)q;(void)buffer;(void)wait;return pdFAIL; }

#include "../Robot/robot_guidance_tick.inc"

static CanBackendResult tx(void *ctx,const CanFrame *frame)
{
    (void)ctx;++frames;
    if (frame->id==0x80U) ++syncs;
    if (frame->id==0x80U && frames!=fail_attempt) ++accepted_syncs;
    return frames==fail_attempt ? fail_result : CAN_BACKEND_OK;
}
static CanBackendResult rx(void *ctx,CanFrame *frame)
{ (void)ctx;(void)frame;return CAN_BACKEND_WOULD_BLOCK; }
static bool owner(void *ctx) { (void)ctx;return owner_ok; }
static bool observe(void *ctx,const SupervisorGuidanceDryRunCycle *c)
{ (void)ctx;(void)c;++observer_calls;return observer_ok; }
static bool take(void *ctx,SupervisorGuidanceCandidate *out)
{ (void)ctx;++candidate_calls;*out=produced;return candidate_present; }

static RobotConfig robot;
static AvatarMPositionScale scales[ROBOT_DOF];
static CanBackend backend;
static SupervisorGuidanceDryRunCycle cycle;
static unsigned cases;
static void setup(void)
{
    memset(&robot_guidance_first_failure,0,sizeof(robot_guidance_first_failure));
    memset(&robot_guidance_can_trace,0,sizeof(robot_guidance_can_trace));
    robot_guidance_successful_dispatches=robot_guidance_last_tick_us=0;
    memset(&robot_guidance_gate,0,sizeof(robot_guidance_gate));
    robot_guidance_gate.have_previous=true;
    robot_guidance_gate.last_produced_us=8000;
    posts=frames=syncs=accepted_syncs=observer_calls=candidate_calls=fail_attempt=0;
    observer_ok=candidate_present=owner_ok=post_ok=true;
    fail_result=CAN_BACKEND_ERROR;
    robot_config_init_ur5(&robot);
    cycle=(SupervisorGuidanceDryRunCycle){.robot=&robot,.scales=scales,
        .now_us=10000,.now_ms=10,.period_s=.002,.runtime_timestamp_ms=10,.safety_timestamp_ms=10,
        .teaching_active=true,.manual_guidance_requested=true,.motion_permitted=true,
        .robot_homed=true,.drives_ready=true,.communication_healthy=true,.safety_valid=true,.feedback_healthy=true};
    produced=(SupervisorGuidanceCandidate){.valid=true,.produced_us=10000};
    diagnostic_gate_limits=(HandGuidingCommandGateConfig){.maximum_candidate_age_us=10000};
    for (unsigned i=0;i<ROBOT_DOF;i++) {
        assert(avatar_m_position_scale_default(&scales[i],50));
        cycle.feedback[i]=(JointDriveAxisFeedback){.feedback_valid=true,.operation_enabled=true,.timestamp_us=9000};
        diagnostic_gate_limits.max_step_rad[i]=.008;
        diagnostic_gate_limits.max_target_feedback_error_rad[i]=.1;
        diagnostic_gate_limits.max_quantization_error_rad[i]=.00001;
    }
    backend=(CanBackend){.send=robot_guidance_audited_send,.receive=rx};
    robot_guidance_upstream_send=tx;
    CanopenMasterConfig cfg={.backend=&backend,.node_ids={1,2,3,4,5,6},.node_count=6};
    assert(canopen_master_init(&can_boot_master,&cfg));
    assert(canopen_master_bind_runtime_owner(&can_boot_master,owner,NULL));
    canopen_master_set_drive_permission(&can_boot_master,true);
    robot_observer=(SupervisorGuidanceDryRunPort){.tick=observe,.take_candidate=take};
    host_guidance_demo.last_failure=HOST_GUIDANCE_FAIL_NONE;
    virtual_ft_receiver.state=(VirtualFtState){.connected=true,.enabled=true,.sequence=123,
        .received_us=(uint32_t)virtual_ft_monotonic_us()};
}
static RobotGuidanceFirstFailure reject(RobotGuidanceRejectStage stage,const char *reason,unsigned expected_frames)
{
    assert(!robot_guidance_tick(NULL,&cycle));
    assert(posts==1 && frames==expected_frames);
    RobotGuidanceFirstFailure f;
    assert(robot_guidance_failure_snapshot(&f));
    assert(f.stage==stage);
    RobotGuidanceExplanation e=robot_guidance_explain(&f);
    if (strcmp(e.reason,reason)) fprintf(stderr,"expected %s, got %s\n",reason,e.reason);
    assert(!strcmp(e.reason,reason));
    assert(f.fault_posted==post_ok && f.input_before.sequence==123);
    assert(!f.input_before.fault_latched && f.input_before.enabled);
    assert(f.failure_mono_us>=f.tick_mono_us && f.cycle.now_us==10000);
    assert(f.input_sample_mono_us>=f.tick_mono_us);
    assert((uint32_t)f.input_sample_mono_us-f.input_before.received_us<100000);
    /* Actual live gate has mutated on failure; snapshot must retain BEFORE. */
    if (stage==ROBOT_GUIDANCE_GATE) assert(robot_guidance_gate.fault_latched);
    assert(f.dispatch_called==(stage==ROBOT_GUIDANCE_CAN_DISPATCH));
    printf("PASS audit stage=%s reason=%s axis=%d attempts=%u sync_attempts=%u\n",
        robot_guidance_stage_name(stage),e.reason,e.axis,frames,syncs);
    ++cases;return f;
}
#define CASE(stage,reason,change) do {setup();change;reject(stage,reason,0);} while(0)
int main(void)
{
    CASE(ROBOT_GUIDANCE_READINESS,"motion_not_permitted",cycle.motion_permitted=false);
    CASE(ROBOT_GUIDANCE_READINESS,"robot_not_homed",cycle.robot_homed=false);
    CASE(ROBOT_GUIDANCE_READINESS,"drives_not_ready",cycle.drives_ready=false);
    CASE(ROBOT_GUIDANCE_READINESS,"feedback_unhealthy",cycle.feedback_healthy=false);
    CASE(ROBOT_GUIDANCE_READINESS,"safety_invalid",cycle.safety_valid=false);
    CASE(ROBOT_GUIDANCE_READINESS,"estop_active",cycle.estop_active=true);
    CASE(ROBOT_GUIDANCE_READINESS,"protective_stop_active",cycle.protective_stop_active=true);
    CASE(ROBOT_GUIDANCE_READINESS,"global_fault_active",cycle.global_fault_active=true);
    assert(observer_calls==0 && candidate_calls==0);
    CASE(ROBOT_GUIDANCE_OBSERVER,"virtual_ft_input_unavailable",observer_ok=false;host_guidance_demo.last_failure=HOST_GUIDANCE_FAIL_INPUT);
    assert(observer_calls==1 && candidate_calls==0);
    CASE(ROBOT_GUIDANCE_CANDIDATE_ABSENT,"candidate_missing_after_arming",candidate_present=false);
    CASE(ROBOT_GUIDANCE_GATE,"gate_already_latched",robot_guidance_gate.fault_latched=true);
    CASE(ROBOT_GUIDANCE_GATE,"candidate_invalid",produced.valid=false);
    CASE(ROBOT_GUIDANCE_GATE,"guidance_not_requested",cycle.manual_guidance_requested=false);
    CASE(ROBOT_GUIDANCE_GATE,"communication_unhealthy",cycle.communication_healthy=false);
    CASE(ROBOT_GUIDANCE_GATE,"candidate_from_future",produced.produced_us=10001);
    CASE(ROBOT_GUIDANCE_GATE,"candidate_stale",diagnostic_gate_limits.maximum_candidate_age_us=500;produced.produced_us=8000);
    CASE(ROBOT_GUIDANCE_GATE,"candidate_cycle_mismatch",produced.produced_us=9999);
    CASE(ROBOT_GUIDANCE_GATE,"candidate_time_not_increasing",robot_guidance_gate.last_produced_us=10000);
    CASE(ROBOT_GUIDANCE_GATE,"invalid_control_period",cycle.period_s=0);
    CASE(ROBOT_GUIDANCE_GATE,"axis_feedback_invalid",cycle.feedback[2].feedback_valid=false);
    CASE(ROBOT_GUIDANCE_GATE,"axis_not_enabled",cycle.feedback[2].operation_enabled=false);
    CASE(ROBOT_GUIDANCE_GATE,"feedback_from_future",cycle.feedback[2].timestamp_us=10001);
    CASE(ROBOT_GUIDANCE_GATE,"nonfinite_candidate",produced.position_rad[2]=NAN);
    CASE(ROBOT_GUIDANCE_GATE,"axis_configuration",diagnostic_gate_limits.max_step_rad[2]=0);
    CASE(ROBOT_GUIDANCE_GATE,"joint_position_max",produced.position_rad[2]=robot.limits.qMax[2]+1);
    CASE(ROBOT_GUIDANCE_GATE,"joint_velocity",produced.velocity_rad_s[2]=robot.limits.qdMax[2]+1);
    CASE(ROBOT_GUIDANCE_GATE,"feedback_conversion",scales[2].direction=0);
    CASE(ROBOT_GUIDANCE_GATE,"target_feedback_error",produced.position_rad[2]=.11);
    CASE(ROBOT_GUIDANCE_GATE,"joint_step",produced.position_rad[2]=.009);
    CASE(ROBOT_GUIDANCE_GATE,"joint_step_velocity_bound",produced.position_rad[2]=.005;robot.limits.qdMax[2]=1);
    CASE(ROBOT_GUIDANCE_GATE,"target_quantization",produced.position_rad[2]=.0000007;diagnostic_gate_limits.max_quantization_error_rad[2]=1e-9);
    CASE(ROBOT_GUIDANCE_CAN_DISPATCH,"can_permission_denied",can_boot_master.drive_command_permission=false);
    CASE(ROBOT_GUIDANCE_CAN_DISPATCH,"can_owner_denied",owner_ok=false);
    CASE(ROBOT_GUIDANCE_CAN_DISPATCH,"can_uninitialized",can_boot_master.initialized=false);
    CASE(ROBOT_GUIDANCE_CAN_DISPATCH,"can_node_count",can_boot_master.node_count=5);
    CASE(ROBOT_GUIDANCE_CAN_DISPATCH,"can_backend_invalid",can_boot_master.backend=NULL);
    setup();can_boot_master.drives[2].node_id=0;
    reject(ROBOT_GUIDANCE_CAN_DISPATCH,"rpdo_build_rejected",2);assert(syncs==0);
    setup();fail_attempt=3;
    RobotGuidanceFirstFailure transport=reject(ROBOT_GUIDANCE_CAN_DISPATCH,"can_rpdo_transport",3);
    assert(transport.can_permitted && !transport.can_permission_after && !can_boot_master.drive_command_permission && syncs==0 && accepted_syncs==0);
    setup();fail_attempt=7;fail_result=CAN_BACKEND_WOULD_BLOCK;
    reject(ROBOT_GUIDANCE_CAN_DISPATCH,"can_sync_transport",7);assert(syncs==1 && accepted_syncs==0);
    /* A later invalid drive cannot obscure the transport's FIRST failure. */
    setup();fail_attempt=2;can_boot_master.drives[2].node_id=0;
    reject(ROBOT_GUIDANCE_CAN_DISPATCH,"can_rpdo_transport",2);
    setup();can_boot_master.backend=NULL;can_boot_master.drives[0].node_id=0;
    reject(ROBOT_GUIDANCE_CAN_DISPATCH,"rpdo_build_rejected",0);
    setup();post_ok=false;cycle.feedback_healthy=false;
    RobotGuidanceFirstFailure first=reject(ROBOT_GUIDANCE_READINESS,"feedback_unhealthy",0);
    /* Subsequent state mutations and a second rejection cannot overwrite it. */
    cycle.feedback_healthy=true;owner_ok=false;virtual_ft_receiver.state.sequence=999;
    assert(!robot_guidance_tick(NULL,&cycle));
    RobotGuidanceFirstFailure again;assert(robot_guidance_failure_snapshot(&again));
    assert(!memcmp(&first,&again,sizeof(first)));
    setup();robot_guidance_gate.have_previous=false;candidate_present=false;
    assert(robot_guidance_tick(NULL,&cycle) && posts==0 && frames==0);
    assert(!robot_guidance_first_failure.captured);
    setup();assert(robot_guidance_tick(NULL,&cycle));
    assert(posts==0 && frames==7 && syncs==1 && robot_guidance_successful_dispatches==1);
    assert(!robot_guidance_first_failure.captured);
    /* The second identical cycle is rejected: no timing gate was weakened. */
    frames=syncs=0;reject(ROBOT_GUIDANCE_GATE,"candidate_time_not_increasing",0);
    printf("PASS %u negative cases; exact callback, real gate/CAN, immutable first failure; snapshot=%zu bytes\n",cases,sizeof(RobotGuidanceFirstFailure));
    return 0;
}
