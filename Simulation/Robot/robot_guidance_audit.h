#ifndef ROBOT_GUIDANCE_AUDIT_H
#define ROBOT_GUIDANCE_AUDIT_H
/* Host diagnostics only. Never linked into either STM32 image. The control
 * callback copies bounded values; explanation/replay/stdio run in HMI. */
#include "../../HandGuiding/guidance_command_gate.h"
#include "../Guidance/host_guidance_demo.h"
#include "../../CANComm/CANopen/canopen_master_types.h"

typedef enum {
    ROBOT_GUIDANCE_READINESS,
    ROBOT_GUIDANCE_OBSERVER,
    ROBOT_GUIDANCE_CANDIDATE_ABSENT,
    ROBOT_GUIDANCE_GATE,
    ROBOT_GUIDANCE_CAN_DISPATCH
} RobotGuidanceRejectStage;

typedef struct {
    bool active;
    uint32_t attempts, accepted, sync_attempts, failed_id;
    CanBackendResult failed_result;
} RobotGuidanceCanTrace;

typedef struct {
    bool captured;
    RobotGuidanceRejectStage stage;
    uint64_t tick_mono_us, failure_mono_us, previous_tick_gap_us;
    uint64_t successful_dispatches;
    SupervisorGuidanceDryRunCycle cycle;
    SupervisorGuidanceCandidate candidate;
    HandGuidingCommandGateState gate_before;
    HandGuidingCommandGateConfig gate_limits;
    bool observer_called, candidate_called, gate_called, dispatch_called;
    HostGuidanceFailure observer_failure;
    VirtualFtState input_before;
    uint64_t input_sample_mono_us;
    bool can_initialized, can_permitted, can_owner_allowed, can_backend_valid;
    uint8_t can_nodes;
    AvatarMDrive drives_before[ROBOT_DOF];
    int32_t targets[ROBOT_DOF];
    RobotGuidanceCanTrace transport;
    bool can_permission_after, fault_posted;
} RobotGuidanceFirstFailure;

typedef struct {
    const char *reason;
    int axis; /* one-based, zero for a cycle-level condition */
    double value, limit;
} RobotGuidanceExplanation;

const char *robot_guidance_stage_name(RobotGuidanceRejectStage stage);
/* Read-only diagnosis. Gate replay uses the actual validator on COPIES of
 * the exact prior gate, rejected candidate and cycle, never a fresh gate. */
RobotGuidanceExplanation robot_guidance_explain(const RobotGuidanceFirstFailure *failure);
void robot_guidance_print_failure(FILE *stream,const RobotGuidanceFirstFailure *failure);
#endif
