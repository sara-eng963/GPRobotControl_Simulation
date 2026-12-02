#include "robot_guidance_audit.h"
#include <math.h>
#include <inttypes.h>

const char *robot_guidance_stage_name(RobotGuidanceRejectStage stage)
{
    switch (stage) {
    case ROBOT_GUIDANCE_READINESS: return "readiness";
    case ROBOT_GUIDANCE_OBSERVER: return "observer";
    case ROBOT_GUIDANCE_CANDIDATE_ABSENT: return "candidate_absent";
    case ROBOT_GUIDANCE_GATE: return "command_gate";
    case ROBOT_GUIDANCE_CAN_DISPATCH: return "can_dispatch";
    default: return "unknown";
    }
}

RobotGuidanceExplanation robot_guidance_explain(const RobotGuidanceFirstFailure *f)
{
    const SupervisorGuidanceDryRunCycle *c=&f->cycle;
    const HandGuidingCommandGateState *s=&f->gate_before;
    const SupervisorGuidanceCandidate *p=&f->candidate;
    const HandGuidingCommandGateConfig *g=&f->gate_limits;
#define REASON(test,name,v,l) do {if (test) return (RobotGuidanceExplanation){name,0,(double)(v),(double)(l)};} while(0)
    if (f->stage==ROBOT_GUIDANCE_READINESS) {
        REASON(!c->motion_permitted,"motion_not_permitted",0,1);
        REASON(!c->robot_homed,"robot_not_homed",0,1);
        REASON(!c->drives_ready,"drives_not_ready",0,1);
        REASON(!c->feedback_healthy,"feedback_unhealthy",0,1);
        REASON(!c->safety_valid,"safety_invalid",0,1);
        REASON(c->estop_active,"estop_active",1,0);
        REASON(c->protective_stop_active,"protective_stop_active",1,0);
        REASON(c->global_fault_active,"global_fault_active",1,0);
    }
    if (f->stage==ROBOT_GUIDANCE_OBSERVER)
        return (RobotGuidanceExplanation){host_guidance_failure_name(f->observer_failure),0,0,0};
    REASON(f->stage==ROBOT_GUIDANCE_CANDIDATE_ABSENT,"candidate_missing_after_arming",0,1);
    if (f->stage==ROBOT_GUIDANCE_CAN_DISPATCH) {
        REASON(!f->can_owner_allowed,"can_owner_denied",0,1);
        REASON(!f->can_permitted,"can_permission_denied",0,1);
        REASON(!f->can_initialized,"can_uninitialized",0,1);
        REASON(f->can_nodes!=ROBOT_DOF,"can_node_count",f->can_nodes,ROBOT_DOF);
        /* Actual failed handoff wins over a hypothetical failure building
         * a LATER, unvisited axis. Never diagnose an unexecuted operation. */
        REASON(f->transport.failed_id==0x80U && f->transport.failed_result!=CAN_BACKEND_OK,
            "can_sync_transport",f->transport.failed_result,CAN_BACKEND_OK);
        REASON(f->transport.failed_result!=CAN_BACKEND_OK,"can_rpdo_transport",f->transport.failed_result,CAN_BACKEND_OK);
        const unsigned next=f->transport.attempts;
        if (next<ROBOT_DOF) {
            CanFrame frame;
            if (!avatar_m_drive_build_rpdo4_target(&f->drives_before[next],f->targets[next],&frame))
                return (RobotGuidanceExplanation){"rpdo_build_rejected",(int)next+1,0,0};
        }
        REASON(!f->can_backend_valid,"can_backend_invalid",0,1);
        return (RobotGuidanceExplanation){"can_dispatch_unclassified",0,0,0};
    }
    if (f->stage==ROBOT_GUIDANCE_GATE) {
        HandGuidingCommandGateState copy=*s;
        int32_t unused[ROBOT_DOF];
        REASON(hand_guiding_command_gate_validate(&copy,g,c,p,unused),"gate_replay_passed_investigate",0,0);
        REASON(s->fault_latched,"gate_already_latched",1,0);
        REASON(!c->robot || !c->scales || c->robot->identity.dof!=ROBOT_DOF,"gate_configuration",0,1);
        REASON(!p->valid,"candidate_invalid",0,1);
        REASON(!c->teaching_active || !c->manual_guidance_requested,"guidance_not_requested",0,1);
        REASON(!c->motion_permitted || !c->robot_homed || !c->drives_ready || !c->safety_valid ||
            !c->feedback_healthy || c->estop_active || c->protective_stop_active || c->global_fault_active,
            "gate_readiness",0,1);
        REASON(!c->communication_healthy,"communication_unhealthy",0,1);
        REASON(!g->maximum_candidate_age_us,"candidate_age_configuration",0,1);
        REASON(p->produced_us>c->now_us,"candidate_from_future",p->produced_us,c->now_us);
        REASON(c->now_us-p->produced_us>g->maximum_candidate_age_us,"candidate_stale",c->now_us-p->produced_us,g->maximum_candidate_age_us);
        REASON(p->produced_us!=c->now_us,"candidate_cycle_mismatch",p->produced_us,c->now_us);
        REASON(s->have_previous && p->produced_us<=s->last_produced_us,"candidate_time_not_increasing",p->produced_us,s->last_produced_us);
        REASON(!isfinite(c->period_s) || c->period_s<=0,"invalid_control_period",c->period_s,0);
        for (unsigned i=0;i<ROBOT_DOF;i++) {
            const JointDriveAxisFeedback *fb=&c->feedback[i];
            const RobotConfig *r=c->robot;
            const double q=p->position_rad[i],qd=p->velocity_rad_s[i];
            double actual=0,rounded=0;
            int32_t units=0;
            const double bound=r->limits.qdMax[i]*c->period_s;
#define AXIS(test,name,v,l) do {if (test) return (RobotGuidanceExplanation){name,(int)i+1,(double)(v),(double)(l)};} while(0)
            AXIS(!fb->feedback_valid,"axis_feedback_invalid",0,1);
            AXIS(!fb->operation_enabled,"axis_not_enabled",0,1);
            AXIS(fb->timestamp_us>c->now_us,"feedback_from_future",fb->timestamp_us,c->now_us);
            AXIS(!isfinite(q) || !isfinite(qd),"nonfinite_candidate",q,qd);
            AXIS(!isfinite(r->limits.qMin[i]) || !isfinite(r->limits.qMax[i]) ||
                !isfinite(r->limits.qdMax[i]) || r->limits.qMin[i]>=r->limits.qMax[i] || r->limits.qdMax[i]<=0 ||
                !isfinite(g->max_target_feedback_error_rad[i]) || g->max_target_feedback_error_rad[i]<=0 ||
                !isfinite(g->max_step_rad[i]) || g->max_step_rad[i]<=0 ||
                !isfinite(g->max_quantization_error_rad[i]) || g->max_quantization_error_rad[i]<=0 ||
                !isfinite(bound) || bound<=0,"axis_configuration",0,1);
            AXIS(q<r->limits.qMin[i],"joint_position_min",q,r->limits.qMin[i]);
            AXIS(q>r->limits.qMax[i],"joint_position_max",q,r->limits.qMax[i]);
            AXIS(fabs(qd)>r->limits.qdMax[i],"joint_velocity",fabs(qd),r->limits.qdMax[i]);
            AXIS(!avatar_m_position_units_to_joint_rad(&c->scales[i],fb->actual_position_units,&actual),"feedback_conversion",0,1);
            AXIS(fabs(q-actual)>g->max_target_feedback_error_rad[i],"target_feedback_error",fabs(q-actual),g->max_target_feedback_error_rad[i]);
            AXIS(s->have_previous && fabs(q-s->last_command_rad[i])>g->max_step_rad[i],"joint_step",fabs(q-s->last_command_rad[i]),g->max_step_rad[i]);
            AXIS(s->have_previous && fabs(q-s->last_command_rad[i])>bound,"joint_step_velocity_bound",fabs(q-s->last_command_rad[i]),bound);
            AXIS(!avatar_m_joint_rad_to_position_units(&c->scales[i],q,&units) ||
                !avatar_m_position_units_to_joint_rad(&c->scales[i],units,&rounded),"target_conversion",0,1);
            AXIS(fabs(rounded-q)>g->max_quantization_error_rad[i],"target_quantization",fabs(rounded-q),g->max_quantization_error_rad[i]);
            AXIS(rounded<r->limits.qMin[i] || rounded>r->limits.qMax[i],"rounded_joint_limit",rounded,q);
#undef AXIS
        }
    }
#undef REASON
    return (RobotGuidanceExplanation){"unclassified",0,0,0};
}

void robot_guidance_print_failure(FILE *out,const RobotGuidanceFirstFailure *f)
{
    if (!f->captured) return;
    const RobotGuidanceExplanation e=robot_guidance_explain(f);
    const SupervisorGuidanceDryRunCycle *c=&f->cycle;
    fprintf(out,"[E061 FIRST] stage=%s reason=%s axis=%d value=%.17g limit=%.17g "
        "cycle_us=%" PRIu64 " mono_us=%" PRIu64 " tick_gap_us=%" PRIu64 " callback_to_reject_us=%" PRIu64
        " successful_dispatches=%" PRIu64 " observer_called=%u candidate_called=%u gate_called=%u dispatch_called=%u fault_posted=%u\n",
        robot_guidance_stage_name(f->stage),e.reason,e.axis,e.value,e.limit,c->now_us,f->tick_mono_us,
        f->previous_tick_gap_us,f->failure_mono_us-f->tick_mono_us,f->successful_dispatches,
        f->observer_called,f->candidate_called,f->gate_called,f->dispatch_called,f->fault_posted);
    fprintf(out,"[E061 BEFORE] motion=%u homed=%u drives=%u feedback=%u safety=%u communication=%u "
        "teaching=%u requested=%u estop=%u protective=%u global_fault=%u runtime_ms=%u safety_ms=%u "
        "candidate_valid=%u produced_us=%" PRIu64 " previous_us=%" PRIu64 " have_previous=%u gate_latched=%u period_s=%.9g observer_reason=%s\n",
        c->motion_permitted,c->robot_homed,c->drives_ready,c->feedback_healthy,c->safety_valid,c->communication_healthy,
        c->teaching_active,c->manual_guidance_requested,c->estop_active,c->protective_stop_active,c->global_fault_active,
        c->runtime_timestamp_ms,c->safety_timestamp_ms,f->candidate.valid,f->candidate.produced_us,
        f->gate_before.last_produced_us,f->gate_before.have_previous,f->gate_before.fault_latched,c->period_s,
        f->observer_called ? host_guidance_failure_name(f->observer_failure) : "not_called");
    fprintf(out,"[E061 INPUT BEFORE] mono_us=%" PRIu64 " connected=%u enabled=%u latched=%u reason=%s sequence=%u age_us=%u\n",
        f->input_sample_mono_us,f->input_before.connected,f->input_before.enabled,f->input_before.fault_latched,
        virtual_ft_fault_name(f->input_before.fault_reason),f->input_before.sequence,
        f->input_before.connected ? (uint32_t)f->input_sample_mono_us-f->input_before.received_us : 0);
    fprintf(out,"[E061 CAN BEFORE] initialized=%u permission=%u owner_allowed=%u backend_valid=%u nodes=%u permission_after=%u "
        "attempts=%u accepted=%u sync_attempts=%u failed_id=0x%03X backend_result=%u\n",
        f->can_initialized,f->can_permitted,f->can_owner_allowed,f->can_backend_valid,f->can_nodes,f->can_permission_after,
        f->transport.attempts,f->transport.accepted,f->transport.sync_attempts,f->transport.failed_id,f->transport.failed_result);
    /* Feedback evidence is also needed when readiness/observer fails before
     * the command gate is called. All six records are bounded. */
    for (unsigned i=0;i<ROBOT_DOF;i++)
            fprintf(out,"[E061 AXIS] J%u q=%.17g qd=%.17g prior_q=%.17g feedback_units=%d feedback_us=%" PRIu64 " valid=%u enabled=%u\n",
                i+1,f->candidate.position_rad[i],f->candidate.velocity_rad_s[i],f->gate_before.last_command_rad[i],
                c->feedback[i].actual_position_units,c->feedback[i].timestamp_us,c->feedback[i].feedback_valid,c->feedback[i].operation_enabled);
}
