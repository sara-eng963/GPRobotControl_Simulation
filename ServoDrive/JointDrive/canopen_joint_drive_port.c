#include "canopen_joint_drive_port.h"
#include "../CiA402/cia402.h"
#include <math.h>

static bool configured(void *context)
{
    const CanopenMaster *master = (const CanopenMaster *)context;
    return master != NULL && master->initialized &&
           master->node_count == JOINT_DRIVE_AXES;
}

static bool poll_drive(void *context, uint32_t now_ms)
{
    return canopen_master_poll((CanopenMaster *)context, now_ms);
}

static bool ready_for_motion(void *context, uint32_t now_ms)
{
    return canopen_master_ready_for_motion((const CanopenMaster *)context, now_ms);
}

static bool healthy(void *context, uint32_t now_ms)
{
    return canopen_master_healthy((const CanopenMaster *)context, now_ms);
}

static bool all_feedback_valid(void *context)
{
    return canopen_master_all_feedback_valid((const CanopenMaster *)context);
}

static bool read_axis(void *context, size_t axis, JointDriveAxisFeedback *feedback)
{
    if (feedback == NULL) return false;
    const CanopenMaster *master = (const CanopenMaster *)context;
    const AvatarMDrive *drive = canopen_master_drive(master, axis);
    if (drive == NULL) return false;
    feedback->feedback_valid = drive->feedback_valid;
    feedback->operation_enabled =
        drive->cia402_state == CIA402_STATE_OPERATION_ENABLED;
    feedback->actual_position_units = master->latest_tpdo[axis].value;
    feedback->sequence = master->tpdo_rx_count[axis];
    feedback->timestamp_us = master->latest_tpdo[axis].timestamp_us;
    return true;
}

static bool send_targets(void *context, const int32_t *targets, size_t count)
{
    /* The coordinator retains the six-RPDO4-then-SYNC transaction contract. */
    return canopen_master_send_target_cycle((CanopenMaster *)context,
                                             targets, count);
}

static uint32_t feedback_sequence(void *context, size_t axis)
{
    return canopen_master_tpdo_rx_count((const CanopenMaster *)context, axis);
}

JointDrivePort canopen_joint_drive_port_make(CanopenMaster *master)
{
    const JointDrivePort port = {
        .context = master,
        .is_configured = configured,
        .poll = poll_drive,
        .ready_for_motion = ready_for_motion,
        .healthy = healthy,
        .all_feedback_valid = all_feedback_valid,
        .read_axis = read_axis,
        .send_targets = send_targets,
        .feedback_sequence = feedback_sequence,
    };
    return port;
}

/* Velocity capability: same master and owner, separate SI-unit boundary. */
static JointDriveSiChannel si_channel(CanopenVelocityChannel raw)
{
    return (JointDriveSiChannel){
        .timestamp_ms=raw.timestamp_ms,.sequence=raw.sequence,
        .valid=raw.valid,.fresh=raw.fresh,
        .operation_enabled=raw.valid &&
            cia402_is_operation_enabled(cia402_get_state(raw.statusword))
    };
}

static bool velocity_read_axis(void *context,size_t axis,uint32_t now_ms,
                               JointDriveVelocityFeedback *out)
{
    const CanopenJointVelocityAdapter *a=context;
    CanopenVelocityAxisFeedback raw;
    if (!a || !out || axis>=JOINT_DRIVE_AXES ||
        !canopen_master_read_velocity_axis(a->master,axis,now_ms,
            a->timing.position_max_age_ms,a->timing.velocity_max_age_ms,&raw))
        return false;
    JointDriveVelocityFeedback result={
        .position=si_channel(raw.position),.velocity=si_channel(raw.velocity)
    };
    if (raw.position.valid &&
        !avatar_m_position_units_to_joint_rad(&a->position[axis],
            raw.position.value,&result.position.value)) return false;
    if (raw.velocity.valid &&
        !avatar_m_speed_units_to_joint_rad_s(&a->position[axis],&a->velocity[axis],
            raw.velocity.value,&result.velocity.value)) return false;
    *out=result;
    return true;
}

/* Validate conversion of all currently received channels. Missing initial
 * TPDO3 is permitted here; the master independently owns freshness,
 * enable state and zero-prime deadlines. */
static bool velocity_feedback_convertible(CanopenJointVelocityAdapter *a,uint32_t now_ms)
{
    for (size_t i=0;i<JOINT_DRIVE_AXES;++i) {
        JointDriveVelocityFeedback sample;
        if (!velocity_read_axis(a,i,now_ms,&sample)) return false;
    }
    return true;
}

static bool velocity_poll(void *context,uint32_t now_ms)
{
    CanopenJointVelocityAdapter *a=context;
    if (!canopen_master_poll(a->master,now_ms)) return false;
    if (a->master->velocity_fault_latched) return false;
    if (a->master->velocity_cycle_started && !velocity_feedback_convertible(a,now_ms)) {
        (void)canopen_master_abort_velocity(a->master);
        return false;
    }
    return true;
}

static bool velocity_prime(void *context,uint32_t now_ms)
{
    CanopenJointVelocityAdapter *a=context;
    if (!velocity_feedback_convertible(a,now_ms)) return false;
    return canopen_master_prime_velocity_cycle(a->master,now_ms,
        a->timing.position_max_age_ms,a->timing.velocity_max_age_ms,
        a->timing.command_max_gap_ms);
}

static bool velocity_ready(void *context,uint32_t now_ms)
{
    CanopenJointVelocityAdapter *a=context;
    return canopen_master_velocity_cycle_ready(a->master,now_ms) &&
           velocity_feedback_convertible(a,now_ms);
}

static bool velocity_send(void *context,const double *targets,size_t count,
                          uint32_t now_ms)
{
    CanopenJointVelocityAdapter *a=context;
    /* No partial cycle can result from a late-axis conversion failure.
     * The master enforces owner permission even for the abort path. */
    if (!velocity_ready(a,now_ms) || !targets || count!=JOINT_DRIVE_AXES) {
        if (a->master->velocity_cycle_started)
            (void)canopen_master_abort_velocity(a->master);
        return false;
    }
    int32_t raw[JOINT_DRIVE_AXES];
    for (size_t i=0;i<JOINT_DRIVE_AXES;++i)
        if (!avatar_m_joint_rad_s_to_speed_units(&a->position[i],&a->velocity[i],
                targets[i],&raw[i])) {
            (void)canopen_master_abort_velocity(a->master);
            return false;
        }
    return canopen_master_send_velocity_cycle(a->master,raw,count,now_ms);
}

static bool velocity_abort(void *context)
{
    CanopenJointVelocityAdapter *a=context;
    return canopen_master_abort_velocity(a->master);
}

static bool velocity_stop_pending(void *context,uint32_t *axis_mask)
{
    const CanopenJointVelocityAdapter *a=context;
    return canopen_master_velocity_stop_pending(a->master,axis_mask);
}

bool canopen_joint_velocity_port_init(CanopenJointVelocityAdapter *adapter,
    CanopenMaster *master,const AvatarMPositionScale position[JOINT_DRIVE_AXES],
    const AvatarMVelocityScale velocity[JOINT_DRIVE_AXES],
    JointDriveVelocityTiming timing,JointDriveVelocityPort *out)
{
    if (!adapter || !master || !master->initialized ||
        master->node_count!=JOINT_DRIVE_AXES || !master->owner_check ||
        !master->owner_check(master->owner_check_context) ||
        master->velocity_cycle_started || !position || !velocity || !out ||
        !timing.position_max_age_ms || timing.position_max_age_ms>INT32_MAX ||
        !timing.velocity_max_age_ms || timing.velocity_max_age_ms>INT32_MAX ||
        !timing.command_max_gap_ms || timing.command_max_gap_ms>INT32_MAX)
        return false;
    CanopenJointVelocityAdapter next={.master=master,.timing=timing};
    for (size_t i=0;i<JOINT_DRIVE_AXES;++i) {
        if (!avatar_m_velocity_scale_valid(&position[i],&velocity[i])) return false;
        const double encoder_gain=position[i].units_per_motor_rev*position[i].reduction_ratio;
        if (!isfinite(encoder_gain) || encoder_gain<=0.0) return false;
        next.position[i]=position[i];
        next.velocity[i]=velocity[i];
    }
    *adapter=next;
    *out=(JointDriveVelocityPort){
        .context=adapter,.poll=velocity_poll,.prime=velocity_prime,
        .ready=velocity_ready,.read_axis=velocity_read_axis,
        .send_velocity=velocity_send,.abort=velocity_abort,
        .stop_pending=velocity_stop_pending
    };
    return true;
}
