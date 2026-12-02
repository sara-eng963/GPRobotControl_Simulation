#include "avatar_m_velocity.h"
#include "avatar_m_pdo.h"

#include <math.h>
#include <stddef.h>

#define MOTOR_RPM_PER_RAD_S (60.0 / (2.0 * 3.14159265358979323846))

static double units_per_joint_rad_s(const AvatarMPositionScale *axis,
                                    double units_per_motor_rpm)
{
    return axis->reduction_ratio * MOTOR_RPM_PER_RAD_S * units_per_motor_rpm;
}

bool avatar_m_velocity_scale_valid(const AvatarMPositionScale *axis,
                                   const AvatarMVelocityScale *speed)
{
    if (!avatar_m_position_scale_valid(axis) || !speed ||
        !isfinite(speed->target_units_per_motor_rpm) ||
        speed->target_units_per_motor_rpm<=0.0 ||
        !isfinite(speed->feedback_units_per_motor_rpm) ||
        speed->feedback_units_per_motor_rpm<=0.0 ||
        speed->max_abs_target_units<=0 ||
        speed->max_abs_target_units>AVATAR_M_TARGET_SPEED_MAX ||
        speed->max_abs_feedback_units<=0) return false;
    const double command_gain=units_per_joint_rad_s(axis,speed->target_units_per_motor_rpm);
    const double feedback_gain=units_per_joint_rad_s(axis,speed->feedback_units_per_motor_rpm);
    return isfinite(command_gain) && command_gain>0.0 &&
           isfinite(feedback_gain) && feedback_gain>0.0 &&
           isfinite((double)speed->max_abs_feedback_units/feedback_gain);
}

bool avatar_m_joint_rad_s_to_speed_units(const AvatarMPositionScale *axis,
    const AvatarMVelocityScale *speed, double joint_rad_s, int32_t *target)
{
    if (!target || !isfinite(joint_rad_s) ||
        !avatar_m_velocity_scale_valid(axis,speed)) return false;
    double raw=joint_rad_s*units_per_joint_rad_s(axis,speed->target_units_per_motor_rpm)
                          * (double)axis->direction;
    if (!isfinite(raw) || fabs(raw)>(double)speed->max_abs_target_units)
        return false;
    *target=(int32_t)round(raw);
    return true;
}

bool avatar_m_speed_units_to_joint_rad_s(const AvatarMPositionScale *axis,
    const AvatarMVelocityScale *speed, int32_t actual_speed, double *joint_rad_s)
{
    if (!joint_rad_s || !avatar_m_velocity_scale_valid(axis,speed) ||
        actual_speed>speed->max_abs_feedback_units ||
        actual_speed< -speed->max_abs_feedback_units) return false;
    double v=(double)actual_speed /
             units_per_joint_rad_s(axis,speed->feedback_units_per_motor_rpm)
             * (double)axis->direction;
    if (!isfinite(v)) return false;
    *joint_rad_s=v;
    return true;
}
