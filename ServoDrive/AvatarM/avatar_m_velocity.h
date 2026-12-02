#ifndef AVATAR_M_VELOCITY_H
#define AVATAR_M_VELOCITY_H

#include "avatar_m_position.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Explicit per-drive calibration. No assumed/default speed units.
 * Factors are positive raw units per motor-shaft RPM. If the device
 * reports output-shaft RPM, include the inverse reducer ratio in the
 * appropriate factor. Direction and reduction ratio come from the same
 * installation calibration used for position; zero offset is irrelevant.
 * These numerical factors do NOT establish hardware commissioning status.
 * The master must independently confirm mapping, units and safe limits. */
typedef struct
{
    double target_units_per_motor_rpm;
    double feedback_units_per_motor_rpm;
    int32_t max_abs_target_units;   /* <= documented raw target limit */
    int32_t max_abs_feedback_units; /* explicit plausibility bound */
} AvatarMVelocityScale;

bool avatar_m_velocity_scale_valid(const AvatarMPositionScale *axis,
                                   const AvatarMVelocityScale *speed);

/* Reject nonfinite or out-of-range commands; do not saturate.
 * Round to nearest raw unit (ties away from zero). Output unchanged
 * on failure. */
bool avatar_m_joint_rad_s_to_speed_units(const AvatarMPositionScale *axis,
    const AvatarMVelocityScale *speed, double joint_rad_s, int32_t *target);

/* Reject out-of-range raw feedback. Output unchanged on failure. */
bool avatar_m_speed_units_to_joint_rad_s(const AvatarMPositionScale *axis,
    const AvatarMVelocityScale *speed, int32_t actual_speed, double *joint_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* AVATAR_M_VELOCITY_H */
