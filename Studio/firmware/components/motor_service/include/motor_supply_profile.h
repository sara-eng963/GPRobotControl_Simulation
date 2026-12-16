#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Bench supply qualification, not motor identification or a vendor rating.
 * 24 V is an isolated initialization candidate, not a motion release.
 * Preserve the existing 36 V +/-10% window; apply the same provisional
 * nominal tolerance to 24 V. Explicit rated-voltage selection is required
 * for initialization. A measured voltage cannot identify a motor model. */
typedef struct {
    uint32_t nominal, min_decivolts, max_decivolts;
    bool regression_motion_qualified;
} MotorSupplyProfile;

static inline MotorSupplyProfile motor_supply_profile(uint32_t nominal)
{
    switch(nominal) {
    case 0: /* legacy 36 V command */
    case 36: return (MotorSupplyProfile){36,324,396,true};
    case 24: return (MotorSupplyProfile){24,216,264,false};
    default: return (MotorSupplyProfile){0};
    }
}
static inline bool motor_supply_matches(uint32_t nominal,uint32_t raw)
{
    MotorSupplyProfile p=motor_supply_profile(nominal);
    return p.nominal && raw<=UINT16_MAX &&
        raw*10U>=p.min_decivolts*327U && raw*10U<=p.max_decivolts*327U;
}
/* For passive classification/disable only; no implicit model selection. */
static inline uint32_t motor_supply_observed_band(uint32_t raw)
{
    if(motor_supply_matches(24,raw)) return 24;
    if(motor_supply_matches(36,raw)) return 36;
    return 0;
}
