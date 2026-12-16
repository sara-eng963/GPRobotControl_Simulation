/* Shared initialization policy derived from DMODESW and drive_init.
 * No regression application code, ESP-IDF calls, mode change, heartbeat
 * automatic restart, parameter save, target download or enable.
 * Explicit Initialize may restore the controller heartbeat for a qualified
 * disabled watchdog stop; it never proves retained demand clearance.
 * Common parameters are temporary and never selected by a test mode. */
#include "motor_initialization.h"
#include "motor_lifecycle.h"
#include "motor_supply_profile.h"
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>

static bool settings_valid(const MotorInitSettings *s)
{
    return s && (s->producer == 100 || s->producer == 1000) &&
        (s->consumer_timeout == 1000 || s->consumer_timeout == 2000) &&
        (s->current_limit == 3503 || s->current_limit == 7003) &&
        (s->profile_velocity == 0 || s->profile_velocity == 100) &&
        (s->profile_acceleration == 100 || s->profile_acceleration == 1000) &&
        s->pending_clearance_confirmed <= 1 &&
        motor_supply_profile(s->nominal_voltage).nominal != 0;
}

static const char *write_verify(const MotorInitIo *io, uint16_t index,
                                uint8_t sub, uint8_t width, uint32_t old_value,
                                uint32_t requested)
{
    if (old_value == requested) return NULL;
    const char *e;
    uint32_t cw = 0, pwm = 0, alarm = 0, actual = 0;
    if ((e = io->read(io->context, 0x6040, 0, 2, &cw)) ||
        (e = io->read(io->context, 0x2613, 0, 2, &pwm)) ||
        (e = io->read(io->context, 0x260e, 0, 2, &alarm))) return e;
    if (cw || pwm || alarm) return "INIT_CONFIG_NOT_DISABLED";
    if ((e = io->configure(io->context, index, sub, width, requested)) ||
        (e = io->read(io->context, index, sub, width, &actual)) ||
        (e = io->read(io->context, 0x6040, 0, 2, &cw)) ||
        (e = io->read(io->context, 0x2613, 0, 2, &pwm))) return e;
    return actual == requested && !cw && !pwm ? NULL : "INIT_CONFIG_READBACK";
}

const char *motor_initialization_run(const MotorInitIo *io, uint8_t expected,
                                     const MotorInitSettings *settings,
                                     MotorInitReport *result)
{
    if (!io || !result || !io->read || !io->disable || !io->configure ||
        !io->preoperational || !io->restore_heartbeat || !io->pause || !io->nmt)
        return "INTERNAL";
    *result = (MotorInitReport){0};
    if (!settings_valid(settings)) return "INIT_SETTINGS_RANGE";
    MotorInitReport anchor = {0}, sample = {0};
    const char *e = motor_lifecycle_snapshot(io, &anchor);
    if (e) return e;
    *result = anchor; // Retain entry diagnostics on failure.
    MotorSupplyProfile supply=motor_supply_profile(settings->nominal_voltage);
    if(!motor_supply_matches(supply.nominal,anchor.voltage))
        return "INIT_SUPPLY_PROFILE_MISMATCH";
    /* The 24 V family has not yet been model-qualified for protection
     * changes. Preserve its observed protection setting. */
    if(!supply.regression_motion_qualified && settings->current_limit!=anchor.current_limit)
        return "INIT_PROFILE_CURRENT_PRESERVE";
    const bool confirmed=settings->pending_clearance_confirmed==1;
    if((e=motor_lifecycle_entry_reason(&anchor,expected,confirmed))) return e;
    MotorEntry entry = motor_lifecycle_classify(&anchor, expected, confirmed);
    if(entry==ENTRY_BLOCKED) {
        if(anchor.alarm && anchor.alarm!=0x0020) return "INIT_MOTOR_ALARM";
        if(anchor.nmt==4) return "INIT_WATCHDOG_STATE";
        if(anchor.cw==2 && anchor.cache && !confirmed) return "INIT_PENDING_CLEARANCE_REQUIRED";
        return "INIT_UNQUALIFIED_ENTRY";
    }
    if(settings->current_limit>anchor.current_limit) return "INIT_CURRENT_INCREASE";
    if(settings->current_limit!=anchor.current_limit) {
        uint32_t old_time=anchor.current_limit%10, new_time=settings->current_limit%10;
        if(old_time && (!new_time || new_time>old_time)) return "INIT_CURRENT_DURATION_INCREASE";
    }
    sample = anchor;
    // Three complete stationary observations before any download.
    for (unsigned i = 0; i < 2; ++i) {
        if ((e = io->pause(io->context)) || (e = motor_lifecycle_snapshot(io, &sample))) return e;
        if (motor_lifecycle_classify(&sample, expected, confirmed) != entry || !motor_lifecycle_unchanged(&anchor, &sample))
            return "INIT_ENTRY_UNSTABLE";
    }
    unsigned writes = 0;
    if (entry == ENTRY_WATCHDOG) {
        if((e=motor_lifecycle_restore_watchdog(io,expected,&anchor,&sample,confirmed))) return e;
    }
    if (entry == ENTRY_COLD) {
        result->disable_writes = 1; // Attempt, even if ACK is uncertain.
        if ((e = io->disable(io->context))) return e;
        writes = 1;
        for (unsigned i = 0; i < 3; ++i) {
            if ((i && (e = io->pause(io->context))) || (e = motor_lifecycle_snapshot(io, &sample))) return e;
            if (motor_lifecycle_classify(&sample, expected, confirmed) != ENTRY_DISABLED || !motor_lifecycle_unchanged(&anchor, &sample))
                return "INIT_DISABLE_READBACK";
        }
    }
    if((e=motor_lifecycle_normalize_sync(io,expected,&anchor,&sample,confirmed))) return e;
    /* Retain the regression PRE-OP constraint for producer changes.
     * Do not issue NMT Start here; that belongs to later mode preparation. */
    if (sample.producer != settings->producer && sample.nmt != 127) {
        if ((e = io->preoperational(io->context))) return e;
        if ((e = motor_lifecycle_snapshot(io, &sample))) return e;
        if (motor_lifecycle_classify(&sample, expected, confirmed) != ENTRY_DISABLED ||
            !motor_lifecycle_same_motion_state(&anchor, &sample) || sample.nmt != 127)
            return "INIT_PREOP_READBACK";
    }
    const uint32_t consumer = 0x007f0000U | settings->consumer_timeout;
    if ((e = write_verify(io, 0x261d, 0, 2, sample.current_limit, settings->current_limit)) ||
        (e = write_verify(io, 0x6081, 0, 4, sample.profile_velocity, settings->profile_velocity)) ||
        (e = write_verify(io, 0x6083, 0, 4, sample.profile_acceleration, settings->profile_acceleration)) ||
        (e = write_verify(io, 0x1016, 1, 4, sample.consumer, consumer)) ||
        (e = write_verify(io, 0x1017, 0, 2, sample.producer, settings->producer))) return e;
    for (unsigned i = 0; i < 3; ++i) {
        if ((i && (e = io->pause(io->context))) || (e = motor_lifecycle_snapshot(io, &sample))) return e;
        if (motor_lifecycle_classify(&sample, expected, confirmed) != ENTRY_DISABLED ||
            !motor_lifecycle_same_motion_state(&anchor, &sample) ||
            sample.producer != settings->producer || sample.consumer != consumer ||
            sample.current_limit != settings->current_limit ||
            sample.profile_velocity != settings->profile_velocity ||
            sample.profile_acceleration != settings->profile_acceleration)
            return "INIT_CONFIG_FINAL";
    }
    *result = sample;
    result->disable_writes = writes;
    return NULL;
}
