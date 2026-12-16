#pragma once
#include "motor_initialization.h"
#include <stdbool.h>

typedef enum { ENTRY_BLOCKED, ENTRY_DISABLED, ENTRY_COLD, ENTRY_WATCHDOG } MotorEntry;

bool motor_lifecycle_idle_velocity(uint32_t velocity);
bool motor_lifecycle_disabled_status(uint32_t sw);
const char *motor_lifecycle_snapshot(const MotorInitIo *, MotorInitReport *);
const char *motor_lifecycle_entry_reason(const MotorInitReport *,uint8_t,bool);
MotorEntry motor_lifecycle_classify(const MotorInitReport *, uint8_t expected, bool pending_clearance_confirmed);
bool motor_lifecycle_same_motion_state(const MotorInitReport *, const MotorInitReport *);
bool motor_lifecycle_unchanged(const MotorInitReport *, const MotorInitReport *);

/* Three fresh, stable observations must match exactly one approved state.
 * The caller supplies the already-qualified before/after configuration;
 * no pending-demand clearance, state transition or write is inferred. */
const char *motor_lifecycle_requalify_write(const MotorInitIo *,uint8_t,bool,
    const MotorInitReport *,MotorEntry,const MotorInitReport *,MotorEntry,bool *);

/* Terminal watchdog disable only. No heartbeat, target, SYNC, NMT or
 * configuration writes. Independent physical torque isolation is required. */
bool motor_lifecycle_fault_disable_eligible(const MotorInitReport *, uint8_t);
const char *motor_lifecycle_fault_disable(const MotorInitIo *, uint8_t, MotorInitReport *);

/* Disabled-state recovery. Neither heartbeat nor sync-off proves internal
 * target-buffer clearance. The caller must supply independent qualification. */
const char *motor_lifecycle_restore_watchdog(const MotorInitIo *, uint8_t,
    const MotorInitReport *, MotorInitReport *, bool);
const char *motor_lifecycle_normalize_sync(const MotorInitIo *, uint8_t,
    MotorInitReport *, MotorInitReport *, bool);

/* Only an explicitly enumerated local deadline failure can take the clean
 * quiescence path. Transport/protocol faults and uncertain PDOs stay locked. */
bool motor_lifecycle_clean_timing_fault(const char *reason, uint8_t mode,
    bool clean_route, bool pending, uint32_t cycles, uint32_t rpdo, uint32_t sync);
