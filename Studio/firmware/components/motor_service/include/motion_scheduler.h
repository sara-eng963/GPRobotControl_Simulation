#pragma once
#include "motion_profile.h"

/* Wake before the absolute release; never transmit ahead of it.
 * The existing release and SYNC lateness limits remain unchanged. */
#define MOTION_RELEASE_LEAD_US 350
typedef struct {
    int64_t max_entry_late_us, max_wake_late_us;
    uint32_t missed_lead;
} MotionReleaseTiming;

bool motion_wait_release(int64_t (*now_us)(void),
                         bool (*wait_until)(int64_t),
                         int64_t release, MotionReleaseTiming *timing);

typedef struct {
    void *context;
    int64_t (*now_us)(void);
    bool (*wait_until)(int64_t);
    const char *(*service)(void *);
} MotionClock;

typedef struct {
    uint32_t cycles, release_over, slot_over, service_over;
    int64_t max_release_us, max_slot_late_us, max_interval_error_us;
    int32_t min_offset, max_offset;
    MotionReleaseTiming release_timing;
} MotionTiming;

/* Actual MCU timing measurement, not a motor simulation. No PDO/SYNC. */
const char *motion_scheduler_preflight(const MotionClock *clock,
                                      const MotionProfile *profile,
                                      MotionTiming *result);
