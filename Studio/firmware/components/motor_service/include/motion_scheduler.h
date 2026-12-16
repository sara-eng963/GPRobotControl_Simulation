#pragma once
#include "motion_profile.h"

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
} MotionTiming;

/* Actual MCU timing measurement, not a motor simulation. No PDO/SYNC. */
const char *motion_scheduler_preflight(const MotionClock *clock,
                                      const MotionProfile *profile,
                                      MotionTiming *result);
