#ifndef HOST_SUPERVISOR_RELEASE_H
#define HOST_SUPERVISOR_RELEASE_H
/* Unified POSIX simulation ONLY. This is not a physical timing source and
 * never supplies timestamps to candidates, feedback or the command gate. */
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint64_t releases, missed_periods, rephases, late_releases;
    uint64_t max_gap_us, last_gap_us, last_release_us;
    uint64_t wait_rechecks, duplicate_tick_waits;
    uint64_t window_cycles, window_elapsed_us, low_service_windows;
    uint32_t low_service_streak, period_us;
    bool sustained_low_service;
} RobotHostReleaseStats;

typedef struct {
    RobotHostReleaseStats stats;
    uint64_t deadline_us, excess_us, window_start_us, window_releases;
    uint64_t completion_tick, tick_mask;
    uint32_t tick_us;
    bool valid, rephase_pending;
} RobotHostRelease;

/* Pure policy entry points used by deterministic clock/tick tests. */
bool robot_host_release_begin(RobotHostRelease *s,uint32_t period_us,
                              uint32_t tick_us,uint64_t now_us);
bool robot_host_release_prepare(RobotHostRelease *s,uint64_t now_us,uint64_t tick);
/* UINT64_MAX means invalid clock ordering; zero means a genuine new release. */
uint64_t robot_host_release_remaining(const RobotHostRelease *s,uint64_t now_us,uint64_t tick);
bool robot_host_release_accept(RobotHostRelease *s,uint64_t now_us,uint64_t tick);

/* FreeRTOS POSIX adapter. Positive relative blocking delays only. */
bool robot_host_release_init(RobotHostRelease *s,uint32_t period_ticks);
bool robot_host_release_wait(RobotHostRelease *s);
void robot_host_release_snapshot(RobotHostReleaseStats *out);
#endif
