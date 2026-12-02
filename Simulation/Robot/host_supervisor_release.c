#define _POSIX_C_SOURCE 200809L
#include "host_supervisor_release.h"
#include "../Guidance/virtual_ft_clock.h"
#include "../Timing/host_timing_trace.h"
#include "FreeRTOS.h"
#include "task.h"
#include <limits.h>
#include <string.h>

static RobotHostReleaseStats published;
static uint64_t sat_add(uint64_t a,uint64_t b) { return UINT64_MAX-a<b ? UINT64_MAX : a+b; }

bool robot_host_release_begin(RobotHostRelease *s,uint32_t period_us,
                              uint32_t tick_us,uint64_t now)
{
    memset(s,0,sizeof(*s));
    if (!period_us || !tick_us || !now || now>UINT64_MAX-period_us) return false;
    s->valid=true;s->stats.period_us=period_us;s->tick_us=tick_us;
    s->tick_mask=UINT64_MAX;
    s->stats.releases=1;s->stats.last_release_us=now;
    s->window_start_us=now;
    return true;
}

bool robot_host_release_prepare(RobotHostRelease *s,uint64_t now,uint64_t tick)
{
    if (!s->valid || !now || now<s->stats.last_release_us || now>UINT64_MAX-s->stats.period_us)
        return false;
    s->completion_tick=tick;
    s->deadline_us=s->stats.last_release_us+s->stats.period_us;
    s->rephase_pending=now>=s->deadline_us;
    /* Already overdue: discard the release debt and block for a full new
     * period. Never run extra control cycles to repay old wall-clock slots. */
    if (s->rephase_pending) s->deadline_us=now+s->stats.period_us;
    return true;
}

uint64_t robot_host_release_remaining(const RobotHostRelease *s,uint64_t now,uint64_t tick)
{
    if (!s->valid || !now || now<s->stats.last_release_us || !s->deadline_us) return UINT64_MAX;
    uint64_t wait=now<s->deadline_us ? s->deadline_us-now : 0;
    /* A wall-clock release is insufficient if the RTOS clock has not moved
     * since cycle completion. Tick subtraction is wrap-safe, but a reversed
     * clock is never accepted as advancement. No synthetic tick increment. */
    const uint64_t delta=(tick-s->completion_tick)&s->tick_mask;
    if ((delta==0 || delta>=s->tick_mask/2U+1U) && wait<s->tick_us) wait=s->tick_us;
    return wait;
}

bool robot_host_release_accept(RobotHostRelease *s,uint64_t now,uint64_t tick)
{
    if (robot_host_release_remaining(s,now,tick)!=0) return false;
    const uint64_t gap=now-s->stats.last_release_us,period=s->stats.period_us;
    /* Count equivalent unserviced nominal host periods, including fractional
     * lateness carried across releases. Do not count or dispatch fake cycles. */
    const uint64_t excess=sat_add(s->excess_us,gap-period);
    s->stats.missed_periods=sat_add(s->stats.missed_periods,excess/period);
    s->excess_us=excess%period;
    if (s->rephase_pending || now-s->deadline_us>=period)
        s->stats.rephases=sat_add(s->stats.rephases,1);
    if (gap>period+s->tick_us) s->stats.late_releases=sat_add(s->stats.late_releases,1);
    s->stats.last_gap_us=gap;
    if (gap>s->stats.max_gap_us) s->stats.max_gap_us=gap;
    s->stats.last_release_us=now;s->stats.releases=sat_add(s->stats.releases,1);
    ++s->window_releases;
    const uint64_t elapsed=now-s->window_start_us;
    if (elapsed>=UINT64_C(1000000)) {
        s->stats.window_cycles=s->window_releases;s->stats.window_elapsed_us=elapsed;
        /* Diagnostic classification, NOT a safety authorization/deadline.
         * Two measured >=1 s windows below half the nominal service rate
         * distinguish sustained low throughput from isolated host jitter. */
        const bool low=s->window_releases<(elapsed/period)/2U;
        if (low) {
            s->stats.low_service_windows=sat_add(s->stats.low_service_windows,1);
            if (s->stats.low_service_streak<UINT32_MAX) ++s->stats.low_service_streak;
        } else s->stats.low_service_streak=0;
        s->stats.sustained_low_service=s->stats.low_service_streak>=2;
        s->window_start_us=now;s->window_releases=0;
    }
    /* Rephase to the REAL observed release. An old deadline is never kept
     * as a backlog, and no timestamp in the control pipeline is altered. */
    s->deadline_us=0;
    return true;
}

static void publish(const RobotHostRelease *s)
{
    taskENTER_CRITICAL();published=s->stats;taskEXIT_CRITICAL();
    timing_value(TIMING_HOST_RELEASE_GAP,s->stats.last_gap_us);
    timing_value(TIMING_HOST_MISSED_PERIODS,s->stats.missed_periods);
    timing_value(TIMING_HOST_LOW_SERVICE,s->stats.sustained_low_service);
}
bool robot_host_release_init(RobotHostRelease *s,uint32_t period_ticks)
{
    _Static_assert(sizeof(TickType_t)<=sizeof(uint64_t),"Host release tick storage too small");
    const uint64_t period=(uint64_t)period_ticks*1000000U/configTICK_RATE_HZ;
    if (!period || period>UINT32_MAX) {memset(s,0,sizeof(*s));return false;}
    const bool ok=robot_host_release_begin(s,(uint32_t)period,
        1000000U/configTICK_RATE_HZ,virtual_ft_monotonic_us());
    s->tick_mask=(uint64_t)(TickType_t)~(TickType_t)0;
    if (ok) publish(s);
    return ok;
}
bool robot_host_release_wait(RobotHostRelease *s)
{
    if (!robot_host_release_prepare(s,virtual_ft_monotonic_us(),(uint64_t)xTaskGetTickCount())) {
        vTaskDelay(1);return false;
    }
    for (;;) {
        const uint64_t now=virtual_ft_monotonic_us();
        const uint64_t tick=(uint64_t)xTaskGetTickCount();
        const uint64_t remaining=robot_host_release_remaining(s,now,tick);
        if (remaining==UINT64_MAX) {vTaskDelay(1);return false;}
        if (!remaining) {
            if (!robot_host_release_accept(s,now,tick)) return false;
            publish(s);return true;
        }
        ++s->stats.wait_rechecks;
        if (tick==s->completion_tick) ++s->stats.duplicate_tick_waits;
        /* A RELATIVE, positive kernel wait cannot become a no-delay call if
         * preempted between sampling now and entering the delay API. Recheck
         * both clocks after every wake; pended ticks cannot create a burst. */
        const uint64_t ticks=(remaining*configTICK_RATE_HZ+999999U)/1000000U;
        vTaskDelay((TickType_t)(ticks ? ticks : 1));
    }
}
void robot_host_release_snapshot(RobotHostReleaseStats *out)
{
    taskENTER_CRITICAL();*out=published;taskEXIT_CRITICAL();
}
