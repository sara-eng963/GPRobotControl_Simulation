#include "motion_scheduler.h"
#include <stddef.h>

bool motion_wait_release(int64_t (*now_us)(void),
                         bool (*wait_until)(int64_t),
                         int64_t release, MotionReleaseTiming *timing)
{
    if(!now_us || !wait_until || !timing) return false;
    const int64_t early=release-MOTION_RELEASE_LEAD_US;
    int64_t entry=now_us(), late=entry-release;
    if(late>timing->max_entry_late_us) timing->max_entry_late_us=late;
    if(entry<early) {
        if(!wait_until(early)) return false;
        late=now_us()-early;
        if(late>timing->max_wake_late_us) timing->max_wake_late_us=late;
    } else ++timing->missed_lead;
    /* At most the lead interval is spent in this final wait.
     * No interrupt masking, relative drift, catch-up or early RPDO. */
    while(now_us()<release) {}
    return true;
}

const char *motion_scheduler_preflight(const MotionClock *c,
                                      const MotionProfile *p, MotionTiming *r)
{
    if (!c || !c->now_us || !c->wait_until || !c->service ||
        !r || !motion_profile_valid(p)) return "MOTION_TIMING_ARGUMENT";
    *r=(MotionTiming){0};
    int64_t release=c->now_us()+MOTION_CYCLE_US, previous=0;
    for (uint32_t k=0; k<motion_profile_total_cycles(p); ++k, release+=MOTION_CYCLE_US) {
        if (!motion_wait_release(c->now_us,c->wait_until,release,&r->release_timing))
            return "MOTION_TIMER";
        int64_t late=c->now_us()-release;
        if (late>r->max_release_us) r->max_release_us=late;
        if (late>250) ++r->release_over;
        const char *e=c->service(c->context);
        if (e) return e;
        int32_t q=motion_profile_offset(p,k);
        if (q<r->min_offset) r->min_offset=q;
        if (q>r->max_offset) r->max_offset=q;
        int64_t slot=release+1400;
        if (c->now_us()>=slot) ++r->service_over;
        if (!c->wait_until(slot-250)) return "MOTION_TIMER";
        while(c->now_us()<slot) {} // Same short final phase wait as regression.
        int64_t t=c->now_us();
        late=t-slot;
        if(late>r->max_slot_late_us) r->max_slot_late_us=late;
        if(late>100) ++r->slot_over;
        if(previous) {
            int64_t d=t-previous-MOTION_CYCLE_US;
            if(d<0) d=-d;
            if(d>r->max_interval_error_us) r->max_interval_error_us=d;
        }
        previous=t;
        ++r->cycles;
        if(r->release_over || r->slot_over || r->service_over) return "MOTION_TIMING_DEADLINE";
    }
    return NULL;
}
