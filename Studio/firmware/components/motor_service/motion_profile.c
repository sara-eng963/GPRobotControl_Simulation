#include "motion_profile.h"
#include <stddef.h>

const MotionProfile MOTION_REGRESSION_MODE7 = {
    .amplitude=16384, .leg_ms=2000, .hold_ms=500, .rounds=1
};

/* Candidate envelope derived from the existing DMODE7 trajectory:
 * never increase excursion or shorten legs/holds relative to that profile. */
bool motion_profile_valid(const MotionProfile *p)
{
    return p && p->amplitude >= 1 && p->amplitude <= 16384 &&
        p->leg_ms >= 2000 && p->leg_ms <= 4000 && !(p->leg_ms % 2) &&
        p->hold_ms >= 500 && p->hold_ms <= 1000 && !(p->hold_ms % 2) &&
        p->rounds >= 1 && p->rounds <= 3;
}
uint32_t motion_profile_block_cycles(const MotionProfile *p)
{
    return 4 * (p->leg_ms / 2) + 2 * (p->hold_ms / 2);
}
uint32_t motion_profile_total_cycles(const MotionProfile *p)
{
    return p->rounds * motion_profile_block_cycles(p);
}
int32_t motion_profile_offset(const MotionProfile *p, uint32_t cycle)
{
    if (!motion_profile_valid(p)) return 0;
    uint32_t n = p->leg_ms / 2, h = p->hold_ms / 2;
    uint32_t k = cycle % motion_profile_block_cycles(p);
    if (k < h || k >= h + 4*n) return 0;
    uint32_t q=k-h, leg=q/n, x=q%n;
    int64_t N=n, X=x;
    int32_t step=(int32_t)((int64_t)p->amplitude*X*X*(3*N-2*X)/(N*N*N));
    int32_t a=(int32_t)p->amplitude;
    return leg==0?step:leg==1?a-step:leg==2?-step:-a+step;
}
