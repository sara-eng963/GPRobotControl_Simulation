#include "motor_settling.h"
#include <stddef.h>

bool motor_settling_valid(const MotorSettling *s)
{
    return s && s->timeout_ms>=1200 && s->timeout_ms<=2400 &&
        s->samples>=3 && s->samples<=8 &&
        s->interval_ms>=20 && s->interval_ms<=100;
}
void motor_settling_begin(MotorSettleWindow *w,const MotorSettling *s,int64_t now)
{
    *w=(MotorSettleWindow){.deadline=now+(int64_t)s->timeout_ms*1000,
        .next_sample=now,.active=true};
}
MotorSettleResult motor_settling_observe(MotorSettleWindow *w,const MotorSettling *s,
    int64_t now,bool qualified)
{
    if(!w->active || now>=w->deadline) return SETTLE_TIMEOUT;
    /* Even a nonqualifying sample between scheduled count points resets
     * the streak. No timeout extension, no early acceptance. */
    if(!qualified) { w->consecutive=0; return SETTLE_WAIT; }
    if(now<w->next_sample) return SETTLE_WAIT;
    w->next_sample=now+(int64_t)s->interval_ms*1000;
    if(++w->consecutive>=s->samples) return SETTLE_PASS;
    return SETTLE_WAIT;
}
