#include "motor_settling.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    MotorSettling s={1200,3,20};
    MotorSettleWindow w={0};
    assert(motor_settling_valid(&s));
    motor_settling_begin(&w,&s,0);
    assert(motor_settling_observe(&w,&s,0,true)==SETTLE_WAIT);
    assert(motor_settling_observe(&w,&s,10000,true)==SETTLE_WAIT);
    assert(w.consecutive==1);
    assert(motor_settling_observe(&w,&s,20000,true)==SETTLE_WAIT);
    assert(motor_settling_observe(&w,&s,25000,false)==SETTLE_WAIT);
    assert(w.consecutive==0);
    assert(motor_settling_observe(&w,&s,40000,true)==SETTLE_WAIT);
    assert(motor_settling_observe(&w,&s,60000,true)==SETTLE_WAIT);
    assert(motor_settling_observe(&w,&s,80000,true)==SETTLE_PASS);
    motor_settling_begin(&w,&s,0);
    assert(motor_settling_observe(&w,&s,1199999,false)==SETTLE_WAIT);
    assert(motor_settling_observe(&w,&s,1200000,true)==SETTLE_TIMEOUT);
    s.samples=2;
    assert(!motor_settling_valid(&s));
    s=(MotorSettling){2400,8,100};
    assert(motor_settling_valid(&s));
    motor_settling_begin(&w,&s,0);
    for(int i=0;i<7;++i)
        assert(motor_settling_observe(&w,&s,i*100000LL,true)==SETTLE_WAIT);
    assert(motor_settling_observe(&w,&s,700000,true)==SETTLE_PASS);
    puts("MOTOR_SETTLING PASS");
    return 0;
}
