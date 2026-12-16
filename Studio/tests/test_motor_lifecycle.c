/* Pure classification and policy tests. No hardware emulation. */
#include "motor_lifecycle.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    MotorInitReport s={.node=3,.nmt=4,.mode=7,.cw=0,.sw=0x0434,
        .pwm=0,.alarm=0x0020,.sync=1,.velocity=0xffff,.consumer=0x007f07d0,
        .producer=1000,.current_limit=3503,.current=8,.voltage=11325};
    assert(motor_lifecycle_classify(&s,3,false)==ENTRY_BLOCKED);
    assert(motor_lifecycle_classify(&s,3,true)==ENTRY_WATCHDOG);
    s.alarm=0x0021;
    assert(motor_lifecycle_classify(&s,3,true)==ENTRY_BLOCKED);
    s.alarm=0x0020; s.pwm=1;
    assert(motor_lifecycle_classify(&s,3,true)==ENTRY_BLOCKED);
    s.pwm=0; s.sync=2;
    assert(motor_lifecycle_classify(&s,3,true)==ENTRY_BLOCKED);
    s.sync=0; s.mode=3;
    assert(motor_lifecycle_classify(&s,3,false)==ENTRY_WATCHDOG);
    s.mode=1;
    assert(motor_lifecycle_classify(&s,3,false)==ENTRY_WATCHDOG);
    s.mode=7; s.alarm=0; s.nmt=127;
    assert(motor_lifecycle_classify(&s,3,true)==ENTRY_DISABLED);
    assert(motor_lifecycle_classify(&s,3,false)==ENTRY_BLOCKED);
    assert(motor_lifecycle_clean_timing_fault("MOTION_RELEASE_DEADLINE",7,true,false,14,14,14));
    assert(!motor_lifecycle_clean_timing_fault("MOTION_RELEASE_DEADLINE",7,true,true,14,15,14));
    assert(!motor_lifecycle_clean_timing_fault("MOTION_RELEASE_DEADLINE",7,false,false,14,14,14));
    assert(!motor_lifecycle_clean_timing_fault("MOTION_SYNC_TX",7,true,false,14,14,14));
    assert(!motor_lifecycle_clean_timing_fault("MOTION_RELEASE_DEADLINE",7,true,false,14,15,14));
    puts("MOTOR_LIFECYCLE_POLICY PASS");
    return 0;
}
