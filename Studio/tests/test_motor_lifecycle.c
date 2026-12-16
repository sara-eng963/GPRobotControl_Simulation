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
    /* Same classification for every joint and non-factory settings. */
    for(uint8_t n=1;n<=6;++n) {
        MotorInitReport c={.node=n,.nmt=5,.mode=1,.cw=2,.sw=0x0414,
            .pwm=0xff28,.velocity=1,.producer=1000,.consumer=0x007f07d0,
            .current_limit=7003,.current=8,.voltage=11325};
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_COLD);
        c.current_limit=3503;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_COLD);
        c.producer=500; c.consumer=0x007f05dc; c.current_limit=5003;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_COLD);
        c.cache=12345;
        assert(motor_lifecycle_classify(&c,n,false)==ENTRY_BLOCKED);
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_COLD);
        c.cw=0; c.pwm=0;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_DISABLED);
        c.nmt=4; c.alarm=0x0020;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_WATCHDOG);
        c.consumer=0x000605dc;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_BLOCKED);
        c.nmt=5; c.alarm=0;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_DISABLED);
        c.producer=0;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_BLOCKED);
        c.producer=100; c.velocity_target=1;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_BLOCKED);
        c.velocity_target=0; c.alarm=1;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_BLOCKED);
        c.alarm=0; c.cw=15;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_BLOCKED);
        c.cw=0; c.current_limit=10010;
        assert(motor_lifecycle_classify(&c,n,true)==ENTRY_BLOCKED);
    }
    puts("MOTOR_LIFECYCLE_POLICY PASS");
    return 0;
}
