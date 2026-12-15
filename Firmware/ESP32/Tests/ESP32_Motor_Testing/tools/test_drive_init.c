#include "drive_init.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    const DriveInitSnapshot cold={.cw=2,.sw=0x0414,.pwm=0x0026,.mode=1,.current=8};
    const DriveInitProfile profile={.node=1,.producer=1000,.consumer=0x007F03E8,.current_limit=7003,.voltage=11259};
    DriveInitSnapshot s=cold;
    DriveInitProfile p=profile;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_COLD_NEEDS_DISABLE);
    s.pwm=0xFFB4;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_COLD_NEEDS_DISABLE);
    assert(drive_init_classify(0x7F,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s.cw=0;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s.pwm=0;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_DISABLED);
    assert(drive_init_classify(0x7F,&s,&p,1)==DRIVE_INIT_DISABLED);
    assert(drive_init_classify(4,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s.alarm=0x20;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s=cold;s.cache=1;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s=cold;s.sync=1;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s=cold;s.velocity_target=1;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s=cold;s.velocity=0xFFFD;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    assert(drive_init_classify_registers(5,&s,&p,1)==DRIVE_INIT_COLD_NEEDS_DISABLE);
    s=cold;s.current=101;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s=cold;p.node=2;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    p=profile;p.voltage=100;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    p=profile;p.current_limit=3503;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s.cw=0;s.pwm=0;s.mode=7;s.sync=1;
    assert(drive_init_classify(5,&s,&p,1)==DRIVE_INIT_DISABLED);
    puts("drive_init: 18 assertions passed");
    return 0;
}
