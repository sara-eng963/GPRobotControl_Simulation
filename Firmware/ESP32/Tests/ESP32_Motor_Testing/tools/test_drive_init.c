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
    const DriveInitSnapshot watchdog={.cw=0,.sw=0x0434,.alarm=0x20,
        .mode=1,.cache=0xFFFE0000U,.position=1844588,.current=16};
    const DriveInitProfile warm={.node=1,.producer=1000,.consumer=0x007F03E8,
        .current_limit=3503,.voltage=11259};
    s=watchdog;p=warm;
    assert(drive_init_sdo_watchdog_signature(4,&s,&p,1));
    assert(!drive_init_sdo_watchdog_signature(5,&s,&p,1));
    assert(drive_init_classify(4,&s,&p,1)==DRIVE_INIT_BLOCKED);
    s.mode=3;
    assert(drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s.mode=7;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;s.sync=1;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;s.cw=0x2F;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;s.pwm=1;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;s.alarm=0x21;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;s.velocity_target=1;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;s.velocity=2;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    s=watchdog;p.consumer=0x007F07D0;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    p=warm;p.current_limit=7003;
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,1));
    p=warm;s=watchdog;s.alarm=0;
    assert(drive_init_same_sdo_restart_profile(&watchdog,&s,&warm,&p));
    s.cache=0;
    assert(!drive_init_same_sdo_restart_profile(&watchdog,&s,&warm,&p));
    s=watchdog;p.producer=100;
    assert(!drive_init_same_sdo_restart_profile(&watchdog,&s,&warm,&p));
    const DriveInitSnapshot interrupted={.cw=0x2F,.sw=0x0037,.pwm=0xFE63,
        .alarm=0x20,.mode=1,.cache=0x0AF078AF,.position=183591659,
        .velocity=0xFFFF,.current=8};
    p=warm;p.node=2;s=interrupted;
    assert(drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,2));
    assert(!drive_init_sdo_fault_disable_signature(5,&s,&p,2));
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,1));
    s.sw=0x0437;
    assert(drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.sync=1;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.cw=0x4F;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.alarm=0x21;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.velocity=2;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.velocity_target=1;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.mode=7;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    s=interrupted;s.cw=0;s.sw=0x0434;s.pwm=0;
    assert(!drive_init_sdo_fault_disable_signature(4,&s,&p,2));
    /* A register signature alone never establishes clean history. */
    const DriveInitSnapshot mode7_clean={.cw=0,.sw=0x0434,.pwm=0,
        .alarm=0x20,.mode=7,.sync=1,.cache=183630170,.position=183630171,.current=8};
    const DriveInitProfile mode7_profile={.node=2,.producer=100,.consumer=0x007F07D0,
        .current_limit=3503,.voltage=11233};
    s=mode7_clean;p=mode7_profile;
    assert(drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    assert(!drive_init_mode7_clean_watchdog_signature(5,&s,&p,2));
    assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,1));
    assert(!drive_init_sdo_watchdog_signature(4,&s,&p,2));
    s.cw=0x0F;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    s=mode7_clean;s.pwm=1;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    s=mode7_clean;s.position=s.cache+33U;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    s=mode7_clean;s.sync=0;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    s=mode7_clean;s.velocity_target=1;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    s=mode7_clean;s.alarm=0x21;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    s=mode7_clean;p.consumer=0x007F03E8;assert(!drive_init_mode7_clean_watchdog_signature(4,&s,&p,2));
    puts("drive_init: 57 assertions passed");
    return 0;
}
