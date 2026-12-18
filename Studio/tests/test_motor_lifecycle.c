/* Pure classification and policy tests. No hardware emulation. */
#include "motor_lifecycle.h"
#include "motor_supply_profile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    MotorInitReport s;
    unsigned writes,pauses;
    bool fail_write,bad_readback;
    unsigned disable_recoveries,config_recoveries,config_writes;
    bool apply_on_recover,drift_on_recover;
} FakeFault;
static const char *fault_read(void *ctx,uint16_t i,uint8_t sub,uint8_t width,uint32_t *v)
{
    FakeFault *f=ctx;
    (void)sub;(void)width;
    switch(i) {
    case 0x2615:*v=f->s.node;break;
    case 0x6060:*v=f->s.mode;break;
    case 0x261c:*v=f->s.sync;break;
    case 0x2613:*v=f->s.pwm;break;
    case 0x6040:*v=f->s.cw;break;
    case 0x6041:*v=f->s.sw;break;
    case 0x260e:*v=f->s.alarm;break;
    case 0x607a:*v=f->s.cache;break;
    case 0x60ff:*v=f->s.velocity_target;break;
    case 0x6064:*v=f->s.position;break;
    case 0x606c:*v=f->s.velocity;break;
    case 0x1017:*v=f->s.producer;break;
    case 0x1016:*v=f->s.consumer;break;
    case 0x261d:*v=f->s.current_limit;break;
    case 0x6078:*v=f->s.current;break;
    case 0x6079:*v=f->s.voltage;break;
    case 0x6081:*v=f->s.profile_velocity;break;
    case 0x6083:*v=f->s.profile_acceleration;break;
    default:return "UNKNOWN_OBJECT";
    }
    return NULL;
}
static const char *fault_disable(void *ctx)
{
    FakeFault *f=ctx;++f->writes;
    if(f->fail_write) return "SDO_TX";
    if(f->disable_recoveries) {
        --f->disable_recoveries;
        if(f->apply_on_recover){f->s.cw=0;f->s.sw=0x0434;f->s.pwm=0;}
        if(f->drift_on_recover)f->s.cache++;
        return MOTOR_INIT_WRITE_REQUALIFY;
    }
    f->s.cw=0;f->s.sw=0x0434;f->s.pwm=0;
    if(f->bad_readback) ++f->s.cache;
    return NULL;
}
static const char *fault_pause(void *ctx)
{
    ++((FakeFault *)ctx)->pauses;return NULL;
}
static uint8_t fault_nmt(void *ctx){return (uint8_t)((FakeFault *)ctx)->s.nmt;}
static FakeFault fault_fixture(uint8_t node)
{
    return (FakeFault){.s={.node=node,.nmt=4,.mode=7,.cw=0xf,.sw=0x0437,
        .pwm=0x179,.alarm=0x20,.sync=1,.cache=0xaf51f80,.position=183836548,
        .velocity=1,.producer=1000,.consumer=0x007f03e8,.current_limit=3503,
        .current=8,.voltage=11233,.profile_acceleration=1000}};
}
static void test_fault_disable(void)
{
    for(unsigned n=1;n<=126;++n) {
        FakeFault f=fault_fixture((uint8_t)n);
        MotorInitIo io={.context=&f,.read=fault_read,.disable=fault_disable,
                        .pause=fault_pause,.nmt=fault_nmt};
        MotorInitReport r={0};
        assert(motor_lifecycle_fault_disable_eligible(&f.s,(uint8_t)n));
        assert(motor_lifecycle_classify(&f.s,(uint8_t)n,true)==ENTRY_BLOCKED);
        assert(!motor_lifecycle_fault_disable(&io,(uint8_t)n,&r));
        assert(f.writes==1 && r.disable_writes==1 && r.cw==0 && r.pwm==0);
        assert(r.nmt==4 && r.alarm==0x20 && r.sync==1 && r.cache==0xaf51f80);
        assert(motor_lifecycle_classify(&r,(uint8_t)n,false)==ENTRY_BLOCKED);
        assert(!motor_lifecycle_fault_disable(&io,(uint8_t)n,&r));
        assert(f.writes==1 && r.disable_writes==0);
    }
    FakeFault f=fault_fixture(2);
    MotorInitIo io={.context=&f,.read=fault_read,.disable=fault_disable,
                    .pause=fault_pause,.nmt=fault_nmt};
    MotorInitReport r={0};
    assert(motor_lifecycle_fault_disable(&io,3,&r) && !f.writes);
    f.s.velocity=2;
    assert(motor_lifecycle_fault_disable(&io,2,&r) && !f.writes);
    f=fault_fixture(2);f.s.alarm=0x21;
    assert(motor_lifecycle_fault_disable(&io,2,&r) && !f.writes);
    f=fault_fixture(2);f.s.mode=3;f.s.sync=0;
    assert(motor_lifecycle_fault_disable_eligible(&f.s,2));
    assert(!motor_lifecycle_fault_disable(&io,2,&r) && f.writes==1 && r.cw==0 && r.pwm==0);
    f=fault_fixture(2);f.s.mode=3;f.s.sync=0;f.s.cw=0x002f;
    assert(motor_lifecycle_fault_disable(&io,2,&r) && r.disable_writes==0 && f.writes==0);
    f=fault_fixture(2);f.fail_write=true;
    assert(motor_lifecycle_fault_disable(&io,2,&r) && f.writes==1);
    f=fault_fixture(2);f.bad_readback=true;
    assert(motor_lifecycle_fault_disable(&io,2,&r) && f.writes==1);
    f=fault_fixture(2);f.s.mode=1;f.s.sync=0;f.s.cw=0x2f;
    assert(!motor_lifecycle_fault_disable(&io,2,&r) && f.writes==1);
}

static const char *fake_configure(void *ctx,uint16_t i,uint8_t sub,uint8_t width,uint32_t v)
{
    FakeFault *f=ctx;(void)sub;(void)width;++f->config_writes;
    uint32_t *p=NULL;
    switch(i) {
    case 0x261d:p=&f->s.current_limit;break;
    case 0x6081:p=&f->s.profile_velocity;break;
    case 0x6083:p=&f->s.profile_acceleration;break;
    case 0x1016:p=&f->s.consumer;break;
    case 0x1017:p=&f->s.producer;break;
    default:return "UNEXPECTED_CONFIG";
    }
    if(f->config_recoveries) {
        --f->config_recoveries;
        if(f->apply_on_recover)*p=v;
        if(f->drift_on_recover)f->s.cache++;
        return MOTOR_INIT_WRITE_REQUALIFY;
    }
    *p=v;return NULL;
}
static const char *fake_unexpected(void *ctx){(void)ctx;return "UNEXPECTED_TRANSITION";}
static FakeFault cold_fixture(uint8_t n)
{
    FakeFault f=fault_fixture(n);
    f.s.nmt=5;f.s.mode=1;f.s.cw=2;f.s.sw=0x0414;f.s.alarm=0;f.s.sync=0;
    f.s.cache=0;f.s.voltage=7972;f.s.current_limit=7003;
    f.s.profile_velocity=1500;f.s.profile_acceleration=20000;
    return f;
}
static void test_initialization_recovery(void)
{
    MotorInitSettings settings={.producer=1000,.consumer_timeout=1000,.current_limit=7003,
        .profile_velocity=100,.profile_acceleration=1000,.nominal_voltage=24};
    MotorInitReport result={0};
    for(unsigned n=1;n<=126;++n) {
        FakeFault f=cold_fixture((uint8_t)n);f.disable_recoveries=1;f.config_recoveries=1;
        MotorInitIo io={.context=&f,.read=fault_read,.disable=fault_disable,.configure=fake_configure,
            .preoperational=fake_unexpected,.restore_heartbeat=fake_unexpected,.pause=fault_pause,.nmt=fault_nmt};
        assert(!motor_initialization_run(&io,(uint8_t)n,&settings,&result));
        assert(f.writes==2 && result.disable_writes==2 && f.config_writes==3);
        assert(result.cw==0 && result.pwm==0 && result.profile_velocity==100);
        f=cold_fixture((uint8_t)n);f.disable_recoveries=1;f.config_recoveries=1;f.apply_on_recover=true;
        assert(!motor_initialization_run(&io,(uint8_t)n,&settings,&result));
        assert(f.writes==1 && f.config_writes==2);
        f=cold_fixture((uint8_t)n);f.disable_recoveries=3;
        assert(!strcmp(motor_initialization_run(&io,(uint8_t)n,&settings,&result),"INIT_DISABLE_RETRY_EXHAUSTED"));
        assert(f.writes==3 && !f.config_writes);
        f=cold_fixture((uint8_t)n);f.disable_recoveries=1;f.drift_on_recover=true;
        assert(!strcmp(motor_initialization_run(&io,(uint8_t)n,&settings,&result),"INIT_REQUALIFY_STATE"));
        assert(f.writes==1 && !f.config_writes);
        f=cold_fixture((uint8_t)n);f.config_recoveries=3;
        assert(!strcmp(motor_initialization_run(&io,(uint8_t)n,&settings,&result),"INIT_CONFIG_RETRY_EXHAUSTED"));
        assert(f.writes==1 && f.config_writes==3);
        f=cold_fixture((uint8_t)n);f.config_recoveries=1;f.drift_on_recover=true;
        assert(!strcmp(motor_initialization_run(&io,(uint8_t)n,&settings,&result),"INIT_REQUALIFY_STATE"));
        assert(f.writes==1 && f.config_writes==1);
        f=cold_fixture((uint8_t)n);f.fail_write=true;
        assert(!strcmp(motor_initialization_run(&io,(uint8_t)n,&settings,&result),"SDO_TX"));
        assert(f.writes==1 && !f.config_writes);
    }
    puts("MOTOR_INITIALIZATION_RECOVERY 882 scenarios PASS");
}

int main(void)
{
    test_fault_disable();
    test_initialization_recovery();
    assert(motor_supply_matches(24,24U*327U));
    assert(motor_supply_matches(36,36U*327U));
    assert(motor_supply_matches(0,36U*327U));
    assert(!motor_supply_matches(24,36U*327U));
    assert(!motor_supply_matches(36,24U*327U));
    assert(!motor_supply_matches(48,48U*327U));
    assert(motor_supply_profile(24).regression_motion_qualified);
    assert(motor_supply_profile(36).regression_motion_qualified);
    assert(motor_supply_observed_band(30U*327U)==0);
    for(unsigned n=1;n<=126;++n) {
        FakeFault f=fault_fixture((uint8_t)n);
        f.s.voltage=24U*327U;
        MotorInitIo io={.context=&f,.read=fault_read,.disable=fault_disable,
                        .pause=fault_pause,.nmt=fault_nmt};
        MotorInitReport r={0};
        assert(motor_lifecycle_fault_disable_eligible(&f.s,(uint8_t)n));
        assert(!motor_lifecycle_fault_disable(&io,(uint8_t)n,&r));
        assert(motor_lifecycle_classify(&r,(uint8_t)n,true)==ENTRY_WATCHDOG);
        MotorInitReport drift=r;
        drift.voltage=36U*327U;
        assert(!motor_lifecycle_unchanged(&r,&drift));
    }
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
