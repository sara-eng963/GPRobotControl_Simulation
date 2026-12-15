/* DMODE1: attended single J1 Mode 1 SDO functional trial.
 * The AVATAR manual v1.6 pp13,15,17-18 documents position commands,
 * not safe recovery. Only healthy disabled PREOP->OP NMT Start;
 * no SYNC, RPDO, mode change, reset, save,
 * retries or automatic rearm. Independent cutoff is mandatory.
 * Raw command/feedback equality is a test hypothesis, not calibration. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "canopen_heartbeat.h"
#include "canopen_nmt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "test_console.h"
#include "drive_init.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <inttypes.h>
#include <limits.h>
#include <string.h>

#define NODE ((uint8_t)TEST_NODE)
#ifdef DMODE1_CONFIG_IMAGE
#define J2_CONFIG_ONLY (TEST_JOINT==2U)
#else
#define J2_CONFIG_ONLY 0
#endif
#define STEP_COUNTS INT32_C(131072)
#define TOLERANCE INT64_C(32)
/* J2 gets a longer bounded moving-target observation window; keep
 * the original position tolerance, all guards and session deadline. */
#define MOVE_SETTLE_TIMEOUT_MS ((TEST_JOINT==2U)?20000U:12000U)
/* J3 first campaign settled, then failed the next absolute entry.
 * Require a longer uninterrupted run of the existing strict settled
 * predicate for actual moves. No relaxation of velocity or position. */
#define MOVE_SETTLE_SAMPLES ((TEST_JOINT==3U)?8U:3U)
#define OVERSHOOT INT64_C(4096)
#define TRAVEL_COUNTS INT64_C(135168)
#define PROFILE_RPM 100U
#define PROFILE_ACCEL 1000U
#define CURRENT_CANDIDATE 3503U
#define ABS_ROUNDS 2U
#define EXPECTED_MOVES (4U*ABS_ROUNDS+2U)
static const char *why="NONE";
static int64_t deadline, hb_last, hb_period=1500000LL, hb_due;
static uint8_t boot_nmt;
static bool boot_discovery=true, boot_start_pending, boot_audit_only;
static unsigned j2_config_phase,j2_disable_attempts,j2_consumer_attempts;
static bool boot_fault_disable,boot_clean_restart,boot_recover_pending,clean_restart_verified;
static unsigned fault_disable_attempts;
static bool hb_enabled, consumer_required, armed, cleanup;
static bool arm_window, sdo_ambiguous, final_disable_started, reference_valid;
static uint32_t tx, hb_tx, moves;
static int32_t reference;
static int64_t clock_us(void){return esp_timer_get_time();}
static bool fail(const char *s){
    if(!strcmp(why,"NONE")){
        why=s;
        printf("MODE1_ABORT,reason=%s,armed=%u; %s\n",why,(unsigned)armed,
               (armed||arm_window)?"USE INDEPENDENT CUTOFF NOW":"Maintain independent inhibition");
        fflush(stdout);
    }
    hb_enabled=false;
    return false;
}
/* Only J3's attended Mode1 candidate may account for the transport's
 * positively classified pure arbitration losses on SDO uploads.
 * No general bus-error suppression: matched retry and transport health
 * are still required, and raw errors remain in the terminal log. */
static bool mode1_events_ok(const D2dBusInfo *b){
    if(TEST_JOINT==3U)
        return d2d_transport_ok()&&b->errors==d2d_arbitration_recovered();
    return !b->errors&&d2d_no_error_events();
}
static bool clean(void){
    D2dBusInfo b={0};
    return (clock_us()<deadline && d2d_transport_ok() &&
            d2d_info(&b) && b.state==0 && !b.tec && !b.rec && !b.drops && mode1_events_ok(&b))
        || fail("BUS_OR_DEADLINE");
}
static bool fresh(void){
    return (hb_last && clock_us()-hb_last<=hb_period)||fail("HEARTBEAT_STALE");
}
static bool observe(const D2dRx *r){
    const CanFrame *f=&r->frame;
    if(f->id==(0x700U+NODE)){
        if(f->dlc!=1U)return fail("HEARTBEAT_LENGTH");
        if(!hb_last&&boot_discovery&&!tx){
            boot_nmt=f->data[0];
            printf("MODE1_STARTUP_NMT,observed=%02X\n",(unsigned)boot_nmt);
            if(!drive_init_observable_nmt(boot_nmt))return fail("BOOT_NMT_UNKNOWN");
        }
        if(boot_clean_restart&&boot_recover_pending&&boot_discovery&&!armed&&
           boot_nmt==4U&&(f->data[0]==5U||f->data[0]==0x7FU)){
            boot_nmt=f->data[0];boot_recover_pending=false;
        }
        if(boot_start_pending&&!armed&&boot_nmt==0x7FU&&f->data[0]==5U){
            boot_nmt=5U;boot_start_pending=false;
        }
        if(f->data[0]!=boot_nmt){
            printf("MODE1_HEARTBEAT_DETAIL,received=%02X,expected=%02X,armed=%u\n",
                (unsigned)f->data[0],(unsigned)boot_nmt,(unsigned)armed);
            return fail("HEARTBEAT_STATE_CHANGED");
        }
        hb_last=r->us;return true;
    }
    if((f->id==(0x180U+NODE)||f->id==(0x280U+NODE)||f->id==(0x480U+NODE))&&f->dlc==6U)return true;
    if(f->id==(0x380U+NODE)&&f->dlc==8U)return true;
    return fail("UNEXPECTED_OR_ORPHAN_RX");
}
static bool drain(void){
    D2dRx r;
    for(unsigned i=0;i<128U;i++){
        if(!d2d_pop(&r))return clean();
        if(!observe(&r))return false;
    }
    return fail("RX_BACKLOG");
}
static bool tx_frame(const CanFrame *f,int64_t *done){
    if((!cleanup&&strcmp(why,"NONE"))||!clean()||!fresh())return false;
    if(boot_fault_disable){
        const uint8_t zero[]={0x2B,0x40,0x60,0,0,0,0,0};
        if(f->id!=0x600U+NODE||f->dlc!=8U)return fail("FAULT_DISABLE_TX_GUARD");
        if(f->data[0]!=0x40U){
            if(fault_disable_attempts||memcmp(f->data,zero,8))
                return fail("FAULT_DISABLE_TX_GUARD");
            ++fault_disable_attempts;
        }
    }
    if(boot_clean_restart&&boot_discovery){
        const bool upload=f->id==0x600U+NODE&&f->dlc==8U&&f->data[0]==0x40U;
        const bool heartbeat=f->id==0x77FU&&f->dlc==1U&&f->data[0]==5U&&
            hb_enabled&&consumer_required;
        if(!upload&&!heartbeat)return fail("CLEAN_RESTART_TX_GUARD");
    }
    if(J2_CONFIG_ONLY){
        if(f->id!=0x600U+NODE||f->dlc!=8U)return fail("J2_CONFIG_TX_GUARD");
        const bool upload=f->data[0]==0x40U;
        if(!upload){
            const uint8_t zero_cw[]={0x2B,0x40,0x60,0,0,0,0,0};
            const uint8_t consumer[]={0x23,0x16,0x10,1,0xE8,0x03,0x7F,0};
            if(!boot_audit_only&&j2_config_phase==1U&&!j2_disable_attempts&&
               !memcmp(f->data,zero_cw,8))++j2_disable_attempts;
            else if(!boot_audit_only&&j2_config_phase==2U&&!j2_consumer_attempts&&
                    !memcmp(f->data,consumer,8))++j2_consumer_attempts;
            else return fail("J2_CONFIG_TX_GUARD");
        }
    }
    ++tx;
    const int64_t tx_deadline=clock_us()+50000LL;
    const uint16_t idx=(uint16_t)f->data[1]|((uint16_t)f->data[2]<<8);
    const bool feedback_upload=TEST_JOINT==3U&&armed&&!cleanup&&!boot_discovery&&
        f->id==0x600U+NODE&&f->dlc==8U&&f->data[0]==0x40U&&f->data[3]==0U&&
        (idx==0x6064U||idx==0x6041U||idx==0x606CU||idx==0x260EU)&&
        !f->data[4]&&!f->data[5]&&!f->data[6]&&!f->data[7];
    const bool sent=feedback_upload?d2d_send_read_retry(f,tx_deadline,done):
        d2d_send(f,tx_deadline,done);
    return (sent&&clean())||fail("TX");
}
static bool service(void){
    if(!hb_enabled||!consumer_required||clock_us()<hb_due)return true;
    CanFrame f={0};int64_t done=0;
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
       !tx_frame(&f,&done))return fail("CONTROLLER_HEARTBEAT");
    ++hb_tx;hb_due=done+100000LL;return true;
}
static bool exchange(CanFrame *f,uint16_t idx,uint8_t sub,uint8_t width,bool write,uint32_t *out){
    if(!drain()||!fresh()||!service())return false;
    sdo_ambiguous=true;
    int64_t done=0;if(!tx_frame(f,&done))return false;
    const int64_t end=clock_us()+50000LL;
    while(clock_us()<end){
        D2dRx r;CanopenSdoResponse v={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id!=(0x580U+NODE)){if(!observe(&r))return false;continue;}
        if(r.us<=done||!canopen_sdo_parse_response(NODE,&r.frame,&v)||
           v.index!=idx||v.subindex!=sub)return fail("SDO_CORRELATION");
        if(write ? v.type!=CANOPEN_SDO_RESPONSE_WRITE_OK :
           (v.type!=CANOPEN_SDO_RESPONSE_READ||v.data_size!=width))
            return fail("SDO_REPLY");
        sdo_ambiguous=false;
        if(!write)*out=v.value;
        return drain()&&fresh()&&service();
    }
    printf("MODE1_TIMEOUT,index=%04X,sub=%u\n",(unsigned)idx,(unsigned)sub);
    return fail("SDO_TIMEOUT");
}
static bool rd(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *out){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&exchange(&f,idx,sub,width,false,out);
}
static bool eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;
    if(!rd(idx,sub,width,&v))return false;
    if(v!=expected){
        printf("MODE1_MISMATCH,index=%04X,expected=%08" PRIX32 ",actual=%08" PRIX32 "\n",(unsigned)idx,expected,v);
        return fail("READBACK");
    }
    return true;
}
static bool wr(uint16_t idx,uint8_t width,uint32_t v){
    if(boot_discovery)return fail("BOOT_WRITE_GUARD");
    CanFrame f={0};
    /* Small explicit write allowlist, no generic console downloads. On
     * a fault, only one explicit zero-controlword attempt is available. */
    const bool allowed=(idx==0x6040U&&width==2U&&
        (v==0U||(!cleanup&&(v==15U||v==47U||v==79U||v==95U))))||
        (!cleanup&&((idx==0x261DU&&width==2U&&v==CURRENT_CANDIDATE)||
        (idx==0x6081U&&width==4U&&v==PROFILE_RPM)||
        (idx==0x6083U&&width==4U&&v==PROFILE_ACCEL)||
        (idx==0x607AU&&width==4U&&reference_valid)));
    if(!allowed)return fail("WRITE_GUARD");
    if(idx==0x6040U&&armed&&v==0U){
        if(final_disable_started)return fail("DISABLE_ALREADY_ATTEMPTED");
        final_disable_started=true;
    }
    bool built=width==2U?canopen_sdo_build_write_u16(NODE,idx,0,(uint16_t)v,&f):
        width==4U?canopen_sdo_build_write_u32(NODE,idx,0,v,&f):false;
    return built&&exchange(&f,idx,0,width,true,NULL);
}
static int32_t signed_pos(uint32_t raw){int32_t p;memcpy(&p,&raw,sizeof p);return p;}
static int64_t dist(int32_t a,int32_t b){int64_t d=(int64_t)a-b;return d<0?-d:d;}
typedef struct{int32_t pos;uint32_t sw,vel,alarm;} Sample;
static bool sample(Sample *s){
    uint32_t raw;
    if(!rd(0x6064,0,4,&raw)||!rd(0x6041,0,2,&s->sw)||
       !rd(0x606C,0,2,&s->vel)||!rd(0x260E,0,2,&s->alarm))return false;
    s->pos=signed_pos(raw);
    if(s->alarm)return fail("DRIVE_ALARM");
    return true;
}
static bool idle(uint32_t v){return v==0U||v==1U||v==0xFFFFU;}
static bool disabled(uint32_t sw){return sw==0x0414U||sw==0x0434U;}
static bool enabled(uint32_t sw){return sw==0x0037U||sw==0x0437U;}
static bool serial_stop(void){
    if(!armed||cleanup)return true;
    int c=getchar();
    if(c==EOF){clearerr(stdin);return true;}
    return c!='0'||fail("OPERATOR_STOP");
}
static bool pause_until(int64_t t){
    while(clock_us()<t){
        if(!serial_stop()||!drain()||!fresh()||!service())return false;
        int64_t wake=t;
        if(hb_enabled&&consumer_required&&hb_due<wake)wake=hb_due;
        if(clock_us()<wake)(void)d2d_wait(wake);
    }
    return true;
}
static bool settle(int32_t start,int32_t target,bool drive_enabled,uint32_t timeout_ms,bool print){
    int64_t end=clock_us()+(int64_t)timeout_ms*1000;
    int64_t lo=start<target?start:target,hi=start>target?start:target;
    /* For an unchanged target, require stationary raw feedback rather
     * than the wider moving interval. */
    const int64_t margin=start==target?TOLERANCE:OVERSHOOT;
    const unsigned required=(drive_enabled&&start!=target)?MOVE_SETTLE_SAMPLES:3U;
    unsigned consecutive=0;int64_t peak=0,next_print=0;
    while(clock_us()<end){
        Sample s={0};
        if(!serial_stop()||!sample(&s))return false;
        int64_t error=dist(s.pos,target);
        if(error>peak)peak=error;
        if(dist(s.pos,reference)>TRAVEL_COUNTS ||
           (int64_t)s.pos<lo-margin||(int64_t)s.pos>hi+margin||
           !(drive_enabled?enabled(s.sw):disabled(s.sw)))return fail("POSITION_OR_STATUS");
        if(print&&clock_us()>=next_print){
            printf("MODE1_SAMPLE,t_us=%" PRId64 ",target=%" PRId32 ",actual=%" PRId32 ",sw=%04" PRIX32 ",vel=%04" PRIX32 "\n",
                       clock_us(),target,s.pos,s.sw,s.vel);
            next_print=clock_us()+200000LL;
        }
        if(error<=TOLERANCE&&idle(s.vel)&&(!drive_enabled||start==target||(s.sw&0x0400U))){
            if(++consecutive>=required){
                printf("MODE1_SETTLED,target=%" PRId32 ",actual=%" PRId32 ",peak_error=%" PRId64 ",consecutive=%u\n",target,s.pos,peak,consecutive);
                return true;
            }
        }else consecutive=0;
        if(!pause_until(clock_us()+20000LL))return false;
    }
    return fail("SETTLE_TIMEOUT");
}
/* Normal start of a healthy, already disabled PRE-OP drive only.
 * No NMT reset and no recovery from HB04. The caller has verified the
 * mode-specific neutral target/configuration under physical isolation. */
static bool boot_start_operational(void){
    if(boot_nmt==5U)return true;
    if(boot_discovery||armed||boot_nmt!=0x7FU||boot_start_pending||
       !eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x260E,0,2,0U)||!eq(0x60FF,0,4,0U)||
       !eq(0x607A,0,4,(uint32_t)reference)||!drain()||!fresh())
        return fail("BOOT_START_GUARD");
    hb_enabled=true;hb_due=clock_us();
    if(!service())return false;
    CanFrame f={0};int64_t done=0;
    if(!canopen_nmt_build(CANOPEN_NMT_START,NODE,&f))return fail("BOOT_NMT_BUILD");
    boot_start_pending=true;
    if(!tx_frame(&f,&done))return false;
    const int64_t end=clock_us()+2500000LL;
    while(boot_start_pending&&clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=clock_us()+10000LL;if(wake>end)wake=end;
        if(boot_start_pending)(void)d2d_wait(wake);
    }
    if(boot_start_pending||boot_nmt!=5U||!drain()||!fresh()||
       !eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x260E,0,2,0U)||!eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x6060,0,1,1U)||!eq(0x261C,0,2,0U)||
       !eq(0x60FF,0,4,0U)||!settle(reference,reference,false,1000U,false))
        return fail("BOOT_START_READBACK");
    printf("MODE1_BOOT_START,verified_operational_disabled=1\n");
    return true;
}
/* Configuration-only J2 admission. No heartbeat restoration, NMT,
 * target write, logical enable, RPDO, SYNC, or persistent save. */
static bool j2_consumer_config(const DriveInitSnapshot *s,const DriveInitProfile *p){
    if(!J2_CONFIG_ONLY||boot_audit_only||armed||boot_nmt!=5U||
       !drive_init_profile_ok(p,s,NODE)||!drive_init_idle(s)||
       s->alarm||s->mode!=1U||s->sync||s->velocity_target||
       p->producer!=1000U||(p->consumer!=0x007F07D0U&&p->consumer!=0x007F03E8U)||
       !((s->cw==2U&&s->sw==0x0414U&&s->cache==0U)||
         (s->cw==0U&&disabled(s->sw)&&s->pwm==0U)))
        return fail("J2_CONFIG_ENTRY");
    const int32_t anchor=signed_pos(s->position);
    CanFrame f={0};
    if(s->cw!=0U){
        j2_config_phase=1U;
        if(!canopen_sdo_build_write_u16(NODE,0x6040,0,0,&f)||
           !exchange(&f,0x6040,0,2,true,NULL))return fail("J2_DISABLE");
        j2_config_phase=0U;
    }
    if(!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U))return false;
    DriveInitSnapshot disabled_s={0};DriveInitProfile before={0};
    for(unsigned i=0;i<3U;++i){
        if(!drive_init_read_entry(rd,&disabled_s,&before)||
           drive_init_classify(boot_nmt,&disabled_s,&before,NODE)!=DRIVE_INIT_DISABLED||
           disabled_s.mode!=1U||disabled_s.sync!=0U||disabled_s.cache!=s->cache||
           before.producer!=p->producer||before.consumer!=p->consumer||
           before.current_limit!=p->current_limit||
           dist(signed_pos(disabled_s.position),anchor)>TOLERANCE||
           !pause_until(clock_us()+20000LL))return fail("J2_DISABLED_CHECK");
    }
    if(before.consumer!=0x007F03E8U){
        j2_config_phase=2U;
        if(!canopen_sdo_build_write_u32(NODE,0x1016,1,0x007F03E8U,&f)||
           !exchange(&f,0x1016,1,4,true,NULL))return fail("J2_CONSUMER_WRITE");
        j2_config_phase=0U;
    }
    DriveInitSnapshot final={0};DriveInitProfile after={0};
    if(!eq(0x1016,1,4,0x007F03E8U)||
       !drive_init_read_entry(rd,&final,&after)||
       drive_init_classify(boot_nmt,&final,&after,NODE)!=DRIVE_INIT_DISABLED||
       final.mode!=1U||final.sync!=0U||final.cache!=s->cache||
       after.producer!=p->producer||after.consumer!=0x007F03E8U||
       after.current_limit!=p->current_limit||
       dist(signed_pos(final.position),anchor)>TOLERANCE)
        return fail("J2_CONSUMER_READBACK");
    printf("J2_CONSUMER_CONFIG,old=%08" PRIX32 ",new=%08" PRIX32 ",cw=0000,pwm=0000,enable=0\n",p->consumer,after.consumer);
    return true;
}
/* Reuse D07-X's alarm-state zero-controlword operation; never follow
 * an interrupted move with heartbeat restoration or a new target. */
static bool fault_disable_only(const DriveInitSnapshot *initial,const DriveInitProfile *profile){
    if(J2_CONFIG_ONLY||TEST_JOINT!=2U||armed||
       !drive_init_sdo_fault_disable_signature(boot_nmt,initial,profile,NODE))
        return fail("FAULT_DISABLE_SIGNATURE");
    const int32_t anchor=signed_pos(initial->position);
    DriveInitSnapshot s={0};DriveInitProfile p={0};
    for(unsigned i=0;i<2U;++i){
        if(!pause_until(clock_us()+20000LL)||!drive_init_read_entry(rd,&s,&p)||
           !drive_init_sdo_fault_disable_signature(boot_nmt,&s,&p,NODE)||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE)return fail("FAULT_DISABLE_UNSTABLE");
    }
    CanFrame f={0};
    if(!canopen_sdo_build_write_u16(NODE,0x6040U,0U,0U,&f)||
       !exchange(&f,0x6040U,0U,2U,true,NULL))return fail("FAULT_DISABLE_WRITE");
    for(unsigned i=0;i<3U;++i){
        if(!pause_until(clock_us()+20000LL)||!drive_init_read_entry(rd,&s,&p)||
           boot_nmt!=4U||s.cw||!disabled(s.sw)||s.pwm||s.alarm!=0x0020U||
           !drive_init_idle(&s)||!drive_init_profile_ok(&p,&s,NODE)||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE)return fail("FAULT_DISABLE_READBACK");
    }
    printf("MODE1_FAULT_DISABLE,verified_registers=1,cw=0000,pwm=0000,alarm=0020,cache=%08" PRIX32 ",pending_clearance=NOT_INFERRED\n",s.cache);
    return true;
}
/* D07-Y / DMODE3 clean-shutdown restart contract. Only mode1 here.
 * The operator must establish clean completed SDO history independently;
 * an alarm-state CW0 write after interrupted motion is NOT that history. */
static bool clean_restart(DriveInitSnapshot *initial,DriveInitProfile *profile){
    if(!boot_clean_restart||armed||initial->mode!=1U||
       !drive_init_sdo_watchdog_signature(boot_nmt,initial,profile,NODE))
        return fail("CLEAN_RESTART_SIGNATURE");
    const int32_t anchor=signed_pos(initial->position);
    DriveInitSnapshot s={0};DriveInitProfile p={0};
    for(unsigned i=0;i<2U;++i){
        if(!pause_until(clock_us()+20000LL)||!drive_init_read_entry(rd,&s,&p)||
           !drive_init_sdo_watchdog_signature(boot_nmt,&s,&p,NODE)||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE)return fail("CLEAN_RESTART_UNSTABLE");
    }
    consumer_required=true;boot_recover_pending=true;hb_enabled=true;hb_due=clock_us();
    if(!service())return false;
    const int64_t end=clock_us()+2500000LL;
    while(boot_recover_pending&&clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=clock_us()+10000LL;if(wake>end)wake=end;
        if(boot_recover_pending)(void)d2d_wait(wake);
    }
    if(boot_recover_pending||!(boot_nmt==5U||boot_nmt==0x7FU))
        return fail("CLEAN_RESTART_TRANSITION");
    for(unsigned i=0;i<3U;++i){
        if(!drive_init_read_entry(rd,&s,&p)||
           drive_init_classify(boot_nmt,&s,&p,NODE)!=DRIVE_INIT_DISABLED||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE||
           !pause_until(clock_us()+20000LL))return fail("CLEAN_RESTART_READBACK");
    }
    *initial=s;*profile=p;clean_restart_verified=true;
    printf("MODE1_CLEAN_RESTART,communication=1,nmt=%02X,cache=%08" PRIX32 ",pending_clearance=NOT_INFERRED\n",(unsigned)boot_nmt,s.cache);
    return true;
}
static bool entry(void){
    Sample s={0};
    const int64_t end=clock_us()+3500000LL;
    while(!hb_last&&clock_us()<end){
        D2dRx r;
        if(d2d_pop(&r)){if(!observe(&r))return false;}
        else (void)d2d_wait(end);
    }
    DriveInitSnapshot init={0};
    DriveInitProfile profile={0};
    if(!fresh()||!drive_init_read_entry(rd,&init,&profile))return fail("BOOT_DISCOVERY");
    hb_period=profile.producer==100U?300000LL:1500000LL;
    s.pos=signed_pos(init.position);s.sw=init.sw;s.vel=init.velocity;s.alarm=init.alarm;
    const uint32_t cw=init.cw,cache=init.cache,mode=init.mode,sync=init.sync;
    const uint32_t producer=profile.producer,consumer=profile.consumer;
    printf("MODE1_BOOT_SNAPSHOT,nmt=%02X,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",pwm=%04" PRIX32 ",sync=%" PRIu32 ",cache=%08" PRIX32 ",velocity_target=%" PRIu32 ",actual=%" PRId32 ",velocity_raw=%04" PRIX32 ",producer=%" PRIu32 ",consumer=%08" PRIX32 ",limit=%" PRIu32 ",current=%" PRIu32 ",voltage=%" PRIu32 "\n",
        (unsigned)boot_nmt,mode,cw,s.sw,s.alarm,init.pwm,sync,cache,init.velocity_target,s.pos,s.vel,producer,consumer,profile.current_limit,init.current,profile.voltage);
    const uint32_t current=profile.current_limit;
    if(boot_audit_only)return true;
    if(J2_CONFIG_ONLY)return j2_consumer_config(&init,&profile);
    if(boot_fault_disable)return fault_disable_only(&init,&profile);
    if(boot_clean_restart){
        if(!clean_restart(&init,&profile))return false;
        s.pos=signed_pos(init.position);s.sw=init.sw;s.vel=init.velocity;s.alarm=init.alarm;
    }
    if(boot_nmt==4U)return fail("BOOT_WATCHDOG_LOCKOUT");
    const DriveInitClass entry_class=drive_init_classify(boot_nmt,&init,&profile,NODE);
    printf("MODE1_INIT_CLASS,%s\n",drive_init_class_name(entry_class));
    /* Mode1 does not change mode or SYNC. Retain the original
     * mode-specific neutral-cache and configuration preconditions. */
    if(entry_class==DRIVE_INIT_BLOCKED||mode!=1U||sync!=0U||
       (!clean_restart_verified&&cache!=0U&&dist(signed_pos(cache),s.pos)>4))
        return fail("COLD_ENTRY_PROFILE");
    boot_discovery=false;
    consumer_required=consumer!=0U;
    hb_period=producer==100U?300000LL:1500000LL;
    printf("MODE1_ENTRY,cw=%04" PRIX32 ",sw=%04" PRIX32 ",cache=%08" PRIX32 ",actual=%" PRId32 ",current=%" PRIu32 ",consumer=%08" PRIX32 "\n",
           cw,s.sw,cache,s.pos,current,consumer);
    /* Physically inhibited preparation; no enable or controller HB. */
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||
       !sample(&s)||!disabled(s.sw)||!idle(s.vel)||!eq(0x2613,0,2,0U))
        return fail("DISABLE_CHECK");
    printf("MODE1_DISABLE_CHECK,VERIFIED_REGISTER,pwm=0000\n");
    if(current==7003U&&(!wr(0x261D,2,CURRENT_CANDIDATE)||
       !eq(0x261D,0,2,CURRENT_CANDIDATE)||!eq(0x6040,0,2,0U)))return false;
    if(!wr(0x6081,4,PROFILE_RPM)||!eq(0x6081,0,4,PROFILE_RPM)||
       !eq(0x6040,0,2,0U)||!wr(0x6083,4,PROFILE_ACCEL)||
       !eq(0x6083,0,4,PROFILE_ACCEL)||!eq(0x6040,0,2,0U))return false;
    if(!sample(&s)||!disabled(s.sw)||!idle(s.vel)||
       (int64_t)s.pos<INT32_MIN+TRAVEL_COUNTS||(int64_t)s.pos>INT32_MAX-TRAVEL_COUNTS)
        return fail("REFERENCE");
    reference=s.pos;reference_valid=true;
    if(!settle(reference,reference,false,1000U,false)||
       !wr(0x607A,4,(uint32_t)reference)||
       !eq(0x607A,0,4,(uint32_t)reference)||!eq(0x6040,0,2,0U)||
       !eq(0x2613,0,2,0U)||!settle(reference,reference,false,1000U,false))
        return fail("NEUTRAL_STAGE");
    return boot_start_operational();
}
static bool arm_confirm(void){
    if(boot_fault_disable||(boot_clean_restart&&!clean_restart_verified))return fail("RECOVERY_NO_ARM");
    arm_window=true;
    printf("MODE1_TOLERANCE,moving=%" PRId64 ",stationary=%" PRId64 ",move_timeout_ms=%u,move_settle_samples=%u\n",TOLERANCE,TOLERANCE,MOVE_SETTLE_TIMEOUT_MS,MOVE_SETTLE_SAMPLES);
    printf("MODE1_PREPARED,reference=%" PRId32 ",step=%" PRId32 ",rpm=%u,accel=%u\n",
           reference,(int32_t)STEP_COUNTS,PROFILE_RPM,PROFILE_ACCEL);
    printf("Only if unloaded secured fixture, full shaft/cable clearance, verified independent cutoff, qualified entry and independently qualified pending-target clearance after any preceding fault: release independent torque inhibition and enter r within 30 s. 0 stops/cancels. No person near moving parts.\n");
    fflush(stdout);
    const int64_t end=clock_us()+30000000LL;
    unsigned count=0;int first=0;
    while(clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            if(count!=1U||first!='r')return fail("ARM_CANCELLED");
            armed=true;
            return true;
        }
        if(c=='0')return fail("ARM_CANCELLED");
        if(!count)first=c;
        if(count<2U)++count;
    }
    return fail("ARM_TIMEOUT");
}
static bool prepare_active(void){
    if(boot_nmt!=5U||boot_start_pending)return fail("BOOT_NOT_OPERATIONAL");
    if(!eq(0x6040,0,2,0U)||!eq(0x6060,0,1,1U)||
       !eq(0x261C,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x6081,0,4,PROFILE_RPM)||!eq(0x6083,0,4,PROFILE_ACCEL)||
       !eq(0x261D,0,2,CURRENT_CANDIDATE)||
       !settle(reference,reference,false,1000U,false))return false;
    /* Only start 127 heartbeat after a fresh healthy disabled observation;
     * never restore an alarmed session. */
    hb_enabled=true;hb_due=clock_us();
    return service()&&wr(0x6040,2,15U)&&eq(0x6040,0,2,15U)&&
        settle(reference,reference,true,1500U,false)&&
        wr(0x6040,2,47U)&&eq(0x6040,0,2,47U)&&
        settle(reference,reference,true,1000U,false);
}
static bool absolute_move(int32_t target){
    Sample s={0};
    if(!serial_stop()||!sample(&s))return false;
    const bool status_ok=enabled(s.sw),velocity_ok=idle(s.vel);
    const bool target_ok=dist(target,reference)<=STEP_COUNTS;
    const bool position_ok=dist(s.pos,reference)<=TRAVEL_COUNTS;
    if(!status_ok||!velocity_ok||!target_ok||!position_ok){
        printf("MODE1_ABS_ENTRY_DETAIL,actual=%" PRId32 ",target=%" PRId32 ",reference=%" PRId32 ",sw=%04" PRIX32 ",vel=%04" PRIX32 ",status_ok=%u,velocity_ok=%u,target_ok=%u,position_ok=%u\n",
            s.pos,target,reference,s.sw,s.vel,(unsigned)status_ok,(unsigned)velocity_ok,(unsigned)target_ok,(unsigned)position_ok);
        return fail("ABS_ENTRY");
    }
    if(!eq(0x6040,0,2,47U)||!eq(0x6060,0,1,1U))return false;
    printf("MODE1_MOVE,kind=ABS,start=%" PRId32 ",target=%" PRId32 "\n",s.pos,target);
    fflush(stdout);
    if(!wr(0x607A,4,(uint32_t)target)||!eq(0x607A,0,4,(uint32_t)target)||
       !settle(s.pos,target,true,MOVE_SETTLE_TIMEOUT_MS,true))return false;
    ++moves;return true;
}
static bool relative_move(int32_t delta,bool first){
    Sample s={0};
    if(!serial_stop()||!sample(&s))return false;
    if(!enabled(s.sw)||!idle(s.vel)||dist(s.pos,reference)>TRAVEL_COUNTS){
        printf("MODE1_REL_ENTRY_DETAIL,actual=%" PRId32 ",reference=%" PRId32 ",sw=%04" PRIX32 ",vel=%04" PRIX32 "\n",s.pos,reference,s.sw,s.vel);
        return fail("REL_ENTRY");
    }
    const int64_t target=(int64_t)s.pos+delta;
    if(target<INT32_MIN||target>INT32_MAX||
       dist((int32_t)target,reference)>STEP_COUNTS+TOLERANCE)return fail("REL_TARGET");
    /* Clear immediate absolute semantics before staging a delta.
     * The manual's 004F/005F relative path is a candidate to test,
     * not inferred CiA402 behavior. Stop if staging changes position. */
    if(first&&(!wr(0x6040,2,15U)||!eq(0x6040,0,2,15U)||
       !settle(s.pos,s.pos,true,1000U,false)))return false;
    if(!first&&!eq(0x6040,0,2,79U))return false;
    if(!wr(0x607A,4,(uint32_t)delta)||!eq(0x607A,0,4,(uint32_t)delta)||
       !settle(s.pos,s.pos,true,1000U,false))return false;
    if(first&&(!wr(0x6040,2,79U)||!eq(0x6040,0,2,79U)||
       !settle(s.pos,s.pos,true,1000U,false)))return false;
    printf("MODE1_MOVE,kind=REL,start=%" PRId32 ",delta=%" PRId32 ",target=%" PRId64 "\n",s.pos,delta,target);
    fflush(stdout);
    if(!wr(0x6040,2,95U)||!settle(s.pos,(int32_t)target,true,MOVE_SETTLE_TIMEOUT_MS,true)||
       !eq(0x6040,0,2,79U))return false;
    ++moves;return true;
}
/* Repetition extends test duration without extending the original
 * target envelope, per-move timeout or overall session deadline. */
static bool extended_campaign(void){
    for(unsigned round=0;round<ABS_ROUNDS;++round){
        printf("MODE1_ROUND,%u,expected=%u\n",round+1U,ABS_ROUNDS);
        if(!absolute_move(reference+STEP_COUNTS)||!absolute_move(reference)||
           !absolute_move(reference-STEP_COUNTS)||!absolute_move(reference))return false;
    }
    return relative_move(STEP_COUNTS,true)&&relative_move(-STEP_COUNTS,false)&&
        (moves==EXPECTED_MOVES||fail("MOVE_COUNT"));
}
static bool normal_disable(void){
    Sample s={0};
    if(!sample(&s)||!enabled(s.sw)||!idle(s.vel)||dist(s.pos,reference)>TOLERANCE*2)
        return fail("FINAL_POSITION");
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||
       !settle(s.pos,s.pos,false,1500U,false)||!eq(0x2613,0,2,0U))return false;
    armed=false;arm_window=false;hb_enabled=false;
    return true;
}
static int mode1_choice(void){
    unsigned count=0;int first=0;
    fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            return count==1U&&(first=='a'||first=='r'||(!J2_CONFIG_ONLY&&(first=='b'||first=='c')))?first:0;
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DMODE1_READY,joint=%u,node=%u\n",(unsigned)TEST_JOINT,(unsigned)TEST_NODE);
    if(TEST_JOINT!=1U&&TEST_JOINT!=2U&&!(TEST_JOINT==3U&&TEST_NODE==3U)){printf("DMODE1_END,BLOCKED,reason=JOINT_PROFILE\n");return;}
#ifdef DMODE1_CONFIG_IMAGE
    if(!J2_CONFIG_ONLY){printf("DMODE1_END,BLOCKED,reason=CONFIG_JOINT\n");return;}
#endif
    if(TEST_JOINT==3U)
        printf("J3 Mode1 candidate: J1 raw-count campaign, not calibrated travel. Independently verify J3 physical travel/stopping envelope for the full profile, known clean command history, secured fixture and independent fault containment before arming. No production release. Feedback uploads only: one classified arbitration retry; all writes and heartbeat remain single-shot.\n");
    if(TEST_JOINT==2U&&!J2_CONFIG_ONLY)
        printf("J2 Mode1 candidate: same raw-count campaign as J1, not calibrated travel. Local authorization requires independently verified physical travel/stopping envelope for the full raw profile, known clean command history, and reviewed independent fault containment for prior moving CAN/driver faults. No production release.\n");
    if(J2_CONFIG_ONLY)printf("J2 configuration-only: a audits; r verifies known clean entry and independently maintained physical torque isolation, disables with CW0 if required, sets 1016:01 to node127/1000ms, verifies readback. No motion, HB restoration or persistent save.\n");
    else printf("Mode1 only. Confirm known cold or qualified healthy disabled entry and independently qualified pending-target clearance after any preceding fault, independent torque inhibition active, rated supply, secured unloaded actuator, sole controller, independent cutoff. Verify rated repeated-duty and thermal conditions. No human near moving parts. Enter r to prepare; then a separate r to arm after preparation. 0 during motion requests stop.\n");
    if(!J2_CONFIG_ONLY)printf("a = upload-only audit; r = normal isolated preparation; b = J2 interrupted absolute SDO fault: one CW0 and readback ONLY, independent continuous torque isolation required; c = clean SDO-only shutdown watchdog restart ONLY with independently established completed clean history and pending-demand clearance, then separate arm. b completion does NOT qualify c. 0 cancels.\n");
    const int choice=mode1_choice();
    if(!choice){printf("DMODE1_END,CANCELLED\n");return;}
    if(TEST_JOINT==3U&&choice!='a'&&choice!='r'){
        printf("DMODE1_END,BLOCKED,reason=J3_RECOVERY_NOT_QUALIFIED\n");return;
    }
    boot_audit_only=choice=='a';boot_fault_disable=choice=='b';boot_clean_restart=choice=='c';
    if(!d2d_bus_init()){printf("DMODE1_END,BLOCKED,reason=BUS_INIT\n");return;}
    deadline=clock_us()+120000000LL;
    const bool entry_ok=entry();
    if(boot_fault_disable){
        D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
        d2d_print_errors();d2d_print_arbitration();
        const bool ok=entry_ok&&info&&quiet&&bus.state==0&&!bus.tec&&!bus.rec&&
            !bus.errors&&!bus.drops&&d2d_no_error_events()&&!hb_tx&&!armed&&fault_disable_attempts==1U;
        printf("MODE1_FAULT_DISABLE_END,%s,attempts=%u,tx=%" PRIu32 ",hb=%" PRIu32 ",quiet=%u,reason=%s\n",
            ok?"COMPLETE_REGISTER_ONLY":"STOPPED",fault_disable_attempts,tx,hb_tx,(unsigned)quiet,why);
        printf("Maintain independent isolation. No restart or arm authorization.\n");
        return;
    }
    if(boot_audit_only){
        D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
        d2d_print_errors();d2d_print_arbitration();
        const bool ok=entry_ok&&info&&quiet&&bus.state==0&&!bus.tec&&!bus.rec&&
            !bus.errors&&!bus.drops&&d2d_no_error_events()&&!hb_tx;
        printf("MODE1_BOOT_AUDIT,%s,tx=%" PRIu32 ",hb=%" PRIu32 ",quiet=%u,reason=%s\n",
            ok?"COMPLETE_READ_ONLY":"INCOMPLETE",tx,hb_tx,(unsigned)quiet,why);
        printf("Maintain independent physical isolation. No preparation or arm authorization.\n");
        return;
    }
    if(J2_CONFIG_ONLY){
        D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
        d2d_print_errors();d2d_print_arbitration();
        const bool ok=entry_ok&&info&&quiet&&bus.state==0&&!bus.tec&&!bus.rec&&
            !bus.errors&&!bus.drops&&d2d_no_error_events()&&!hb_tx&&!armed;
        printf("J2_CONSUMER_END,%s,disable_attempts=%u,consumer_attempts=%u,tx=%" PRIu32 ",hb=%" PRIu32 ",quiet=%u,reason=%s\n",
            ok?"COMPLETE_REGISTER_ONLY":"STOPPED",j2_disable_attempts,j2_consumer_attempts,tx,hb_tx,(unsigned)quiet,why);
        printf("Maintain independent isolation. Volatile configuration only; no motion authorization.\n");
        return;
    }
    bool ok=entry_ok&&arm_confirm()&&prepare_active()&&extended_campaign()&&normal_disable();
    bool stop_attempted=false,disable_verified=ok,fault_cw0_readback=false;
    hb_enabled=false;
    if(!ok&&armed){
        if(!strcmp(why,"NONE"))(void)fail("SEQUENCE");
        /* No new heartbeat, demand, reset or retry after a fault. Only
         * one explicit CW0000 attempt on unambiguous healthy transport. */
        cleanup=true;
        if(!sdo_ambiguous&&!final_disable_started&&drain()&&fresh()&&clean()){
            stop_attempted=true;
            fault_cw0_readback=wr(0x6040,2,0U)&&eq(0x6040,0,2,0U);
        }
        cleanup=false;
    }
    D2dBusInfo bus={0};bool info=d2d_info(&bus);
    bool quiet=d2d_bus_quiet();
    d2d_print_errors();d2d_print_arbitration();
    ok=ok&&info&&quiet&&!bus.tec&&!bus.rec&&!bus.drops&&bus.state==0&&mode1_events_ok(&bus);
    printf("DMODE1_END,%s,moves=%" PRIu32 ",tx=%" PRIu32 ",hb=%" PRIu32 ",disable_verified=%u,stop_attempted=%u,fault_cw0_readback=%u,tec=%" PRIu32 ",rec=%" PRIu32 ",errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
           ok?"COMPLETE_REVIEW_REQUIRED":"STOPPED",moves,tx,hb_tx,(unsigned)disable_verified,(unsigned)stop_attempted,(unsigned)fault_cw0_readback,
           bus.tec,bus.rec,bus.errors,bus.drops,(unsigned)quiet,why);
    printf("Independently establish safe condition and record visible direction, motion and stop. No automatic rearm. No angle calibration or safety certification.\n");
    fflush(stdout);
}
