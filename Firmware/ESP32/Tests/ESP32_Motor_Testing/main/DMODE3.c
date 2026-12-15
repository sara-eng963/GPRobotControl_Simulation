/* DMODE3: candidate attended J1-only SDO velocity functional trial.
 * AVATAR manual v1.6 p18; target units inconsistent in the printed
 * example, so signed command/feedback correspondence is a hypothesis.
 * Only healthy disabled PREOP->OP NMT Start and separate isolated
 * known-clean SDO shutdown watchdog restart qualification; no RPDO, SYNC,
 * reset, save, retries or automatic rearm.
 * Physical clearance and independently verified stop reserve are
 * required; software count limits are not safety-rated protection. */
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
#define TOLERANCE INT64_C(32)
#define TRAVEL_COUNTS INT64_C(131072)
#define RUN_LIMIT INT64_C(98304)
#define SPEED_LIMIT_RAW 600
#define PROFILE_RPM 0U
#define PROFILE_ACCEL 100U
/* J3: longer observation deadlines only for zero-demand/stationary
 * settling. Nonzero segments and all acceptance limits are unchanged. */
#ifdef DSTOP_IMAGE
#define ZERO_SETTLE_US 4000000LL
#define STATIONARY_SETTLE_US 2400000LL
#define PRE_DISABLE_DWELL_REQUIRED 1
#else
#define ZERO_SETTLE_US ((TEST_JOINT==3U)?4000000LL:2000000LL)
#define STATIONARY_SETTLE_US ((TEST_JOINT==3U)?2400000LL:1200000LL)
#define PRE_DISABLE_DWELL_REQUIRED (TEST_JOINT==3U)
#endif
#define J3_PRE_DISABLE_DWELL_US 600000LL
#define CURRENT_CANDIDATE 3503U
#define BIDIRECTIONAL_ROUNDS 3U
#define EXPECTED_MOVES (2U*BIDIRECTIONAL_ROUNDS+3U)
#define EXPECTED_ZERO_STOPS (2U*BIDIRECTIONAL_ROUNDS+1U)
static const char *why="NONE";
static int64_t deadline, hb_last, hb_period=1500000LL, hb_due;
static uint8_t boot_nmt;
static bool boot_discovery=true, boot_start_pending, boot_audit_only;
static bool boot_restart_only, boot_restart_motion, boot_recover_pending;
static bool restart_heartbeat_verified, restart_prepared;
static bool hb_enabled, consumer_required, armed, cleanup;
static bool arm_window, sdo_ambiguous, final_disable_started, reference_valid;
static uint32_t tx, hb_tx, moves, zero_stops;
static int32_t reference;
static int64_t clock_us(void){return esp_timer_get_time();}
#ifdef DSTOP_IMAGE
/* Diagnostics only: RAM trace, printed after existing cleanup and bus quiet.
 * Oldest records are overwritten if capacity is exceeded; report that fact.
 * No change to the transport, fault decisions, or physical safety gates. */
#define STOP_TRACE_CAP 1024U
typedef struct {
    int64_t t0,t1;
    int32_t p,v,anchor;
    uint16_t sw;
    uint8_t phase,kind;
} StopTrace;
static StopTrace stop_trace[STOP_TRACE_CAP];
static uint32_t stop_total;
static uint8_t stop_phase;
static void stop_record(uint8_t kind,int64_t t0,int64_t t1,int32_t p,int32_t v,uint16_t sw,int32_t anchor){
    stop_trace[stop_total%STOP_TRACE_CAP]=(StopTrace){t0,t1,p,v,anchor,sw,stop_phase,kind};
    ++stop_total;
}
static void stop_mark(uint8_t phase,int32_t anchor,int32_t command){
    stop_phase=phase;
    const int64_t t=clock_us();
    stop_record(1U,t,t,anchor,command,0U,anchor);
}
static void stop_dump(void){
    const uint32_t first=stop_total>STOP_TRACE_CAP?stop_total-STOP_TRACE_CAP:0U;
    printf("DSTOP_TRACE,records=%" PRIu32 ",overwritten=%" PRIu32 "\n",stop_total-first,first);
    puts("DSTOP_SCHEMA,kind=0:feedback_1:phase_2:zero_anchor_3:zero_drift_guard_4:write_begin_5:write_transaction_ok_6:write_transaction_failed_7:stationary_guard_8:register_readback; phase=0:entry_1:disabled_2:enabled_3:moving_4:zero_demand_5:pre_disable_6:post_disable; sample_t0=position_read_complete,sample_t1=velocity_read_complete; sample_anchor_not_used");
    for(uint32_t k=first;k<stop_total;++k){
        const StopTrace *x=&stop_trace[k%STOP_TRACE_CAP];
        printf("DSTOP_TRACE_ROW,k=%" PRIu32 ",phase=%u,kind=%u,t0=%" PRId64 ",t1=%" PRId64 ",p=%" PRId32 ",v=%" PRId32 ",sw=%04X,anchor=%" PRId32 "\n",k,(unsigned)x->phase,(unsigned)x->kind,x->t0,x->t1,x->p,x->v,(unsigned)x->sw,x->anchor);
    }
}
#endif
static bool fail(const char *s){
    if(!strcmp(why,"NONE")){
        why=s;
        printf("MODE3_ABORT,reason=%s,armed=%u; %s\n",why,(unsigned)armed,
               (armed||arm_window)?"USE INDEPENDENT CUTOFF NOW":"Maintain independent inhibition");
        fflush(stdout);
    }
    hb_enabled=false;
    return false;
}
static bool clean(void){
    D2dBusInfo b={0};
    return (clock_us()<deadline && d2d_transport_ok() && d2d_no_error_events() &&
            d2d_info(&b) && b.state==0 && !b.tec && !b.rec && !b.errors && !b.drops)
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
            printf("MODE3_STARTUP_NMT,observed=%02X\n",(unsigned)boot_nmt);
            if(!drive_init_observable_nmt(boot_nmt))return fail("BOOT_NMT_UNKNOWN");
        }
        if((boot_restart_only||boot_restart_motion)&&boot_recover_pending&&boot_discovery&&!armed&&
           boot_nmt==4U&&(f->data[0]==5U||f->data[0]==0x7FU)){
            boot_nmt=f->data[0];boot_recover_pending=false;
            printf("MODE3_RESTART_NMT,observed=%02X\n",(unsigned)boot_nmt);
        }
        if(boot_start_pending&&!armed&&boot_nmt==0x7FU&&f->data[0]==5U){
            boot_nmt=5U;boot_start_pending=false;
        }
        if(f->data[0]!=boot_nmt){
            printf("MODE3_HEARTBEAT_DETAIL,received=%02X,expected=%02X,armed=%u\n",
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
    ++tx;
    return (d2d_send(f,clock_us()+50000LL,done)&&clean())||fail("TX");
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
    printf("MODE3_TIMEOUT,index=%04X,sub=%u\n",(unsigned)idx,(unsigned)sub);
    return fail("SDO_TIMEOUT");
}
static bool rd(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *out){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&exchange(&f,idx,sub,width,false,out);
}
static bool eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;
    if(!rd(idx,sub,width,&v))return false;
#ifdef DSTOP_IMAGE
    if(final_disable_started&&(idx==0x6040U||idx==0x2613U)){
        const int64_t t=clock_us();
        stop_record(8U,t,t,(int32_t)idx,(int32_t)v,0U,(int32_t)expected);
    }
#endif
    if(v!=expected){
        printf("MODE3_MISMATCH,index=%04X,expected=%08" PRIX32 ",actual=%08" PRIX32 "\n",(unsigned)idx,expected,v);
        return fail("READBACK");
    }
    return true;
}
static bool wr(uint16_t idx,uint8_t width,uint32_t v){
    if(boot_discovery)return fail("BOOT_WRITE_GUARD");
    if(boot_restart_only&&armed)return fail("RESTART_NO_ARM");
    if((boot_restart_only||boot_restart_motion)&&!armed&&
       (!restart_heartbeat_verified||restart_prepared||
       !((idx==0x6081U&&width==4U&&v==PROFILE_RPM)||
         (idx==0x6083U&&width==4U&&v==PROFILE_ACCEL)||
         (idx==0x60FFU&&width==4U&&v==0U)||
         (idx==0x6060U&&width==1U&&v==3U)||
         (idx==0x607AU&&width==4U&&reference_valid&&v==(uint32_t)reference))))
        return fail("RESTART_WRITE_GUARD");
    CanFrame f={0};
    /* Small explicit write allowlist, no generic console downloads. On
     * a fault, only one explicit zero-controlword attempt is available. */
    const bool speed_value=v==0U||v==30U||v==50U||v==(uint32_t)-30;
    const bool allowed=(idx==0x6040U&&width==2U&&
        (v==0U||(!cleanup&&armed&&v==15U)))||
        (!cleanup&&((idx==0x261DU&&width==2U&&v==CURRENT_CANDIDATE&&!armed)||
        (idx==0x6081U&&width==4U&&v==PROFILE_RPM&&!armed)||
        (idx==0x6083U&&width==4U&&v==PROFILE_ACCEL&&!armed)||
        (idx==0x6060U&&width==1U&&v==3U&&!armed)||
        (idx==0x607AU&&width==4U&&reference_valid&&!armed&&v==(uint32_t)reference)||
        (idx==0x60FFU&&width==4U&&speed_value&&(v==0U||armed))));
    if(!allowed)return fail("WRITE_GUARD");
    if(idx==0x6040U&&armed&&v==0U){
        if(final_disable_started)return fail("DISABLE_ALREADY_ATTEMPTED");
        final_disable_started=true;
    }
    bool built=width==1U?canopen_sdo_build_write_u8(NODE,idx,0,(uint8_t)v,&f):
        width==2U?canopen_sdo_build_write_u16(NODE,idx,0,(uint16_t)v,&f):
        width==4U?canopen_sdo_build_write_u32(NODE,idx,0,v,&f):false;
#ifdef DSTOP_IMAGE
    if(idx==0x60FFU||idx==0x6040U){
        const int64_t t=clock_us();
        stop_record(4U,t,t,(int32_t)idx,(int32_t)v,0U,0);
        const bool ok=built&&exchange(&f,idx,0,width,true,NULL);
        const int64_t done=clock_us();
        stop_record(ok?5U:6U,t,done,(int32_t)idx,(int32_t)v,0U,0);
        return ok;
    }
#endif
    return built&&exchange(&f,idx,0,width,true,NULL);
}
static int32_t signed_pos(uint32_t raw){int32_t p;memcpy(&p,&raw,sizeof p);return p;}
static int64_t dist(int32_t a,int32_t b){int64_t d=(int64_t)a-b;return d<0?-d:d;}
typedef struct{int32_t pos;uint32_t sw,vel,alarm;} Sample;
static bool sample(Sample *s){
    uint32_t raw;
#ifdef DSTOP_IMAGE
    if(!rd(0x6064,0,4,&raw))return false;
    const int64_t pt=clock_us();
    if(!rd(0x6041,0,2,&s->sw)||!rd(0x606C,0,2,&s->vel))return false;
    const int64_t vt=clock_us();
    s->pos=signed_pos(raw);
    const int32_t vel=(s->vel&0x8000U)?(int32_t)(s->vel&0xffffU)-65536:(int32_t)s->vel;
    stop_record(0U,pt,vt,s->pos,vel,(uint16_t)s->sw,0);
    if(!rd(0x260E,0,2,&s->alarm))return false;
#else
    if(!rd(0x6064,0,4,&raw)||!rd(0x6041,0,2,&s->sw)||
       !rd(0x606C,0,2,&s->vel)||!rd(0x260E,0,2,&s->alarm))return false;
    s->pos=signed_pos(raw);
#endif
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

static int32_t speed_signed(uint32_t raw){
    return raw&0x8000U?(int32_t)(raw&0xFFFFU)-65536:(int32_t)(raw&0xFFFFU);
}
static bool electrical(void){
    uint32_t current=0,voltage=0;
    if(!rd(0x6078,0,2,&current)||!rd(0x6079,0,2,&voltage))return false;
    if(current<=3503U&&voltage*10U>=324U*327U&&voltage*10U<=396U*327U)
        return true;
    printf("MODE3_ELECTRICAL_DETAIL,current_raw=%" PRIu32 ",voltage_raw=%" PRIu32 "\n",current,voltage);
    return fail("ELECTRICAL_GUARD");
}
static bool stationary(int32_t anchor,bool active){
#ifdef DSTOP_IMAGE
    stop_mark(active?2U:(final_disable_started?6U:1U),anchor,0);
#endif
    const int64_t until=clock_us()+STATIONARY_SETTLE_US;
    unsigned consecutive=0,transients=0;
    while(clock_us()<until){
        Sample s={0};
        if(!serial_stop()||!sample(&s)||!electrical())return false;
        const int64_t displacement=dist(s.pos,anchor);
        const int32_t velocity=speed_signed(s.vel);
#ifdef DSTOP_IMAGE
        if(!(active?enabled(s.sw):disabled(s.sw))||displacement>TOLERANCE||
           (!idle(s.vel)&&(active||velocity< -3||velocity>3))){
            const int64_t t=clock_us();
            stop_record(7U,t,t,s.pos,velocity,(uint16_t)s.sw,anchor);
        }
#endif
        if(!(active?enabled(s.sw):disabled(s.sw))||
           displacement>TOLERANCE){
            printf("MODE3_STATIONARY_DETAIL,active=%u,sw=%04" PRIX32 ",velocity_raw=%" PRId32 ",anchor=%" PRId32 ",actual=%" PRId32 ",delta=%" PRId64 "\n",
                (unsigned)active,s.sw,velocity,anchor,s.pos,displacement);
            return fail(!(active?enabled(s.sw):disabled(s.sw))?
                "STATIONARY_STATUS":"STATIONARY_POSITION");
        }
        /* Keep the original final idle criterion. For disabled
         * settling only, tolerate a bounded transient in the already
         * tested zero-command feedback band (+/-3 raw), never count
         * it as a stationary sample. No re-anchor or deadline extension. */
        if(!idle(s.vel)){
            if(active||velocity< -3||velocity>3){
                printf("MODE3_STATIONARY_DETAIL,active=%u,sw=%04" PRIX32 ",velocity_raw=%" PRId32 ",delta=%" PRId64 "\n",
                    (unsigned)active,s.sw,velocity,displacement);
                return fail("STATIONARY_VELOCITY");
            }
            consecutive=0;++transients;
        }else if(++consecutive==3U){
            if(clock_us()>=until)break;
            printf("MODE3_STATIONARY_PASS,active=%u,consecutive=%u,transients=%u,delta=%" PRId64 "\n",
                (unsigned)active,consecutive,transients,displacement);
            return true;
        }
        if(!pause_until(clock_us()+20000LL))return false;
    }
    printf("MODE3_STATIONARY_TIMEOUT,active=%u,consecutive=%u,transients=%u\n",
        (unsigned)active,consecutive,transients);
    return fail("STATIONARY_TIMEOUT");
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
       !eq(0x6060,0,1,3U)||!eq(0x261C,0,2,0U)||
       !eq(0x60FF,0,4,0U)||!stationary(reference,false))
        return fail("BOOT_START_READBACK");
    printf("MODE3_BOOT_START,verified_operational_disabled=1\n");
    return true;
}
/* Explicit, torque-isolated restart qualification only. Neither this
 * signature nor a retained readable cache proves history/hidden clearance.
 * No writes while HB04, no reset, no arm in this image path. */
static bool restart_watchdog(const DriveInitSnapshot *initial,const DriveInitProfile *profile){
    if(!(boot_restart_only||boot_restart_motion)||armed||!boot_discovery||
       !drive_init_sdo_watchdog_signature(boot_nmt,initial,profile,NODE))
        return fail("RESTART_SIGNATURE");
    const int32_t anchor=signed_pos(initial->position);
    DriveInitSnapshot s={0};DriveInitProfile p={0};
    for(unsigned i=0;i<2U;++i){
        if(!pause_until(clock_us()+20000LL)||!drive_init_read_entry(rd,&s,&p)||
           !drive_init_sdo_watchdog_signature(boot_nmt,&s,&p,NODE)||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE)
            return fail("RESTART_UNSTABLE_ENTRY");
    }
    printf("MODE3_RESTART_ENTRY,verified_disabled_registers=1,history=OPERATOR_QUALIFIED,cache=%08" PRIX32 "\n",initial->cache);
    if(!drain()||!fresh())return false;
    /* Only heartbeat in this phase; download guard remains closed.
     * Accept one documented healthy transition from stopped, not reset. */
    consumer_required=true;hb_period=1500000LL;
    boot_recover_pending=true;hb_enabled=true;hb_due=clock_us();
    if(!service())return false;
    const int64_t end=clock_us()+2500000LL;
    while(boot_recover_pending&&clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=clock_us()+10000LL;if(wake>end)wake=end;
        if(boot_recover_pending)(void)d2d_wait(wake);
    }
    if(boot_recover_pending||!(boot_nmt==5U||boot_nmt==0x7FU))
        return fail("RESTART_HEARTBEAT_TRANSITION");
    for(unsigned i=0;i<3U;++i){
        if(!drive_init_read_entry(rd,&s,&p)||
           drive_init_classify(boot_nmt,&s,&p,NODE)!=DRIVE_INIT_DISABLED||
           !drive_init_same_sdo_restart_profile(initial,&s,profile,&p)||
           dist(signed_pos(s.position),anchor)>TOLERANCE||
           !pause_until(clock_us()+20000LL))
            return fail("RESTART_RECOVERED_READBACK");
    }
    restart_heartbeat_verified=true;
    printf("MODE3_RESTART_COMMUNICATION,PASS,nmt=%02X,cache_retained=%08" PRIX32 ",pending_clearance=NOT_INFERRED\n",(unsigned)boot_nmt,s.cache);
    return true;
}
static bool restart_prepare(const DriveInitSnapshot *initial,const DriveInitProfile *profile){
    if(!restart_watchdog(initial,profile))return false;
    Sample s={0};
    if(!sample(&s)||!disabled(s.sw)||!idle(s.vel)||
       dist(s.pos,signed_pos(initial->position))>TOLERANCE||
       (int64_t)s.pos<INT32_MIN+TRAVEL_COUNTS||(int64_t)s.pos>INT32_MAX-TRAVEL_COUNTS)
        return fail("RESTART_REFERENCE");
    reference=s.pos;reference_valid=true;
    if(!eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x60FF,0,4,0U)||!eq(0x261C,0,2,0U)||!stationary(reference,false))
        return fail("RESTART_DISABLED");
    boot_discovery=false;
    /* Existing qualified Mode3 preparation objects, no enable or
     * nonzero velocity demand. Do not replay the old relative operand. */
    if(!wr(0x6081,4,PROFILE_RPM)||!eq(0x6081,0,4,PROFILE_RPM)||
       !eq(0x6040,0,2,0U)||!wr(0x6083,4,PROFILE_ACCEL)||
       !eq(0x6083,0,4,PROFILE_ACCEL)||!eq(0x6040,0,2,0U)||
       !wr(0x60FF,4,0U)||!eq(0x60FF,0,4,0U)||!eq(0x6040,0,2,0U)||
       !wr(0x6060,1,3U)||!eq(0x6060,0,1,3U)||!eq(0x6040,0,2,0U)||
       !eq(0x2613,0,2,0U)||!eq(0x261C,0,2,0U)||!stationary(reference,false)||
       !wr(0x607A,4,(uint32_t)reference)||!eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x6040,0,2,0U)||!eq(0x2613,0,2,0U)||!stationary(reference,false)||
       !boot_start_operational())
        return fail("RESTART_MODE3_PREPARE");
    DriveInitSnapshot final={0};DriveInitProfile p={0};
    for(unsigned i=0;i<3U;++i){
        if(!drive_init_read_entry(rd,&final,&p)||
           drive_init_classify(boot_nmt,&final,&p,NODE)!=DRIVE_INIT_DISABLED||
           boot_nmt!=5U||final.mode!=3U||final.sync!=0U||
           final.cache!=(uint32_t)reference||dist(signed_pos(final.position),reference)>TOLERANCE||
           p.current_limit!=CURRENT_CANDIDATE||p.producer!=profile->producer||
           p.consumer!=profile->consumer||!eq(0x6081,0,4,PROFILE_RPM)||
           !eq(0x6083,0,4,PROFILE_ACCEL)||!pause_until(clock_us()+20000LL))
            return fail("RESTART_FINAL_READBACK");
    }
    /* Observe two additional heartbeat periods with the same disabled
     * profile, no new downloads. Freshness is checked throughout. */
    const int64_t healthy_since=hb_last;
    if(!pause_until(clock_us()+2200000LL)||hb_last-healthy_since<1500000LL||
       !drive_init_read_entry(rd,&final,&p)||
       drive_init_classify(boot_nmt,&final,&p,NODE)!=DRIVE_INIT_DISABLED||
       boot_nmt!=5U||final.mode!=3U||final.sync!=0U||
       final.cache!=(uint32_t)reference||dist(signed_pos(final.position),reference)>TOLERANCE||
       p.current_limit!=CURRENT_CANDIDATE||p.producer!=profile->producer||
       p.consumer!=profile->consumer||!eq(0x6081,0,4,PROFILE_RPM)||
       !eq(0x6083,0,4,PROFILE_ACCEL))
        return fail("RESTART_HEALTHY_HOLD");
    restart_prepared=true;
    printf("MODE3_RESTART_READY,mode=3,cw=0000,pwm=0000,alarm=0000,sync=0,neutral=%" PRId32 ",velocity_target=0,enable=0\n",reference);
    return true;
}
static int mode3_boot_choice(void){
    unsigned count=0;int first=0;fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            return count==1U&&(first=='a'||first=='b'||first=='c'||first=='r')?first:0;
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
}
static bool entry(void){
    Sample s={0};
    int64_t until=clock_us()+3500000LL;
    while(!hb_last&&clock_us()<until){
        D2dRx r;
        if(d2d_pop(&r)){if(!observe(&r))return false;}
        else (void)d2d_wait(until);
    }
    DriveInitSnapshot init={0};
    DriveInitProfile profile={0};
    if(!fresh()||!drive_init_read_entry(rd,&init,&profile))return fail("BOOT_DISCOVERY");
    hb_period=profile.producer==100U?300000LL:1500000LL;
    s.pos=signed_pos(init.position);s.sw=init.sw;s.vel=init.velocity;s.alarm=init.alarm;
    const uint32_t cw=init.cw,cache=init.cache,mode=init.mode,sync=init.sync;
    const uint32_t producer=profile.producer,consumer=profile.consumer;
    printf("MODE3_BOOT_SNAPSHOT,nmt=%02X,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",alarm=%04" PRIX32 ",pwm=%04" PRIX32 ",sync=%" PRIu32 ",cache=%08" PRIX32 ",velocity_target=%" PRIu32 ",actual=%" PRId32 ",velocity_raw=%04" PRIX32 ",producer=%" PRIu32 ",consumer=%08" PRIX32 ",limit=%" PRIu32 ",current=%" PRIu32 ",voltage=%" PRIu32 "\n",
        (unsigned)boot_nmt,mode,cw,s.sw,s.alarm,init.pwm,sync,cache,init.velocity_target,s.pos,s.vel,producer,consumer,profile.current_limit,init.current,profile.voltage);
    const uint32_t current=profile.current_limit,pwm=init.pwm;
    if(boot_audit_only)return true;
    if(boot_restart_only||boot_restart_motion)return restart_prepare(&init,&profile);
    if(boot_nmt==4U)return fail("BOOT_WATCHDOG_LOCKOUT");
    const DriveInitClass entry_class=drive_init_classify(boot_nmt,&init,&profile,NODE);
    printf("MODE3_INIT_CLASS,%s\n",drive_init_class_name(entry_class));
    /* Retain the qualified Mode3 baseline before changing mode. */
    if(entry_class==DRIVE_INIT_BLOCKED||mode!=1U||sync!=0U||cache!=0U||
       producer!=1000U||consumer!=0x007F03E8U||current!=7003U||
       (int64_t)s.pos<INT32_MIN+TRAVEL_COUNTS||
       (int64_t)s.pos>INT32_MAX-TRAVEL_COUNTS)
        return fail("COLD_ENTRY_PROFILE");
    boot_discovery=false;
    consumer_required=true;
    hb_period=1500000LL;
    reference=s.pos;reference_valid=true;
    printf("MODE3_ENTRY,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",pwm=%04" PRIX32 ",actual=%" PRId32 "\n",
        mode,cw,s.sw,pwm,reference);
    if(!wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||
       !eq(0x2613,0,2,0U)||!stationary(reference,false)||
       !wr(0x261D,2,CURRENT_CANDIDATE)||!eq(0x261D,0,2,CURRENT_CANDIDATE)||
       !eq(0x6040,0,2,0U)||!wr(0x6081,4,0U)||!eq(0x6081,0,4,0U)||
       !eq(0x6040,0,2,0U)||!wr(0x6083,4,PROFILE_ACCEL)||
       !eq(0x6083,0,4,PROFILE_ACCEL)||!eq(0x6040,0,2,0U)||
       !wr(0x607A,4,(uint32_t)reference)||!eq(0x607A,0,4,(uint32_t)reference)||
       !eq(0x6040,0,2,0U)||!wr(0x60FF,4,0U)||!eq(0x60FF,0,4,0U)||
       !eq(0x6040,0,2,0U)||!wr(0x6060,1,3U)||!eq(0x6060,0,1,3U)||
       !eq(0x6040,0,2,0U)||!eq(0x60FF,0,4,0U)||!eq(0x261C,0,2,0U)||
       !eq(0x2613,0,2,0U)||!stationary(reference,false))
        return fail("MODE3_PREPARE");
    return boot_start_operational();
}
static bool arm_confirm(void){
    if(boot_restart_only)return fail("RESTART_NO_ARM");
    if(boot_restart_motion&&(!restart_prepared||!restart_heartbeat_verified||boot_nmt!=5U))
        return fail("RESTART_NOT_READY");
    arm_window=true;
    printf("MODE3_PREPARED,reference=%" PRId32 ",command_raw=30/50,accel=%u\n",reference,PROFILE_ACCEL);
    printf("Arm only with independent verified physical travel and stopping reserve, full shaft/cable clearance, secured unloaded fixture, rated supply, qualified entry, independently qualified pending-target clearance after any preceding fault and independent cutoff. Enter r within 30 s; 0 cancels. Do not arm if any condition is unverified.\n");
    fflush(stdout);
    int64_t end=clock_us()+30000000LL;
    unsigned count=0;int first=0;
    while(clock_us()<end){
        if(!drain()||!fresh()||!service())return false;
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            if(count!=1U||first!='r')return fail("ARM_CANCELLED");
            armed=true;return true;
        }
        if(c=='0')return fail("ARM_CANCELLED");
        if(!count)first=c;
        if(count<2U)++count;
    }
    return fail("ARM_TIMEOUT");
}
static bool prepare_active(void){
    if(boot_nmt!=5U||boot_start_pending)return fail("BOOT_NOT_OPERATIONAL");
    if(boot_restart_only||(boot_restart_motion&&(!armed||!restart_prepared||!restart_heartbeat_verified)))
        return fail("RESTART_ARM_GUARD");
    if(!eq(0x6040,0,2,0U)||!eq(0x6060,0,1,3U)||
       !eq(0x261C,0,2,0U)||!eq(0x2613,0,2,0U)||
       !eq(0x607A,0,4,(uint32_t)reference)||!eq(0x60FF,0,4,0U)||
       !eq(0x6081,0,4,0U)||!eq(0x6083,0,4,PROFILE_ACCEL)||
       !eq(0x261D,0,2,CURRENT_CANDIDATE)||!stationary(reference,false))
        return false;
    hb_enabled=true;hb_due=clock_us();
    return service()&&wr(0x6040,2,15U)&&eq(0x6040,0,2,15U)&&
        eq(0x60FF,0,4,0U)&&stationary(reference,true);
}
static bool segment(int32_t demand){
#ifdef DSTOP_IMAGE
    stop_mark(demand?3U:4U,reference,demand);
#endif
    Sample s={0};
    if(!serial_stop()||!sample(&s)||!enabled(s.sw)||
       !eq(0x6040,0,2,15U)||!eq(0x6060,0,1,3U)||
       !eq(0x261C,0,2,0U)||
       dist(s.pos,reference)>(demand?RUN_LIMIT:TRAVEL_COUNTS))
        return fail("SEGMENT_ENTRY");
    int32_t initial=s.pos;
    printf("MODE3_COMMAND,raw=%" PRId32 ",start=%" PRId32 "\n",demand,initial);
    fflush(stdout);
    if(!wr(0x60FF,4,(uint32_t)demand)||!eq(0x60FF,0,4,(uint32_t)demand))
        return false;
    const int64_t start=clock_us(),end=start+(demand?2000000LL:ZERO_SETTLE_US);
    int64_t steady=0,next_print=0;
    int32_t stop_anchor=0;
    int32_t min=INT32_MAX,max=INT32_MIN;
    unsigned n=0;
    while(clock_us()<end){
        if(!serial_stop()||!sample(&s)||!electrical()||
           !eq(0x6040,0,2,15U)||!eq(0x60FF,0,4,(uint32_t)demand)||
           !enabled(s.sw))
            return fail("SAMPLE_GUARD");
        int32_t v=speed_signed(s.vel);
        int64_t t=clock_us();
        if(v>SPEED_LIMIT_RAW||v< -SPEED_LIMIT_RAW||
           dist(s.pos,reference)>(demand?RUN_LIMIT:TRAVEL_COUNTS)||
           (demand>0&&v< -10)||(demand<0&&v>10))
            return fail("SPEED_DIRECTION_OR_TRAVEL");
        int32_t err=v-demand*10;
        if(err<0)err=-err;
        int32_t tol=demand<0?-demand:demand;
        if(!demand)tol=3;
        bool reached=err<=tol;
        if(reached){
            if(!steady){steady=t;stop_anchor=s.pos;min=v;max=v;n=0;
#ifdef DSTOP_IMAGE
                if(!demand)stop_record(2U,t,t,s.pos,v,(uint16_t)s.sw,stop_anchor);
#endif
            }
            if(v<min)min=v;
            if(v>max)max=v;
            ++n;
            if(!demand&&dist(s.pos,stop_anchor)>TOLERANCE){
#ifdef DSTOP_IMAGE
                stop_record(3U,t,t,s.pos,v,(uint16_t)s.sw,stop_anchor);
#endif
                return fail("ZERO_POSITION_DRIFT");
            }
        }else{steady=0;n=0;}
        if(t>=next_print){
            printf("MODE3_SAMPLE,t_us=%" PRId64 ",target_raw=%" PRId32 ",speed_raw=%" PRId32 ",position=%" PRId32 ",sw=%04" PRIX32 "\n",
                t,demand,v,s.pos,s.sw);
            next_print=t+200000LL;
        }
        if(steady&&n>=3U&&t-steady>=400000LL){
            if(demand&&((demand>0&&(int64_t)s.pos-initial<=TOLERANCE)||
                       (demand<0&&(int64_t)initial-s.pos<=TOLERANCE)))
                return fail("POSITION_DIRECTION");
            printf("MODE3_SEGMENT,raw=%" PRId32 ",min_speed_raw=%" PRId32 ",max_speed_raw=%" PRId32 ",delta_counts=%" PRId64 ",settle_us=%" PRId64 ",samples=%u\n",
                demand,min,max,(int64_t)s.pos-initial,steady-start,n);
            if(demand)++moves;else ++zero_stops;
            return true;
        }
        if(!pause_until(clock_us()+20000LL))return false;
    }
    return fail("SPEED_SETTLE_TIMEOUT");
}
/* Repeat the existing signed-speed pair with a verified zero stop
 * between demands. The reference and travel envelope are never reset.
 * Retain the original live speed-change sequence once at the end. */
static bool extended_campaign(void){
#ifdef DSTOP_IMAGE
    /* Subset of the previously demonstrated signed and live-change profile.
     * No extra repetitions, no increased demand or movement envelope. */
    return segment(30)&&segment(0)&&segment(-30)&&segment(0)&&
        segment(30)&&segment(50)&&segment(30)&&segment(0)&&
        ((moves==5U&&zero_stops==3U)||fail("SEGMENT_COUNT"));
#else
    for(unsigned round=0;round<BIDIRECTIONAL_ROUNDS;++round){
        printf("MODE3_ROUND,%u,expected=%u\n",round+1U,BIDIRECTIONAL_ROUNDS);
        if(!segment(30)||!segment(0)||!segment(-30)||!segment(0))return false;
    }
    return segment(30)&&segment(50)&&segment(30)&&segment(0)&&
        ((moves==EXPECTED_MOVES&&zero_stops==EXPECTED_ZERO_STOPS)||fail("SEGMENT_COUNT"));
#endif
}
/* J3: confirm the last zero command has reached a continuously idle
 * state before releasing torque. Keep the original pre-disable anchor
 * for the subsequent disabled check; never extend the travel envelope. */
static bool j3_pre_disable_dwell(int32_t anchor){
#ifdef DSTOP_IMAGE
    stop_mark(5U,anchor,0);
#endif
    const int64_t end=clock_us()+STATIONARY_SETTLE_US;
    int64_t steady=0;
    unsigned n=0;
    while(clock_us()<end){
        Sample s={0};
        if(!serial_stop()||!sample(&s)||!electrical()||
           !eq(0x6040,0,2,15U)||!eq(0x6060,0,1,3U)||
           !eq(0x261C,0,2,0U)||!eq(0x60FF,0,4,0U))return false;
        const int32_t v=speed_signed(s.vel);
        const int64_t displacement=dist(s.pos,anchor);
        if(!enabled(s.sw)||!idle(s.vel)||displacement>TOLERANCE||
           dist(s.pos,reference)>TRAVEL_COUNTS){
#ifdef DSTOP_IMAGE
            const int64_t t=clock_us();
            stop_record(7U,t,t,s.pos,v,(uint16_t)s.sw,anchor);
#endif
            printf("MODE3_PRE_DISABLE_DETAIL,sw=%04" PRIX32 ",velocity_raw=%" PRId32 ",anchor=%" PRId32 ",actual=%" PRId32 ",delta=%" PRId64 "\n",
                s.sw,v,anchor,s.pos,displacement);
            return fail("PRE_DISABLE_STATIONARY");
        }
        const int64_t t=clock_us();
        if(t>=end)return fail("PRE_DISABLE_TIMEOUT");
        if(!steady)steady=t;
        ++n;
        if(n>=3U&&t-steady>=J3_PRE_DISABLE_DWELL_US){
            printf("MODE3_PRE_DISABLE_DWELL,PASS,samples=%u,dwell_us=%" PRId64 ",delta=%" PRId64 "\n",
                n,t-steady,displacement);
            return true;
        }
        if(!pause_until(clock_us()+20000LL))return false;
    }
    return fail("PRE_DISABLE_TIMEOUT");
}
static bool normal_disable(void){
    Sample s={0};
    if(!sample(&s)||!enabled(s.sw)||!idle(s.vel)||
       !eq(0x60FF,0,4,0U)||dist(s.pos,reference)>TRAVEL_COUNTS||
       (PRE_DISABLE_DWELL_REQUIRED&&!j3_pre_disable_dwell(s.pos))||
       !wr(0x6040,2,0U)||!eq(0x6040,0,2,0U)||
       !eq(0x2613,0,2,0U)||!stationary(s.pos,false))
        return fail("FINAL_DISABLE");
    armed=false;arm_window=false;hb_enabled=false;
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DMODE3_READY,joint=%u,node=%u\n",(unsigned)TEST_JOINT,(unsigned)TEST_NODE);
    if(TEST_JOINT!=1U&&TEST_JOINT!=2U&&!(TEST_JOINT==3U&&TEST_NODE==3U)){printf("DMODE3_END,BLOCKED,reason=JOINT_PROFILE\n");return;}
    if(TEST_JOINT==3U)printf("J3 candidate: unchanged J1 velocity profile; clean completed Mode1 history and independently qualified pending-demand clearance required for isolated c preparation. Verify physical travel/stopping reserve and independent fault containment. No production release.\n");
    if(TEST_JOINT==2U)printf("J2 candidate: unchanged J1 raw velocity profile; independent physical travel/stopping envelope and reviewed independent fault containment for prior moving CAN/driver faults required before local authorization. No production release.\n");
    printf("Mode3 candidate. Independently establish qualified mode1 entry, independently qualified pending-target clearance after any preceding fault and physical torque inhibition, secured unloaded fixture, rated supply, verified travel/stopping reserve, sole controller, independent cutoff and verified repeated-duty/thermal conditions. r prepares only; separate r arms. 0 requests termination; independent cutoff on fault.\n");
    printf("a = upload-only boot audit; r = qualified isolated preparation. b = isolated clean SDO-only shutdown watchdog restart qualification, NEVER arm. c = same qualified restart preparation followed by a separate arm decision in the SAME session. b/c require verified clean prior shutdown, known complete SDO-only command history, independently qualified pending-demand clearance, and continuous physical torque isolation with CAN logic powered during preparation. 0 cancels.\n");
#ifdef DSTOP_IMAGE
    puts("DSTOP_READY,J1/node1 or J3/node3; a=audit, r=qualified cold preparation, separate r=arm. b/c not admitted. Record independent physical position/motion continuously through stopping and torque removal. No automatic continuation after fault.");
#endif
    const int choice=mode3_boot_choice();
#ifdef DSTOP_IMAGE
    if(!((TEST_JOINT==1U&&TEST_NODE==1U)||(TEST_JOINT==3U&&TEST_NODE==3U))||(choice!='a'&&choice!='r')){puts("DSTOP_END,CANCELLED_OR_BLOCKED");return;}
#endif
    if(!choice){printf("DMODE3_END,CANCELLED\n");return;}
    boot_audit_only=choice=='a';boot_restart_only=choice=='b';boot_restart_motion=choice=='c';
    if(!d2d_bus_init()){printf("DMODE3_END,BLOCKED,reason=BUS_INIT\n");return;}
    deadline=clock_us()+120000000LL;
    const bool entry_ok=entry();
    if(boot_audit_only){
        D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
        d2d_print_errors();d2d_print_arbitration();
        const bool ok=entry_ok&&info&&quiet&&bus.state==0&&!bus.tec&&!bus.rec&&
            !bus.errors&&!bus.drops&&d2d_no_error_events()&&!hb_tx;
        printf("MODE3_BOOT_AUDIT,%s,tx=%" PRIu32 ",hb=%" PRIu32 ",quiet=%u,reason=%s\n",
            ok?"COMPLETE_READ_ONLY":"INCOMPLETE",tx,hb_tx,(unsigned)quiet,why);
        printf("Maintain independent physical isolation. No preparation or arm authorization.\n");
        return;
    }
    if(boot_restart_only){
        hb_enabled=false;
        D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
        d2d_print_errors();d2d_print_arbitration();
        const bool ok=entry_ok&&restart_heartbeat_verified&&info&&quiet&&bus.state==0&&
            !bus.tec&&!bus.rec&&!bus.errors&&!bus.drops&&d2d_no_error_events()&&!armed&&!moves;
        printf("MODE3_RESTART_END,%s,communication=%u,prepared=%u,enable=0,moves=0,tx=%" PRIu32 ",hb=%" PRIu32 ",quiet=%u,reason=%s\n",
            ok?"COMPLETE_ISOLATED":"INCOMPLETE",(unsigned)restart_heartbeat_verified,(unsigned)entry_ok,tx,hb_tx,(unsigned)quiet,why);
        printf("Maintain independent isolation. Heartbeat stopped on exit; watchdog may recur. No motion or pending-clearance proof.\n");
        return;
    }
    /* c continues without stopping heartbeat or resetting CAN. The b
     * diagnostic still exits above and can never enter this path. */
    bool ok=entry_ok&&arm_confirm()&&prepare_active()&&extended_campaign()&&normal_disable();
    bool stop_attempted=false,disable_verified=ok,fault_cw0_readback=false;
    hb_enabled=false;
    if(!ok&&armed){
        if(!strcmp(why,"NONE"))(void)fail("SEQUENCE");
        cleanup=true;
        if(!sdo_ambiguous&&!final_disable_started&&drain()&&fresh()&&clean()){
            stop_attempted=true;
            fault_cw0_readback=wr(0x6040,2,0U)&&eq(0x6040,0,2,0U);
        }
        cleanup=false;
    }
    D2dBusInfo bus={0};bool info=d2d_info(&bus),quiet=d2d_bus_quiet();
    d2d_print_errors();d2d_print_arbitration();
    ok=ok&&info&&quiet&&!bus.tec&&!bus.rec&&!bus.errors&&!bus.drops&&bus.state==0&&d2d_no_error_events();
    if(boot_restart_motion)printf("MODE3_RESTART_CONTINUATION,communication=%u,prepared=%u,motion_complete=%u\n",
        (unsigned)restart_heartbeat_verified,(unsigned)restart_prepared,(unsigned)ok);
    printf("DMODE3_END,%s,moves=%" PRIu32 ",zero_stops=%" PRIu32 ",tx=%" PRIu32 ",hb=%" PRIu32 ",disable_verified=%u,stop_attempted=%u,fault_cw0_readback=%u,tec=%u,rec=%u,errors=%u,drops=%u,quiet=%u,reason=%s\n",
        ok?"COMPLETE_REVIEW_REQUIRED":"STOPPED",moves,zero_stops,tx,hb_tx,
        (unsigned)disable_verified,(unsigned)stop_attempted,(unsigned)fault_cw0_readback,
        (unsigned)bus.tec,(unsigned)bus.rec,(unsigned)bus.errors,(unsigned)bus.drops,(unsigned)quiet,why);
    printf("Establish independent safe condition. Record physical direction, speed and stop. No automatic rearm or safety certification.\n");
#ifdef DSTOP_IMAGE
    stop_dump();
    printf("DSTOP_END,%s,moves=%" PRIu32 ",zero_stops=%" PRIu32 ",disable_verified=%u,reason=%s\n",ok?"COMPLETE_REVIEW_REQUIRED":"STOPPED",moves,zero_stops,(unsigned)disable_verified,why);
#endif
    fflush(stdout);
}
