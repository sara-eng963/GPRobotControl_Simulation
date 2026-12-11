#include "test_console.h"
/* Volume 2D D05 -- one guarded, unloaded physical actuator.
 * Compile now; populate profile ONLY from reviewed 2A evidence before lab use.
 * This implementation supports a pre-established neutral demand and verified
 * SDO 6040 controlword sequences in static profile position mode (mode 1). It does not set a
 * target, change mode, send NMT/SYNC, clear alarms, or generate heartbeat.
 * If the verified sequence requires any of those, leave locked and adapt it.
 * Independent stop and operator supervision are mandatory. Not safety-rated.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#include "motor_test_inhibited_session.h"

#define MAX_STEPS 4U
#define ALARM_BIT 0x0008U
#define RESPONSE_US 50000LL
#define TRACE_CAP 2048U
#define SAMPLE_PERIOD_US 40000LL

typedef struct {
    uint16_t word;           /* Exact 2A controlword, no generic sequence. */
    uint16_t status_mask;    /* Verified 6041 bits for this step. */
    uint16_t status_expected;
    uint32_t settle_ms;      /* Verified bounded settling interval. */
} Step;

typedef struct {
    bool approved;
    uint8_t node, mode;
    uint16_t initial_control, initial_mask, initial_status;
    uint16_t neutral_index;
    uint8_t neutral_sub;
    uint32_t neutral_raw;    /* Exact readable neutral target/cache value. */
    int32_t reference_raw;   /* Verified actual position at neutral demand. */
    int32_t lower_raw, upper_raw;
    uint32_t max_displacement_raw, hold_ms;
    unsigned enable_n, stop_n, disable_n;
    Step enable[MAX_STEPS], stop[MAX_STEPS], disable[MAX_STEPS];
} Profile;

/* Replace all placeholders with reviewed 2A values. Set approved last.
 * Volatile source prevents build-time removal of the locked test path. */
static const volatile Profile lab_profile = {
    .approved = false,
    .node = 0, .mode = 0,
    .initial_control = 0, .initial_mask = 0, .initial_status = 0,
    .neutral_index = 0, .neutral_sub = 0, .neutral_raw = 0,
    .reference_raw = 0, .lower_raw = 0, .upper_raw = 0,
    .max_displacement_raw = 0, .hold_ms = 0,
    .enable_n = 0, .stop_n = 0, .disable_n = 0,
    .enable = {{0}}, .stop = {{0}}, .disable = {{0}}
};

/* Do not unlock the legacy motion path by editing only the profile.
 * Its heartbeat/NMT/fault supervision must first be qualified. */
static const bool functional_sequence_qualified=false;
static Profile p;
static CanBackend bus;
static bool communication_ok = true;
static bool fault_latched;
static int32_t baseline;
static unsigned trace_n;
static bool trace_overflow;
static struct { int64_t t; CanFrame f; const char *event; } trace[TRACE_CAP];

static void record(const char *event, const CanFrame *f) {
    if (trace_n >= TRACE_CAP) { trace_overflow = true; return; }
    trace[trace_n].t = esp_timer_get_time();
    trace[trace_n].f = *f;
    trace[trace_n++].event = event;
}
static void dump(void) {
    printf("FRAME,t_us,event,id,dlc,data_hex\n");
    for (unsigned i=0;i<trace_n;i++) {
        const CanFrame *f=&trace[i].f;
        printf("FRAME,%" PRId64 ",%s,%03X,%u,",trace[i].t,trace[i].event,(unsigned)f->id,(unsigned)f->dlc);
        for (unsigned j=0;j<f->dlc && j<8;j++) printf("%02X",(unsigned)f->data[j]);
        putchar('\n');
    }
    printf("TRACE_OVERFLOW,%u\n",(unsigned)trace_overflow);
}

static bool valid_steps(const Step *s,unsigned n) {
    if (!n || n>MAX_STEPS) return false;
    for (unsigned i=0;i<n;i++) {
        /* No fault reset or new-position trigger. Status alarm bit must be 0. */
        if ((s[i].word & 0x0090U) || !s[i].status_mask ||
            !(s[i].status_mask & ALARM_BIT) || (s[i].status_expected & ALARM_BIT) ||
            (s[i].status_expected & (uint16_t)~s[i].status_mask) ||
            s[i].settle_ms>500U) return false;
    }
    return true;
}
static bool valid_profile(void) {
    return p.approved && canopen_node_id_valid(p.node) && p.mode==1 &&
        p.neutral_index==0x607AU && p.neutral_sub==0 &&
        p.initial_mask && (p.initial_mask & ALARM_BIT) && !(p.initial_status & ALARM_BIT) &&
        !(p.initial_status & (uint16_t)~p.initial_mask) &&
        p.lower_raw < p.reference_raw && p.reference_raw < p.upper_raw &&
        p.max_displacement_raw && p.hold_ms && p.hold_ms<=2000U &&
        valid_steps(p.enable,p.enable_n) && valid_steps(p.stop,p.stop_n) &&
        valid_steps(p.disable,p.disable_n);
}

/* Reject orphan replies before a request. No retries after ambiguity. */
static bool exchange(CanFrame *tx, uint16_t index, bool write, uint8_t width, uint32_t *value) {
    CanFrame rx={0}; CanopenSdoResponse r={0};
    if (!communication_ok) return false;
    int64_t deadline=esp_timer_get_time()+10000;
    for (;;) {
        CanBackendResult rc=can_backend_receive(&bus,&rx);
        if (rc==CAN_BACKEND_WOULD_BLOCK) break;
        if (rc!=CAN_BACKEND_OK || rx.id==canopen_sdo_tx_id(p.node) || esp_timer_get_time()>=deadline) goto fail;
        if (rx.id==canopen_heartbeat_id(p.node) && rx.dlc==1 && rx.data[0]==0) goto fail;
    }
    record("TX_REQUEST",tx);
    if (can_backend_send(&bus,tx)!=CAN_BACKEND_OK) goto fail;
    record("TX_DONE_OBSERVED",tx);
    deadline=esp_timer_get_time()+RESPONSE_US;
    while (esp_timer_get_time()<deadline) {
        CanBackendResult rc=can_backend_receive(&bus,&rx);
        if (rc==CAN_BACKEND_WOULD_BLOCK) { vTaskDelay(1); continue; }
        if (rc!=CAN_BACKEND_OK) goto fail;
        if (rx.id==canopen_heartbeat_id(p.node) && rx.dlc==1 && rx.data[0]==0) goto fail;
        if (rx.id!=canopen_sdo_tx_id(p.node)) continue;
        record("RX_OBSERVED",&rx);
        if (esp_timer_get_time()>=deadline || !canopen_sdo_parse_response(p.node,&rx,&r) || r.index!=index || r.subindex!=0) goto fail;
        if (r.type==CANOPEN_SDO_RESPONSE_ABORT) goto fail; /* raw abort retained */
        if (write) { if (r.type!=CANOPEN_SDO_RESPONSE_WRITE_OK) goto fail; }
        else { if (r.type!=CANOPEN_SDO_RESPONSE_READ || r.data_size!=width) goto fail; *value=r.value; }
        return true;
    }
fail:
    communication_ok=false; fault_latched=true;
    printf("D05 TRANSPORT FAULT: use independent stop NOW; command effect unknown.\n");
    return false;
}
static bool read_object(uint16_t index,uint8_t width,uint32_t *value) {
    CanFrame tx;
    return canopen_sdo_build_read(p.node,index,0,&tx) && exchange(&tx,index,false,width,value);
}
static bool write_control(uint16_t word) {
    CanFrame tx;
    return canopen_sdo_build_write_u16(p.node,0x6040,0,word,&tx) && exchange(&tx,0x6040,true,0,NULL);
}
static bool position_ok(int32_t pos,int32_t reference) {
    int64_t d=(int64_t)pos-reference;
    if (d<0) d=-d;
    return pos>=p.lower_raw && pos<=p.upper_raw && (uint64_t)d<=p.max_displacement_raw;
}
static bool sample(uint16_t *status,int32_t *pos) {
    uint32_t s=0,v=0;
    if (!read_object(0x6041,2,&s) || !read_object(0x6064,4,&v)) return false;
    *status=(uint16_t)s; memcpy(pos,&v,sizeof *pos); return true;
}
static bool precheck(int32_t *position) {
    uint32_t cw=0,mode=0,neutral=0; uint16_t st=0;
    if (!read_object(0x6040,2,&cw) || !read_object(0x6060,1,&mode) ||
        !read_object(p.neutral_index,4,&neutral) || !sample(&st,position)) return false;
    printf("PRECHECK,cw=%04" PRIX32 ",mode=%" PRIu32 ",target=%08" PRIX32 ",status=%04X,pos=%" PRId32 "\n",cw,mode,neutral,(unsigned)st,*position);
    return cw==p.initial_control && mode==p.mode && neutral==p.neutral_raw &&
        (st&p.initial_mask)==p.initial_status && !(st&ALARM_BIT) && position_ok(*position,p.reference_raw);
}
/* A bounded wait samples position/status continuously. It is not hard real-time. */
static bool supervise(uint32_t ms,uint16_t mask,uint16_t expected,bool settling) {
    int64_t end=esp_timer_get_time()+(int64_t)ms*1000;
    uint16_t st=0; int32_t pos=0;
    do {
        int64_t next=esp_timer_get_time()+SAMPLE_PERIOD_US;
        if (!sample(&st,&pos)) return false;
        if ((st&ALARM_BIT) || !position_ok(pos,baseline) || trace_overflow ||
            (!settling && (st&mask)!=expected)) {
            if (!fault_latched) printf("D05 SUPERVISION FAULT: use independent stop NOW.\n");
            fault_latched=true; return false;
        }
        while (esp_timer_get_time()<next && esp_timer_get_time()<end) vTaskDelay(1);
    } while (esp_timer_get_time()<end);
    if ((st&mask)!=expected) {
        if (!fault_latched) printf("D05 STATUS MISMATCH: use independent stop NOW.\n");
        fault_latched=true; return false;
    }
    return true;
}
static bool execute(const Step *s,unsigned n,bool recovery) {
    bool ok=true;
    for (unsigned i=0;i<n;i++) {
        if (!communication_ok || !write_control(s[i].word)) return false;
        if (!supervise(s[i].settle_ms,s[i].status_mask,s[i].status_expected,true)) {
            ok=false; fault_latched=true;
            if (!recovery || !communication_ok) return false;
        }
    }
    return ok;
}


/* D05 preparation runs on the known inhibited 04/0020 baseline. A mode
 * request is not proof of actual drive mode; no target or enable is issued.
 * The legacy functional sequence remains locked until separately qualified. */
static void prep_result(const char *id,const char *result){
    printf("RESULT,D05.%s,%s\n",id,result);
}
static bool prep_baseline(uint32_t mode,uint32_t cw,uint32_t sw){
    return prep_read_eq(0x2615,0,2,NODE)&&prep_read_eq(0x6040,0,2,cw)&&
        prep_read_eq(0x6041,0,2,sw)&&prep_read_eq(0x6060,0,1,mode)&&
        prep_read_eq(0x1016,1,4,0x007F07D0)&&prep_read_eq(0x1017,0,2,100)&&
        prep_read_eq(0x1403,2,1,1);
}
/* Diagnostic stability only, not a safety-rated standstill detector.
 * Keep independent physical inhibition throughout. Preserve the exact-zero
 * single-read verdict separately. Reject any larger velocity or drift. */
static bool prep_stability(const char *phase,uint32_t *last_pos,
                           bool check_reference,uint32_t reference){
    int64_t lo=INT64_MAX,hi=INT64_MIN;
    for(unsigned i=0;i<8U;i++){
        uint32_t raw=0,actual=0;
        if(!prep_read_object(0x606C,0,2,&raw)||
           !prep_read_object(0x6064,0,4,&actual))return false;
        int32_t speed=raw<=0x7FFFU?(int32_t)raw:(int32_t)raw-65536;
        int32_t signed_pos=0,signed_ref=0;
        memcpy(&signed_pos,&actual,sizeof signed_pos);
        memcpy(&signed_ref,&reference,sizeof signed_ref);
        int64_t p64=signed_pos,delta=p64-(int64_t)signed_ref;
        if(p64<lo)lo=p64;
        if(p64>hi)hi=p64;
        printf("STABILITY,%s,%u,velocity_raw_signed=%" PRId32 ",pos=%" PRId32 ",span=%" PRId64 "\n",phase,i+1,speed,signed_pos,hi-lo);
        if(speed< -1 || speed>1 || hi-lo>4 ||
           (check_reference && (delta< -64 || delta>64))){
            printf("RESULT,D05.STABILITY_%s,FAIL\n",phase);return prep_fail("RAW_STABILITY_LIMIT");
        }
        *last_pos=actual;
    }
    printf("RESULT,D05.STABILITY_%s,PASS_RAW_DIAGNOSTIC_ONLY\n",phase);
    return true;
}

static void prepare_d05(void){
    printf("D05 preparation only, node %u. Existing 04/0020, requested mode 7 or 1; supports verified 0006 partial-run continuation.\n",(unsigned)NODE);
    printf("Requires approved model-specific supply, secure unloaded fixture, brake, independent physical torque inhibition and emergency stop; no other CAN controller or drive.\n");
    printf("Restores controller heartbeat (may clear alarm), requests mode 1 if needed, reads feedback/target/profile and rechecks baseline. Inhibited target-cache staging and non-enable controlword readbacks; no operation enable, NMT, SYNC, reset or save.\n");
    printf("Type r then Enter only when prerequisites are verified.\n");
    if(!test_confirm_run()){printf("D05 CANCELLED\n");return;}
    can_twai_init(&prep_bus);
    CanFrame hb={0},tx={0};
    bool preop=false,relatched=false,mode_attempted=false;
    unsigned received=0,sent=0,stage=0;
    int64_t next=0,last=0;
    uint32_t old_pos=0,old_target=0,pos=0,target=0,velocity=0,v=0,initial_mode=0,initial_cw=0,initial_sw=0,recovered_sw=0;
    bool resume=false;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(0x04U)||
       !prep_read_eq(0x260E,0,2,0x20)||
       !prep_read_object(0x6060,0,1,&initial_mode)||
       (initial_mode!=1U && initial_mode!=7U)||
       !prep_read_object(0x6040,0,2,&initial_cw)||
       !prep_read_object(0x6041,0,2,&initial_sw)||
       !((initial_cw==2U && initial_sw==0x0414U)||
         (initial_cw==6U && initial_mode==1U &&
          (initial_sw==0x0414U||initial_sw==0x0434U)))||
       !prep_baseline(initial_mode,initial_cw,initial_sw)||
       !canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&hb)||
       !prep_drain())goto finish;
    resume=initial_cw==6U;
    recovered_sw=resume?0x0434U:0x0414U;
    printf("D05_ENTRY,%s\n",resume?"RESUME_0006":"FRESH_0002");
    prep_result("01_BASELINE","PASS");stage=1;
    next=esp_timer_get_time();
    for(unsigned i=0;i<30U;i++){
        if(!prep_monitor(next,&preop,&relatched,last,&received)||relatched)goto finish;
        int64_t now=esp_timer_get_time();
        if(now-next>20000 || (i && now-last<75000))goto finish;
        prep_trace("CONTROLLER_HB_TX_REQUEST",&hb);
        if(can_backend_send(&prep_bus,&hb)!=CAN_BACKEND_OK)goto finish;
        last=esp_timer_get_time();
        prep_trace("CONTROLLER_HB_TX_DONE",&hb);
        ++sent;next+=100000;
    }
    if(received<20U||!preop)goto finish;
    prep_require_preop=true;
    prep_hb=hb;
    prep_next_hb=next;
    prep_session_end=esp_timer_get_time()+10000000;
    prep_keepalive=true;
    if(!prep_read_eq(0x260E,0,2,0)||
       !prep_baseline(initial_mode,initial_cw,recovered_sw)||!prep_read_object(0x6064,0,4,&old_pos)||
       !prep_read_object(0x607A,0,4,&old_target))goto finish;
    prep_result("02_RECOVERY","PASS");stage=2;
    /* Existing 2-second watchdog stays active. All mode/config checks must
     * finish inside the bounded alarm-free window; no second mode write. */
    if(!prep_drain()||!prep_service())goto finish;
    if(initial_mode==7U){
        if(!canopen_sdo_build_write_u8(NODE,0x6060,0,1U,&tx))goto finish;
        mode_attempted=true;
        if(!prep_exchange(&tx,0x6060,0,0,true,NULL))goto finish;
    }
    if(!prep_read_eq(0x6060,0,1,1U)||!prep_read_eq(0x260E,0,2,0U)||
       !prep_read_eq(0x6040,0,2,initial_cw)||!prep_read_eq(0x6041,0,2,recovered_sw))goto finish;
    prep_result("03_REQUESTED_MODE_1",initial_mode==1U?"PASS_ALREADY_REQUESTED":"PASS");stage=3;
    static const struct{uint16_t index;uint8_t width;} fields[]={
        {0x6064,4},{0x607A,4},{0x606C,2},{0x6078,2},{0x6079,2},
        {0x6081,4},{0x6083,4},{0x260A,2},{0x260B,2},{0x261D,2},
        {0x2619,2},{0x261C,2},{0x261F,4}
    };
    for(unsigned i=0;i<sizeof fields/sizeof fields[0];i++){
        if(!prep_read_object(fields[i].index,0,fields[i].width,&v))goto finish;
        if(fields[i].index==0x6064)pos=v;
        if(fields[i].index==0x607A)target=v;
        if(fields[i].index==0x606C)velocity=v;
    }
    if(!prep_read_eq(0x260E,0,2,0U)||!prep_baseline(1U,initial_cw,recovered_sw))goto finish;
    prep_result("04_PROFILE_SNAPSHOT","PASS");stage=4;
    printf("D05_SNAPSHOT,old_pos=0x%08" PRIX32 ",old_target=0x%08" PRIX32 ",pos=0x%08" PRIX32 ",target=0x%08" PRIX32 ",velocity_raw=0x%08" PRIX32 "\n",old_pos,old_target,pos,target,velocity);
    prep_result("05_TARGET_EQUALITY",pos==target?"PASS_RAW_EQUALITY_ONLY":"FAIL");
    prep_result("06_ZERO_VELOCITY",velocity==0?"PASS_RAW_READBACK_ONLY":"FAIL");
    prep_result("07_ACTUAL_MODE","BLOCKED_6061_UNVERIFIED");
    /* Candidate absolute cache only, under independently maintained physical
     * inhibition. 6040=0002 has neither operation-enable nor trigger bits.
     * No equality claim is used to grant torque authorization. */
    uint32_t observed_pos=0;
    if(resume){
        /* Prior run failed velocity criterion after acknowledged 0006.
         * Requalify current condition without rewriting the cache or
         * erasing historical failure. Never resume after an unknown state. */
        pos=target;
        if(!prep_read_eq(0x607A,0,4,pos)||
           !prep_stability("RESUME_0006",&observed_pos,true,pos)||
           !prep_read_eq(0x260E,0,2,0U)||
           !prep_baseline(1U,6U,0x0434U)||
           !prep_read_eq(0x607A,0,4,pos))goto finish;
        prep_result("08_CACHE_REVALIDATION","PASS_RAW_ONLY");
        prep_result("TRANSITION_0006_RECHECK","PASS_RAW_DIAGNOSTIC_ONLY");
        stage=5;
    } else {
    if(!prep_read_eq(0x260E,0,2,0U) ||
       !prep_read_eq(0x6040,0,2,2U)||!prep_read_eq(0x6041,0,2,0x0414U)||
       !prep_stability("BEFORE_CACHE",&pos,false,0U)||
       !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x6040,0,2,2U)||
       !prep_read_eq(0x6041,0,2,0x0414U))goto finish;
    if(!canopen_sdo_build_write_u32(NODE,0x607A,0,pos,&tx)||
       !prep_exchange(&tx,0x607A,0,0,true,NULL)||
       !prep_read_eq(0x607A,0,4,pos)||
       !prep_read_eq(0x260E,0,2,0U)||
       !prep_read_eq(0x6040,0,2,2U)||
       !prep_read_eq(0x6041,0,2,0x0414U)||
       !prep_stability("AFTER_CACHE",&observed_pos,true,pos)||
       !prep_read_eq(0x260E,0,2,0U)||!prep_read_eq(0x6040,0,2,2U)||
       !prep_read_eq(0x6041,0,2,0x0414U)||!prep_read_eq(0x607A,0,4,pos))goto finish;
    prep_result("08_CACHE_WRITE_READBACK","PASS_RAW_ONLY");stage=5;
    }
    /* These words have bit3 (allow operation) and bit4 (trigger) clear.
     * Observe actual vendor transitions, not assumed canonical states.
     * Independent physical torque inhibition remains mandatory throughout. */
    static const uint16_t words[]={0x0006U,0x0007U,0x0002U,0x0000U};
    for(unsigned i=resume?1U:0U;i<sizeof words/sizeof words[0];i++){
        uint32_t sw=0,actual=0;
        if(!prep_read_eq(0x260E,0,2,0U)||
           !prep_read_eq(0x6060,0,1,1U)||
           !prep_read_eq(0x607A,0,4,pos)||
           !canopen_sdo_build_write_u16(NODE,0x6040,0,words[i],&tx)||
           !prep_exchange(&tx,0x6040,0,0,true,NULL)||
           !prep_read_eq(0x6040,0,2,words[i])||
           !prep_read_object(0x6041,0,2,&sw)||
           !prep_read_object(0x6064,0,4,&actual)||
           !prep_read_eq(0x260E,0,2,0U))goto finish;
        printf("D05_TRANSITION,cw=0x%04X,sw=0x%04" PRIX32 ",pos=0x%08" PRIX32 "\n",(unsigned)words[i],sw,actual);
        /* Reject an enabled or fault-like status. Raw positions must remain
         * within a small diagnostic drift window; not a physical travel limit. */
        int64_t delta=(int64_t)(int32_t)actual-(int64_t)(int32_t)pos;
        if((sw&8U)||((sw&0x6FU)==0x27U)||delta>64||delta< -64)goto finish;
        if(!prep_stability("AFTER_TRANSITION",&observed_pos,true,pos)||
           !prep_read_eq(0x6040,0,2,words[i])||
           !prep_read_eq(0x6041,0,2,sw)||
           !prep_read_eq(0x260E,0,2,0U))goto finish;
        printf("RESULT,D05.TRANSITION_%04X,PASS_READBACK_ONLY\n",(unsigned)words[i]);
    }
    stage=6;
    prep_result("09_INHIBITED_TRANSITIONS","PASS_READBACK_ONLY");
    printf("Final controlword 0000 read back. No physical torque-state claim. Maintain inhibition.\n");
finish:
    prep_keepalive=false;
    printf("D05_TERMINATION,stage=%u,reason=%s,last_drive_age_us=%" PRId64 ",hb_lateness_us=%" PRId64 "\n",stage,prep_failure?prep_failure:(stage==6?"COMPLETE":"PRECONDITION_OR_TRANSITION_REJECTED"),(int64_t)(prep_last_drive?esp_timer_get_time()-prep_last_drive:-1),(int64_t)(prep_next_hb?esp_timer_get_time()-prep_next_hb:0));
    prep_flush();
    if(stage<1)prep_result("01_BASELINE","FAIL_OR_BLOCKED");
    if(stage<2)prep_result("02_RECOVERY","BLOCKED_OR_FAIL");
    if(stage<3)prep_result("03_REQUESTED_MODE_1",mode_attempted?"UNVERIFIED":"BLOCKED");
    if(stage<4)prep_result("04_PROFILE_SNAPSHOT","BLOCKED_OR_INCOMPLETE");
    if(stage<4){
        prep_result("05_TARGET_EQUALITY","BLOCKED");
        prep_result("06_ZERO_VELOCITY","BLOCKED");
        prep_result("07_ACTUAL_MODE","BLOCKED");

    }
    if(stage<5)prep_result("08_CACHE_WRITE_READBACK","BLOCKED_OR_INCOMPLETE");
    if(stage<6)prep_result("09_INHIBITED_TRANSITIONS","BLOCKED_OR_INCOMPLETE");
    prep_result("10_ENABLE","BLOCKED");
    prep_result("11_HOLD","BLOCKED");
    prep_result("12_STOP","BLOCKED");
    prep_result("13_DISABLE","BLOCKED");
    prep_result("14_FAULT_HANDLING","BLOCKED");
    if(can_backend_valid(&prep_bus))can_twai_print_status();
    printf("D05 PREPARATION,%s,heartbeats_sent=%u; no enable authorized. Maintain independent inhibition.\n",stage==6?"INHIBITED_CHECKS_COMPLETE":"STOPPED",sent+prep_keepalive_sent);
}

/* The observed 0007 -> 0437 invalidates the inhibited transition
 * assumption. Block both legacy paths until vendor behavior and independent
 * physical safety are qualified. No heartbeat restoration on entry. */
static const volatile bool d05_vendor_sequence_qualified=false;

/* After 0007 -> 0437, never restore heartbeat with a possibly enabled
 * demand. Characterize disable command only while independent torque
 * inhibition is maintained and the known communication alarm is present.
 * This is not an emergency stop or proof of electrical torque removal. */
static void d05_disable_in_alarm(void){
    printf("D05: inhibited disable characterization, node %u.\n",(unsigned)NODE);
    printf("Maintain independent physical torque inhibition, secure fixture and verified stop/brake. No other CAN controller.\n");
    printf("No heartbeat restoration, NMT, SYNC, target, mode or enable write. At most one 6040=0000 write under existing 04/0020 alarm.\n");
    printf("Type r then Enter only with these prerequisites established.\n");
    if(!test_confirm_run())return;
    can_twai_init(&prep_bus);
    uint32_t cw=0,sw=0,pos=0,after=0,velocity=0,alarm=0;
    CanFrame tx={0};
    bool attempted=false,acked=false,verified=false;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(0x04U)||
       !prep_read_eq(0x2615,0,2,NODE)||
       !prep_read_eq(0x260E,0,2,0x20U)||
       !prep_read_object(0x6040,0,2,&cw)||
       !prep_read_object(0x6041,0,2,&sw)||
       !prep_read_eq(0x6060,0,1,1U)||
       !prep_read_object(0x6064,0,4,&pos)||
       !prep_read_object(0x606C,0,2,&velocity))goto done;
    printf("DISABLE_BASELINE,cw=%04" PRIX32 ",sw=%04" PRIX32 ",pos=%08" PRIX32 ",velocity=%04" PRIX32 "\n",cw,sw,pos,velocity);
    if((cw!=7U&&cw!=0U)|| (sw!=0x0437U&&sw!=0x0434U&&sw!=0x0414U))goto done;
    if(!prep_read_eq(0x260E,0,2,0x20U)||
       !prep_read_eq(0x6040,0,2,cw)||
       !prep_read_eq(0x6041,0,2,sw))goto done;
    if(cw==7U){
        if(!canopen_sdo_build_write_u16(NODE,0x6040,0,0U,&tx))goto done;
        attempted=true;
        if(!prep_exchange(&tx,0x6040,0,0,true,NULL))goto done;
        acked=true;
    }
    if(!prep_read_eq(0x6040,0,2,0U)||
       !prep_read_object(0x6041,0,2,&sw)||
       !prep_read_object(0x6064,0,4,&after)||
       !prep_read_object(0x606C,0,2,&velocity)||
       !prep_read_object(0x260E,0,2,&alarm))goto done;
    printf("DISABLE_READBACK,cw=0000,sw=%04" PRIX32 ",pos=%08" PRIX32 ",velocity=%04" PRIX32 ",alarm=%04" PRIX32 "\n",sw,after,velocity,alarm);
    if(alarm!=0x20U||!prep_observe_state(0x04U)||
       !prep_read_eq(0x6040,0,2,0U)||
       !prep_read_eq(0x260E,0,2,0x20U))goto done;
    verified=true;
done:
    printf("RESULT,D05.DISABLE_COMMAND,%s\n",verified?(acked?"PASS_ACK_READBACK_ONLY":"ALREADY_ZERO_READBACK_ONLY"):(attempted?"UNVERIFIED":"BLOCKED"));
    printf("RESULT,D05.PHYSICAL_TORQUE_REMOVAL,BLOCKED_UNVERIFIED\n");
    printf("RESULT,D05.ENABLE_HOLD_QUICKSTOP_FAULT,BLOCKED\n");
    printf("D05_END,reason=%s,write_attempted=%u,write_ack=%u\n",prep_failure?prep_failure:(verified?"COMPLETE_RAW_ONLY":"BASELINE_OR_STATE_REJECTED"),(unsigned)attempted,(unsigned)acked);
    if(can_backend_valid(&prep_bus))can_twai_print_status();
    printf("Maintain independent inhibition. No automatic recovery or re-arm.\n");
}

void app_main(void) {
    setvbuf(stdin,NULL,_IONBF,0);
    if(!d05_vendor_sequence_qualified){
        printf("D05 BLOCKED: unexpected 0007 -> 0437 observed on M8025B.\n");
        printf("Normal sequence locked; only inhibited disable characterization available.\n");
        d05_disable_in_alarm();
        return;
    }
    p=lab_profile;
    printf("\n===== D05: ENABLE / STOP / DISABLE =====\n");
    if (!valid_profile() || !functional_sequence_qualified) {
        printf("Functional profile locked; running inhibited preparation only.\n");
        prepare_d05(); return;
    }
    printf("One secured unloaded actuator, verified 1 Mbit/s, D01-D04 passed.\n");
    printf("Confirm independent stop, safe travel, brake, neutralized cached targets,\n");
    printf("approved speed/acceleration, static neutral hold and heartbeat configuration.\n");
    printf("Stop/disable sequence must be approved for normal and fault conditions.\n");
    printf("This test sends no heartbeat, NMT, mode/target writes or SYNC.\n");
    printf("If the drive requires those for safe enable/hold/stop, do NOT arm.\n");
    printf("Type r then Enter to start one bounded sequence; anything else cancels.\n");
    if (!test_confirm_run()) { printf("D05 CANCELLED\n"); return; }
    can_twai_init(&bus);
    if (!can_backend_valid(&bus) || !precheck(&baseline)) {
        printf("D05 BLOCKED: precheck failed; no control writes.\n"); dump(); return;
    }
    /* No serial waits while energized. Stop/disable follows automatically. */
    bool enabled=execute(p.enable,p.enable_n,false);
    const Step *last=&p.enable[p.enable_n-1];
    bool held=enabled && supervise(p.hold_ms,last->status_mask,last->status_expected,false);
    if (!held) fault_latched=true;
    /* Use approved stop and disable only while SDO transport remains trustworthy.
     * If transport fails, the previous TX may have taken effect; operator must
     * use independent stop. No blind retries or stale-command replay. */
    bool stopped=communication_ok && execute(p.stop,p.stop_n,true);
    bool disabled=communication_ok && execute(p.disable,p.disable_n,true);
    if (!stopped || !disabled || trace_overflow) fault_latched=true;
    if (fault_latched) printf("D05 FAULT: apply independent stop; verify physical safe state. No automatic re-arm.\n");
    printf("ENABLE,%s\nHOLD,%s\nSTOP,%s\nDISABLE,%s\n",enabled?"PASS":"FAIL",held?"PASS":"FAIL",stopped?"PASS":"UNVERIFIED",disabled?"PASS":"UNVERIFIED");
    dump();
    can_twai_print_status();
    printf("D05 SOFTWARE SEQUENCE: %s\n",fault_latched?"FAIL":"PASS");
    printf("Physical stop, brake, displacement and lab acceptance require independent observation.\n");
    printf("No restart or re-arm within this run. Reset only after verified safe state.\n");
}
