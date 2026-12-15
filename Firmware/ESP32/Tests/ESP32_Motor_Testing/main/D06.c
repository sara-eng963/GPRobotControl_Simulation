#include "test_console.h"
/* Volume 2D D06: guarded single-axis profile-position experiment.
 * Derived from D05. Locked until reviewed physical profile and D05 lab PASS.
 * A reviewed raw-count profile can defer angular calibration; it cannot
 * defer independent stopping, physical travel bounds or command/feedback mapping.
 * Supports absolute SDO 607A demands and reviewed 6040 trigger sequences.
 * Does not configure mode/speed, send NMT, SYNC, or controller heartbeat.
 * Independent stop and supervision required. Not a safety-rated controller.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <limits.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_heartbeat.h"
#include "canopen_ids.h"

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
    /* Signed counts per output degree, independently measured in 2A. */
    double command_gain, feedback_gain, move_deg, tolerance_deg;
    /* Raw-only functional qualification. Independently reviewed command and
     * feedback offsets are separate; no assumption of equal scale/sign. */
    bool raw_only;
    int32_t command_step_raw, feedback_step_raw;
    int32_t command_lower_raw, command_upper_raw;
    uint32_t raw_tolerance;
    uint32_t move_ms, heartbeat_ms, heartbeat_timeout_ms;
    uint32_t profile_velocity,profile_accel;
    bool controller_heartbeat_verified;
    unsigned trigger_n;
    Step trigger[MAX_STEPS];
} Profile;

/* Replace all placeholders with reviewed 2A values. Set approved last.
 * Volatile source prevents build-time removal of the locked test path. */
static const volatile Profile lab_profiles[6] = {
    [0]={.approved=false}, /* J1 */
    [1]={.approved=false}, /* J2 */
    [2]={.approved=false}, /* J3 */
    [3]={.approved=false}, /* J4 */
    [4]={.approved=false}, /* J5 */
    [5]={.approved=false}  /* J6 */
};

static Profile p;
static CanBackend bus;
static bool communication_ok = true;
static bool fault_latched;
static int32_t baseline;
static int64_t last_heartbeat;
static bool heartbeat_seen;
static bool calibration_read_only;
static uint8_t calibration_state;
static int32_t command_target[3], feedback_target[3]; /* reference, +, - */
static struct { int32_t target, expected, start, actual; int64_t peak_error;
    unsigned settled; bool ok; } moves[8];
static unsigned move_n;
static int32_t tolerance_raw;
static bool movement_active;
static bool hold_neutral=true;
static int32_t move_start, move_expected;
#ifdef DREG4J_IMAGE
#include "j2_motion_profile.h"
static int64_t relative_delta;
static bool consumer_required;
static int64_t controller_due,controller_last;
static bool service_controller(void)
{
    if(!consumer_required||!controller_due)return true;
    const int64_t t=esp_timer_get_time();
    if(t<controller_due)return true;
    CanFrame frame={0};
    if(t-controller_due>100000||
       !canopen_heartbeat_build(127,CANOPEN_HEARTBEAT_OPERATIONAL,&frame)||
       can_backend_send(&bus,&frame)!=CAN_BACKEND_OK||!can_twai_diag_clean()||
       (controller_last&&esp_timer_get_time()-controller_last>250000)){
        communication_ok=false;fault_latched=true;
        printf("D06 CONTROLLER HEARTBEAT FAULT: use independent stop NOW.\n");
        return false;
    }
    controller_last=esp_timer_get_time();
    controller_due=controller_last+100000;
    return true;
}
#endif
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

static bool valid_steps(const Step *s,unsigned n,bool trigger) {
    if (!n || n>MAX_STEPS) return false;
    for (unsigned i=0;i<n;i++) {
        /* No fault reset; absolute trigger steps only (no relative bit). */
        if ((s[i].word & (trigger ? 0x00C0U : 0x0090U)) || !s[i].status_mask ||
            !(s[i].status_mask & ALARM_BIT) || (s[i].status_expected & ALARM_BIT) ||
            (s[i].status_expected & (uint16_t)~s[i].status_mask) ||
            s[i].settle_ms>500U) return false;
    }
    return true;
}
static bool valid_profile(void) {
    return p.approved && p.node==TEST_NODE && canopen_node_id_valid(p.node) && p.mode==1 &&
        p.neutral_index==0x607AU && p.neutral_sub==0 &&
        p.initial_mask && (p.initial_mask & ALARM_BIT) && !(p.initial_status & ALARM_BIT) &&
        !(p.initial_status & (uint16_t)~p.initial_mask) &&
        p.lower_raw < p.reference_raw && p.reference_raw < p.upper_raw &&
        p.max_displacement_raw && p.hold_ms && p.hold_ms<=2000U &&
        valid_steps(p.enable,p.enable_n,false) && valid_steps(p.stop,p.stop_n,false) &&
        valid_steps(p.disable,p.disable_n,false) && valid_steps(p.trigger,p.trigger_n,true) &&
        p.heartbeat_ms>0 && p.heartbeat_ms<=2000U &&
        p.heartbeat_timeout_ms>p.heartbeat_ms && p.heartbeat_timeout_ms<=5000U &&
        p.move_ms>=120U && p.move_ms<=2000U &&
        (p.raw_only ?
            p.command_step_raw!=0 && p.feedback_step_raw!=0 &&
            p.command_lower_raw<p.command_upper_raw &&
            p.raw_tolerance>0U && p.raw_tolerance<=INT32_MAX &&
            (int64_t)p.raw_tolerance*2 < llabs((long long)p.feedback_step_raw) :
            isfinite(p.command_gain) && p.command_gain!=0.0 &&
            isfinite(p.feedback_gain) && p.feedback_gain!=0.0 &&
            isfinite(p.move_deg) && p.move_deg>0.0 && isfinite(p.tolerance_deg) &&
            p.tolerance_deg>0.0 && p.tolerance_deg<p.move_deg/2.0);
}

static bool heartbeat_frame(const CanFrame *f) {
    if (f->id!=canopen_heartbeat_id(p.node)) return true;
    record("HEARTBEAT",f);
    if(calibration_read_only){
        if(f->dlc!=1 || (f->data[0]!=4U&&f->data[0]!=0x7FU&&f->data[0]!=5U))return false;
        if(calibration_state&&calibration_state!=f->data[0])return false;
        calibration_state=f->data[0];
    }else if (f->dlc!=1 || f->data[0]!=5U) return false; /* approved operational state */
    heartbeat_seen=true; last_heartbeat=esp_timer_get_time(); return true;
}
static bool heartbeat_fresh(void) {
    return heartbeat_seen && esp_timer_get_time()-last_heartbeat <= (int64_t)p.heartbeat_timeout_ms*1000;
}
/* Reject orphan replies before a request. No retries after ambiguity. */
static bool exchange(CanFrame *tx, uint16_t index, bool write, uint8_t width, uint32_t *value) {
    CanFrame rx={0}; CanopenSdoResponse r={0};
    if (!communication_ok || (calibration_read_only && (write || tx->id!=canopen_sdo_rx_id(TEST_NODE) ||
        tx->dlc!=8U || tx->data[0]!=0x40U))) return false;
    int64_t deadline=esp_timer_get_time()+10000;
    for (;;) {
        CanBackendResult rc=can_backend_receive(&bus,&rx);
        if (rc==CAN_BACKEND_WOULD_BLOCK) break;
        if (rc!=CAN_BACKEND_OK || rx.id==canopen_sdo_tx_id(p.node) || esp_timer_get_time()>=deadline) goto fail;
        if (!heartbeat_frame(&rx)) goto fail;
    }
#ifdef DREG4J_IMAGE
    if(!service_controller())return false;
#endif
    record("TX_REQUEST",tx);
    if (can_backend_send(&bus,tx)!=CAN_BACKEND_OK) goto fail;
    record("TX_DONE_OBSERVED",tx);
    deadline=esp_timer_get_time()+RESPONSE_US;
    while (esp_timer_get_time()<deadline) {
        CanBackendResult rc=can_backend_receive(&bus,&rx);
        if (rc==CAN_BACKEND_WOULD_BLOCK) { vTaskDelay(1); continue; }
        if (rc!=CAN_BACKEND_OK) goto fail;
        if (!heartbeat_frame(&rx)) goto fail;
        if (rx.id!=canopen_sdo_tx_id(p.node)) continue;
        record("RX_OBSERVED",&rx);
        if (esp_timer_get_time()>=deadline || !canopen_sdo_parse_response(p.node,&rx,&r) || r.index!=index || r.subindex!=tx->data[3]) goto fail;
        if (r.type==CANOPEN_SDO_RESPONSE_ABORT) goto fail; /* raw abort retained */
        if (write) { if (r.type!=CANOPEN_SDO_RESPONSE_WRITE_OK) goto fail; }
        else { if (r.type!=CANOPEN_SDO_RESPONSE_READ || r.data_size!=width) goto fail; *value=r.value; }
        return true;
    }
fail:
    communication_ok=false; fault_latched=true;
    if(calibration_read_only)printf("D06 CALIBRATION READ FAILED; no writes sent. Maintain physical inhibition.\n");
    else printf("D06 TRANSPORT FAULT: use independent stop NOW; command effect unknown.\n");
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
static bool write_target(int32_t value) {
    CanFrame tx;
    return canopen_sdo_build_write_u32(p.node,0x607A,0,(uint32_t)value,&tx) && exchange(&tx,0x607A,true,0,NULL);
}
static bool round_raw(double value,int32_t *out) {
    if (!isfinite(value) || value<(double)INT32_MIN+1 || value>(double)INT32_MAX-1) return false;
    *out=(int32_t)(value+(value>=0.0?0.5:-0.5)); return true;
}
static bool calculate_targets(void) {
    int32_t neutral; memcpy(&neutral,&p.neutral_raw,sizeof neutral);
    command_target[0]=neutral; feedback_target[0]=p.reference_raw;
    if(p.raw_only){
        if(neutral<p.command_lower_raw||neutral>p.command_upper_raw)return false;
        tolerance_raw=(int32_t)p.raw_tolerance;
        for(unsigned i=1;i<=2;++i){
            int64_t direction=i==1U?1:-1;
            int64_t cmd=(int64_t)neutral+direction*p.command_step_raw;
            int64_t fb=(int64_t)p.reference_raw+direction*p.feedback_step_raw;
            if(cmd<p.command_lower_raw||cmd>p.command_upper_raw||
               fb<INT32_MIN||fb>INT32_MAX||!position_ok((int32_t)fb,p.reference_raw))return false;
            command_target[i]=(int32_t)cmd;feedback_target[i]=(int32_t)fb;
        }
        return true;
    }
    if (!round_raw(fabs(p.feedback_gain)*p.tolerance_deg,&tolerance_raw) || tolerance_raw<1) return false;
#ifdef DREG4J_IMAGE
    if(neutral<p.command_lower_raw||neutral>p.command_upper_raw)return false;
#endif
    for (unsigned i=1;i<=2;i++) {
        double angle=i==1?p.move_deg:-p.move_deg;
        if (!round_raw((double)neutral+p.command_gain*angle,&command_target[i]) ||
            !round_raw((double)p.reference_raw+p.feedback_gain*angle,&feedback_target[i]) ||
            !position_ok(feedback_target[i],p.reference_raw) || command_target[i]==neutral ||
            llabs((long long)feedback_target[i]-p.reference_raw)<=tolerance_raw) return false;
    }
#ifdef DREG4J_IMAGE
    for(unsigned i=1;i<=2;++i)
        if(command_target[i]<p.command_lower_raw||command_target[i]>p.command_upper_raw)return false;
#endif
    return command_target[1]!=command_target[2];
}
static bool await_heartbeat(void) {
    int64_t until=esp_timer_get_time()+(int64_t)p.heartbeat_timeout_ms*1000;
    while (!heartbeat_fresh() && esp_timer_get_time()<until) {
        CanFrame f; CanBackendResult rc=can_backend_receive(&bus,&f);
        if (rc==CAN_BACKEND_ERROR) return false;
        if (rc==CAN_BACKEND_WOULD_BLOCK) {vTaskDelay(1);continue;}
        if (f.id==canopen_sdo_tx_id(p.node) || !heartbeat_frame(&f)) return false;
    }
    return heartbeat_fresh();
}
static bool precheck(int32_t *position) {
    uint32_t cw=0,mode=0,neutral=0,hb=0; uint16_t st=0;
    if (!read_object(0x6040,2,&cw) || !read_object(0x6060,1,&mode) ||
        !read_object(p.neutral_index,4,&neutral) || !read_object(0x1017,2,&hb) || !sample(&st,position)) return false;
    printf("PRECHECK,cw=%04" PRIX32 ",mode=%" PRIu32 ",target=%08" PRIX32 ",status=%04X,pos=%" PRId32 "\n",cw,mode,neutral,(unsigned)st,*position);
#ifdef DREG4J_IMAGE
    uint32_t velocity,acceleration,consumers,consumer=0;
    CanFrame request;
    if(!p.profile_velocity||!p.profile_accel||!read_object(0x6081,4,&velocity)||
       !read_object(0x6083,4,&acceleration)||velocity!=p.profile_velocity||acceleration!=p.profile_accel||
       !read_object(0x1016,1,&consumers)||consumers>1U||
        (consumers&&(!canopen_sdo_build_read(p.node,0x1016,1,&request)||
                    !exchange(&request,0x1016,false,4,&consumer)))||
        (consumer&&(!p.controller_heartbeat_verified||consumer!=0x007F07D0U)))
        return false;
    consumer_required=consumer!=0U;
#endif
    return hb==p.heartbeat_ms && cw==p.initial_control && mode==p.mode && neutral==p.neutral_raw &&
        (st&p.initial_mask)==p.initial_status && !(st&ALARM_BIT) && position_ok(*position,p.reference_raw) && llabs((long long)*position-p.reference_raw)<=tolerance_raw;
}
/* A bounded wait samples position/status continuously. It is not hard real-time. */
static bool supervise(uint32_t ms,uint16_t mask,uint16_t expected,bool settling) {
    int64_t end=esp_timer_get_time()+(int64_t)ms*1000;
    uint16_t st=0; int32_t pos=0;
    do {
        int64_t next=esp_timer_get_time()+SAMPLE_PERIOD_US;
        if (!sample(&st,&pos)) return false;
        if ((st&ALARM_BIT) || !position_ok(pos,p.reference_raw) || trace_overflow || !heartbeat_fresh() ||
            (hold_neutral && llabs((long long)pos-p.reference_raw)>tolerance_raw) ||
            (movement_active && ((move_expected>move_start && (int64_t)pos< (int64_t)move_start-tolerance_raw) ||
                                 (move_expected<move_start && (int64_t)pos> (int64_t)move_start+tolerance_raw))) ||
            (!settling && (st&mask)!=expected)) {
            if (!fault_latched) printf("D06 SUPERVISION FAULT: use independent stop NOW.\n");
            fault_latched=true; return false;
        }
        if (movement_active && move_n<8) {
            int64_t error=llabs((long long)pos-move_expected);
            if (error>moves[move_n].peak_error) moves[move_n].peak_error=error;
            moves[move_n].actual=pos;
            if (error<=tolerance_raw) moves[move_n].settled++; else moves[move_n].settled=0;
        }
        while (esp_timer_get_time()<next && esp_timer_get_time()<end) vTaskDelay(1);
    } while (esp_timer_get_time()<end);
    if ((st&mask)!=expected) {
        if (!fault_latched) printf("D06 STATUS MISMATCH: use independent stop NOW.\n");
        fault_latched=true; return false;
    }
    return true;
}
static bool execute(const Step *s,unsigned n,bool recovery) {
    bool ok=true;
    for (unsigned i=0;i<n;i++) {
        if (!communication_ok || (!recovery && !heartbeat_fresh()) || !write_control(s[i].word)) return false;
        if (!supervise(s[i].settle_ms,s[i].status_mask,s[i].status_expected,true)) {
            ok=false; fault_latched=true;
            if (!recovery || !communication_ok) return false;
        }
    }
    return ok;
}
static bool move(unsigned i) {
    uint16_t st; int32_t pos;
    if (i>2 || move_n>=8 || fault_latched || !heartbeat_fresh() || !sample(&st,&pos) ||
        !heartbeat_fresh() || (st&ALARM_BIT) || !position_ok(pos,p.reference_raw)) return false;
    const Step *enabled=&p.enable[p.enable_n-1];
    const Step *trigger_end=&p.trigger[p.trigger_n-1];
    /* State at start must be the verified enable/trigger terminal state. */
    const Step *start=move_n?trigger_end:enabled;
    if ((st&start->status_mask)!=start->status_expected ||
        llabs((long long)pos-(move_n?moves[move_n-1].expected:p.reference_raw))>tolerance_raw) return false;
    move_start=pos; move_expected=feedback_target[i];
    int32_t command=command_target[i];
#ifdef DREG4J_IMAGE
    if(move_n>=4U){
        /* Application-relative, using the fresh feedback sample and the
         * verified absolute trigger. Never guess vendor relative-bit semantics. */
        relative_delta=i?(int64_t)feedback_target[i]-p.reference_raw:-relative_delta;
        int64_t expected=(int64_t)pos+relative_delta;
        if(expected<INT32_MIN||expected>INT32_MAX||
           !position_ok((int32_t)expected,p.reference_raw))return false;
        if(!round_raw((double)command_target[0]+(expected-p.reference_raw)*p.command_gain/p.feedback_gain,&command)||
           command<p.command_lower_raw||command>p.command_upper_raw)return false;
        move_expected=(int32_t)expected;
    }
#endif
    moves[move_n].target=command; moves[move_n].expected=move_expected;
    moves[move_n].start=pos; moves[move_n].actual=pos;
    movement_active=true;
    uint32_t target_readback=0;
    bool ok=write_target(command) && read_object(0x607A,4,&target_readback) &&
        target_readback==(uint32_t)command && execute(p.trigger,p.trigger_n,false) &&
        supervise(p.move_ms,trigger_end->status_mask,trigger_end->status_expected,false) &&
        moves[move_n].settled>=3;
    moves[move_n++].ok=ok; movement_active=false;
    if (!ok) fault_latched=true;
    return ok;
}

/* Read-only stationary reference capture. Never moves the actuator.
 * Repeat at independently established, externally measured reference poses
 * only under an approved physical positioning procedure. No brake release
 * or repositioning is authorized by this test. */
static void calibration_capture(void){
    const unsigned count=16U;
    struct RefSample {int32_t pos;uint32_t velocity,cw,sw,alarm;} samples[16]={0};
    uint32_t id=0,num=0,den=0,mode=0,target=0,cw=0,sw=0,alarm=0;
    unsigned n=0;
    bool ok=false;
    calibration_read_only=true;
    p.node=TEST_NODE;
    can_twai_init(&bus);
    if(!can_backend_valid(&bus))goto done;
    /* Wait for a selected-node heartbeat without sending any application frame. */
    int64_t end=esp_timer_get_time()+3500000;
    while(esp_timer_get_time()<end&&!heartbeat_seen){
        CanFrame f={0};CanBackendResult rc=can_backend_receive(&bus,&f);
        if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(rc!=CAN_BACKEND_OK||f.id==canopen_sdo_tx_id(p.node)||!heartbeat_frame(&f))goto done;
    }
    if(!heartbeat_seen||!read_object(0x2615,2,&id)||id!=TEST_NODE||
       !read_object(0x6040,2,&cw)||!read_object(0x6041,2,&sw)||
       !read_object(0x260E,2,&alarm)||!read_object(0x6060,1,&mode)||
       !read_object(0x260A,2,&num)||!read_object(0x260B,2,&den)||
       !read_object(0x607A,4,&target))goto done;
    if(!num||!den)goto done;
    /* Only previously observed inhibited raw baselines. These do not prove
     * actual torque inhibition; the independent physical condition is mandatory. */
    if(!((cw==0U||cw==2U)&&(sw==0x0414U||sw==0x0434U))||
       (calibration_state==4U?alarm!=0x20U:alarm!=0U))goto done;
    for(unsigned i=0;i<count;i++){
        uint32_t raw=0;
        struct RefSample *s=&samples[n];
        if(!read_object(0x6064,4,&raw)||
           !read_object(0x606C,2,&s->velocity)||
           !read_object(0x6040,2,&s->cw)||
           !read_object(0x6041,2,&s->sw)||
           !read_object(0x260E,2,&s->alarm))goto done;
        memcpy(&s->pos,&raw,sizeof raw);
        ++n;
        if(s->cw!=cw||s->sw!=sw||s->alarm!=alarm)goto done;
        /* Drain incoming traffic during the short intersample interval. */
        end=esp_timer_get_time()+40000;
        while(esp_timer_get_time()<end){
            CanFrame f={0};CanBackendResult rc=can_backend_receive(&bus,&f);
            if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
            if(rc!=CAN_BACKEND_OK||f.id==canopen_sdo_tx_id(p.node)||!heartbeat_frame(&f))goto done;
        }
    }
    ok=!trace_overflow;
done:
    printf("D06_REFERENCE_CONFIG,joint=%u,node=%u,state=%02X,gear_num=%" PRIu32 ",gear_den=%" PRIu32 ",requested_mode=%" PRIu32 ",cache_raw=%08" PRIX32 "\n",
        (unsigned)TEST_JOINT,(unsigned)TEST_NODE,(unsigned)calibration_state,num,den,mode,target);
    printf("CAL_SAMPLE,index,position_signed,velocity_raw,cw,sw,alarm\n");
    int32_t low=0,high=0;int64_t sum=0;
    for(unsigned i=0;i<n;i++){
        struct RefSample *s=&samples[i];
        if(!i||s->pos<low)low=s->pos;
        if(!i||s->pos>high)high=s->pos;
        sum+=s->pos;
        printf("CAL_SAMPLE,%u,%" PRId32 ",%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 ",%04" PRIX32 "\n",i+1,s->pos,s->velocity,s->cw,s->sw,s->alarm);
    }
    if(can_backend_valid(&bus))can_twai_print_status();
    printf("D06_REFERENCE,%s,samples=%u,mean_raw=%.3f,span_counts=%" PRId64 ",trace_overflow=%u\n",
        ok?"CAPTURE_COMPLETE_REVIEW_REQUIRED":"STOPPED",n,n?(double)sum/n:0.0,(int64_t)high-low,(unsigned)trace_overflow);
    printf("No angle or command scaling certified. Record independently measured output angle and measurement uncertainty with this log. No writes, no heartbeat TX, no movement authorized.\n");
    if(!ok)dump();
}
static int d06_choice(void){
    unsigned count=0;int first=0;fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(!count)continue;return count==1U?first:0;}
        if(!count)first=c;
        if(count<2U)++count;
    }
}

void app_main(void) {
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D06: BOUNDED POSITION MOVES =====\n");
    unsigned joint=TEST_JOINT;
    printf("Physical joint J%u, selected node %u\n",joint,(unsigned)TEST_NODE);
    if(joint<1U||joint>6U){printf("D06 BLOCKED: explicit reviewed joint required. No CAN initialized.\n");return;}
#ifdef DREG4REF_IMAGE
    /* Dedicated reference-only entry: the legacy 'm' motion selector is
     * unreachable in this image. No state change or motion authorization. */
    printf("DREG4REF_READY,joint=%u,node=%u\n",joint,(unsigned)TEST_NODE);
    printf("Maintain independent physical torque inhibition, verified rated supply, secured unloaded fixture and sole controller. No repositioning or brake release. Enter c to capture; otherwise cancel.\n");
    if(d06_choice()=='c')calibration_capture();
    else printf("DREG4REF_CANCELLED\n");
    return;
#endif
#ifdef DREG4J_IMAGE
    const Profile configured=J2_POSITION_PROFILE;
    p=configured;
    if(TEST_JOINT!=2U||TEST_NODE!=2U||p.raw_only||!p.profile_velocity||!p.profile_accel){
        printf("DREG4J_BLOCKED,calibrated_J2_profile_required\n");return;
    }
#else
    printf("c = stationary read-only reference capture; m = reviewed physical motion profile.\n");
    printf("For c: correct rated supply, independently verified physical torque inhibition, secured unloaded fixture, no other controller. No repositioning or brake release authorized.\n");
    int choice=d06_choice();
    if(choice=='c'){calibration_capture();return;}
    if(choice!='m'){printf("D06 CANCELLED\n");return;}
    p=lab_profiles[joint-1U];
#endif
    if (!valid_profile() || !calculate_targets()) {
        printf("D06 BLOCKED: review 2A profile and selected TEST_NODE; no CAN initialized or commands sent.\n"); return;
    }
    printf("One secured unloaded actuator, verified 1 Mbit/s, D01-D05 physical tests passed.\n");
    printf("Confirm independent stop, safe travel, brake, neutralized cached targets,\n");
    printf("approved speed/acceleration, static neutral hold and heartbeat configuration.\n");
    printf("Stop/disable sequence must be approved for normal and fault conditions.\n");
#ifdef DREG4J_IMAGE
    printf("Position demands use absolute SDO writes. A reviewed active 127 consumer is serviced only after healthy entry. No NMT, mode writes or SYNC.\n");
#else
    printf("Absolute SDO position demands only. No controller heartbeat, NMT, mode writes or SYNC.\n");
    printf("If the drive requires those for safe enable/hold/stop, do NOT arm.\n");
#endif
    printf("Confirm verified absolute trigger sequence, command/feedback mapping and physical travel limits.\n");
    printf("%s\n",p.raw_only?"Raw-count qualification only; no calibrated angular accuracy claim.":"Calibrated angle reference required.");
    printf("Type r then Enter to start eight bounded moves; anything else cancels.\n");
#ifdef DREG4J_IMAGE
    if (!test_confirm_motion()) { printf("DREG4J_END,CANCELLED\n"); return; }
#else
    if (!test_confirm_run()) { printf("D06 CANCELLED\n"); return; }
#endif
    can_twai_init(&bus);
    if (!can_backend_valid(&bus) || !precheck(&baseline) || !await_heartbeat()) {
        printf("D06 BLOCKED: precheck failed; no control writes.\n"); dump();
#ifdef DREG4J_IMAGE
        printf("DREG4J_END,BLOCKED\n");fflush(stdout);
#endif
        return;
    }
    /* No serial waits while energized. Stop/disable follows automatically. */
#ifdef DREG4J_IMAGE
    controller_due=esp_timer_get_time();
    bool enabled=service_controller()&&execute(p.enable,p.enable_n,false);
#else
    bool enabled=execute(p.enable,p.enable_n,false);
#endif
    const Step *last=&p.enable[p.enable_n-1];
    bool held=enabled && supervise(p.hold_ms,last->status_mask,last->status_expected,false);
    if (!held) fault_latched=true;
    hold_neutral=false;
    bool moved=held;
    const unsigned order[]={1,0,2,0,1,0,2,0};
    for (unsigned i=0; moved && i<sizeof order/sizeof order[0]; i++) moved=move(order[i]);
    if (!moved) { fault_latched=true; printf("D06 MOVE FAULT: apply independent stop NOW.\n"); }
    /* Use approved stop and disable only while SDO transport remains trustworthy.
     * If transport fails, the previous TX may have taken effect; operator must
     * use independent stop. No blind retries or stale-command replay. */
    bool stopped=communication_ok && execute(p.stop,p.stop_n,true);
    bool disabled=communication_ok && execute(p.disable,p.disable_n,true);
#ifdef DREG4J_IMAGE
    uint32_t speed=0;
    if(disabled&&(!read_object(0x606C,2,&speed)||(speed!=0&&speed!=1&&speed!=65535U)))
        disabled=false;
    controller_due=0;
    if(!can_twai_diag_clean())fault_latched=true;
#endif
    if (!stopped || !disabled || trace_overflow) fault_latched=true;
    if (fault_latched) printf("D06 FAULT: apply independent stop; verify physical safe state. No automatic re-arm.\n");
    printf("ENABLE,%s\nHOLD,%s\nSTOP,%s\nDISABLE,%s\n",enabled?"PASS":"FAIL",held?"PASS":"FAIL",stopped?"PASS":"UNVERIFIED",disabled?"PASS":"UNVERIFIED");
    if(p.raw_only){
        printf("MOVE_RAW,number,target_raw,expected_feedback_raw,start_raw,actual_raw,delta_raw,peak_error_raw,settled_samples,result\n");
        for(unsigned i=0;i<move_n;++i)printf("MOVE_RAW,%u,%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId64 ",%" PRId64 ",%u,%s\n",i+1,moves[i].target,moves[i].expected,moves[i].start,moves[i].actual,(int64_t)moves[i].actual-p.reference_raw,moves[i].peak_error,moves[i].settled,moves[i].ok?"PASS":"FAIL");
    }else{
        printf("MOVE,number,target_raw,expected_feedback_raw,start_raw,actual_raw,angle_deg,peak_error_raw,settled_samples,result\n");
        for (unsigned i=0;i<move_n;i++) printf("MOVE,%u,%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%.6f,%" PRId64 ",%u,%s\n",i+1,moves[i].target,moves[i].expected,moves[i].start,moves[i].actual,((double)moves[i].actual-p.reference_raw)/p.feedback_gain,moves[i].peak_error,moves[i].settled,moves[i].ok?"PASS":"FAIL");
    }
    dump();
    can_twai_print_status();
    printf("D06 SOFTWARE SEQUENCE: %s\n",fault_latched?"FAIL":"PASS");
    printf("Independent physical direction, repeatability, stop and brake evidence required for lab acceptance.\n");
    printf("%s\n",p.raw_only?"Angular calibration remains deferred.":"Independent physical angle evidence required.");
    printf("No restart or re-arm within this run. Reset only after verified safe state.\n");
#ifdef DREG4J_IMAGE
    printf("DREG4J_END,%s,absolute=%u,relative=%u\n",
           fault_latched?"FAIL":"COMPLETE",move_n<4?move_n:4,move_n<4?0:move_n-4);
    fflush(stdout);
#endif
}

#ifdef MOTOR_REGRESSION_IMAGE
/* Deliberately expose only the unchanged read-only capture in DREG. */
void reg_d06_capture(void){calibration_capture();}
#endif
