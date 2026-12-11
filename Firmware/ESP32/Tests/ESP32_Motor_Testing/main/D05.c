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
static bool confirm_arm(void) {
    char line[16]; unsigned n=0; bool overflow=false;
    for (;;) {
        int c=getchar();
        if (c==EOF) { clearerr(stdin); vTaskDelay(1); continue; }
        if (c=='\r'||c=='\n') {
            if (!n && !overflow) continue;
            line[n]='\0'; return !overflow && strcmp(line,"ARM D05")==0;
        }
        if (n+1<sizeof line) line[n++]=(char)c; else overflow=true;
    }
}

void app_main(void) {
    setvbuf(stdin,NULL,_IONBF,0);
    p=lab_profile;
    printf("\n===== D05: ENABLE / STOP / DISABLE =====\n");
    if (!valid_profile()) {
        printf("D05 BLOCKED: review 2A profile; no CAN initialized or commands sent.\n"); return;
    }
    printf("One secured unloaded actuator, verified 1 Mbit/s, D01-D04 passed.\n");
    printf("Confirm independent stop, safe travel, brake, neutralized cached targets,\n");
    printf("approved speed/acceleration, static neutral hold and heartbeat configuration.\n");
    printf("Stop/disable sequence must be approved for normal and fault conditions.\n");
    printf("This test sends no heartbeat, NMT, mode/target writes or SYNC.\n");
    printf("If the drive requires those for safe enable/hold/stop, do NOT arm.\n");
    printf("Type ARM D05 to start one bounded sequence; anything else cancels.\n");
    if (!confirm_arm()) { printf("D05 CANCELLED\n"); return; }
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
