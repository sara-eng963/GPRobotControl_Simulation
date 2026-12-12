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

#define N 222U
#define RESPONSE_US 50000LL
#define CAPTURE_US 5000000LL
typedef struct {
    uint32_t count;
    int64_t first, last, min_gap, max_gap;
    CanFrame sample;
    uint16_t dlc_mask;
} Traffic;
/* Sparse bounded table: avoid exhausting ESP32 internal DRAM. */
#define TRAFFIC_SLOTS 128U
static Traffic traffic[TRAFFIC_SLOTS];
static uint16_t traffic_id[TRAFFIC_SLOTS];
static unsigned traffic_used;
static bool traffic_overflow;
static CanFrame last_other;
static int64_t last_other_us;
static unsigned attempts, tx_ok, reply_ok;
typedef struct {
    int64_t request, done, rx, preceding_us, during_us;
    CanFrame preceding, during, response;
    bool has_response;
    const char *result;
    uint32_t value, abort_code;
} Record;
static Record records[N];
static bool is_sdo(const CanFrame *f) {
    return f->id >= 0x581U && f->id <= 0x5FFU;
}
static void observe(const CanFrame *f, int64_t t) {
    unsigned slot=0;
    while (slot<traffic_used && traffic_id[slot]!=f->id) ++slot;
    if (slot==traffic_used) {
        if (traffic_used==TRAFFIC_SLOTS) { traffic_overflow=true; return; }
        traffic_id[traffic_used++]=f->id;
    }
    Traffic *s = &traffic[slot];
    if (!s->count) { s->first = t; s->min_gap = INT64_MAX; }
    else {
        int64_t gap = t - s->last;
        if (gap < s->min_gap) s->min_gap = gap;
        if (gap > s->max_gap) s->max_gap = gap;
    }
    ++s->count; s->last = t; s->sample = *f;
    s->dlc_mask |= (uint16_t)(1U << f->dlc);
    if (!is_sdo(f)) { last_other = *f; last_other_us = t; }
}
static void frame_data(const CanFrame *f) {
    for (unsigned j=0; j<f->dlc && j<8; ++j) printf("%02X",(unsigned)f->data[j]);
}
static void print_traffic(void) {
    puts("TRAFFIC,id,count,dlc_mask,first_us,last_us,min_gap_us,max_gap_us,last_data");
    for (unsigned i=0;i<traffic_used;++i) {
        Traffic *s=&traffic[i];
        if (!s->count) continue;
        printf("TRAFFIC,%03X,%" PRIu32 ",%03X,%" PRId64 ",%" PRId64 ",%" PRId64 ",%" PRId64 ",",
            (unsigned)traffic_id[i],s->count,(unsigned)s->dlc_mask,s->first,s->last,
            s->count>1?s->min_gap:0,s->max_gap);
        frame_data(&s->sample); puts("");
    }
}
/* Normal active CAN controller: no application sends here, but hardware ACKs. */
static bool drain(CanBackend *b, int64_t until, bool reject_sdo) {
    do {
        CanFrame f={0};
        CanBackendResult rc=can_backend_receive(b,&f);
        if (rc==CAN_BACKEND_ERROR) { puts("RX_BACKEND_ERROR"); return false; }
        if (rc==CAN_BACKEND_OK) {
            observe(&f,esp_timer_get_time());
            if (traffic_overflow) { puts("TRAFFIC_TABLE_OVERFLOW"); return false; }
            if (reject_sdo && is_sdo(&f)) {
                printf("UNEXPECTED_IDLE_SDO,%03X,",(unsigned)f.id); frame_data(&f); puts("");
                return false;
            }
        } else if (esp_timer_get_time()<until) vTaskDelay(1);
    } while (esp_timer_get_time()<until);
    return true;
}
static bool one(CanBackend *b, uint16_t index, unsigned width, int64_t period) {
    CanFrame tx={0}, rx={0};
    CanopenSdoResponse response={0};
    if (!canopen_sdo_build_read(TEST_NODE,index,0,&tx)) return false;
    Record *r=&records[attempts++];
    r->preceding=last_other; r->preceding_us=last_other_us;
    r->request=esp_timer_get_time();
    r->result="TX_BACKEND_ERROR";
    if (can_backend_send(b,&tx)!=CAN_BACKEND_OK) return false;
    r->done=esp_timer_get_time(); ++tx_ok;
    r->result="SDO_TIMEOUT";
    while (esp_timer_get_time()-r->done<RESPONSE_US) {
        CanBackendResult rc=can_backend_receive(b,&rx);
        if (rc==CAN_BACKEND_ERROR) { r->result="RX_BACKEND_ERROR"; return false; }
        if (rc==CAN_BACKEND_WOULD_BLOCK) { vTaskDelay(1); continue; }
        int64_t now=esp_timer_get_time();
        observe(&rx,now);
        if (traffic_overflow) { r->result="TRAFFIC_TABLE_OVERFLOW"; return false; }
        if (!is_sdo(&rx)) { r->during=rx; r->during_us=now; continue; }
        r->has_response=true; r->response=rx; r->rx=now;
        if (now-r->done>=RESPONSE_US) return false;
        if (rx.id!=canopen_sdo_tx_id(TEST_NODE)) { r->result="WRONG_ID"; return false; }
        if (!canopen_sdo_parse_response(TEST_NODE,&rx,&response)) { r->result="MALFORMED"; return false; }
        if (response.index!=index || response.subindex!=0) { r->result="WRONG_OBJECT"; return false; }
        if (response.type==CANOPEN_SDO_RESPONSE_ABORT) { r->abort_code=response.abort_code; r->result="SDO_ABORT"; return false; }
        if (response.type!=CANOPEN_SDO_RESPONSE_READ || response.data_size!=width) { r->result="WRONG_WIDTH"; return false; }
        r->value=response.value;
        if (index==0x6041U && (r->value&8U)) { r->result="DRIVE_ALARM"; return false; }
        ++reply_ok; r->result="OK";
        if (!drain(b,r->request+period,true)) { r->result="OK_REPLY_IDLE_ERROR"; return false; }
        return true;
    }
    return false;
}
static void print_records(uint16_t index) {
    CanFrame tx={0};
    if (!canopen_sdo_build_read(TEST_NODE,index,0,&tx)) return;
    printf("FIXED_REQUEST,%03X,%u,",(unsigned)tx.id,(unsigned)tx.dlc); frame_data(&tx); puts("");
    puts("ATTEMPT,seq,request_us,tx_done_us,rx_us,result,value_hex,abort_hex,prior_other_id,prior_other_us,during_other_id,during_other_us,response_id,response_data");
    for (unsigned i=0;i<attempts;++i) {
        Record *r=&records[i];
        printf("ATTEMPT,%u,%" PRId64 ",%" PRId64 ",%" PRId64 ",%s,%08" PRIX32 ",%08" PRIX32 ",",
            i+1,r->request,r->done,r->rx,r->result,r->value,r->abort_code);
        if (r->preceding_us) printf("%03X,%" PRId64 ",",(unsigned)r->preceding.id,r->preceding_us); else printf(",,");
        if (r->during_us) printf("%03X,%" PRId64 ",",(unsigned)r->during.id,r->during_us); else printf(",,");
        if (r->has_response) { printf("%03X,",(unsigned)r->response.id); frame_data(&r->response); }
        else printf(",");
        puts("");
    }
}
void app_main(void) {
    CanBackend b={0};
    printf("\n===== D01A: ACK ISOLATION / J%u NODE %u =====\n",(unsigned)TEST_JOINT,(unsigned)TEST_NODE);
    puts("READ ONLY. Independent torque inhibition and stop mandatory.");
    puts("Normal active CAN controller; no application TX until selection. No retries.");
    can_twai_init(&b);
    if (!can_backend_valid(&b) || !canopen_node_id_valid(TEST_NODE)) return;
    setvbuf(stdin,NULL,_IONBF,0);
    puts("p: 5s RX only; a: position 100ms; b: status 100ms");
    puts("x: position 200ms; y: status 200ms (interval tests only after review)");
    puts("One selection per boot. Any other non-newline key stops. Verify baseline before selection.");
    int mode;
    for (;;) {
        if (!drain(&b,esp_timer_get_time()+1000,true)) {
            puts("D01A BLOCKED: idle error"); can_twai_print_status(); return;
        }
        mode=getchar();
        if (mode==EOF) clearerr(stdin);
        else if (mode!='\r' && mode!='\n') break;
        vTaskDelay(1);
    }
    if (mode!='p' && mode!='a' && mode!='b' && mode!='x' && mode!='y') { puts("D01A CANCELLED"); return; }
    memset(traffic,0,sizeof traffic); traffic_used=0; traffic_overflow=false; last_other_us=0;
    bool ok=drain(&b,esp_timer_get_time()+CAPTURE_US,true);
    if (mode=='p' || !ok) {
        print_traffic(); can_twai_print_status();
        printf("D01A %s: %s; inspect counters; no application TX\n",mode=='p'?"P":"BASELINE",ok?"CAPTURE COMPLETE":"STOPPED");
        return;
    }
    uint16_t index=(mode=='a'||mode=='x')?0x6064U:0x6041U;
    unsigned width=index==0x6064U?4U:2U;
    int64_t period=(mode=='x'||mode=='y')?200000LL:100000LL;
    printf("D01A SESSION,%c,index=%04X,period_us=%" PRId64 ",limit=%u\n",mode,(unsigned)index,period,N);
    for (unsigned i=0;i<N && ok;++i) ok=one(&b,index,width,period);
    print_records(index); print_traffic(); can_twai_print_status();
    printf("D01A COUNTS,attempted=%u,tx_success=%u,valid_sdo=%u,planned=%u\n",attempts,tx_ok,reply_ok,N);
    printf("D01A SESSION: %s; laboratory acceptance requires clean diagnostic counters and operator baseline comparison\n",
        ok && reply_ok==N && tx_ok==N?"COMPLETE_PENDING_REVIEW":"FAIL/STOPPED");
}
