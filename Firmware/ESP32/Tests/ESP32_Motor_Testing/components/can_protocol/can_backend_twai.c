/* Shared ESP32 TWAI adapter: one owner, one immutable in-flight descriptor.
 * No ISR printing, automatic retries or SDK register access. */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_idf_version.h"
#include "can_backend_twai.h"
#include "twai_tx_policy.h"

#define CAN_BITRATE 1000000
#define RX_QUEUE_LENGTH 128
#define TX_TIMEOUT_MS 100
#define TX_QUEUE_DEPTH 4
#define TRACE_LENGTH 32
#ifndef TWAI_FAIL_RETRY_COUNT
#define TWAI_FAIL_RETRY_COUNT 0
#endif
#ifndef TWAI_DIAG_SAMPLE_PERMILL
#define TWAI_DIAG_SAMPLE_PERMILL 0
#endif

typedef struct { CanFrame frame; int64_t us; } TimedRx;
typedef struct { bool success, match; uint32_t sequence; int64_t us; } TxDone;
typedef struct { int64_t us; uint32_t flags,sequence; } BusError;
typedef struct {
    uint32_t rx_driver,rx_overflow,rx_format,rx_discard,rx_high_water,rx_stale_sdo,rx_matching_sdo;
    uint32_t error_events,ack,bit,form,stuff,arbitration,unknown,callback_drops;
    uint32_t state_changes,trace_evicted;
    int64_t last_state_us;
    uint32_t last_state_from,last_state_to;
    int64_t first_rx_loss_us;
    BusError first, recent[TRACE_LENGTH];
} Diagnostics;
typedef struct {
    CanFrame frame;
    uint32_t seq,epoch,errors_before,errors_after;
    int64_t requested,deadline,submit,submit_return,wait_return;
    esp_err_t submit_rc,fence_rc;
    TxDone done;
    bool submitted,callback_received,confirmed,owner_released;
    const char *reason;
} TxReport;

static twai_node_handle_t node;
static TaskHandle_t owner;
static QueueHandle_t rx_queue,tx_queue;
static portMUX_TYPE diag_mux=portMUX_INITIALIZER_UNLOCKED;
static Diagnostics diag;
static bool rx_quarantined;
/* Request identity is retained under diag_mux until recovery or next send. */
static CanFrame disposal_request;
static bool disposal_request_valid;
static int64_t disposal_from;
static uint32_t active_sequence;
static twai_frame_t tx_frame;
static uint8_t tx_data[8];
static TwaiTxOwnership ownership=TWAI_TX_NOT_SUBMITTED;
static bool tx_blocked, controller_disabled;
static uint32_t epoch,requests,tx_attempts,tx_successes,fence_before,fence_after,fence_fail;
static uint32_t baseline_errors,baseline_rx_loss,baseline_callbacks,baseline_state,baseline_driver_errors;
static bool epoch_valid;
static int configured_retry_count;
static uint32_t baseline_stale_sdo,baseline_matching_sdo,baseline_format,isolated_recoveries;
static TxReport last_tx,first_fault,epoch_fault;
static bool first_fault_valid,epoch_fault_valid;
static const char *tx_failure="NONE";

static bool is_owner(void) { return owner && xTaskGetCurrentTaskHandle()==owner; }
static uint32_t loss(const Diagnostics *d) { return d->rx_driver+d->rx_overflow; }
typedef struct { uint32_t loss,errors,callbacks,states,stale_sdo,matching_sdo,format; bool quarantine; } Health;
static Health health(void)
{
    portENTER_CRITICAL(&diag_mux);
    Health h={loss(&diag),diag.error_events,diag.callback_drops,diag.state_changes,
              diag.rx_stale_sdo,diag.rx_matching_sdo,diag.rx_format,rx_quarantined};
    portEXIT_CRITICAL(&diag_mux);
    return h;
}
static Diagnostics snapshot(void)
{
    portENTER_CRITICAL(&diag_mux);
    Diagnostics d=diag;
    portEXIT_CRITICAL(&diag_mux);
    return d;
}
static void quarantine(void)
{
    epoch_valid=false;
    portENTER_CRITICAL(&diag_mux);
    rx_quarantined=true;
    portEXIT_CRITICAL(&diag_mux);
}
/* Task/ISR caller holds diag_mux; discarded values are never delivered. */
static void record_discard_locked(const TimedRx *r)
{
    ++diag.rx_discard;
    if(r->frame.id>=0x580 && r->frame.id<=0x67f) {
        ++diag.rx_stale_sdo;
        if(disposal_request_valid && r->us>=disposal_from &&
           twai_sdo_discard_matches(disposal_request.id,disposal_request.dlc,disposal_request.data,
                                    r->frame.id,r->frame.dlc,r->frame.data))
            ++diag.rx_matching_sdo;
    }
}
static void discard_rx(void)
{
    TimedRx r;
    for(unsigned i=0;i<RX_QUEUE_LENGTH && xQueueReceive(rx_queue,&r,0)==pdTRUE;++i) {
        portENTER_CRITICAL(&diag_mux);
        record_discard_locked(&r);
        portEXIT_CRITICAL(&diag_mux);
    }
}

static bool error_callback(twai_node_handle_t h,const twai_error_event_data_t *e,void *ctx)
{
    (void)h;(void)ctx;
    const int64_t t=esp_timer_get_time();
    portENTER_CRITICAL_ISR(&diag_mux);
    BusError r={t,e->err_flags.val,active_sequence};
    uint32_t i=diag.error_events++;
    if(!i) diag.first=r;
    if(i>=TRACE_LENGTH) ++diag.trace_evicted;
    diag.recent[i%TRACE_LENGTH]=r;
    diag.ack+=e->err_flags.ack_err;
    diag.bit+=e->err_flags.bit_err;
    diag.form+=e->err_flags.form_err;
    diag.stuff+=e->err_flags.stuff_err;
    diag.arbitration+=e->err_flags.arb_lost;
    diag.unknown+=!e->err_flags.val;
    /* Invalidate RX immediately, before the driver delivers coalesced RX.
     * The classic ESP32 has errata affecting RX data following bus errors.
     * Single-shot arbitration failure also invalidates this strict epoch.
     * Still capture TX completion so ownership can be resolved. */
    rx_quarantined=true;
    portEXIT_CRITICAL_ISR(&diag_mux);
    return false;
}
static bool state_callback(twai_node_handle_t h,const twai_state_change_event_data_t *e,void *ctx)
{
    (void)h;(void)ctx;
    int64_t t=esp_timer_get_time();
    portENTER_CRITICAL_ISR(&diag_mux);
    if(e->old_sta!=e->new_sta) {
        ++diag.state_changes;
        diag.last_state_us=t;
        diag.last_state_from=(uint32_t)e->old_sta;
        diag.last_state_to=(uint32_t)e->new_sta;
        rx_quarantined=true;
    }
    portEXIT_CRITICAL_ISR(&diag_mux);
    return false;
}
static bool rx_callback(twai_node_handle_t h,const twai_rx_done_event_data_t *e,void *ctx)
{
    (void)e;(void)ctx;
    TimedRx r={.us=esp_timer_get_time()};
    twai_frame_t f={.buffer=r.frame.data,.buffer_len=sizeof r.frame.data};
    esp_err_t rc=twai_node_receive_from_isr(h,&f);
    if(rc!=ESP_OK) {
        portENTER_CRITICAL_ISR(&diag_mux);
        if(!loss(&diag)) diag.first_rx_loss_us=r.us;
        ++diag.rx_driver;rx_quarantined=true;
        portEXIT_CRITICAL_ISR(&diag_mux);
        return false;
    }
    if(f.header.ide || f.header.rtr || f.header.fdf ||
       f.header.dlc>8 || f.header.id>CAN_STANDARD_ID_MAX) {
        portENTER_CRITICAL_ISR(&diag_mux);
        ++diag.rx_format;
        portEXIT_CRITICAL_ISR(&diag_mux);
        return false;
    }
    r.frame.id=f.header.id;r.frame.dlc=f.header.dlc;
    portENTER_CRITICAL_ISR(&diag_mux);
    bool sink=rx_quarantined;
    if(sink) record_discard_locked(&r);
    portEXIT_CRITICAL_ISR(&diag_mux);
    if(sink) return false;
    BaseType_t wake=pdFALSE;
    if(xQueueSendFromISR(rx_queue,&r,&wake)!=pdTRUE) {
        portENTER_CRITICAL_ISR(&diag_mux);
        if(!loss(&diag)) diag.first_rx_loss_us=r.us;
        ++diag.rx_overflow;rx_quarantined=true;
        if(r.frame.id>=0x580 && r.frame.id<=0x67f) ++diag.rx_stale_sdo;
        portEXIT_CRITICAL_ISR(&diag_mux);
    } else {
        UBaseType_t depth=uxQueueMessagesWaitingFromISR(rx_queue);
        portENTER_CRITICAL_ISR(&diag_mux);
        if(depth>diag.rx_high_water) diag.rx_high_water=depth;
        portEXIT_CRITICAL_ISR(&diag_mux);
    }
    return wake==pdTRUE;
}
static bool tx_callback(twai_node_handle_t h,const twai_tx_done_event_data_t *e,void *ctx)
{
    (void)h;(void)ctx;
    TxDone d={.success=e->is_tx_success,.match=e->done_tx_frame==&tx_frame,
              .us=esp_timer_get_time()};
    portENTER_CRITICAL_ISR(&diag_mux);
    d.sequence=active_sequence;
    portEXIT_CRITICAL_ISR(&diag_mux);
    BaseType_t wake=pdFALSE;
    if(xQueueSendFromISR(tx_queue,&d,&wake)!=pdTRUE) {
        portENTER_CRITICAL_ISR(&diag_mux);
        ++diag.callback_drops;
        rx_quarantined=true;
        portEXIT_CRITICAL_ISR(&diag_mux);
    }
    return wake==pdTRUE;
}

static const char *classify_callback_error(const TxReport *r)
{
    Diagnostics d=snapshot();
    uint32_t n=r->errors_after-r->errors_before;
    if(!n || n>TRACE_LENGTH || r->errors_after>d.error_events ||
       d.error_events-r->errors_before>TRACE_LENGTH) return "TX_CALLBACK_FAILED";
    uint32_t flags=0;
    for(uint32_t i=r->errors_before;i<r->errors_after;++i) {
        BusError e=d.recent[i%TRACE_LENGTH];
        if(!e.flags || e.sequence!=r->seq || e.us<r->submit || e.us>r->done.us)
            return "TX_CALLBACK_FAILED";
        flags|=e.flags;
    }
    twai_error_flags_t f={.val=flags};
    twai_error_flags_t known={0};
    known.ack_err=known.bit_err=known.form_err=known.stuff_err=known.arb_lost=1;
    unsigned kinds=f.ack_err+f.bit_err+f.form_err+f.stuff_err+f.arb_lost;
    if(kinds!=1 || (flags & ~known.val)) return "TX_CALLBACK_FAILED";
    if(f.ack_err) return "TX_ACK_ERROR";
    if(f.bit_err) return "TX_BIT_ERROR";
    if(f.form_err) return "TX_FORM_ERROR";
    if(f.stuff_err) return "TX_STUFF_ERROR";
    return "TX_ARBITRATION_LOST";
}
static CanBackendResult fail(const char *reason)
{
    last_tx.reason=reason;
    last_tx.errors_after=health().errors;
    last_tx.owner_released=ownership!=TWAI_TX_OWNED;
    if(!first_fault_valid) { first_fault=last_tx;first_fault_valid=true; }
    if(!epoch_fault_valid) { epoch_fault=last_tx;epoch_fault_valid=true; }
    tx_failure=reason;tx_blocked=true;
    quarantine();
    return CAN_BACKEND_ERROR;
}
static const char *transport_status(twai_node_status_t *s,twai_node_record_t *r)
{
    if(!is_owner() || !node || controller_disabled ||
       twai_node_get_info(node,s,r)!=ESP_OK) return "CAN_INFO";
    if(s->state!=TWAI_ERROR_ACTIVE) return "CAN_STATE";
    if(s->tx_error_count || s->rx_error_count) return "CAN_ERROR_COUNTERS";
    Health h=health();
    if(h.quarantine || h.loss!=baseline_rx_loss) return "CAN_RX_QUARANTINE";
    if(tx_blocked || ownership==TWAI_TX_OWNED ||
       h.callbacks!=baseline_callbacks ||
       uxQueueMessagesWaiting(tx_queue) || s->tx_queue_remaining!=TX_QUEUE_DEPTH ||
       twai_node_transmit_wait_all_done(node,0)!=ESP_OK) return "CAN_TX_UNCERTAIN";
    return NULL;
}
bool can_twai_readonly_epoch_clean(void)
{
    twai_node_status_t s={0};twai_node_record_t r={0};
    if(!epoch_valid || transport_status(&s,&r)) return false;
    Health h=health();
    return twai_epoch_history_clean(h.errors,h.states,r.bus_err_num,
        baseline_errors,baseline_state,baseline_driver_errors,h.quarantine);
}
const char *can_twai_readonly_epoch_begin(void)
{
    epoch_valid=false;
    Health a=health();
    twai_node_status_t s={0};twai_node_record_t r={0};
    const char *e=transport_status(&s,&r);
    if(e) return e;
    Health b=health();
    if(a.errors!=b.errors || a.loss!=b.loss || a.callbacks!=b.callbacks ||
       a.states!=b.states || b.quarantine) return "CAN_ERRORS_DURING_QUALIFICATION";
    if(!twai_epoch_history_clean(b.errors,b.states,r.bus_err_num,
          baseline_errors,baseline_state,baseline_driver_errors,b.quarantine)) {
        quarantine();
        return "CAN_EPOCH_HISTORY_CHANGED";
    }
    ++epoch;epoch_valid=true;
    return NULL;
}

/* Shared completion engine. Ordinary calls may block on the callback
 * queue; real-time calls poll only within the absolute microsecond slot. */
static CanBackendResult transmit(const CanFrame *f,int64_t deadline,int64_t *done_us,bool timed)
{
    if(!is_owner()) return CAN_BACKEND_ERROR;
    if(tx_blocked || ownership==TWAI_TX_OWNED) return CAN_BACKEND_ERROR; // preserve fault
    int64_t start=esp_timer_get_time();
    last_tx=(TxReport){.seq=++requests,.epoch=epoch,.requested=start,.deadline=deadline,
        .submit_rc=ESP_ERR_INVALID_STATE,.fence_rc=ESP_ERR_INVALID_STATE,.reason="NONE"};
    if(f) last_tx.frame=*f;
    if(!f || f->id>CAN_STANDARD_ID_MAX || f->dlc>CAN_CLASSIC_MAX_DATA_BYTES)
        return fail("TX_INVALID_FRAME");
    if(configured_retry_count!=0 &&
       (timed || !twai_native_isolated_frame(f->id,f->dlc,f->data)))
        return fail("TX_NATIVE_MOTION_OR_COMMAND_UNQUALIFIED");
    if(!done_us || deadline<=start || (timed && deadline-start>2000))
        return fail("TX_DEADLINE_BEFORE_SUBMIT");
    if(controller_disabled || health().quarantine) return fail("TX_QUARANTINED");
    if((timed || epoch_valid) && !can_twai_readonly_epoch_clean()) return fail("TX_EPOCH_REJECTED");
    twai_node_status_t s={0};
    if(twai_node_get_info(node,&s,NULL)!=ESP_OK || s.state==TWAI_ERROR_BUS_OFF)
        return fail("TX_CONTROLLER_STATE");
    last_tx.fence_rc=twai_node_transmit_wait_all_done(node,0);
    if(uxQueueMessagesWaiting(tx_queue) || s.tx_queue_remaining!=TX_QUEUE_DEPTH ||
        last_tx.fence_rc!=ESP_OK) {
        ++fence_fail;ownership=TWAI_TX_OWNED;return fail("TX_PRE_FENCE");
    }
    if(esp_timer_get_time()>=deadline) return fail("TX_DEADLINE_BEFORE_SUBMIT");
    ++fence_before;
    memcpy(tx_data,f->data,f->dlc);
    memset(&tx_frame,0,sizeof tx_frame);
    tx_frame.header.id=f->id;tx_frame.header.dlc=f->dlc;
    tx_frame.buffer=tx_data;tx_frame.buffer_len=f->dlc;
    portENTER_CRITICAL(&diag_mux);
    active_sequence=last_tx.seq;
    disposal_request=*f;
    disposal_request_valid=twai_sdo_request(f->id,f->dlc,f->data[0]);
    disposal_from=esp_timer_get_time();
    last_tx.errors_before=diag.error_events;
    portEXIT_CRITICAL(&diag_mux);
    last_tx.submit=esp_timer_get_time();
    if(last_tx.submit>=deadline) {
        portENTER_CRITICAL(&diag_mux);active_sequence=0;portEXIT_CRITICAL(&diag_mux);
        return fail("TX_DEADLINE_BEFORE_SUBMIT");
    }
    ownership=TWAI_TX_OWNED;
    ++tx_attempts;
    last_tx.submit_rc=twai_node_transmit(node,&tx_frame,0);
    last_tx.submit_return=esp_timer_get_time();
    if(last_tx.submit_rc!=ESP_OK) return fail("TX_SUBMIT_REJECTED");
    last_tx.submitted=true;
    if(timed) {
        do {
            if(xQueueReceive(tx_queue,&last_tx.done,0)==pdTRUE) {
                last_tx.callback_received=true;break;
            }
        } while(esp_timer_get_time()<deadline);
    } else {
        int64_t remaining=deadline-esp_timer_get_time();
        if(remaining>0)
            last_tx.callback_received=xQueueReceive(tx_queue,&last_tx.done,
                pdMS_TO_TICKS((uint32_t)((remaining+999)/1000)))==pdTRUE;
    }
    last_tx.wait_return=esp_timer_get_time();
    last_tx.errors_after=health().errors;
    if(!last_tx.callback_received) return fail("TX_CALLBACK_TIMEOUT");
    if(!last_tx.done.match || last_tx.done.sequence!=last_tx.seq) {
        ++fence_fail;return fail("TX_FRAME_MISMATCH");
    }
    /* The callback is not itself a descriptor-release fence. Verify the
     * driver after it completes the ISR handoff; never overwrite while owned. */
    last_tx.fence_rc=twai_node_transmit_wait_all_done(node,0);
    if(last_tx.fence_rc!=ESP_OK || uxQueueMessagesWaiting(tx_queue) ||
        twai_node_get_info(node,&s,NULL)!=ESP_OK || s.tx_queue_remaining!=TX_QUEUE_DEPTH) {
        ++fence_fail;return fail("TX_POST_FENCE");
    }
    ownership=TWAI_TX_RELEASED;
    last_tx.owner_released=true;
    ++fence_after;
    portENTER_CRITICAL(&diag_mux);active_sequence=0;portEXIT_CRITICAL(&diag_mux);
    if(!last_tx.done.success) return fail(classify_callback_error(&last_tx));
    ++tx_successes;
    last_tx.confirmed=true;
    if(last_tx.done.us>=deadline || last_tx.wait_return>=deadline ||
       esp_timer_get_time()>=deadline) return fail("TX_DEADLINE_AFTER_SUBMIT");
    if(health().callbacks!=baseline_callbacks) return fail("TX_CALLBACK_LOSS");
    /* Physical confirmation is not an SDO response qualification. */
    if(health().errors!=last_tx.errors_before &&
       !strcmp(classify_callback_error(&last_tx),"TX_ACK_ERROR"))
        return fail("TX_ACK_RETRIED_RX_UNQUALIFIED");
    if((timed || epoch_valid) && !can_twai_readonly_epoch_clean()) return fail("TX_EPOCH_CHANGED");
    if(esp_timer_get_time()>=deadline) return fail("TX_DEADLINE_AFTER_FENCE");
    *done_us=last_tx.done.us;
    return CAN_BACKEND_OK;
}
static CanBackendResult backend_send(void *ctx,const CanFrame *f)
{
    (void)ctx;int64_t done=0;
    return transmit(f,esp_timer_get_time()+TX_TIMEOUT_MS*1000LL,&done,false);
}
static CanBackendResult receive(CanFrame *f,int64_t *us)
{
    if(!is_owner() || !f || !us) return CAN_BACKEND_ERROR;
    if(health().quarantine) { discard_rx();return CAN_BACKEND_ERROR; }
    TimedRx r;
    if(xQueueReceive(rx_queue,&r,0)!=pdTRUE) return CAN_BACKEND_WOULD_BLOCK;
    if(health().quarantine) { discard_rx();return CAN_BACKEND_ERROR; }
    *f=r.frame;*us=r.us;return CAN_BACKEND_OK;
}
static CanBackendResult backend_receive(void *ctx,CanFrame *f)
{
    (void)ctx;int64_t us;return receive(f,&us);
}
CanBackendResult can_twai_receive_timed(CanFrame *f,int64_t *us) {return receive(f,us);}
CanBackendResult can_twai_send_deadline(const CanFrame *f,int64_t deadline,int64_t *us)
{return transmit(f,deadline,us,true);}

void can_twai_init(CanBackend *backend)
{
    configASSERT(backend && !node);
    owner=xTaskGetCurrentTaskHandle();
    rx_queue=xQueueCreate(RX_QUEUE_LENGTH,sizeof(TimedRx));
    tx_queue=xQueueCreate(1,sizeof(TxDone));
    ESP_ERROR_CHECK(rx_queue && tx_queue?ESP_OK:ESP_ERR_NO_MEM);
    twai_onchip_node_config_t cfg={
        .io_cfg.tx=21,.io_cfg.rx=22,.io_cfg.quanta_clk_out=-1,.io_cfg.bus_off_indicator=-1,
        .bit_timing.bitrate=CAN_BITRATE,.bit_timing.sp_permill=TWAI_DIAG_SAMPLE_PERMILL,
#ifdef TWAI_DIAG_ACK_PROBE
        .flags.enable_self_test=1,
#ifdef TWAI_DIAG_SELF_ECHO
        .flags.enable_loopback=1,
#endif
#endif
        .fail_retry_cnt=TWAI_FAIL_RETRY_COUNT,.tx_queue_depth=TX_QUEUE_DEPTH
    };
    configured_retry_count=cfg.fail_retry_cnt;
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg,&node));
    twai_event_callbacks_t cb={.on_rx_done=rx_callback,.on_tx_done=tx_callback,
        .on_error=error_callback,.on_state_change=state_callback};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node,&cb,NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
    *backend=(CanBackend){.send=backend_send,.receive=backend_receive,
        .confirmed_cycle_required=true,.confirmed_cycle=NULL};
    puts("\nTWAI BACKEND READY");
    printf("Bitrate: %d bit/s\nTX=21 RX=22\n",CAN_BITRATE);
#ifdef TWAI_DIAG_ACK_PROBE
#ifdef TWAI_DIAG_SELF_ECHO
    puts("TWAI_ACK_PROBE,self_test=1,loopback=1,normal_ack_qualification=0");
#else
    puts("TWAI_ACK_PROBE,self_test=1,loopback=0,normal_ack_qualification=0");
#endif
#endif
    printf("TWAI_DIAG_CONFIG,sample_requested_permill=%u,tx_fence=1,retry=%d,rx_capacity=%u,idf=%d.%d.%d,owner_core=%d,strict_epoch=1,sdk_race_candidate=%d\n",
        (unsigned)TWAI_DIAG_SAMPLE_PERMILL,configured_retry_count,RX_QUEUE_LENGTH,
        ESP_IDF_VERSION_MAJOR,ESP_IDF_VERSION_MINOR,ESP_IDF_VERSION_PATCH,(int)xPortGetCoreID(),
#ifdef TWAI_SDK_RACE_CANDIDATE
        1
#else
        0
#endif
    );
}
bool can_twai_motion_transport_qualified(void)
{
    return node && configured_retry_count==0;
}
bool can_twai_diag_clean(void)
{
    twai_node_status_t s={0};twai_node_record_t r={0};
    Diagnostics d=snapshot();
    return !transport_status(&s,&r) && !r.bus_err_num && !d.error_events &&
        !loss(&d) && !d.callback_drops && !fence_fail && tx_attempts==tx_successes;
}

static const char *state_name(twai_error_state_t s)
{
    switch(s) {
    case TWAI_ERROR_ACTIVE:return "ERROR_ACTIVE";
    case TWAI_ERROR_WARNING:return "ERROR_WARNING";
    case TWAI_ERROR_PASSIVE:return "ERROR_PASSIVE";
    case TWAI_ERROR_BUS_OFF:return "BUS_OFF";
    default:return "UNKNOWN";
    }
}
static void report_tx(const char *tag,const TxReport *r)
{
    printf("%s,id=%03X,dlc=%u,data=",tag,(unsigned)r->frame.id,(unsigned)r->frame.dlc);
    for(unsigned i=0;i<r->frame.dlc && i<8;++i) printf("%02X",r->frame.data[i]);
    printf(",seq=%" PRIu32 ",epoch=%" PRIu32 ",reason=%s,submitted=%u,confirmed=%u,owner_released=%u,"
        "submit_rc=%s(0x%X),fence_rc=%s,request_us=%" PRId64 ",deadline_us=%" PRId64
        ",submit_us=%" PRId64 ",submit_return_us=%" PRId64 ",callback_received=%u,"
        "callback_success=%u,frame_matches=%u,callback_us=%" PRId64 ",wait_return_us=%" PRId64
        ",events_before=%" PRIu32 ",events_after=%" PRIu32 "\n",
        r->seq,r->epoch,r->reason?r->reason:"NONE",(unsigned)r->submitted,(unsigned)r->confirmed,
        (unsigned)r->owner_released,esp_err_to_name(r->submit_rc),(unsigned)r->submit_rc,
        esp_err_to_name(r->fence_rc),r->requested,r->deadline,r->submit,r->submit_return,
        (unsigned)r->callback_received,(unsigned)r->done.success,(unsigned)r->done.match,
        r->done.us,r->wait_return,r->errors_before,r->errors_after);
}
static void report_error(const char *tag,BusError e)
{
    twai_error_flags_t f={.val=e.flags};
    printf("%s,t_us=%" PRId64 ",flags=0x%08" PRIX32 ",arb_lost=%u,bit_err=%u,form_err=%u,stuff_err=%u,ack_err=%u,seq=%" PRIu32 "\n",
        tag,e.us,e.flags,(unsigned)f.arb_lost,(unsigned)f.bit_err,(unsigned)f.form_err,
        (unsigned)f.stuff_err,(unsigned)f.ack_err,e.sequence);
}
void can_twai_readonly_report(void)
{
    twai_node_status_t s={0};twai_node_record_t r={0};
    if(!node || twai_node_get_info(node,&s,&r)!=ESP_OK) {puts("CAN_STATUS,UNAVAILABLE");return;}
    Diagnostics d=snapshot();
    printf("CAN_STATUS,state=%s,tec=%u,rec=%u,bus_errors=%lu,rx_drops=%lu,tx_attempts=%u,tx_successes=%u,tx_failure=%s,tx_queue_free=%lu,error_events=%lu,error_trace_drops=%lu\n",
        state_name(s.state),(unsigned)s.tx_error_count,(unsigned)s.rx_error_count,
        (unsigned long)r.bus_err_num,(unsigned long)loss(&d),(unsigned)tx_attempts,(unsigned)tx_successes,
        tx_failure,(unsigned long)s.tx_queue_remaining,(unsigned long)d.error_events,(unsigned long)d.trace_evicted);
    printf("TWAI_RX_DETAIL,driver_loss=%u,queue_overflow=%u,format_rejected=%u,quarantine_discard=%u,stale_sdo=%u,high_water=%u,capacity=%u,first_loss_us=%" PRId64 "\n",
        (unsigned)d.rx_driver,(unsigned)d.rx_overflow,(unsigned)d.rx_format,(unsigned)d.rx_discard,
        (unsigned)d.rx_stale_sdo,(unsigned)d.rx_high_water,RX_QUEUE_LENGTH,d.first_rx_loss_us);
    printf("TWAI_ERROR_SUMMARY,ack=%u,bit=%u,form=%u,stuff=%u,arbitration=%u,unknown=%u,state_changes=%u,callback_drops=%u,epoch=%u,ownership=%u,quarantine=%u,trace_evicted=%u\n",
        (unsigned)d.ack,(unsigned)d.bit,(unsigned)d.form,(unsigned)d.stuff,(unsigned)d.arbitration,
        (unsigned)d.unknown,(unsigned)d.state_changes,(unsigned)d.callback_drops,(unsigned)epoch,
        (unsigned)ownership,(unsigned)health().quarantine,(unsigned)d.trace_evicted);
    if(requests) report_tx("TWAI_LAST_TX",&last_tx);
    if(first_fault_valid) report_tx("TWAI_FIRST_TX_FAULT",&first_fault);
    if(epoch_fault_valid && (!first_fault_valid || epoch_fault.seq!=first_fault.seq))
        report_tx("TWAI_EPOCH_TX_FAULT",&epoch_fault);
    if(d.state_changes) printf("TWAI_STATE_DETAIL,from=%u,to=%u,t_us=%" PRId64 "\n",
        (unsigned)d.last_state_from,(unsigned)d.last_state_to,d.last_state_us);
    if(d.error_events) {
        report_error("TWAI_FIRST_BUS_ERROR",d.first);
        uint32_t n=d.error_events<TRACE_LENGTH?d.error_events:TRACE_LENGTH;
        for(uint32_t i=d.error_events-n;i<d.error_events;++i) report_error("TWAI_BUS_ERROR",d.recent[i%TRACE_LENGTH]);
    }
    fflush(stdout);
}
void can_twai_print_status(void)
{
    twai_node_status_t s={0};twai_node_record_t r={0};
    if(!node || twai_node_get_info(node,&s,&r)!=ESP_OK) {puts("CAN_STATUS,UNAVAILABLE");return;}
    Diagnostics d=snapshot();
    printf("\n--- CAN STATUS ---\nState: %d\nTEC: %u\nREC: %u\nBus errors: %lu\nRX drops: %lu\nTX blocked: %s\n",
        (int)s.state,(unsigned)s.tx_error_count,(unsigned)s.rx_error_count,(unsigned long)r.bus_err_num,
        (unsigned long)loss(&d),tx_blocked?"YES":"NO");
    printf("TWAI_DIAG,attempts=%u,successes=%u,failure=%s,callback_drops=%lu,error_events=%lu,error_trace_drops=%lu,tx_queue_free=%lu\n",
        (unsigned)tx_attempts,(unsigned)tx_successes,tx_failure,(unsigned long)d.callback_drops,
        (unsigned long)d.error_events,(unsigned long)d.trace_evicted,(unsigned long)s.tx_queue_remaining);
    printf("TWAI_TX_FENCE,before=%u,after=%u,fail=%u\n",(unsigned)fence_before,(unsigned)fence_after,(unsigned)fence_fail);
    can_twai_readonly_report();
}

/* Explicit controller-only recovery. No automatic calls, frame replay,
 * delete/recreate, or claim about motor pending-target clearance. */
static const char *recover_controller(unsigned ack_events,bool heartbeat,int64_t deadline)
{
    const bool isolated_sdo=ack_events!=0 && !heartbeat;
    const bool attributed_ack=ack_events!=0;
    if(!is_owner() || !node || controller_disabled) return "CAN_CONTROLLER_RESET_REQUIRED";
    quarantine();discard_rx();
    twai_node_status_t s={0};
    if(twai_node_get_info(node,&s,NULL)!=ESP_OK) return "CAN_INFO";
    Health old=health();
    // Discarded SDO traffic invalidates protocol history. Do not infer
    // a fresh protocol epoch from controller-only recovery.
    if(attributed_ack) {
        if(s.state!=TWAI_ERROR_ACTIVE || !s.tx_error_count || s.rx_error_count ||
           old.errors-baseline_errors!=ack_events || old.loss!=baseline_rx_loss ||
           old.callbacks!=baseline_callbacks || old.states!=baseline_state ||
           old.format!=baseline_format ||
           (heartbeat ? old.stale_sdo!=baseline_stale_sdo :
            !twai_sdo_disposal_qualified(old.stale_sdo-baseline_stale_sdo,
                                         old.matching_sdo-baseline_matching_sdo)))
            return "CAN_ACK_RECOVERY_HEALTH";
    } else if(old.stale_sdo!=baseline_stale_sdo) return "CAN_STALE_SDO_QUARANTINE";
    bool off=s.state==TWAI_ERROR_BUS_OFF;
    bool idle=!off && twai_node_transmit_wait_all_done(node,0)==ESP_OK;
    if(!twai_recovery_allowed(ownership,!uxQueueMessagesWaiting(tx_queue),
        s.tx_queue_remaining==TX_QUEUE_DEPTH,idle,off,old.callbacks!=baseline_callbacks))
        return "CAN_TX_OWNERSHIP_UNCERTAIN";
    if(isolated_sdo) {
        /* Original response timeout plus margin. No send or acceptance of
         * stale data; the bounded reply-window assumption needs bench validation. */
        int64_t guard=esp_timer_get_time()+350000;
        do {
            vTaskDelay(1);discard_rx();
            Health q=health();
            if(q.errors!=old.errors || q.loss!=old.loss ||
               q.callbacks!=old.callbacks || q.states!=old.states || q.format!=old.format ||
               !twai_sdo_disposal_qualified(q.stale_sdo-baseline_stale_sdo,
                                            q.matching_sdo-baseline_matching_sdo))
                return "CAN_SDO_RECOVERY_GUARD";
        } while(esp_timer_get_time()<guard);
        old=health();
        if(old.errors-baseline_errors!=ack_events || old.loss!=baseline_rx_loss ||
           old.callbacks!=baseline_callbacks || old.states!=baseline_state ||
           old.format!=baseline_format ||
           !twai_sdo_disposal_qualified(old.stale_sdo-baseline_stale_sdo,
                                        old.matching_sdo-baseline_matching_sdo))
            return "CAN_SDO_RECOVERY_GUARD";
    }
    if(deadline && esp_timer_get_time()>=deadline) return "CAN_HEARTBEAT_RECOVERY_DEADLINE";
    if(off) {
        if(twai_node_recover(node)!=ESP_OK) return "CAN_RECOVERY_REJECTED";
    } else {
        /* HAL start resets error counters; the driver may retain TX, hence
         * the ownership/queue gate above. No delete or queued replay. */
        if(twai_node_disable(node)!=ESP_OK) return "CAN_DISABLE_REJECTED";
        controller_disabled=true;
        discard_rx();
        if(twai_node_enable(node)!=ESP_OK) return "CAN_ENABLE_REJECTED";
        controller_disabled=false;
    }
    int64_t end=esp_timer_get_time()+2000000;
    if(deadline && deadline<end) end=deadline;
    do {
        if(twai_node_get_info(node,&s,NULL)!=ESP_OK) return "CAN_INFO";
        if(s.state==TWAI_ERROR_ACTIVE && !s.tx_error_count && !s.rx_error_count) break;
        vTaskDelay(1);
    } while(esp_timer_get_time()<end);
    if(s.state!=TWAI_ERROR_ACTIVE || s.tx_error_count || s.rx_error_count)
        return "CAN_RECOVERY_TIMEOUT";
    /* Observe 200 ms in quarantine. No application TX. The motor service
     * subsequently requires its own full discovery and state qualification. */
    Health a=health();
    if(attributed_ack && (a.errors!=old.errors || a.loss!=old.loss ||
       a.callbacks!=old.callbacks || a.states!=old.states || a.format!=old.format ||
       a.stale_sdo!=old.stale_sdo)) return "CAN_SDO_RECOVERY_RESET_TRAFFIC";
    int64_t quiet_until=esp_timer_get_time()+200000;
    if(deadline && quiet_until>=deadline) return "CAN_HEARTBEAT_RECOVERY_DEADLINE";
    while(esp_timer_get_time()<quiet_until) {
        vTaskDelay(1);
        discard_rx();
        Health b=health();
        if(b.errors!=a.errors || b.loss!=a.loss || b.callbacks!=a.callbacks ||
            b.states!=a.states || b.format!=a.format || b.stale_sdo!=old.stale_sdo)
            return "CAN_RECOVERY_TRAFFIC_FAULT";
    }
    twai_node_record_t recovered_record={0};
    if(twai_node_get_info(node,&s,&recovered_record)!=ESP_OK || s.state!=TWAI_ERROR_ACTIVE ||
        s.tx_error_count || s.rx_error_count || s.tx_queue_remaining!=TX_QUEUE_DEPTH ||
        uxQueueMessagesWaiting(tx_queue) || twai_node_transmit_wait_all_done(node,0)!=ESP_OK)
        return "CAN_RECOVERY_READBACK";
    portENTER_CRITICAL(&diag_mux);
    bool unchanged=diag.error_events==a.errors && loss(&diag)==a.loss &&
        diag.callback_drops==a.callbacks && diag.state_changes==a.states &&
        diag.rx_stale_sdo==old.stale_sdo && diag.rx_format==a.format;
    if(unchanged) {
        baseline_rx_loss=loss(&diag);baseline_callbacks=diag.callback_drops;
        baseline_errors=diag.error_events;baseline_state=diag.state_changes;
        baseline_driver_errors=recovered_record.bus_err_num;
        baseline_stale_sdo=diag.rx_stale_sdo;
        baseline_matching_sdo=diag.rx_matching_sdo;
        baseline_format=diag.rx_format;
        disposal_request_valid=false;
        rx_quarantined=false;
    }
    portEXIT_CRITICAL(&diag_mux);
    if(!unchanged) return "CAN_RECOVERY_TRAFFIC_FAULT";
    if(deadline && esp_timer_get_time()>=deadline) {
        quarantine();return "CAN_HEARTBEAT_RECOVERY_DEADLINE";
    }
    tx_blocked=false;tx_failure="NONE";
    const char *e=can_twai_readonly_epoch_begin();
    if(e) { tx_blocked=true;quarantine();return e; }
    epoch_fault_valid=false;
    printf("TWAI_RECOVERY,TRANSPORT_REQUALIFIED,epoch=%u,no_replay=1,motor_authorization=0\n",(unsigned)epoch);
    return NULL;
}

const char *can_twai_readonly_recover(void)
{
    return recover_controller(0,false,0);
}

/* Completed pure ACK fault, including a successful native retry with
 * unqualified RX. Never resume retained TX or infer motor clearance. */
const char *can_twai_recover_isolated_sdo(const CanFrame *request)
{
    if(!is_owner() || !node || !request ||
       !twai_sdo_request(request->id,request->dlc,request->data[0]) ||
       !epoch_fault_valid || !tx_blocked || controller_disabled ||
       ownership!=TWAI_TX_RELEASED || !last_tx.owner_released ||
       !last_tx.submitted || !last_tx.callback_received ||
       !last_tx.done.match ||
       last_tx.done.sequence!=last_tx.seq || last_tx.fence_rc!=ESP_OK ||
       last_tx.frame.id!=request->id || last_tx.frame.dlc!=request->dlc ||
       memcmp(last_tx.frame.data,request->data,request->dlc))
        return "CAN_SDO_RECOVERY_OWNERSHIP_OR_REQUEST";
    const unsigned events=last_tx.errors_after-last_tx.errors_before;
    const bool reason_ok=last_tx.confirmed ?
        (!strcmp(last_tx.reason,"TX_ACK_RETRIED_RX_UNQUALIFIED") ||
         !strcmp(last_tx.reason,"TX_EPOCH_CHANGED")) :
        !strcmp(last_tx.reason,"TX_ACK_ERROR");
    twai_node_status_t s={0};twai_node_record_t rec={0};
    if(twai_node_get_info(node,&s,&rec)!=ESP_OK)
        return "CAN_SDO_RECOVERY_COUNTER";
    if(!reason_ok || !twai_ack_recovery_eligible(last_tx.confirmed,last_tx.done.success,
        !strcmp(classify_callback_error(&last_tx),"TX_ACK_ERROR"),events,
        rec.bus_err_num-baseline_driver_errors,s.state==TWAI_ERROR_ACTIVE,
        s.tx_error_count,s.rx_error_count))
        return "CAN_SDO_RECOVERY_NOT_ACK";
    printf("TWAI_SDO_RECOVERY,BEGIN,node=%u,index=%04X,sub=%u,command=%02X,seq=%u,confirmed=%u,ack_events=%u,tec=%u,retry=%d\n",
        (unsigned)(request->id-0x600U),(unsigned)(request->data[1]|(request->data[2]<<8)),
        (unsigned)request->data[3],(unsigned)request->data[0],(unsigned)last_tx.seq,
        (unsigned)last_tx.confirmed,events,(unsigned)s.tx_error_count,configured_retry_count);
    const char *e=recover_controller(events,false,0);
    if(e) {
        printf("TWAI_SDO_RECOVERY,BLOCKED,reason=%s\n",e);
        return e;
    }
    ++isolated_recoveries;
    Health h=health();
    printf("TWAI_SDO_RECOVERY,COMPLETE,count=%u,epoch=%u,stale_total=%u,matching_total=%u,no_replay=1\n",
        (unsigned)isolated_recoveries,(unsigned)epoch,(unsigned)h.stale_sdo,(unsigned)h.matching_sdo);
    return NULL;
}

/* A heartbeat has no SDO reply. Requalify only an already completed native
 * retry in the caller's idle isolated session. The old heartbeat is not
 * replayed. The caller must preserve its watchdog and motor-heartbeat age. */
const char *can_twai_recover_idle_heartbeat(void)
{
    if(!is_owner() || !node || controller_disabled || !tx_blocked ||
       !epoch_fault_valid || ownership!=TWAI_TX_RELEASED ||
       !last_tx.owner_released || !last_tx.submitted || !last_tx.callback_received ||
       !last_tx.done.match || last_tx.done.sequence!=last_tx.seq ||
       last_tx.fence_rc!=ESP_OK ||
       strcmp(last_tx.reason,"TX_ACK_RETRIED_RX_UNQUALIFIED"))
        return "CAN_HEARTBEAT_RECOVERY_NOT_CONFIRMED";
    const int64_t deadline=last_tx.done.us+350000;
    const unsigned events=last_tx.errors_after-last_tx.errors_before;
    twai_node_status_t s={0};twai_node_record_t r={0};
    if(twai_node_get_info(node,&s,&r)!=ESP_OK) return "CAN_HEARTBEAT_RECOVERY_INFO";
    Health h=health();
    if(last_tx.errors_before!=baseline_errors ||
       !twai_confirmed_heartbeat_recovery(configured_retry_count==-1,
          last_tx.frame.id,last_tx.frame.dlc,last_tx.frame.data,
          last_tx.confirmed,last_tx.done.success,
          !strcmp(classify_callback_error(&last_tx),"TX_ACK_ERROR"),events,
          r.bus_err_num-baseline_driver_errors,s.state==TWAI_ERROR_ACTIVE,
          s.tx_error_count,s.rx_error_count,h.stale_sdo==baseline_stale_sdo,
          last_tx.done.us<last_tx.deadline && last_tx.wait_return<last_tx.deadline &&
          esp_timer_get_time()<deadline))
        return "CAN_HEARTBEAT_RECOVERY_NOT_ACK";
    const char *e=recover_controller(events,true,deadline);
    if(e) return e;
    printf("TWAI_HEARTBEAT_RECOVERY,COMPLETE,seq=%u,ack_events=%u,tec=%u,epoch=%u,elapsed_us=%" PRId64 ",confirmed=1,no_replay=1,motor_authorization=0\n",
        (unsigned)last_tx.seq,events,(unsigned)s.tx_error_count,(unsigned)epoch,
        esp_timer_get_time()-last_tx.done.us);
    return NULL;
}
