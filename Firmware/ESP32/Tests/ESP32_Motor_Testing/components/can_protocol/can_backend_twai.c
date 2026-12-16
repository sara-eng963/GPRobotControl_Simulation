
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_err.h"
#include "esp_timer.h"
#include <inttypes.h>

#include "can_backend_twai.h"

#define CAN_BITRATE 1000000
#define RX_QUEUE_LENGTH 32
#define TX_TIMEOUT_MS 100
#define TX_QUEUE_DEPTH 4

/* Standalone D02 controlled transport comparison. Defaults preserve baseline. */
#ifndef TWAI_DIAG_SAMPLE_PERMILL
#define TWAI_DIAG_SAMPLE_PERMILL 0
#endif
#ifndef TWAI_DIAG_TX_FENCE
#define TWAI_DIAG_TX_FENCE 0
#endif
#if TWAI_DIAG_TX_FENCE
static unsigned fence_before, fence_after, fence_fail;
#endif

static twai_node_handle_t node;

static QueueHandle_t rx_queue;
#ifdef STUDIO_TIMED_TRANSPORT
typedef struct { CanFrame frame; int64_t us; } TimedRx;
#endif
static QueueHandle_t tx_queue;

static volatile uint32_t rx_drops = 0;
static bool tx_blocked = false;

static uint8_t tx_data[8];
static twai_frame_t tx_frame;

/* Bounded diagnostics only; no ISR printing or retry policy changes. */
typedef struct { bool success, frame_matches; int64_t time_us; } TxDone;
typedef struct { int64_t time_us; twai_error_flags_t flags; } BusError;
static QueueHandle_t error_queue;
static volatile uint32_t error_events, error_trace_drops, tx_callback_drops;
static unsigned tx_attempts, tx_successes;
static CanFrame last_tx;
static esp_err_t last_submit_rc;
static int64_t last_submit_us, last_submit_return_us, last_wait_return_us;
static TxDone last_done;
static bool last_done_received;
static const char *tx_failure = "NONE";

static bool error_callback(twai_node_handle_t handle,
    const twai_error_event_data_t *event, void *context)
{
    (void)handle; (void)context;
    BusError entry = {.time_us = esp_timer_get_time(), .flags = event->err_flags};
    BaseType_t wake = pdFALSE;
    ++error_events;
    if (xQueueSendFromISR(error_queue, &entry, &wake) != pdTRUE)
        ++error_trace_drops;
    return wake == pdTRUE;
}

/* ============== RX CALLBACK ============== */

static bool rx_callback(
    twai_node_handle_t handle,
    const twai_rx_done_event_data_t *event,
    void *context)
{
    CanFrame received = {0};

    twai_frame_t frame = {
        .buffer = received.data,
        .buffer_len = sizeof(received.data)
    };

    BaseType_t wake = pdFALSE;

    if (twai_node_receive_from_isr(handle, &frame)
            != ESP_OK) {
        rx_drops++;
        return false;
    }

    /* The repository supports standard Classical CAN. */

    if (frame.header.ide ||
        frame.header.rtr ||
        frame.header.fdf ||
        frame.header.dlc > 8 ||
        frame.header.id > CAN_STANDARD_ID_MAX) {
        return false;
    }

    received.id = (uint16_t)frame.header.id;
    received.dlc = frame.header.dlc;

#ifdef STUDIO_TIMED_TRANSPORT
    TimedRx timed = {.frame=received, .us=esp_timer_get_time()};
    if (xQueueSendFromISR(rx_queue, &timed, &wake) != pdTRUE) {
#else
    if (xQueueSendFromISR(rx_queue, &received, &wake) != pdTRUE) {
#endif
        rx_drops++;
    }

    return wake == pdTRUE;
}

/* ============== TX CALLBACK ============== */

static bool tx_callback(
    twai_node_handle_t handle,
    const twai_tx_done_event_data_t *event,
    void *context)
{
    (void)handle; (void)context;
    TxDone done = {.success = event->is_tx_success,
        .frame_matches = event->done_tx_frame == &tx_frame,
        .time_us = esp_timer_get_time()};
    BaseType_t wake = pdFALSE;
    if (xQueueSendFromISR(tx_queue, &done, &wake) != pdTRUE)
        ++tx_callback_drops;

    return wake == pdTRUE;
}

/* ============== BACKEND SEND ============== */

static CanBackendResult backend_send(
    void *context,
    const CanFrame *frame)
{
    if (frame == NULL ||
        frame->id > CAN_STANDARD_ID_MAX ||
        frame->dlc > CAN_CLASSIC_MAX_DATA_BYTES ||
        tx_blocked) {
        return CAN_BACKEND_ERROR;
    }

    #if TWAI_DIAG_TX_FENCE
    /* Do not reuse the static descriptor while the driver owns a frame. */
    if (uxQueueMessagesWaiting(tx_queue) != 0 ||
        twai_node_transmit_wait_all_done(node, 0) != ESP_OK) {
        ++fence_fail;
        tx_failure = "TX_PRE_FENCE";
        tx_blocked = true;
        return CAN_BACKEND_ERROR;
    }
    ++fence_before;
    #endif
    ++tx_attempts;
    last_tx = *frame;
    last_done = (TxDone){0};
    last_done_received = false;
    last_wait_return_us = 0;
    memcpy(tx_data, frame->data, frame->dlc);

    memset(&tx_frame, 0, sizeof(tx_frame));

    tx_frame.header.id = frame->id;
    tx_frame.header.dlc = frame->dlc;
    tx_frame.buffer = tx_data;
    tx_frame.buffer_len = frame->dlc;

    last_submit_us = esp_timer_get_time();
    last_submit_rc = twai_node_transmit(node, &tx_frame, 0);
    last_submit_return_us = esp_timer_get_time();
    if (last_submit_rc != ESP_OK) {
        tx_failure = "SUBMIT_REJECTED";
        tx_blocked = true;
        return CAN_BACKEND_ERROR;
    }
    last_done_received = xQueueReceive(tx_queue, &last_done,
        pdMS_TO_TICKS(TX_TIMEOUT_MS)) == pdTRUE;
    last_wait_return_us = esp_timer_get_time();
    if (!last_done_received || !last_done.success) {
        tx_failure = !last_done_received ? "TX_CALLBACK_TIMEOUT" : "TX_CALLBACK_FAILED";
        tx_blocked = true;
        return CAN_BACKEND_ERROR;
    }
    #if TWAI_DIAG_TX_FENCE
    /* Callback success alone is not evidence of completed driver ownership. */
    if (!last_done.frame_matches ||
        twai_node_transmit_wait_all_done(node, 0) != ESP_OK) {
        ++fence_fail;
        tx_failure = !last_done.frame_matches ? "TX_FRAME_MISMATCH" : "TX_POST_FENCE";
        tx_blocked = true;
        return CAN_BACKEND_ERROR;
    }
    ++fence_after;
    #endif
    ++tx_successes;
    return CAN_BACKEND_OK;
}

/* ============== BACKEND RECEIVE ============== */

static CanBackendResult backend_receive(
    void *context,
    CanFrame *frame)
{
    if (frame == NULL || rx_drops != 0) {
        return CAN_BACKEND_ERROR;
    }

#ifdef STUDIO_TIMED_TRANSPORT
    TimedRx r;
    if (xQueueReceive(rx_queue, &r, 0) != pdTRUE) return CAN_BACKEND_WOULD_BLOCK;
    *frame=r.frame;
#else
    if (xQueueReceive(rx_queue, frame, 0) != pdTRUE) return CAN_BACKEND_WOULD_BLOCK;
#endif
    return CAN_BACKEND_OK;
}

/* ============== INITIALIZATION ============== */

void can_twai_init(CanBackend *backend)
{
    configASSERT(backend != NULL);
    configASSERT(node == NULL);

#ifdef STUDIO_TIMED_TRANSPORT
    rx_queue = xQueueCreate(RX_QUEUE_LENGTH, sizeof(TimedRx));
#else
    rx_queue = xQueueCreate(RX_QUEUE_LENGTH, sizeof(CanFrame));
#endif

    tx_queue = xQueueCreate(
        1, sizeof(TxDone));
    error_queue = xQueueCreate(32, sizeof(BusError));

    ESP_ERROR_CHECK(
        rx_queue && tx_queue && error_queue ? ESP_OK : ESP_ERR_NO_MEM
    );

    twai_onchip_node_config_t config = {
        .io_cfg.tx = 21,
        .io_cfg.rx = 22,
        .io_cfg.quanta_clk_out = -1,
        .io_cfg.bus_off_indicator = -1,
        .bit_timing.bitrate = CAN_BITRATE,
        .bit_timing.sp_permill = TWAI_DIAG_SAMPLE_PERMILL,
#ifdef TWAI_DIAG_ACK_PROBE
        .flags.enable_self_test = 1, /* ACK not checked; standalone probes only. */
#ifdef TWAI_DIAG_SELF_ECHO
        .flags.enable_loopback = 1,
#endif
#endif
        .fail_retry_cnt = 0,
        .tx_queue_depth = TX_QUEUE_DEPTH
    };

    ESP_ERROR_CHECK(
        twai_new_node_onchip(&config, &node)
    );

    twai_event_callbacks_t callbacks = {
        .on_rx_done = rx_callback,
        .on_tx_done = tx_callback,
        .on_error = error_callback
    };

    ESP_ERROR_CHECK(
        twai_node_register_event_callbacks(
            node, &callbacks, NULL)
    );

    ESP_ERROR_CHECK(twai_node_enable(node));

    *backend = (CanBackend) {
        .context = NULL,
        .send = backend_send,
        .receive = backend_receive,
        .close = NULL,
        .confirmed_cycle_required = true,
        .confirmed_cycle = NULL
    };

    printf("\nTWAI BACKEND READY\n");
    printf("Bitrate: %d bit/s\n", CAN_BITRATE);
    printf("TX=21 RX=22\n");
#ifdef TWAI_DIAG_ACK_PROBE
#ifdef TWAI_DIAG_SELF_ECHO
    printf("TWAI_ACK_PROBE,self_test=1,loopback=1,normal_ack_qualification=0\n");
#else
    printf("TWAI_ACK_PROBE,self_test=1,loopback=0,normal_ack_qualification=0\n");
#endif
#endif
    printf("TWAI_DIAG_CONFIG,sample_requested_permill=%u,tx_fence=%u,retry=0\n",
           (unsigned)TWAI_DIAG_SAMPLE_PERMILL, (unsigned)TWAI_DIAG_TX_FENCE);
}

/* ============== DIAGNOSTICS ============== */

bool can_twai_diag_clean(void)
{
    twai_node_status_t status = {0};
    twai_node_record_t record = {0};
    if (!node || twai_node_get_info(node, &status, &record) != ESP_OK) return false;
    return (int)status.state == 0 && !status.tx_error_count && !status.rx_error_count &&
           !record.bus_err_num && !rx_drops && !tx_blocked &&
           tx_attempts == tx_successes && !strcmp(tx_failure, "NONE") &&
           !tx_callback_drops && !error_events && !error_trace_drops
#if TWAI_DIAG_TX_FENCE
           && !fence_fail
#endif
           ;
}

/* Studio read-only qualification. Historical idle bus-error counters may
 * be baselined, never reset. Any uncertain TX or lost RX remains a hard fault.
 * Caller must have no outstanding or uncertain SDO exchange. */
static bool readonly_epoch_valid;
static uint32_t readonly_bus_errors, readonly_error_events, readonly_trace_drops;

/* No outstanding transmission is allowed across a controller recovery.
 * In bus-off, wait_all_done returns INVALID_STATE, so require the historical
 * successful descriptor fences and an empty driver/callback queue instead.
 * The Studio build enables the fence; non-fenced builds refuse this operation. */
static const char *readonly_tx_quiescent(const twai_node_status_t *status)
{
    if (tx_blocked || tx_attempts != tx_successes ||
        strcmp(tx_failure, "NONE") || tx_callback_drops ||
        uxQueueMessagesWaiting(tx_queue) != 0 ||
        status->tx_queue_remaining != TX_QUEUE_DEPTH)
        return "CAN_TX_UNCERTAIN";
#if TWAI_DIAG_TX_FENCE
    if (fence_fail || fence_before != tx_attempts ||
        fence_after != tx_successes) return "CAN_TX_FENCE";
#else
    return "CAN_TX_FENCE_REQUIRED";
#endif
    if (status->state != TWAI_ERROR_BUS_OFF &&
        twai_node_transmit_wait_all_done(node, 0) != ESP_OK)
        return "CAN_TX_UNCERTAIN";
    return NULL;
}

static const char *readonly_transport_status(twai_node_status_t *status,
                                              twai_node_record_t *record)
{
    if (!node || twai_node_get_info(node, status, record) != ESP_OK)
        return "CAN_INFO";
    if (status->state != TWAI_ERROR_ACTIVE) return "CAN_STATE";
    if (status->tx_error_count || status->rx_error_count)
        return "CAN_ERROR_COUNTERS";
    if (rx_drops) return "CAN_RX_DROPS";
    return readonly_tx_quiescent(status);
}

const char *can_twai_readonly_epoch_begin(void)
{
    readonly_epoch_valid = false;
    const uint32_t events_before = error_events;
    const uint32_t drops_before = error_trace_drops;
    twai_node_status_t status = {0};
    twai_node_record_t record = {0};
    const char *reason = readonly_transport_status(&status, &record);
    if (reason) return reason;
    if (events_before != error_events || drops_before != error_trace_drops)
        return "CAN_ERRORS_DURING_QUALIFICATION";
    readonly_bus_errors = record.bus_err_num;
    readonly_error_events = events_before;
    readonly_trace_drops = drops_before;
    readonly_epoch_valid = true;
    return NULL;
}

bool can_twai_readonly_epoch_clean(void)
{
    twai_node_status_t status = {0};
    twai_node_record_t record = {0};
    return readonly_epoch_valid &&
           !readonly_transport_status(&status, &record) &&
           record.bus_err_num == readonly_bus_errors &&
           error_events == readonly_error_events &&
           error_trace_drops == readonly_trace_drops;
}

/* Compact observation only: counters and diagnostic history are not cleared. */
void can_twai_readonly_report(void)
{
    twai_node_status_t status = {0};
    twai_node_record_t record = {0};
    if (!node || twai_node_get_info(node, &status, &record) != ESP_OK) {
        puts("CAN_STATUS,UNAVAILABLE");
        return;
    }
    const char *state = "UNKNOWN";
    switch (status.state) {
        case TWAI_ERROR_ACTIVE: state = "ERROR_ACTIVE"; break;
        case TWAI_ERROR_WARNING: state = "ERROR_WARNING"; break;
        case TWAI_ERROR_PASSIVE: state = "ERROR_PASSIVE"; break;
        case TWAI_ERROR_BUS_OFF: state = "BUS_OFF"; break;
        default: break;
    }
    printf("CAN_STATUS,state=%s,tec=%u,rec=%u,bus_errors=%lu,"
           "rx_drops=%lu,tx_attempts=%u,tx_successes=%u,tx_failure=%s,"
           "tx_queue_free=%lu,error_events=%lu,error_trace_drops=%lu\n",
           state, (unsigned)status.tx_error_count, (unsigned)status.rx_error_count,
           (unsigned long)record.bus_err_num, (unsigned long)rx_drops,
           tx_attempts, tx_successes, tx_failure,
           (unsigned long)status.tx_queue_remaining, (unsigned long)error_events,
           (unsigned long)error_trace_drops);
}

/* Explicit operator request, never from the idle loop or DETECT.
 * No motor command, no new CAN frame, no clearing of software fault history. */
const char *can_twai_readonly_recover(void)
{
    readonly_epoch_valid = false;
    twai_node_status_t status = {0};
    if (!node || twai_node_get_info(node, &status, NULL) != ESP_OK)
        return "CAN_INFO";
    if (rx_drops) return "CAN_RX_DROPS";
    const char *reason = readonly_tx_quiescent(&status);
    if (reason) return reason;

    if (status.state == TWAI_ERROR_BUS_OFF) {
        if (twai_node_recover(node) != ESP_OK) return "CAN_RECOVERY_REJECTED";
    } else if (status.state != TWAI_ERROR_ACTIVE &&
               status.state != TWAI_ERROR_WARNING &&
               status.state != TWAI_ERROR_PASSIVE) {
        return "CAN_STATE";
    }

    // Only bus-off invokes the driver recovery API. Other states may
    // improve with normal bus traffic; no disable/enable or synthetic TX.
    const int64_t deadline = esp_timer_get_time() + 2000000;
    do {
        if (twai_node_get_info(node, &status, NULL) != ESP_OK)
            return "CAN_INFO";
        if (rx_drops) return "CAN_RX_DROPS";
        reason = readonly_tx_quiescent(&status);
        if (reason) return reason;
        if (status.state == TWAI_ERROR_ACTIVE &&
            !status.tx_error_count && !status.rx_error_count)
            return can_twai_readonly_epoch_begin();
        vTaskDelay(1);
    } while (esp_timer_get_time() < deadline);
    return status.state == TWAI_ERROR_BUS_OFF ? "CAN_RECOVERY_TIMEOUT" :
        status.state != TWAI_ERROR_ACTIVE ? "CAN_STATE" : "CAN_ERROR_COUNTERS";
}

void can_twai_print_status(void)
{
    twai_node_status_t status = {0};
    twai_node_record_t record = {0};

    ESP_ERROR_CHECK(
        twai_node_get_info(node, &status, &record)
    );

    printf("\n--- CAN STATUS ---\n");
    printf("State: %d\n", (int)status.state);
    printf("TEC: %u\n",
           (unsigned)status.tx_error_count);
    printf("REC: %u\n",
           (unsigned)status.rx_error_count);
    printf("Bus errors: %lu\n",
           (unsigned long)record.bus_err_num);
    printf("RX drops: %lu\n",
           (unsigned long)rx_drops);
    printf("TX blocked: %s\n",
           tx_blocked ? "YES" : "NO");
    printf("TWAI_DIAG,attempts=%u,successes=%u,failure=%s,callback_drops=%lu,error_events=%lu,error_trace_drops=%lu,tx_queue_free=%lu\n",
        tx_attempts, tx_successes, tx_failure, (unsigned long)tx_callback_drops,
        (unsigned long)error_events, (unsigned long)error_trace_drops,
        (unsigned long)status.tx_queue_remaining);
    if (tx_attempts) {
        printf("TWAI_LAST_TX,id=%03X,dlc=%u,data=", (unsigned)last_tx.id, (unsigned)last_tx.dlc);
        for (unsigned i=0; i<last_tx.dlc; ++i) printf("%02X",(unsigned)last_tx.data[i]);
        printf(",submit_rc=%s(0x%X),submit_us=%" PRId64 ",submit_return_us=%" PRId64
               ",callback_received=%u,callback_success=%u,frame_matches=%u,callback_us=%" PRId64
               ",wait_return_us=%" PRId64 "\n", esp_err_to_name(last_submit_rc),
               (unsigned)last_submit_rc,last_submit_us,last_submit_return_us,
               (unsigned)last_done_received,(unsigned)last_done.success,
               (unsigned)last_done.frame_matches,last_done.time_us,last_wait_return_us);
    }
    #if TWAI_DIAG_TX_FENCE
    printf("TWAI_TX_FENCE,before=%u,after=%u,fail=%u\n", fence_before, fence_after, fence_fail);
    #endif
    BusError entry;
    UBaseType_t pending = uxQueueMessagesWaiting(error_queue);
    while (pending-- && xQueueReceive(error_queue,&entry,0)==pdTRUE) {
        printf("TWAI_BUS_ERROR,t_us=%" PRId64 ",flags=0x%08" PRIX32
               ",arb_lost=%u,bit_err=%u,form_err=%u,stuff_err=%u,ack_err=%u\n",
               entry.time_us,(uint32_t)entry.flags.val,(unsigned)entry.flags.arb_lost,
               (unsigned)entry.flags.bit_err,(unsigned)entry.flags.form_err,
               (unsigned)entry.flags.stuff_err,(unsigned)entry.flags.ack_err);
    }
}

#ifdef STUDIO_TIMED_TRANSPORT
/* Software callback timestamps, not hardware wire timestamps. Only the
 * existing owner may call these. A timeout latches TX ownership; no retry,
 * descriptor reuse or further demand is permitted. */
CanBackendResult can_twai_receive_timed(CanFrame *frame, int64_t *rx_us)
{
    if (!frame || !rx_us || rx_drops) return CAN_BACKEND_ERROR;
    TimedRx r;
    if(xQueueReceive(rx_queue,&r,0)!=pdTRUE) return CAN_BACKEND_WOULD_BLOCK;
    *frame=r.frame; *rx_us=r.us;
    return CAN_BACKEND_OK;
}

CanBackendResult can_twai_send_deadline(const CanFrame *frame, int64_t deadline, int64_t *done_us)
{
    int64_t start=esp_timer_get_time();
    if (!frame || !done_us || frame->id>CAN_STANDARD_ID_MAX ||
        frame->dlc>CAN_CLASSIC_MAX_DATA_BYTES || tx_blocked ||
        deadline<=start || deadline-start>2000 || !can_twai_readonly_epoch_clean())
        return CAN_BACKEND_ERROR;
    if (uxQueueMessagesWaiting(tx_queue) ||
        twai_node_transmit_wait_all_done(node,0)!=ESP_OK) {
        ++fence_fail; tx_failure="RT_TX_PRE_FENCE"; tx_blocked=true;
        return CAN_BACKEND_ERROR;
    }
    if (esp_timer_get_time()>=deadline) return CAN_BACKEND_ERROR;
    ++fence_before;
    ++tx_attempts;
    last_tx=*frame; last_done=(TxDone){0}; last_done_received=false;
    last_wait_return_us=0;
    memcpy(tx_data,frame->data,frame->dlc);
    memset(&tx_frame,0,sizeof tx_frame);
    tx_frame.header.id=frame->id; tx_frame.header.dlc=frame->dlc;
    tx_frame.buffer=tx_data; tx_frame.buffer_len=frame->dlc;
    last_submit_us=esp_timer_get_time();
    if(last_submit_us>=deadline) {
        tx_failure="RT_TX_LATE_BEFORE_SUBMIT"; tx_blocked=true;
        return CAN_BACKEND_ERROR;
    }
    last_submit_rc=twai_node_transmit(node,&tx_frame,0);
    last_submit_return_us=esp_timer_get_time();
    if(last_submit_rc!=ESP_OK) {
        tx_failure="RT_TX_SUBMIT"; tx_blocked=true; return CAN_BACKEND_ERROR;
    }
    /* Nonblocking queue polling is limited to the current 2 ms slot.
     * Interrupts remain enabled. The high-resolution scheduler sleeps
     * between slots; no FreeRTOS tick-sized TX wait is used here. */
    do {
        if(xQueueReceive(tx_queue,&last_done,0)==pdTRUE) {
            last_done_received=true; last_wait_return_us=esp_timer_get_time();
            if(!last_done.success || !last_done.frame_matches ||
                twai_node_transmit_wait_all_done(node,0)!=ESP_OK ||
                last_done.time_us>=deadline || last_wait_return_us>=deadline) {
                ++fence_fail; tx_failure="RT_TX_COMPLETION"; tx_blocked=true;
                return CAN_BACKEND_ERROR;
            }
            ++fence_after; ++tx_successes;
            *done_us=last_done.time_us;
            if(!can_twai_readonly_epoch_clean() || esp_timer_get_time()>=deadline) {
                tx_failure="RT_TX_TRANSPORT"; tx_blocked=true; return CAN_BACKEND_ERROR;
            }
            return CAN_BACKEND_OK;
        }
    } while(esp_timer_get_time()<deadline);
    last_wait_return_us=esp_timer_get_time();
    tx_failure="RT_TX_TIMEOUT"; tx_blocked=true;
    return CAN_BACKEND_ERROR;
}
#endif
