
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_timer.h"
#include "esp_err.h"

/* ================= CONFIGURATION ================= */

#define BOARD_NAME "ESP32 A"
#define CAN_BITRATE 1000000

#define REQUEST_ID 0x321
#define REPLY_ID   0x322

#define TEST_COUNT  1000
#define PERIOD_MS   20
#define DEADLINE_US 10000

#define RX_LOG_CAPACITY 2048

/* ================= DATA TYPES ================= */

typedef struct {
    uint32_t id;
    uint8_t dlc;
    bool extended;
    bool remote;
    uint8_t data[8];
    int64_t timestamp;
} rx_frame_t;

typedef struct {
    bool success;
    int64_t timestamp;
} tx_result_t;

typedef struct {
    int64_t submit_us;
    int64_t done_us;
} tx_log_t;

/* ================= GLOBAL DATA ================= */

static twai_node_handle_t node;

static QueueHandle_t rx_queue;
static QueueHandle_t tx_queue;
static QueueHandle_t cmd_queue;

static volatile uint32_t rx_drops = 0;
static bool tx_blocked = false;

static tx_log_t tx_log[TEST_COUNT];
static rx_frame_t rx_log[RX_LOG_CAPACITY];

static uint32_t latency[TEST_COUNT];
static bool seen[TEST_COUNT];

static unsigned rx_log_count;
static unsigned log_overflow;

static uint8_t tx_data[8];

static twai_frame_t tx_frame = {
    .buffer = tx_data,
    .buffer_len = 8
};

/* ================= PAYLOAD ================= */

static void make_payload(uint32_t seq, uint8_t *data)
{
    data[0] = (uint8_t)seq;
    data[1] = (uint8_t)(seq >> 8);
    data[2] = (uint8_t)(seq >> 16);
    data[3] = (uint8_t)(seq >> 24);

    data[4] = 0xA5;
    data[5] = 0x5A;
    data[6] = 0xC3;
    data[7] = 0x3C;
}

static uint32_t get_sequence(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static bool valid_pattern(const rx_frame_t *f)
{
    return !f->extended &&
           !f->remote &&
           f->dlc == 8 &&
           f->data[4] == 0xA5 &&
           f->data[5] == 0x5A &&
           f->data[6] == 0xC3 &&
           f->data[7] == 0x3C;
}

/* ================= TWAI CALLBACKS ================= */

static bool rx_callback(
    twai_node_handle_t handle,
    const twai_rx_done_event_data_t *event,
    void *context)
{
    rx_frame_t received = {0};

    twai_frame_t frame = {
        .buffer = received.data,
        .buffer_len = 8
    };

    BaseType_t wake = pdFALSE;

    if (twai_node_receive_from_isr(handle, &frame)
            == ESP_OK) {

        received.id = frame.header.id;
        received.dlc = frame.header.dlc;
        received.extended = frame.header.ide;
        received.remote = frame.header.rtr;
        received.timestamp = esp_timer_get_time();

        if (xQueueSendFromISR(
                rx_queue, &received, &wake) != pdTRUE) {
            rx_drops++;
        }
    } else {
        rx_drops++;
    }

    return wake == pdTRUE;
}

static bool tx_callback(
    twai_node_handle_t handle,
    const twai_tx_done_event_data_t *event,
    void *context)
{
    tx_result_t result = {
        .success = event->is_tx_success,
        .timestamp = esp_timer_get_time()
    };

    BaseType_t wake = pdFALSE;

    xQueueSendFromISR(tx_queue, &result, &wake);

    return wake == pdTRUE;
}

/* ================= CAN TRANSMISSION ================= */

static bool send_frame(
    uint32_t id,
    const uint8_t *data,
    int64_t *submit_us,
    int64_t *done_us)
{
    if (tx_blocked) {
        return false;
    }

    tx_frame.header.id = id;
    memcpy(tx_data, data, 8);

    *submit_us = esp_timer_get_time();

    if (twai_node_transmit(node, &tx_frame, 100)
            != ESP_OK) {
        tx_blocked = true;
        return false;
    }

    tx_result_t result;

    if (xQueueReceive(
            tx_queue, &result,
            pdMS_TO_TICKS(500)) != pdTRUE) {

        tx_blocked = true;
        return false;
    }

    *done_us = result.timestamp;

    if (!result.success) {
        tx_blocked = true;
        return false;
    }

    return true;
}

/* ================= STATUS ================= */

static void print_status(void)
{
    twai_node_status_t status = {0};
    twai_node_record_t record = {0};

    ESP_ERROR_CHECK(
        twai_node_get_info(node, &status, &record)
    );

    printf("\n--- CAN STATUS ---\n");

    printf("State: %d\n", (int)status.state);
    printf("TEC: %u\n", (unsigned)status.tx_error_count);
    printf("REC: %u\n", (unsigned)status.rx_error_count);

    printf("Bus errors: %lu\n",
           (unsigned long)record.bus_err_num);

    printf("RX queue drops: %lu\n",
           (unsigned long)rx_drops);

    printf("TX blocked: %s\n",
           tx_blocked ? "YES" : "NO");
}

/* ================= BUFFERED LOGGING ================= */

static void store_rx(const rx_frame_t *frame)
{
    if (rx_log_count < RX_LOG_CAPACITY) {
        rx_log[rx_log_count++] = *frame;
    } else {
        log_overflow++;
    }
}

static void collect_until(TickType_t until)
{
    rx_frame_t frame;

    while ((int32_t)(until - xTaskGetTickCount()) > 0) {

        if (xQueueReceive(rx_queue, &frame, 1)
                == pdTRUE) {
            store_rx(&frame);
        }
    }

    while (xQueueReceive(rx_queue, &frame, 0)
            == pdTRUE) {
        store_rx(&frame);
    }
}

static int compare_latency(const void *a, const void *b)
{
    uint32_t x = *(const uint32_t *)a;
    uint32_t y = *(const uint32_t *)b;

    return (x > y) - (x < y);
}

static void print_csv_row(
    const char *event,
    int64_t timestamp,
    uint32_t id,
    uint8_t dlc,
    const uint8_t *data,
    bool extended,
    bool remote)
{
    printf("%s,%lld,0x%03lX,%u,",
           event,
           (long long)timestamp,
           (unsigned long)id,
           (unsigned)dlc);

    for (unsigned i = 0; i < dlc && i < 8; i++) {
        printf("%02X", (unsigned)data[i]);
    }

    printf(",%u,%u\n",
           (unsigned)extended,
           (unsigned)remote);
}

static void dump_csv(unsigned sent)
{
    printf("\nCSV_BEGIN\n");
    printf("event,t_us,can_id,dlc,data_hex,extended,remote\n");

    for (unsigned i = 0; i < sent; i++) {

        uint8_t data[8];

        make_payload(i + 1, data);

        print_csv_row(
            "TX_SUBMIT",
            tx_log[i].submit_us,
            REQUEST_ID, 8, data, false, false
        );

        print_csv_row(
            "TX_DONE",
            tx_log[i].done_us,
            REQUEST_ID, 8, data, false, false
        );
    }

    for (unsigned i = 0; i < rx_log_count; i++) {

        rx_frame_t *f = &rx_log[i];

        print_csv_row(
            "RX", f->timestamp, f->id,
            f->dlc, f->data,
            f->extended, f->remote
        );
    }

    printf("CSV_END\n");
}

/* ================= E03 RELIABILITY TEST ================= */

static void run_e03(void)
{
    memset(tx_log, 0, sizeof(tx_log));
    memset(seen, 0, sizeof(seen));

    rx_log_count = 0;
    log_overflow = 0;

    unsigned sent = 0;
    unsigned slot_overruns = 0;

    uint32_t initial_drops = rx_drops;

    twai_node_status_t before = {0};
    twai_node_record_t record_before = {0};

    ESP_ERROR_CHECK(
        twai_node_get_info(node, &before, &record_before)
    );

    printf("\n===== E03 TEST START =====\n");
    printf("Transactions: %d\n", TEST_COUNT);
    printf("Period: %d ms\n", PERIOD_MS);
    printf("Reply deadline: %d us\n", DEADLINE_US);

    print_status();

    /* Allow initial serial output to clear. */
    vTaskDelay(pdMS_TO_TICKS(300));

    TickType_t period = pdMS_TO_TICKS(PERIOD_MS);
    configASSERT(period > 0);

    TickType_t slot = xTaskGetTickCount();

    /* No per-frame printing during this loop. */

    for (unsigned i = 0; i < TEST_COUNT; i++) {

        if ((int32_t)(xTaskGetTickCount() - slot) > 0) {
            slot_overruns++;
        }

        uint8_t data[8];

        make_payload(i + 1, data);

        if (!send_frame(
                REQUEST_ID,
                data,
                &tx_log[i].submit_us,
                &tx_log[i].done_us)) {
            break;
        }

        sent++;

        slot += period;

        collect_until(slot);
    }

    /* Additional window to capture late replies. */
    collect_until(
        xTaskGetTickCount() + pdMS_TO_TICKS(20)
    );

    twai_node_status_t after = {0};
    twai_node_record_t record_after = {0};

    ESP_ERROR_CHECK(
        twai_node_get_info(node, &after, &record_after)
    );

    /* Analyse buffered frames after transmission. */

    unsigned matched = 0;
    unsigned on_time = 0;
    unsigned duplicates = 0;
    unsigned wrong_id = 0;
    unsigned wrong_payload = 0;
    unsigned late = 0;

    for (unsigned i = 0; i < rx_log_count; i++) {

        rx_frame_t *f = &rx_log[i];

        if (f->id != REPLY_ID || f->extended || f->remote) {
            wrong_id++;
            continue;
        }

        if (!valid_pattern(f)) {
            wrong_payload++;
            continue;
        }

        uint32_t seq = get_sequence(f->data);

        if (seq == 0 || seq > sent) {
            wrong_payload++;
            continue;
        }

        unsigned index = seq - 1;

        int64_t dt = f->timestamp - tx_log[index].submit_us;

        if (dt < 0) {
            wrong_payload++;
            continue;
        }

        if (seen[index]) {
            duplicates++;
            continue;
        }

        seen[index] = true;

        latency[matched++] = (uint32_t)dt;

        if (dt > DEADLINE_US) {
            late++;
        } else {
            on_time++;
        }
    }

    unsigned lost = sent - matched;

    bool pass =
        sent == TEST_COUNT &&
        on_time == TEST_COUNT &&
        lost == 0 &&
        duplicates == 0 &&
        wrong_id == 0 &&
        wrong_payload == 0 &&
        late == 0 &&
        slot_overruns == 0 &&
        log_overflow == 0 &&
        rx_drops == initial_drops &&
        record_after.bus_err_num == record_before.bus_err_num &&
        after.tx_error_count == 0 &&
        after.rx_error_count == 0 &&
        !tx_blocked;

    printf("\n===== E03 RESULTS =====\n");

    printf("Requested: %d\n", TEST_COUNT);
    printf("Successfully transmitted: %u\n", sent);
    printf("Valid unique replies: %u\n", matched);
    printf("On-time replies: %u\n", on_time);
    printf("Lost: %u\n", lost);
    printf("Duplicates: %u\n", duplicates);
    printf("Wrong ID: %u\n", wrong_id);
    printf("Wrong payload: %u\n", wrong_payload);
    printf("Late replies: %u\n", late);
    printf("Slot overruns: %u\n", slot_overruns);
    printf("Log overflow: %u\n", log_overflow);

    if (matched > 0) {

        qsort(
            latency,
            matched,
            sizeof(latency[0]),
            compare_latency
        );

        double median =
            ((double)latency[(matched - 1) / 2] +
             (double)latency[matched / 2]) / 2.0;

        unsigned p99_index =
            (99 * matched + 99) / 100 - 1;

        printf("\n--- ROUND-TRIP LATENCY ---\n");

        printf("Min: %lu us\n",
               (unsigned long)latency[0]);

        printf("Median: %.1f us\n", median);

        printf("P99: %lu us\n",
               (unsigned long)latency[p99_index]);

        printf("Max: %lu us\n",
               (unsigned long)latency[matched - 1]);
    }

    print_status();

    printf("\nE03 LOCAL RESULT: %s\n",
           pass ? "PASS" : "FAIL");

    //dump_csv(sent);

    printf("\nE03 COMPLETE\n");
}

/* ================= SERIAL COMMANDS ================= */

static void console_task(void *arg)
{
    while (1) {

        int c = getchar();

        if (c == 'r' || c == 's') {
            xQueueSend(cmd_queue, &c, 0);
        }

        if (c == EOF) {
            clearerr(stdin);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ================= INITIALIZATION ================= */

void app_main(void)
{
    rx_queue = xQueueCreate(16, sizeof(rx_frame_t));
    tx_queue = xQueueCreate(4, sizeof(tx_result_t));
    cmd_queue = xQueueCreate(4, sizeof(int));

    configASSERT(rx_queue && tx_queue && cmd_queue);

    twai_onchip_node_config_t config = {
        .io_cfg.tx = 21,
        .io_cfg.rx = 22,
        .io_cfg.quanta_clk_out = -1,
        .io_cfg.bus_off_indicator = -1,
        .bit_timing.bitrate = CAN_BITRATE,
        .fail_retry_cnt = 0,
        .tx_queue_depth = 4
    };

    ESP_ERROR_CHECK(
        twai_new_node_onchip(&config, &node)
    );

    twai_event_callbacks_t callbacks = {
        .on_rx_done = rx_callback,
        .on_tx_done = tx_callback
    };

    ESP_ERROR_CHECK(
        twai_node_register_event_callbacks(
            node, &callbacks, NULL)
    );

    ESP_ERROR_CHECK(twai_node_enable(node));

    printf("\n============================\n");
    printf("%s E03 CAN TEST READY\n", BOARD_NAME);
    printf("Bitrate: %d bit/s\n", CAN_BITRATE);
    printf("Transactions: %d\n", TEST_COUNT);
    printf("Period: %d ms\n", PERIOD_MS);
    printf("r: Run reliability test\n");
    printf("s: Show CAN status\n");
    printf("============================\n");

    BaseType_t result = xTaskCreate(
        console_task, "console", 4096,
        NULL, 5, NULL
    );

    configASSERT(result == pdPASS);

    while (1) {

        int command;

        if (xQueueReceive(cmd_queue, &command, 0)
                == pdTRUE) {

            if (command == 'r') {
                run_e03();
            }

            if (command == 's') {
                print_status();
            }
        }

        rx_frame_t received;

        if (xQueueReceive(
                rx_queue, &received,
                pdMS_TO_TICKS(20)) == pdTRUE) {

            if (received.id == REQUEST_ID &&
                    valid_pattern(&received)) {

                int64_t submit_us = 0;
                int64_t done_us = 0;

                /* Silent echo: no per-frame printing. */

                send_frame(
                    REPLY_ID,
                    received.data,
                    &submit_us,
                    &done_us
                );
            }
        }
    }
}
