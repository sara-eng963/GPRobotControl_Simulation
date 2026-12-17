#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

/* Standalone passive logger. No TX API is called anywhere. Physically
 * disconnect GPIO21 from transceiver TXD and hold TXD recessive (3.3 V). */
typedef struct {
    int64_t us;
    uint32_t id, flags;
    uint8_t kind, dlc, data[8];
} Event;
static QueueHandle_t queue;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t frames, errors, state_changes, read_fail, queue_drops;

static bool enqueue(const Event *e)
{
    BaseType_t wake = pdFALSE;
    if (xQueueSendFromISR(queue, e, &wake) != pdTRUE) {
        portENTER_CRITICAL_ISR(&mux);
        ++queue_drops;
        portEXIT_CRITICAL_ISR(&mux);
    }
    return wake == pdTRUE;
}

static bool on_rx(twai_node_handle_t node, const twai_rx_done_event_data_t *event, void *ctx)
{
    (void)event; (void)ctx;
    Event e = {.us = esp_timer_get_time(), .kind = 'F'};
    twai_frame_t f = {.buffer = e.data, .buffer_len = sizeof(e.data)};
    if (twai_node_receive_from_isr(node, &f) != ESP_OK) {
        portENTER_CRITICAL_ISR(&mux); ++read_fail; portEXIT_CRITICAL_ISR(&mux);
        return false;
    }
    e.id = f.header.id;
    e.dlc = f.header.dlc;
    e.flags = (f.header.ide ? 1U : 0U) | (f.header.rtr ? 2U : 0U) | (f.header.fdf ? 4U : 0U);
    portENTER_CRITICAL_ISR(&mux); ++frames; portEXIT_CRITICAL_ISR(&mux);
    return enqueue(&e);
}

static bool on_error(twai_node_handle_t node, const twai_error_event_data_t *event, void *ctx)
{
    (void)node; (void)ctx;
    Event e = {.us = esp_timer_get_time(), .kind = 'E', .flags = event->err_flags.val};
    portENTER_CRITICAL_ISR(&mux); ++errors; portEXIT_CRITICAL_ISR(&mux);
    return enqueue(&e);
}

static bool on_state(twai_node_handle_t node, const twai_state_change_event_data_t *event, void *ctx)
{
    (void)node; (void)ctx;
    Event e = {.us = esp_timer_get_time(), .kind = 'S', .id = event->old_sta, .flags = event->new_sta};
    portENTER_CRITICAL_ISR(&mux); ++state_changes; portEXIT_CRITICAL_ISR(&mux);
    return enqueue(&e);
}

void app_main(void)
{
    queue = xQueueCreate(512, sizeof(Event));
    ESP_ERROR_CHECK(queue ? ESP_OK : ESP_ERR_NO_MEM);
    twai_node_handle_t node = NULL;
    twai_onchip_node_config_t cfg = {
        .io_cfg.tx = 21, .io_cfg.rx = 22,
        .io_cfg.quanta_clk_out = -1, .io_cfg.bus_off_indicator = -1,
        .bit_timing.bitrate = 1000000,
        .fail_retry_cnt = 0, .tx_queue_depth = 1,
        .flags.enable_listen_only = 1,
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &node));
    twai_event_callbacks_t callbacks = {.on_rx_done = on_rx, .on_error = on_error, .on_state_change = on_state};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &callbacks, NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
    puts("SNIFFER_READY,bitrate=1000000,rx=22,listen_only=1,tx_api_calls=0");
    int64_t next = esp_timer_get_time() + 1000000;
    for (;;) {
        Event e;
        if (xQueueReceive(queue, &e, pdMS_TO_TICKS(20)) == pdTRUE) {
            if (e.kind == 'F') {
                char hex[17];
                static const char digits[] = "0123456789ABCDEF";
                unsigned n = (e.flags & 2U) ? 0U : (e.dlc <= 8U ? e.dlc : 8U);
                for (unsigned i=0; i<n; ++i) { hex[2*i]=digits[e.data[i]>>4]; hex[2*i+1]=digits[e.data[i]&15]; }
                hex[2*n] = 0;
                printf("F,%" PRId64 ",%03" PRIX32 ",%u,%s,%" PRIu32 "\n", e.us,e.id,(unsigned)e.dlc,hex,e.flags);
            } else if (e.kind == 'E') {
                printf("E,%" PRId64 ",%08" PRIX32 "\n",e.us,e.flags);
            } else {
                printf("S,%" PRId64 ",%" PRIu32 ",%" PRIu32 "\n",e.us,e.id,e.flags);
            }
        }
        int64_t now = esp_timer_get_time();
        if (now >= next) {
            uint32_t f, er, st, r, d;
            portENTER_CRITICAL(&mux); f=frames; er=errors; st=state_changes; r=read_fail; d=queue_drops; portEXIT_CRITICAL(&mux);
            printf("STAT,%" PRId64 ",frames=%" PRIu32 ",errors=%" PRIu32 ",state_changes=%" PRIu32 ",read_fail=%" PRIu32 ",queue_drops=%" PRIu32 "\n", now,f,er,st,r,d);
            fflush(stdout);
            next=now+1000000;
        }
    }
}
