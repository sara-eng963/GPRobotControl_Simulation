#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "driver/uart.h"

#ifndef SNIFFER_UART_BAUD
#define SNIFFER_UART_BAUD 921600
#endif
#define BAUD SNIFFER_UART_BAUD
#define BATCH 128
#define PORT UART_NUM_0
#define HEADER 16
#define MAX_PAYLOAD (10 + BATCH * 17)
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


static uint8_t packet[HEADER + MAX_PAYLOAD];
static uint32_t seq, sent_frames, sent_events, uart_fail, actual_baud;

static void put16(uint8_t *p, uint16_t v) {
    p[0] = v; p[1] = v >> 8;
}
static void put32(uint8_t *p, uint32_t v) {
    for (unsigned i=0; i<4; ++i) p[i] = v >> (8*i);
}
static void put64(uint8_t *p, uint64_t v) {
    for (unsigned i=0; i<8; ++i) p[i] = v >> (8*i);
}
static uint32_t hash(uint32_t h, const uint8_t *p, size_t n) {
    while (n--) h = (h ^ *p++) * UINT32_C(16777619);
    return h;
}
/* CSN2: magic, version, type, payload length, sequence, FNV-1a.
 * All multibyte fields little endian, no native struct padding. */
static bool send_packet(uint8_t kind, uint16_t len) {
    memcpy(packet, "CSN2", 4);
    packet[4]=2; packet[5]=kind;
    put16(packet+6,len); put32(packet+8,seq++);
    put32(packet+12,hash(hash(UINT32_C(2166136261),packet+4,8),packet+HEADER,len));
    if (uart_write_bytes(PORT,packet,HEADER+len) != (int)(HEADER+len)) {
        ++uart_fail;
        return false;
    }
    return true;
}
/* Batch: base timestamp u64, count u16; each event: delta u32,
 * CAN ID + 3 flags u32, tag u8, 0..8 bytes. Error/state tags 16/32. */
static size_t encode(uint8_t *p, const Event *e, int64_t base) {
    uint32_t word;
    uint8_t tag;
    unsigned n=0;
    if (e->kind=='F') {
        word=(e->id & UINT32_C(0x1fffffff)) | ((e->flags & 7U)<<29);
        tag=e->dlc & 15U;
        n=(e->flags & 2U) ? 0U : (tag<=8U ? tag : 8U);
    } else if (e->kind=='E') {
        word=e->flags; tag=16;
    } else {
        word=(e->id & 255U) | ((e->flags & 255U)<<8); tag=32;
    }
    put32(p,(uint32_t)(e->us-base)); put32(p+4,word); p[8]=tag;
    if (n) memcpy(p+9,e->data,n);
    return 9+n;
}
static void stats(void) {
    uint32_t v[9];
    portENTER_CRITICAL(&mux);
    v[0]=frames; v[1]=errors; v[2]=state_changes; v[3]=read_fail; v[4]=queue_drops;
    portEXIT_CRITICAL(&mux);
    v[5]=sent_frames; v[6]=sent_events; v[7]=uart_fail;
    v[8]=uxQueueMessagesWaiting(queue);
    uint8_t *p=packet+HEADER;
    put64(p,esp_timer_get_time());
    for (unsigned i=0;i<9;++i) put32(p+8+4*i,v[i]);
    put32(p+44, BAUD);
    put32(p+48, actual_baud);
    send_packet(2,52);
}
/* Core 1 owns binary serialization and interrupt-driven UART.
 * Bounded work and a real scheduler delay allow IDLE1 to run. */
static void export_task(void *arg) {
    (void)arg;
    const uart_config_t u={
        .baud_rate=BAUD,.data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,.stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_APB,
    };
    ESP_ERROR_CHECK(uart_driver_install(PORT,256,8192,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(PORT,&u));
    ESP_ERROR_CHECK(uart_set_baudrate(PORT,BAUD));
    ESP_ERROR_CHECK(uart_get_baudrate(PORT,&actual_baud));
    uint8_t *p=packet+HEADER;
    int64_t next=0;
    for (;;) {
        Event e;
        if (xQueueReceive(queue,&e,pdMS_TO_TICKS(20))==pdTRUE) {
            int64_t base=e.us;
            uint16_t count=0,fc=0;
            size_t len=10;
            put64(p,base);
            do {
                len+=encode(p+len,&e,base);
                ++count;
                if (e.kind=='F') ++fc;
            } while (count<BATCH && xQueueReceive(queue,&e,0)==pdTRUE);
            put16(p+8,count);
            if (send_packet(1,(uint16_t)len)) { sent_frames+=fc; sent_events+=count; }
        }
        int64_t now=esp_timer_get_time();
        if (now>=next) {
            stats();
            next=now+1000000;
        }
        vTaskDelay(1);
    }
}
/* Core 0 allocates the TWAI interrupt. RX callbacks enqueue only.
 * No transmission API, and physical TX isolation remains required. */
static void can_task(void *arg) {
    (void)arg;
    twai_node_handle_t node=NULL;
    twai_onchip_node_config_t cfg={
        .io_cfg.tx=21,.io_cfg.rx=22,
        .io_cfg.quanta_clk_out=-1,.io_cfg.bus_off_indicator=-1,
        .bit_timing.bitrate=1000000,
        .fail_retry_cnt=0,.tx_queue_depth=1,
        .flags.enable_listen_only=1,
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg,&node));
    twai_event_callbacks_t callbacks={.on_rx_done=on_rx,.on_error=on_error,.on_state_change=on_state};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node,&callbacks,NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}
void app_main(void) {
    queue=xQueueCreate(2048,sizeof(Event));
    ESP_ERROR_CHECK(queue ? ESP_OK : ESP_ERR_NO_MEM);
    esp_log_level_set("*",ESP_LOG_ERROR);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(export_task,"can_export",4096,NULL,5,NULL,1)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(can_task,"can_rx",4096,NULL,5,NULL,0)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
