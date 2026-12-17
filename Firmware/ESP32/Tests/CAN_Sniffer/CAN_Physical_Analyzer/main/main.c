/* Input-only pulse recorder for a second classic ESP32. No TWAI or GPIO outputs. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <inttypes.h>
#include "esp_err.h"
#include "esp_timer.h"
#include "driver/rmt_rx.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#define SYMBOLS 192
#define BAUD 921600
#define RESOLUTION 40000000
#define QUEUE_DEPTH 32
#define IDLE_NS 12000
#define FILTER_NS 50
typedef struct {
    int64_t end_us;
    uint32_t seq;
    uint16_t n;
    uint8_t ch;
    rmt_symbol_word_t words[SYMBOLS];
} Record;
typedef struct {
    rmt_channel_handle_t handle;
    rmt_symbol_word_t buffer[SYMBOLS];
    Record record;
    uint32_t captures, idle, full, drops, arm_fail;
    uint8_t index;
} Channel;
static Channel channels[2];
static QueueHandle_t records;
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static const rmt_receive_config_t config={
    .signal_range_min_ns=FILTER_NS,.signal_range_max_ns=IDLE_NS
};
static bool done(rmt_channel_handle_t h,const rmt_rx_done_event_data_t *e,void *arg)
{
    Channel *c=arg;
    const int64_t now=esp_timer_get_time();
    BaseType_t wake=pdFALSE;
    size_t n=e->num_symbols;
    if(n>SYMBOLS) n=SYMBOLS;
    bool low=false;
    for(size_t i=0;i<n;++i) {
        const rmt_symbol_word_t w=e->received_symbols[i];
        if((w.duration0&&!w.level0)||(w.duration1&&!w.level1)) {low=true;break;}
    }
    portENTER_CRITICAL_ISR(&mux);
    if(n>=SYMBOLS) ++c->full;
    uint32_t seq=low?++c->captures:0;
    if(!low) ++c->idle;
    portEXIT_CRITICAL_ISR(&mux);
    if(low) {
        Record *r=&c->record;
        r->end_us=now;r->seq=seq;r->ch=c->index;r->n=(uint16_t)n;
        memcpy(r->words,e->received_symbols,n*sizeof(rmt_symbol_word_t));
        if(xQueueSendFromISR(records,r,&wake)!=pdTRUE) {
            portENTER_CRITICAL_ISR(&mux);++c->drops;portEXIT_CRITICAL_ISR(&mux);
        }
    }
    /* Public API permits ISR rearming. The driver is back in ENABLE before callback.
     * There is still a blind interval between bursts; this is not a continuous analyzer. */
    if(rmt_receive(h,c->buffer,sizeof c->buffer,&config)!=ESP_OK) {
        portENTER_CRITICAL_ISR(&mux);++c->arm_fail;portEXIT_CRITICAL_ISR(&mux);
    }
    return wake==pdTRUE;
}
static char line[128+SYMBOLS*9];
static uint32_t uart_fail;
static void emit(size_t n)
{
    if(n>=sizeof line || uart_write_bytes(UART_NUM_0,line,n)!=(int)n) ++uart_fail;
}
static void report(void)
{
    uint32_t a[2][5];
    portENTER_CRITICAL(&mux);
    for(unsigned i=0;i<2;++i) {
        a[i][0]=channels[i].captures;a[i][1]=channels[i].idle;
        a[i][2]=channels[i].full;a[i][3]=channels[i].drops;a[i][4]=channels[i].arm_fail;
    }
    portEXIT_CRITICAL(&mux);
    int n=snprintf(line,sizeof line,
       "STAT,us=%" PRId64 ",tx=%u,rx=%u,tx_idle=%u,rx_idle=%u,tx_full=%u,rx_full=%u,tx_drop=%u,rx_drop=%u,tx_arm_fail=%u,rx_arm_fail=%u,uart_fail=%u,queued=%u\n",
       esp_timer_get_time(),(unsigned)a[0][0],(unsigned)a[1][0],(unsigned)a[0][1],(unsigned)a[1][1],
       (unsigned)a[0][2],(unsigned)a[1][2],(unsigned)a[0][3],(unsigned)a[1][3],
       (unsigned)a[0][4],(unsigned)a[1][4],(unsigned)uart_fail,(unsigned)uxQueueMessagesWaiting(records));
    if(n>0) emit((size_t)n);
}
void app_main(void)
{
    records=xQueueCreate(QUEUE_DEPTH,sizeof(Record));
    ESP_ERROR_CHECK(records?ESP_OK:ESP_ERR_NO_MEM);
    /* No pin drives the CAN signals. Only the existing UART console exports data. */
    const uart_config_t u={
        .baud_rate=BAUD,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_APB
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0,256,8192,0,NULL,0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0,&u));
    ESP_ERROR_CHECK(uart_set_baudrate(UART_NUM_0,BAUD));
    uint32_t actual=0;
    ESP_ERROR_CHECK(uart_get_baudrate(UART_NUM_0,&actual));
    uint32_t res[2]={0};
    for(unsigned i=0;i<2;++i) {
        Channel *c=&channels[i];c->index=i;
        rmt_rx_channel_config_t cfg={
            .gpio_num=i?33:32,.clk_src=RMT_CLK_SRC_APB,.resolution_hz=RESOLUTION,
            .mem_block_symbols=SYMBOLS
        };
        ESP_ERROR_CHECK(rmt_new_rx_channel(&cfg,&c->handle));
        ESP_ERROR_CHECK(rmt_get_channel_resolution(c->handle,&res[i]));
        const rmt_rx_event_callbacks_t cb={.on_recv_done=done};
        ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(c->handle,&cb,c));
        ESP_ERROR_CHECK(rmt_enable(c->handle));
    }
    int n=snprintf(line,sizeof line,
        "ANALYZER,version=1,tx_gpio=32,rx_gpio=33,tx_hz=%u,rx_hz=%u,idle_ns=%u,filter_ns=%u,uart=%u,capacity=%u,input_only=1\n",
        (unsigned)res[0],(unsigned)res[1],IDLE_NS,FILTER_NS,(unsigned)actual,SYMBOLS);
    if(n>0) emit((size_t)n);
    for(unsigned i=0;i<2;++i)
        ESP_ERROR_CHECK(rmt_receive(channels[i].handle,channels[i].buffer,sizeof channels[i].buffer,&config));
    static Record r;
    int64_t next=0;
    for(;;) {
        if(xQueueReceive(records,&r,pdMS_TO_TICKS(20))==pdTRUE) {
            n=snprintf(line,sizeof line,"PULSE,%s,%u,%" PRId64 ",%u",
                r.ch?"RX":"TX",(unsigned)r.seq,r.end_us,(unsigned)r.n);
            if(n<0) continue;
            size_t used=(size_t)n;
            for(unsigned i=0;i<r.n && used+10<sizeof line;++i) {
                n=snprintf(line+used,sizeof line-used,",%08" PRIx32,r.words[i].val);
                if(n!=9) break;
                used+=9;
            }
            line[used++]='\n';emit(used);
        }
        if(esp_timer_get_time()>=next) {report();next=esp_timer_get_time()+1000000;}
    }
}
