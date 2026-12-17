/* Standalone read-only J6 comparison. No Studio code or motion commands. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <inttypes.h>
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#ifdef COMPARE_LEGACY
#include "driver/twai.h"
#define DRIVER_NAME "legacy"
#else
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#define DRIVER_NAME "modern"
#endif

#define NODE 6
#define ATTEMPTS 222
#define PERIOD_US 100000
#define RESPONSE_US 50000
typedef struct {
    int64_t us;
    uint32_t id;
    uint8_t dlc, data[8];
    bool extended, remote;
} Frame;
static unsigned attempts, confirmed, valid, faults, rx_count;
static uint32_t fault_flags;
static unsigned last_hb;
static int64_t hb_us;
static bool pending, tx_done, tx_ok, matched;
static uint16_t expected_index;
static uint8_t expected_sub;
static int64_t started, reply_us;
static uint32_t reply_value;

#ifdef COMPARE_LEGACY
static void init_driver(void)
{
    twai_general_config_t g=TWAI_GENERAL_CONFIG_DEFAULT(21,22,TWAI_MODE_NORMAL);
    g.tx_queue_len=4;
    g.rx_queue_len=128;
    g.alerts_enabled=TWAI_ALERT_ALL;
    twai_timing_config_t t=TWAI_TIMING_CONFIG_1MBITS();
    twai_filter_config_t f=TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_ERROR_CHECK(twai_driver_install(&g,&t,&f));
    ESP_ERROR_CHECK(twai_start());
    printf("TIMING,legacy_1M_macro,brp=%u,tseg1=%u,tseg2=%u,sjw=%u\n",
           (unsigned)t.brp,(unsigned)t.tseg_1,(unsigned)t.tseg_2,(unsigned)t.sjw);
}
static esp_err_t submit(const uint8_t *data)
{
    twai_message_t m={.identifier=0x600+NODE,.data_length_code=8,.ss=1};
    memcpy(m.data,data,8);
    return twai_transmit(&m,0);
}
static void status(void)
{
    twai_status_info_t s={0};
    if(twai_get_status_info(&s)!=ESP_OK) {puts("STATUS,UNAVAILABLE");return;}
    printf("STATUS,state=%u,tec=%u,rec=%u,bus_errors=%u,tx_failed=%u,rx_missed=%u,rx_overrun=%u,arb_lost=%u\n",
        (unsigned)s.state,(unsigned)s.tx_error_counter,(unsigned)s.rx_error_counter,
        (unsigned)s.bus_error_count,(unsigned)s.tx_failed_count,(unsigned)s.rx_missed_count,
        (unsigned)s.rx_overrun_count,(unsigned)s.arb_lost_count);
}
#else
typedef struct { unsigned kind; uint32_t flags; Frame frame; } Event;
static QueueHandle_t events;
static twai_node_handle_t node;
static twai_frame_t tx;
static uint8_t tx_data[8];
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static unsigned drops;
static bool enqueue(const Event *e)
{
    BaseType_t wake=pdFALSE;
    if(xQueueSendFromISR(events,e,&wake)!=pdTRUE) {
        portENTER_CRITICAL_ISR(&mux);++drops;portEXIT_CRITICAL_ISR(&mux);
    }
    return wake==pdTRUE;
}
static bool rx_cb(twai_node_handle_t h,const twai_rx_done_event_data_t *e,void *ctx)
{
    (void)e;(void)ctx;
    Event x={.kind=1};
    twai_frame_t f={.buffer=x.frame.data,.buffer_len=8};
    x.frame.us=esp_timer_get_time();
    if(twai_node_receive_from_isr(h,&f)!=ESP_OK) {x.kind=4;return enqueue(&x);}
    x.frame.id=f.header.id;x.frame.dlc=f.header.dlc;
    x.frame.extended=f.header.ide;x.frame.remote=f.header.rtr;
    if(f.header.fdf) x.kind=4;
    return enqueue(&x);
}
static bool tx_cb(twai_node_handle_t h,const twai_tx_done_event_data_t *e,void *ctx)
{
    (void)h;(void)ctx;
    Event x={.kind=2,.flags=(e->is_tx_success?1U:0U)|(e->done_tx_frame==&tx?2U:0U)};
    return enqueue(&x);
}
static bool err_cb(twai_node_handle_t h,const twai_error_event_data_t *e,void *ctx)
{
    (void)h;(void)ctx;
    Event x={.kind=3,.flags=e->err_flags.val};return enqueue(&x);
}
static bool state_cb(twai_node_handle_t h,const twai_state_change_event_data_t *e,void *ctx)
{
    (void)h;(void)ctx;
    if(e->old_sta==e->new_sta) return false;
    Event x={.kind=4,.flags=(unsigned)e->new_sta};return enqueue(&x);
}
static void init_driver(void)
{
    events=xQueueCreate(128,sizeof(Event));
    ESP_ERROR_CHECK(events?ESP_OK:ESP_ERR_NO_MEM);
    twai_onchip_node_config_t c={
        .io_cfg.tx=21,.io_cfg.rx=22,.io_cfg.quanta_clk_out=-1,.io_cfg.bus_off_indicator=-1,
        .bit_timing.bitrate=1000000,.fail_retry_cnt=0,.tx_queue_depth=4
    };
    ESP_ERROR_CHECK(twai_new_node_onchip(&c,&node));
    twai_event_callbacks_t cb={.on_rx_done=rx_cb,.on_tx_done=tx_cb,.on_error=err_cb,.on_state_change=state_cb};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node,&cb,NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
    puts("TIMING,modern_auto_sample_point");
}
static esp_err_t submit(const uint8_t *data)
{
    /* Static storage, one outstanding descriptor; never reuse before idle fence. */
    esp_err_t rc=twai_node_transmit_wait_all_done(node,0);
    if(rc!=ESP_OK) return rc;
    memcpy(tx_data,data,8);
    tx=(twai_frame_t){.header.id=0x600+NODE,.header.dlc=8,.buffer=tx_data,.buffer_len=8};
    return twai_node_transmit(node,&tx,0);
}
static void status(void)
{
    twai_node_status_t s={0};twai_node_record_t r={0};
    if(twai_node_get_info(node,&s,&r)!=ESP_OK) {puts("STATUS,UNAVAILABLE");return;}
    printf("STATUS,state=%u,tec=%u,rec=%u,bus_errors=%u,callback_drops=%u\n",
        (unsigned)s.state,(unsigned)s.tx_error_count,(unsigned)s.rx_error_count,
        (unsigned)r.bus_err_num,drops);
}
#endif

static void receive_frame(const Frame *f)
{
    ++rx_count;
    if(f->extended||f->remote) {++faults;return;}
    if(f->id==0x700+NODE && f->dlc==1) {
        last_hb=f->data[0];hb_us=f->us;
        if(pending && last_hb!=5 && last_hb!=127) ++faults;
    }
    if(f->id!=0x580+NODE) return;
    if(!pending || matched || f->us<started || f->dlc!=8 ||
       f->data[1]!=(uint8_t)expected_index || f->data[2]!=(expected_index>>8) ||
       f->data[3]!=expected_sub ||
       f->data[0]!=(expected_index==0x6041?0x4B:0x43)) {
        ++faults;
        printf("UNEXPECTED_SDO,id=%03X,dlc=%u,cmd=%02X,index=%02X%02X,sub=%u\n",
          (unsigned)f->id,f->dlc,f->data[0],f->data[2],f->data[1],f->data[3]);
        return;
    }
    reply_value=(uint32_t)f->data[4]|((uint32_t)f->data[5]<<8);
    if(expected_index!=0x6041) reply_value|=((uint32_t)f->data[6]<<16)|((uint32_t)f->data[7]<<24);
    matched=true;reply_us=f->us;
}
static void pump(void)
{
#ifdef COMPARE_LEGACY
    uint32_t a=0;
    if(twai_read_alerts(&a,0)==ESP_OK) {
        if(a&(TWAI_ALERT_TX_SUCCESS|TWAI_ALERT_TX_FAILED)) {
            if(!pending||tx_done) ++faults;
            tx_done=true;tx_ok=(a&TWAI_ALERT_TX_SUCCESS)&&!(a&TWAI_ALERT_TX_FAILED);
        }
        uint32_t bad=a&(TWAI_ALERT_TX_FAILED|TWAI_ALERT_BUS_ERROR|TWAI_ALERT_ARB_LOST|
          TWAI_ALERT_RX_QUEUE_FULL|TWAI_ALERT_RX_FIFO_OVERRUN|TWAI_ALERT_ERR_PASS|
          TWAI_ALERT_BUS_OFF|TWAI_ALERT_ABOVE_ERR_WARN|TWAI_ALERT_TX_RETRIED|TWAI_ALERT_PERIPH_RESET);
        if(bad) {++faults;fault_flags|=bad;printf("LEGACY_ALERT,flags=0x%08X,ack_subtype=UNAVAILABLE\n",(unsigned)bad);}
    }
    twai_message_t m;
    for(unsigned i=0;i<128 && twai_receive(&m,0)==ESP_OK;++i) {
        Frame f={.us=esp_timer_get_time(),.id=m.identifier,.dlc=m.data_length_code,.extended=m.extd,.remote=m.rtr};
        memcpy(f.data,m.data,8);receive_frame(&f);
    }
#else
    Event e;
    for(unsigned i=0;i<128 && xQueueReceive(events,&e,0)==pdTRUE;++i) {
        if(e.kind==1) receive_frame(&e.frame);
        else if(e.kind==2) {
            if(!pending||tx_done||!(e.flags&2)) ++faults;
            tx_done=true;tx_ok=(e.flags&3)==3;
        } else {
            ++faults;fault_flags|=e.flags;
            printf("MODERN_EVENT,kind=%u,flags=0x%08X,ack=%u,bit=%u\n",
              e.kind,(unsigned)e.flags,e.kind==3&&!!(e.flags&0x10),e.kind==3&&!!(e.flags&0x02));
        }
    }
    portENTER_CRITICAL(&mux);unsigned lost=drops;portEXIT_CRITICAL(&mux);
    if(lost) ++faults;
#endif
}
static bool read_object(uint16_t index,uint8_t sub)
{
    pump();
    if(faults || !hb_us || esp_timer_get_time()-hb_us>2500000 ||
       (last_hb!=5 && last_hb!=127)) return false;
    const uint8_t data[8]={0x40,(uint8_t)index,(uint8_t)(index>>8),sub,0,0,0,0};
    expected_index=index;expected_sub=sub;pending=true;tx_done=false;tx_ok=false;matched=false;
    started=esp_timer_get_time();++attempts;
    esp_err_t rc=submit(data);
    if(rc==ESP_OK) {
        while(esp_timer_get_time()-started<RESPONSE_US) {
            pump();
            if(faults || (tx_done && !tx_ok) || (tx_done && matched)) break;
            vTaskDelay(1);
        }
        pump();
    }
    if(tx_done&&tx_ok) ++confirmed;
    bool ok=rc==ESP_OK && tx_done && tx_ok && matched && !faults;
#ifndef COMPARE_LEGACY
    if(ok && twai_node_transmit_wait_all_done(node,0)!=ESP_OK) {++faults;ok=false;}
#endif
    if(ok) ++valid;
    printf("READ,seq=%u,id=606,dlc=8,index=%04X,sub=%u,submit=%s,tx_done=%u,tx_ok=%u,matched=%u,value=%08X,observed_reply_us=%" PRId64 ",ok=%u\n",
           attempts,index,sub,esp_err_to_name(rc),tx_done,tx_ok,matched,(unsigned)reply_value,
           matched?reply_us-started:0,ok);
    pending=false;
    if(!ok) return false;
    while(esp_timer_get_time()-started<PERIOD_US) {
        pump();if(faults) return false;vTaskDelay(1);
    }
    return true;
}
static void run(void *arg)
{
    (void)arg;
    printf("DRIVER_COMPARE,driver=%s,idf=%s,node=6,bitrate=1000000,tx=21,rx=22,normal_ack=1,single_shot=1,core=%d\n",DRIVER_NAME,esp_get_idf_version(),xPortGetCoreID());
    puts("READ ONLY. Sole active controller, motor independently torque inhibited. No writes or motion. Enter r once to run; reset does not automatically transmit.");
    setvbuf(stdin,NULL,_IONBF,0);
    int ch;
    do {ch=getchar();if(ch==EOF) clearerr(stdin);vTaskDelay(pdMS_TO_TICKS(20));} while(ch!='r');
    init_driver();
    int64_t until=esp_timer_get_time()+2500000;
    while(esp_timer_get_time()<until && !faults) {pump();vTaskDelay(1);}
    unsigned planned=0;
    const char *reason="ENTRY_HEARTBEAT_OR_BUS";
    if(!faults && hb_us && (last_hb==5||last_hb==127)) {
        reason="STATUS_READ";
        if(read_object(0x6041,0)) {
            reason="DRIVE_ENABLED";
            if((reply_value&0x006F)!=0x0027) {
                reason="TEST_FAULT";
                for(unsigned i=0;i<ATTEMPTS;++i) {
                    if(!read_object(0x1016,1)) break;
                    ++planned;
                }
                if(planned==ATTEMPTS) reason="COMPLETE";
            }
        }
    }
    printf("END,driver=%s,result=%s,reason=%s,test_valid=%u,planned=%u,attempted_including_entry=%u,confirmed=%u,valid_including_entry=%u,faults=%u,flags=0x%08X,rx=%u\n",
       DRIVER_NAME,planned==ATTEMPTS&&!faults?"PASS":"STOPPED",reason,planned,ATTEMPTS,attempts,confirmed,valid,faults,(unsigned)fault_flags,rx_count);
    status();
    puts("No more application transmissions. No motion authorization. Reset only with independent inhibition.");
    vTaskDelete(NULL);
}
void app_main(void)
{
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(run,"driver_compare",6144,NULL,18,NULL,1)==pdPASS?ESP_OK:ESP_ERR_NO_MEM);
}
