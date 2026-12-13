/* Separate, motor-free capture tool. No application CAN transmit API calls. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "canopen_sdo.h"
#include "canopen_heartbeat.h"
#include "canopen_ids.h"
#define CAPACITY 2048U
#define WINDOW_MS 30000U
#define MODE (MONITOR_ACK ? "BENCH_ACK" : "LISTEN_ONLY")
typedef struct {int64_t us; uint32_t id, error; uint8_t dlc, flags, kind, data[8];} Record;
static Record buf[CAPACITY];
static portMUX_TYPE lock=portMUX_INITIALIZER_UNLOCKED;
static unsigned used, overflow, rx_fail, error_events;
static bool capturing;
static void store(const Record *r){
    portENTER_CRITICAL_ISR(&lock);
    if(capturing){
        if(used<CAPACITY)buf[used++]=*r;else ++overflow;
    }
    portEXIT_CRITICAL_ISR(&lock);
}
static bool rx(twai_node_handle_t h,const twai_rx_done_event_data_t *e,void *ctx){
    (void)e;(void)ctx;
    Record r={.us=esp_timer_get_time()};
    twai_frame_t f={.buffer=r.data,.buffer_len=sizeof r.data};
    if(twai_node_receive_from_isr(h,&f)!=ESP_OK){
        portENTER_CRITICAL_ISR(&lock);
        if(capturing)++rx_fail;
        portEXIT_CRITICAL_ISR(&lock);
        return false;
    }
    r.id=f.header.id;r.dlc=f.header.dlc;
    r.flags=(f.header.ide?1:0)|(f.header.rtr?2:0)|(f.header.fdf?4:0);
    store(&r);return false;
}
static bool err(twai_node_handle_t h,const twai_error_event_data_t *e,void *ctx){
    (void)h;(void)ctx;
    Record r={.us=esp_timer_get_time(),.kind=1,.error=e->err_flags.val};
    portENTER_CRITICAL_ISR(&lock);
    if(capturing)++error_events;
    portEXIT_CRITICAL_ISR(&lock);
    store(&r);return false;
}
static const char *classify(const Record *r){
    if(r->flags||r->id>0x7FF||r->dlc>8)return "UNKNOWN_FORMAT";
    uint32_t id=r->id;
    if(id==0)return r->dlc==2?"NMT":"UNKNOWN";
    if(id==0x80)return (r->dlc==0||r->dlc==1)?"SYNC":"UNKNOWN";
    if(id>=0x81&&id<=0xFF)return "EMCY";
    if(id>=0x601&&id<=0x67F){
        if(r->dlc!=8)return "UNKNOWN_SDO_REQUEST";
        if(r->data[0]==0x40 && r->data[4]==0 && r->data[5]==0 && r->data[6]==0 && r->data[7]==0)return "SDO_UPLOAD";
        if((r->data[0]>>5)==1 || (r->data[0]>>5)==0 || (r->data[0]>>5)==6)return "SDO_DOWNLOAD_OR_SEGMENT";
        return "UNKNOWN_SDO_REQUEST";
    }
    CanFrame f={.id=(uint16_t)id,.dlc=r->dlc};
    memcpy(f.data,r->data,r->dlc);
    if(id>=0x581&&id<=0x5FF){
        CanopenSdoResponse p={0};
        if(!canopen_sdo_parse_response((uint8_t)(id-0x580),&f,&p))return "UNKNOWN_SDO_RESPONSE";
        if(p.type==CANOPEN_SDO_RESPONSE_READ)return "SDO_UPLOAD_REPLY";
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT)return "SDO_ABORT";
        if(p.type==CANOPEN_SDO_RESPONSE_WRITE_OK)return "SDO_WRITE_ACK";
        return "UNKNOWN_SDO_RESPONSE";
    }
    if(id>=0x701&&id<=0x77F){
        CanopenHeartbeat hb={0};
        if(!canopen_heartbeat_parse(&f,&hb))return "UNKNOWN";
        if(hb.node_id==127)return "CONTROLLER_HEARTBEAT";
        return "NODE_HEARTBEAT";
    }
    for(unsigned i=0;i<4;i++){
        if(id>0x200+0x100*i&&id<=0x27F+0x100*i)return "RPDO";
        if(id>0x180+0x100*i&&id<=0x1FF+0x100*i)return "TPDO";
    }
    return "UNKNOWN";
}
static bool confirm(void){
    char line[40];unsigned n=0;bool bad=false;
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(!n&&!bad)continue;break;}
        if(n<sizeof(line)-1)line[n++]=(char)c;else bad=true;
    }
    line[n]=0;return !bad&&!strcmp(line,"BENCH_NO_MOTOR");
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\nVENDOR_MONITOR,%s,1000000,TX=%d,RX=22\n",MODE,MONITOR_ACK?21:-1);
    puts("MOTOR-FREE BENCH ONLY. Disconnect ALL actuators. BENCH_ACK emits link ACK/error frames; LISTEN_ONLY electrical passivity UNVERIFIED. Type BENCH_NO_MOTOR to capture 30 seconds.");
    if(!confirm()){puts("CANCELLED");return;}
    twai_node_handle_t node=NULL;
    twai_onchip_node_config_t cfg={
        .io_cfg.tx=MONITOR_ACK?21:-1,.io_cfg.rx=22,
        .io_cfg.quanta_clk_out=-1,.io_cfg.bus_off_indicator=-1,
        .bit_timing.bitrate=1000000,.fail_retry_cnt=0,.tx_queue_depth=1,
        .flags.enable_listen_only=!MONITOR_ACK
    };
    twai_event_callbacks_t cb={.on_rx_done=rx,.on_error=err};
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg,&node));
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node,&cb,NULL));
    puts("CAPTURE_ARMED");fflush(stdout);
    portENTER_CRITICAL(&lock);capturing=true;portEXIT_CRITICAL(&lock);
    int64_t start=esp_timer_get_time();
    ESP_ERROR_CHECK(twai_node_enable(node));
    vTaskDelay(pdMS_TO_TICKS(WINDOW_MS));
    ESP_ERROR_CHECK(twai_node_disable(node));
    int64_t end=esp_timer_get_time();
    portENTER_CRITICAL(&lock);capturing=false;portEXIT_CRITICAL(&lock);
    twai_node_status_t status={0};twai_node_record_t stats={0};
    esp_err_t info=twai_node_get_info(node,&status,&stats);
    printf("CAPTURE_BEGIN,%s,%" PRId64 ",%" PRId64 "\n",MODE,start,end);
    for(unsigned i=0;i<used;i++){
        Record *r=&buf[i];
        if(r->kind){printf("MON_ERROR,%" PRId64 ",0x%08" PRIX32 "\n",r->us,r->error);continue;}
        printf("MON_RX,%" PRId64 ",%08" PRIX32 ",%u,%u,",r->us,r->id,(unsigned)r->dlc,(unsigned)r->flags);
        if(!(r->flags&2))for(unsigned j=0;j<r->dlc&&j<8;j++)printf("%02X",r->data[j]);
        printf(",%s\n",classify(r));
    }
    printf("CAPTURE_END,%u,%u,%u,%u,%d,%lu,%u,%u\n",used,overflow,rx_fail,error_events,(int)info,(unsigned long)stats.bus_err_num,(unsigned)status.tx_error_count,(unsigned)status.rx_error_count);
    puts("APPLICATION_TX=0; electrical passivity not certified. Do not connect an actuator.");
    ESP_ERROR_CHECK(twai_node_delete(node));
}
