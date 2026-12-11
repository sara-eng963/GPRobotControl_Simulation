/* D04L: inhibited heartbeat-consumer characterization in PRE-OP.
 * Read-only SDO and bounded controller heartbeat train; no automatic recovery. */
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
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#define NODE 2U
static CanBackend bus={0};
static void trace(const char *event,const CanFrame *f) {
    printf("FRAME,%" PRId64 ",%s,0x%03X,%u,",esp_timer_get_time(),event,(unsigned)f->id,(unsigned)f->dlc);
    for(unsigned i=0;i<f->dlc && i<8;++i) printf("%02X",(unsigned)f->data[i]);
    putchar('\n');
}
static bool confirm(void) {
    char s[24]; unsigned n=0; bool over=false;
    for(;;) {
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(!n&&!over)continue;s[n]=0;return !over&&!strcmp(s,"HB D04L");}
        if(n+1<sizeof s)s[n++]=(char)c;else over=true;
    }
}
static bool is_sdo(const CanFrame *f){return f->id>=0x581U && f->id<=0x5FFU;}
static bool forbidden_frame(const CanFrame *f) {
    if(f->id==canopen_heartbeat_id(NODE))
        return f->dlc!=1 || f->data[0]!=0x7F;
    for(unsigned i=0;i<4;i++)
        if(f->id==0x180U+i*0x100U+NODE)return true;
    return false;
}
static bool drain(void) {
    int64_t end=esp_timer_get_time()+10000;
    for(;;){
        CanFrame f={0}; CanBackendResult r=can_backend_receive(&bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK)return true;
        if(r!=CAN_BACKEND_OK || esp_timer_get_time()>=end)return false;
        if(is_sdo(&f)){trace("ORPHAN_SDO",&f);return false;}
        if(forbidden_frame(&f)){trace("UNEXPECTED_STATE",&f);return false;}
    }
}
static bool exchange(const CanFrame *tx,uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value){
    if(!drain())return false;
    trace("TX_REQUEST",tx);
    if(can_backend_send(&bus,tx)!=CAN_BACKEND_OK)return false;
    trace("TX_DONE_OBSERVED",tx);
    int64_t end=esp_timer_get_time()+50000;
    while(esp_timer_get_time()<end){
        CanFrame rx={0}; CanopenSdoResponse p={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)return false;
        if(forbidden_frame(&rx)){trace("UNEXPECTED_STATE",&rx);return false;}
        if(!is_sdo(&rx))continue;
        trace("RX_OBSERVED",&rx);
        if(esp_timer_get_time()>=end||rx.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=idx||p.subindex!=sub)return false;
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){printf("ABORT,0x%08" PRIX32 "\n",p.abort_code);return false;}
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||p.data_size!=width)return false;
        *value=p.value;
        printf("READ,0x%04X,%u,%u,0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)sub,(unsigned)width,*value);
        return true;
    }
    printf("TIMEOUT,0x%04X,%u\n",(unsigned)idx,(unsigned)sub);
    return false;
}
static bool read_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    CanFrame f={0};uint32_t v=0;
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&exchange(&f,idx,sub,width,&v)&&v==expected;
}
static bool observe_state(uint8_t expected){
    int64_t end=esp_timer_get_time()+3500000;
    unsigned consecutive=0,pdo_count=0;
    while(esp_timer_get_time()<end){
        CanFrame rx={0};CanopenHeartbeat h={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||is_sdo(&rx))return false;
        if(rx.id==canopen_heartbeat_id(NODE)){
            trace("HEARTBEAT",&rx);
            if(!canopen_heartbeat_parse(&rx,&h)||h.node_id!=NODE||h.state==0)return false;
            if(h.state==expected)++consecutive;else return false;
        }
        for(unsigned i=0;i<4;i++)if(rx.id==0x180U+i*0x100U+NODE)++pdo_count;
    }
    printf("STATE_EXPECTED,0x%02X,consecutive=%u,tpdo_seen=%u\n",(unsigned)expected,consecutive,pdo_count);
    return consecutive>=3 && (expected!=CANOPEN_HEARTBEAT_PRE_OPERATIONAL || pdo_count==0);
}
static bool baseline(void){
    return read_eq(0x2615,0,2,NODE)&&read_eq(0x6040,0,2,2)&&
        read_eq(0x6041,0,2,0x0414)&&read_eq(0x260E,0,2,0)&&
        read_eq(0x6060,0,1,7)&&read_eq(0x1016,0,1,1)&&
        read_eq(0x1016,1,4,0x007F07D0)&&read_eq(0x1017,0,2,100)&&
        read_eq(0x1403,2,1,1);
}
/* Only the observed pre-op state is accepted while transmitting. On any
 * deviation the heartbeat train ends, with no automatic re-arm. During
 * intentional silence log 04 separately and never try to clear it. */
static bool monitor_until(int64_t end,bool silence,int64_t last_tx,
                          unsigned *received,bool *alarm){
    while(esp_timer_get_time()<end){
        CanFrame rx={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK || is_sdo(&rx))return false;
        if(rx.id==canopen_heartbeat_id(NODE)){
            trace("DRIVE_HEARTBEAT",&rx);
            if(rx.dlc!=1)return false;
            ++*received;
            if(silence && rx.data[0]==0x04U){
                printf("OBSERVED_04,elapsed_since_last_tx_us=%" PRId64 "\n",
                       esp_timer_get_time()-last_tx);
                *alarm=true;
                return true;
            }
            if(rx.data[0]!=0x7FU)return false;
        }else if(forbidden_frame(&rx) || rx.id==canopen_heartbeat_id(127U)){
            trace("UNEXPECTED_TRAFFIC",&rx);
            return false;
        }
    }
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04L: INHIBITED HEARTBEAT CONSUMER =====\n");
    printf("Node 2, PRE-OP, requested mode 7. Approved supply, secured unloaded actuator, independent physical torque inhibition and stop required. No other controller.\n");
    printf("30 controller heartbeats at nominal 100 ms, then 3 seconds silence. An alarm may latch. No NMT, SDO writes, enable, targets, SYNC, reset or automatic recovery.\n");
    printf("Type HB D04L only if all prerequisites are verified.\n");
    if(!confirm()){printf("D04L CANCELLED\n");return;}
    can_twai_init(&bus);
    CanFrame tx={0};
    unsigned received=0,silent_received=0,sent=0;
    int64_t last_tx=0,next=0;
    bool alarm=false;
    if(!can_backend_valid(&bus)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||
       !baseline()||!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&tx)||
       !drain())goto stop;
    next=esp_timer_get_time();
    for(unsigned i=0;i<30U;i++){
        if(!monitor_until(next,false,last_tx,&received,&alarm))goto stop;
        int64_t now=esp_timer_get_time();
        if(i && now-last_tx>130000){printf("HOST_SCHEDULE_OVERRUN\n");goto stop;}
        trace("CONTROLLER_HB_TX_REQUEST",&tx);
        if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)goto stop;
        last_tx=esp_timer_get_time();
        trace("CONTROLLER_HB_TX_DONE",&tx);
        ++sent;
        next=last_tx+100000;
    }
    printf("HEARTBEAT_TRAIN,tx=%u,drive_rx=%u\n",sent,received);
    if(received<20U)goto stop;
    printf("SILENCE_BEGIN,last_tx_us=%" PRId64 "\n",last_tx);
    if(!monitor_until(last_tx+3000000,true,last_tx,&silent_received,&alarm))goto stop;
    printf("SILENCE_OBSERVATION,drive_rx=%u,observed_04=%u\n",silent_received,(unsigned)alarm);
    if(alarm){
        printf("D04L WATCHDOG_CANDIDATE: observed 04 after heartbeat withdrawal; inspect log. No recovery sent.\n");
    }else if(silent_received>=20U){
        /* Known status/alarm uploads are read-only. No writes or recovery. */
        bool unchanged=baseline();
        printf("D04L POST_SILENCE_BASELINE,%s\n",unchanged?"UNCHANGED":"CHANGED_OR_UNREADABLE");
        printf("D04L WATCHDOG_UNVERIFIED: no 04 observed in PRE-OP. No physical stop claim.\n");
    }else{
        printf("D04L WATCHDOG_UNVERIFIED: drive heartbeat silence or insufficient observations.\n");
    }
    can_twai_print_status();
    printf("D04L CHARACTERIZATION COMPLETE; maintain inhibition. No automatic recovery.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04L STOPPED,controller_heartbeats_sent=%u; no more commands. Maintain independent inhibition.\n",sent);
}
