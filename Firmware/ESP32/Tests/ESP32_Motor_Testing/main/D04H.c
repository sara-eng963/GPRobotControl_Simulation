/* D04H: three bounded pre-op/Stop/pre-op cycles. Read-only SDO probes.
 * No NMT Start/reset, targets, SDO writes, SYNC, or controller heartbeat.
 * Independent motion inhibition and approved electrical/mechanical conditions required. */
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
        if(c=='\r'||c=='\n'){if(!n&&!over)continue;s[n]=0;return !over&&!strcmp(s,"NMT D04H");}
        if(n+1<sizeof s)s[n++]=(char)c;else over=true;
    }
}
static bool is_sdo(const CanFrame *f){return f->id>=0x581U && f->id<=0x5FFU;}
static bool drain(void) {
    int64_t end=esp_timer_get_time()+10000;
    for(;;){
        CanFrame f={0}; CanBackendResult r=can_backend_receive(&bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK)return true;
        if(r!=CAN_BACKEND_OK || esp_timer_get_time()>=end)return false;
        if(is_sdo(&f)){trace("ORPHAN_SDO",&f);return false;}
        if(f.id==canopen_heartbeat_id(NODE)&&f.dlc==1&&f.data[0]==0)return false;
    }
}
static bool exchange(const CanFrame *tx,uint16_t idx,uint8_t sub,uint8_t width,bool write,uint32_t *value){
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
        if(rx.id==canopen_heartbeat_id(NODE)&&(rx.dlc!=1||rx.data[0]!=0x7F))return false;
        if(!is_sdo(&rx))continue;
        trace("RX_OBSERVED",&rx);
        if(esp_timer_get_time()>=end||rx.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=idx||p.subindex!=sub)return false;
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){printf("ABORT,0x%08" PRIX32 "\n",p.abort_code);return false;}
        if(write)return p.type==CANOPEN_SDO_RESPONSE_WRITE_OK;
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
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&exchange(&f,idx,sub,width,false,&v)&&v==expected;
}
static bool observe_state(uint8_t expected){
    int64_t end=esp_timer_get_time()+1500000;
    unsigned consecutive=0,pdo_count=0;
    while(esp_timer_get_time()<end){
        CanFrame rx={0};CanopenHeartbeat h={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||is_sdo(&rx))return false;
        if(rx.id==canopen_heartbeat_id(NODE)){
            trace("HEARTBEAT",&rx);
            if(!canopen_heartbeat_parse(&rx,&h)||h.node_id!=NODE||h.state==0)return false;
            if(h.state==expected)++consecutive;else consecutive=0;
        }
        for(unsigned i=0;i<4;i++)if(rx.id==0x180U+i*0x100U+NODE)++pdo_count;
    }
    printf("STATE_EXPECTED,0x%02X,consecutive=%u,tpdo_seen=%u\n",(unsigned)expected,consecutive,pdo_count);
    return consecutive>=3 && pdo_count==0;
}
static bool transition(CanopenNmtCommand command,uint8_t expected){
    CanFrame tx={0};
    if(!drain()||!canopen_nmt_build(command,NODE,&tx))return false;
    trace("NMT_TX_REQUEST",&tx);
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return false;
    trace("NMT_TX_DONE_OBSERVED",&tx);
    return observe_state(expected);
}
static bool baseline(void){
    return read_eq(0x2615,0,2,NODE)&&read_eq(0x6040,0,2,2)&&
        read_eq(0x6041,0,2,0x0414)&&read_eq(0x260E,0,2,0)&&
        read_eq(0x6060,0,1,1)&&read_eq(0x1017,0,2,100)&&
        read_eq(0x1403,2,1,1);
}
static bool full_baseline(void){
    return baseline()&&read_eq(0x1016,0,1,1)&&read_eq(0x1016,1,4,0x007F07D0U)&&
        read_eq(0x1603,0,1,1)&&read_eq(0x1603,1,4,0x607A0020U)&&read_eq(0x1403,1,4,0x502U);
}
static bool quiet(uint32_t ms){
    int64_t end=esp_timer_get_time()+(int64_t)ms*1000;
    while(esp_timer_get_time()<end){
        CanFrame f={0};CanBackendResult r=can_backend_receive(&bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)return false;
        trace("UNEXPECTED_RX",&f);return false;
    }
    return true;
}
static bool send_stop(void){
    CanFrame tx={0};
    if(!drain()||!canopen_nmt_build(CANOPEN_NMT_STOP,NODE,&tx))return false;
    trace("NMT_TX_REQUEST",&tx);
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return false;
    trace("NMT_TX_DONE_OBSERVED",&tx);
    return true;
}
static bool stopped_probe(void){
    CanFrame tx={0};
    if(!canopen_sdo_build_read(NODE,0x6041,0,&tx))return false;
    trace("TX_REQUEST",&tx);
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return false;
    trace("TX_DONE_OBSERVED",&tx);
    if(!quiet(250))return false;
    printf("STOP_SDO_NO_RESPONSE,PASS\n");
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04H: NMT STOP/RECOVERY REPEATABILITY =====\n");
    printf("Node 2 only. Approved supply, secured unloaded fixture, brake, independent motion inhibition and stop, no other controller. NMT is not a safety stop.\n");
    printf("From PRE-OP, three cycles: STOP, 1.5 s silence, one status read, PRE-OP, baseline readback. No START, reset, enable, targets or SYNC. Type NMT D04H to confirm.\n");
    if(!confirm()){printf("D04H CANCELLED\n");return;}
    can_twai_init(&bus);
    if(!can_backend_valid(&bus)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||!full_baseline())goto stop;
    for(unsigned i=1;i<=3;i++){
        printf("CYCLE,%u,BEGIN\n",i);
        if(!send_stop()||!quiet(1500))goto stop;
        printf("STOP_SILENCE,PASS\n");
        if(!stopped_probe())goto stop;
        if(!transition(CANOPEN_NMT_PRE_OPERATIONAL,CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||!full_baseline())goto stop;
        printf("CYCLE,%u,PASS\n",i);
    }
    can_twai_print_status();
    printf("D04H REPEATABILITY: PASS (review counters). Left PRE-OP; no automatic operational restart. No motion authorized.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04H STOPPED: unexpected result; no retry or further commands. Verify state independently. No motion authorized.\n");
}
