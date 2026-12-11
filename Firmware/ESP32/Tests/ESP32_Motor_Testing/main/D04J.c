/* D04J: one mode write with independent physical torque inhibition.
 * Already PRE-OP only. No NMT, enable, target, SYNC, save, or restore. */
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
        if(c=='\r'||c=='\n'){if(!n&&!over)continue;s[n]=0;return !over&&!strcmp(s,"MODE D04J");}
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
        if(forbidden_frame(&rx)){trace("UNEXPECTED_STATE",&rx);return false;}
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
static bool baseline(uint32_t mode){
    return read_eq(0x2615,0,2,NODE)&&read_eq(0x6040,0,2,2)&&
        read_eq(0x6041,0,2,0x0414)&&read_eq(0x260E,0,2,0)&&
        read_eq(0x6060,0,1,mode)&&read_eq(0x1017,0,2,1000)&&
        read_eq(0x1403,2,1,255);
}
/* One upload per exceptional object. Timeout is evidence, not proof of unsupported OD. */
static bool probe(uint16_t idx,bool *verified){
    *verified=false;
    CanFrame tx={0};
    if(!drain()||!canopen_sdo_build_read(NODE,idx,0,&tx))return false;
    trace("TX_REQUEST",&tx);
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return false;
    trace("TX_DONE_OBSERVED",&tx);
    int64_t end=esp_timer_get_time()+250000;
    while(esp_timer_get_time()<end){
        CanFrame rx={0};CanopenSdoResponse p={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)return false;
        trace("RX_OBSERVED",&rx);
        if(rx.id==canopen_heartbeat_id(NODE)){
            if(rx.dlc!=1||rx.data[0]!=0x7F)return false;
        }
        for(unsigned i=0;i<4;i++)if(rx.id==0x180U+i*0x100U+NODE)return false;
        if(!is_sdo(&rx))continue;
        if(rx.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=idx||p.subindex!=0)return false;
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){
            printf("PROBE,0x%04X,ABORT,0x%08" PRIX32 "\n",(unsigned)idx,p.abort_code);return true;
        }
        if(p.type!=CANOPEN_SDO_RESPONSE_READ)return false;
        printf("PROBE,0x%04X,READ,width=%u,value=0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)p.data_size,p.value);
        *verified=(p.data_size==1U && p.value==7U);
        return true;
    }
    printf("PROBE,0x%04X,TIMEOUT_250MS\n",(unsigned)idx);
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04J: INHIBITED MODE 7 COMPATIBILITY =====\n");
    printf("Node 2 only; already PRE-OP from D04I. No NMT, enable, targets, SYNC or save.\n");
    printf("REQUIRED: approved model-specific supply, secured unloaded actuator, independent physical torque inhibition and stop, no other controller.\n");
    printf("NMT PRE-OP and statusword are NOT independent torque inhibition. Do not confirm if any prerequisite is unverified.\n");
    printf("One 6060:00=7 write only. No automatic restore. Type MODE D04J to confirm.\n");
    if(!confirm()){printf("D04J CANCELLED\n");return;}
    can_twai_init(&bus);
    bool verified=false,attempted=false;
    CanFrame tx={0};
    if(!can_backend_valid(&bus)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||
       !baseline(1U))goto stop;
    if(!canopen_sdo_build_write_u8(NODE,0x6060,0,7U,&tx))goto stop;
    attempted=true;
    if(!exchange(&tx,0x6060,0,0,true,NULL))goto stop;
    printf("MODE_WRITE_ACK,PASS\n");
    if(!baseline(7U)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL))goto stop;
    if(!probe(0x6061,&verified)||!baseline(7U)||
       !observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL))goto stop;
    can_twai_print_status();
    printf("D04J REQUESTED_MODE_READBACK,PASS\n");
    printf("D04J ACTUAL_MODE_READBACK,%s\n",verified?"PASS":"UNVERIFIED");
    printf("Left PRE-OP, requested mode 7; no motion authorized. Maintain independent inhibition.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04J STOPPED: %s; no retries or further writes. Maintain independent inhibition and verify safe state.\n",
           attempted?"mode write may have taken effect":"precheck failed; no write");
}
