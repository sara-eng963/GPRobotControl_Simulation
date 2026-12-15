#include "test_console.h"
/* D04K: inhibited configuration-only qualification in requested mode 7.
 * Not production BOOT and not evidence of actual mode or physical motion. */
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
#define NODE TEST_NODE
static CanBackend bus={0};
static void trace(const char *event,const CanFrame *f) {
    printf("FRAME,%" PRId64 ",%s,0x%03X,%u,",esp_timer_get_time(),event,(unsigned)f->id,(unsigned)f->dlc);
    for(unsigned i=0;i<f->dlc && i<8;++i) printf("%02X",(unsigned)f->data[i]);
    putchar('\n');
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
/* Independent expected values from the audited production profile and
 * observed J1/J2 dictionaries. No dependency on production value function. */
typedef struct { uint16_t index; uint8_t sub, width; uint32_t expected; } Entry;
static const Entry profile[]={
    {0x1017,0,2,100},{0x1005,0,4,0x80},{0x1403,1,4,(0x500U + NODE)},
    {0x1403,2,1,1},{0x1603,0,1,1},{0x1603,1,4,0x607A0020},
    {0x1803,1,4,(0x480U + NODE)},{0x1803,2,1,255},{0x1A03,0,1,2},
    {0x1A03,1,4,0x60640020},{0x1A03,2,4,0x60410010}
};
static bool baseline(uint32_t consumer){
    return read_eq(0x2615,0,2,NODE)&&read_eq(0x6040,0,2,2)&&
        read_eq(0x6041,0,2,0x0414)&&read_eq(0x260E,0,2,0)&&
        read_eq(0x6060,0,1,7)&&read_eq(0x1016,0,1,1)&&
        read_eq(0x1016,1,4,consumer);
}
static bool profile_matches(bool before){
    for(unsigned i=0;i<sizeof profile/sizeof profile[0];i++){
        Entry e=profile[i];
        if(before&&e.index==0x1017)e.expected=1000;
        if(before&&e.index==0x1403&&e.sub==2)e.expected=255;
        if(!read_eq(e.index,e.sub,e.width,e.expected)){
            printf("PROFILE_MISMATCH,0x%04X,%u,expected=0x%08" PRIX32 "\n",
                   (unsigned)e.index,(unsigned)e.sub,e.expected);
            return false;
        }
    }
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04K: INHIBITED STARTUP PROFILE READBACK =====\n");
    printf("Node %u only. Already PRE-OP, requested mode 7; not actual-mode qualification.\n", (unsigned)NODE);
    printf("REQUIRED: approved model-specific supply, secured unloaded actuator, independent physical torque inhibition and stop, no other controller.\n");
    const bool j1=TEST_JOINT==1U && NODE==1U;
    if(j1) printf("J1: three volatile writes only: 1016:01=0x007F07D0, 1017:00=100 and 1403:02=1. No NMT, enable, target, SYNC, heartbeat restoration, save, or restore.\n");
    else printf("Two volatile writes only: 1017:00=100 and 1403:02=1. No NMT, enable, target, SYNC, save, or restore.\n");
    printf("Type r then Enter only when prerequisites are verified.\n");
    if(!test_confirm_run()){printf("D04K CANCELLED\n");return;}
    can_twai_init(&bus);
    CanFrame tx={0};
    uint32_t sync_control_before=0, sync_control_after=0;
    const uint32_t consumer=j1?0x007F03E8U:0x007F07D0U;
    if(!can_backend_valid(&bus)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||
       !baseline(consumer)||!profile_matches(true))goto stop;
    if(j1){
        if(!canopen_sdo_build_read(NODE,0x261C,0,&tx)||
           !exchange(&tx,0x261C,0,2,false,&sync_control_before))goto stop;
        if(!canopen_sdo_build_write_u32(NODE,0x1016,1,0x007F07D0U,&tx)||
           !exchange(&tx,0x1016,1,0,true,NULL)||!baseline(0x007F07D0U))goto stop;
        printf("CONSUMER_CONFIG_ACK_READBACK,PASS\n");
    }
    if(!canopen_sdo_build_write_u16(NODE,0x1017,0,100U,&tx)||
       !exchange(&tx,0x1017,0,0,true,NULL)||
       !read_eq(0x1017,0,2,100U)||!baseline(0x007F07D0U))goto stop;
    printf("HEARTBEAT_CONFIG_ACK_READBACK,PASS\n");
    if(!canopen_sdo_build_write_u8(NODE,0x1403,2,1U,&tx)||
       !exchange(&tx,0x1403,2,0,true,NULL)||
       !read_eq(0x1403,2,1,1U))goto stop;
    printf("RPDO4_CONFIG_ACK_READBACK,PASS\n");
    if(!profile_matches(false)||!baseline(0x007F07D0U))goto stop;
    if(j1){
        if(!canopen_sdo_build_read(NODE,0x261C,0,&tx)||
           !exchange(&tx,0x261C,0,2,false,&sync_control_after))goto stop;
        printf("SYNC_CONTROL_OBSERVED,before=%04" PRIX32 ",after=%04" PRIX32 "\n",sync_control_before,sync_control_after);
    }
    if(!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL))goto stop;
    can_twai_print_status();
    printf("D04K CONFIGURATION_READBACK,PASS (11 fields)\n");
    printf("Left PRE-OP; requested mode 7, producer 100 ms, RPDO4 type 1. No motion authorized.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04K STOPPED: precheck or transaction failed; no retries. Verify configuration independently and maintain torque inhibition.\n");
}
