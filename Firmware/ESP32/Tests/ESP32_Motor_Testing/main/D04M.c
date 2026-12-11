/* D04M: passive watchdog-state observation and read-only alarm diagnostics.
 * No controller heartbeat, recovery, writes, NMT, targets or SYNC. */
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
        if(c=='\r'||c=='\n'){if(!n&&!over)continue;s[n]=0;return !over&&!strcmp(s,"READ D04M");}
        if(n+1<sizeof s)s[n++]=(char)c;else over=true;
    }
}
static bool is_sdo(const CanFrame *f){return f->id>=0x581U && f->id<=0x5FFU;}
static bool forbidden_frame(const CanFrame *f) {
    if(f->id==canopen_heartbeat_id(NODE))
        return f->dlc!=1 || f->data[0]!=0x04;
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
    int64_t end=esp_timer_get_time()+250000;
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
static bool read_object(uint16_t idx,uint8_t width,uint32_t *value){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,idx,0,&f)&&exchange(&f,idx,0,width,value);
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
    return consecutive>=3 && pdo_count==0;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04M: WATCHDOG ALARM READBACK =====\n");
    printf("Node 2 only; leave existing state after D04L. Approved supply, secured unloaded actuator, independent torque inhibition and stop required.\n");
    printf("Observe 04 heartbeat, then read 260E, 6041, 6040, 6060 only if state remains 04. No recovery or controller heartbeat. Stop on first unsuccessful read.\n");
    printf("Type READ D04M only if prerequisites verified.\n");
    if(!confirm()){printf("D04M CANCELLED\n");return;}
    can_twai_init(&bus);
    uint32_t alarm=0,status=0,control=0,mode=0;
    if(!can_backend_valid(&bus)||!observe_state(0x04U)){
        printf("D04M NO STABLE 04: no SDO commands sent.\n");
        goto done;
    }
    if(!read_object(0x260E,2,&alarm)||
       !read_object(0x6041,2,&status)||
       !read_object(0x6040,2,&control)||
       !read_object(0x6060,1,&mode)){
        printf("D04M READBACK INCOMPLETE: no retry or recovery.\n");
        goto done;
    }
    printf("ALARM_SNAPSHOT,alarm=0x%04" PRIX32 ",status=0x%04" PRIX32 ",control=0x%04" PRIX32 ",requested_mode=%" PRIu32 "\n",alarm,status,control,mode);
    printf("D04M POST_READ_STATE,%s\n",observe_state(0x04U)?"04_OBSERVED":"CHANGED_OR_UNVERIFIED");
done:
    can_twai_print_status();
    printf("D04M CHARACTERIZATION COMPLETE. Maintain inhibition. No recovery sent.\n");
}
