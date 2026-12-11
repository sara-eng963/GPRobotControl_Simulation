#include "test_console.h"
/* D04N: explicitly authorized, inhibited watchdog recovery characterization.
 * Controller heartbeat only; read-only SDOs, no NMT, enable, targets or SYNC. */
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
        return f->dlc!=1 || (f->data[0]!=0x04 && f->data[0]!=0x7F);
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
static bool read_object(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,idx,sub,&f)&&exchange(&f,idx,sub,width,value);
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
static bool read_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t value=0;
    return read_object(idx,sub,width,&value)&&value==expected;
}
static bool unchanged(void){
    return read_eq(0x2615,0,2,NODE)&&read_eq(0x6040,0,2,2)&&
        read_eq(0x6041,0,2,0x0414)&&read_eq(0x6060,0,1,7)&&
        read_eq(0x1016,1,4,0x007F07D0)&&read_eq(0x1017,0,2,100)&&
        read_eq(0x1403,2,1,1);
}
static bool monitor(int64_t end,bool *preop,bool *relatched,
                    int64_t last_tx,unsigned *count){
    while(esp_timer_get_time()<end){
        CanFrame rx={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||is_sdo(&rx)||forbidden_frame(&rx)||
           rx.id==canopen_heartbeat_id(127U))return false;
        if(rx.id!=canopen_heartbeat_id(NODE))continue;
        trace("DRIVE_HEARTBEAT",&rx);
        ++*count;
        if(rx.data[0]==0x7FU)*preop=true;
        else if(*preop){
            if(!*relatched)
                printf("ALARM_RETURN,elapsed_since_last_tx_us=%" PRId64 "\n",
                       esp_timer_get_time()-last_tx);
            *relatched=true;
        }
    }
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04N: WATCHDOG RECOVERY AND HEARTBEAT TIMING =====\n");
    printf("Node %u. Existing 04/0020 alarm from D04M required. Controller heartbeat may clear alarm automatically.\n",(unsigned)NODE);
    printf("Approved supply, secured unloaded actuator, independently verified physical torque inhibition and stop required; no other controller.\n");
    printf("30 controller heartbeats at absolute 100 ms deadlines, read-only D05 planning snapshot, then silence. No NMT, controlword, target, SYNC, reset or SDO writes. No motion authorized.\n");
    printf("Type r then Enter only after prerequisites are verified.\n");
    if(!test_confirm_run()){printf("CANCELLED\n");return;}
    can_twai_init(&bus);
    CanFrame tx={0};
    bool preop=false,relatched=false;
    unsigned sent=0,received=0,after=0;
    int64_t first=0,last=0,next=0,min=INT64_MAX,max=0;
    uint32_t alarm=0,final_alarm=0;
    if(!can_backend_valid(&bus)||!observe_state(0x04U)||
       !read_eq(0x260E,0,2,0x20)||!unchanged()||
       !canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&tx)||
       !drain())goto stop;
    next=esp_timer_get_time();
    for(unsigned i=0;i<30U;i++){
        if(!monitor(next,&preop,&relatched,last,&received)||relatched)goto stop;
        int64_t now=esp_timer_get_time();
        if(now-next>20000 || (i && now-last<75000)){
            printf("HOST_SCHEDULE_OVERRUN\n");goto stop;
        }
        trace("CONTROLLER_HB_TX_REQUEST",&tx);
        if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)goto stop;
        int64_t done=esp_timer_get_time();
        trace("CONTROLLER_HB_TX_DONE",&tx);
        if(i){int64_t dt=done-last;if(dt<min)min=dt;if(dt>max)max=dt;}
        else first=done;
        last=done;
        ++sent;
        next+=100000;
    }
    printf("HEARTBEAT_TRAIN,tx=%u,drive_rx=%u,mean_us=%" PRId64 ",min_us=%" PRId64 ",max_us=%" PRId64 "\n",
           sent,received,(last-first)/29,min,max);
    if(received<20U||!read_object(0x260E,0,2,&alarm)||!unchanged())goto stop;
    const bool recovered=preop && alarm==0U;
    printf("RECOVERY_SNAPSHOT,preop_seen=%u,alarm=0x%04" PRIX32 "\n",(unsigned)preop,alarm);
    /* Gather the D05 planning inputs in the existing alarm-free window.
     * This remains requested mode 7, not a qualified mode-1 enable baseline.
     * Stop well before the configured 2 s consumer timeout if reads are slow. */
    static const struct {uint16_t idx;uint8_t width;} prep[]={
        {0x6064,4},{0x607A,4},{0x606C,2},{0x6078,2},
        {0x6079,2},{0x6081,4},{0x6083,4}
    };
    uint32_t actual=0,target=0,v=0;
    if(!recovered)goto stop;
    for(unsigned i=0;i<sizeof prep/sizeof prep[0];i++){
        if(esp_timer_get_time()-last>1000000 ||
           !read_object(prep[i].idx,0,prep[i].width,&v))goto stop;
        if(prep[i].idx==0x6064)actual=v;
        if(prep[i].idx==0x607A)target=v;
    }
    if(esp_timer_get_time()-last>1250000 ||
       !read_eq(0x260E,0,2,0U) ||
       !read_eq(0x6040,0,2,2U) ||
       !read_eq(0x6041,0,2,0x0414U) ||
       esp_timer_get_time()-last>1600000)goto stop;
    printf("D05_PLANNING_SNAPSHOT,actual_raw=0x%08" PRIX32 ",target_raw=0x%08" PRIX32 ",equal=%u,requested_mode=7\n",
           actual,target,(unsigned)(actual==target));
    printf("D05 profile remains locked. No enable, neutral-target write or physical approval.\n");

    if(!monitor(last+3000000,&preop,&relatched,last,&after)||
       !read_object(0x260E,0,2,&final_alarm)||!unchanged())goto stop;
    printf("AFTER_SILENCE,drive_rx=%u,relatched=%u,alarm=0x%04" PRIX32 "\n",after,(unsigned)relatched,final_alarm);
    printf("D04N RECOVERY_OBSERVATION,%s\n",recovered?"ALARM_CLEARED_AND_PREOP_OBSERVED":"UNVERIFIED");
    printf("D04N WATCHDOG_RETURN,%s\n",recovered&&relatched&&final_alarm==0x20U?"OBSERVED":"UNVERIFIED");
    can_twai_print_status();
    printf("No more controller heartbeats. Maintain independent inhibition. No motion or restart permission granted.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04N STOPPED,controller_heartbeats_sent=%u. No further commands. Maintain independent inhibition.\n",sent);
}
