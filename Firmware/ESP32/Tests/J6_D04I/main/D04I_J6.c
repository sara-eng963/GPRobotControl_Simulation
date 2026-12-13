#include "test_console.h"
/* D04I: guarded pre-op transition from cold-start baseline and isolated OD reads.
 * No NMT START/reset, SDO writes, target, enable or SYNC. Independent inhibition required. */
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
#define NODE 6U
/* J6 adaptation of shared D04I. No retries or active drive commands. */
static uint8_t expected_state=0x05U;
static int64_t last_hb=0;
static unsigned valid_reads, probe_timeouts, probe_aborts, probe_reads;
static bool nmt_attempted;
static CanBackend bus={0};
static void trace(const char *event,const CanFrame *f) {
    printf("FRAME,%" PRId64 ",%s,0x%03X,%u,",esp_timer_get_time(),event,(unsigned)f->id,(unsigned)f->dlc);
    for(unsigned i=0;i<f->dlc && i<8;++i) printf("%02X",(unsigned)f->data[i]);
    putchar('\n');
}
static bool is_sdo(const CanFrame *f){return f->id>=0x581U && f->id<=0x5FFU;}
static bool pdo(const CanFrame *f) {
    for(unsigned i=0;i<4;++i) if(f->id==0x180U+i*0x100U+NODE)return true;
    return false;
}
static bool guard_frame(const CanFrame *f) {
    if(f->id==0x80U+NODE || f->id==canopen_heartbeat_id(127U)) {
        trace("UNEXPECTED_EMCY_OR_CONTROLLER",f);return false;
    }
    if(last_hb && esp_timer_get_time()-last_hb>300000){puts("HEARTBEAT_STALE");return false;}
    if(f->id==canopen_heartbeat_id(NODE)){
        if(f->dlc!=1 || f->data[0]!=expected_state) {
            trace("UNEXPECTED_HEARTBEAT",f);return false;
        }
        last_hb=esp_timer_get_time();
    }
    if(expected_state==0x7FU && pdo(f)){trace("UNEXPECTED_PREOP_PDO",f);return false;}
    return true;
}
static bool fresh(void){return last_hb && esp_timer_get_time()-last_hb<=300000;}
static bool drain(void) {
    int64_t end=esp_timer_get_time()+10000;
    for(;;){
        CanFrame f={0}; CanBackendResult r=can_backend_receive(&bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK)return fresh();
        if(r!=CAN_BACKEND_OK || esp_timer_get_time()>=end)return false;
        if(is_sdo(&f)){trace("ORPHAN_SDO",&f);return false;}
        if(!guard_frame(&f))return false;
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
        if(!guard_frame(&rx)||!fresh())return false;
        if(!is_sdo(&rx))continue;
        trace("RX_OBSERVED",&rx);
        if(esp_timer_get_time()>=end||rx.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=idx||p.subindex!=sub)return false;
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){printf("ABORT,0x%08" PRIX32 "\n",p.abort_code);return false;}
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||p.data_size!=width)return false;
        *value=p.value;
        ++valid_reads;
        printf("READ,0x%04X,%u,%u,0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)sub,(unsigned)width,*value);
        return true;
    }
    printf("TIMEOUT,0x%04X,%u\n",(unsigned)idx,(unsigned)sub);
    return false;
}
static bool read_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    CanFrame f={0};uint32_t v=0;
    if(!canopen_sdo_build_read(NODE,idx,sub,&f)||!exchange(&f,idx,sub,width,&v))return false;
    if(v!=expected){printf("BASELINE_MISMATCH,0x%04X,%u,expected=0x%08" PRIX32 ",actual=0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)sub,expected,v);return false;}
    return true;
}
static bool observe_state(uint8_t expected){
    int64_t end=esp_timer_get_time()+3500000;
    unsigned consecutive=0,pdo_count=0;
    expected_state=expected;last_hb=0;
    int64_t first_deadline=esp_timer_get_time()+300000;
    while(esp_timer_get_time()<end){
        if((!last_hb && esp_timer_get_time()>first_deadline)||(last_hb&&!fresh())){puts("HEARTBEAT_STALE");return false;}
        CanFrame rx={0};CanopenHeartbeat h={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||is_sdo(&rx)||!guard_frame(&rx))return false;
        if(rx.id==canopen_heartbeat_id(NODE)){
            trace("HEARTBEAT",&rx);
            if(!canopen_heartbeat_parse(&rx,&h)||h.node_id!=NODE||h.state==0)return false;
            if(h.state==expected)++consecutive;else consecutive=0;
        }
        for(unsigned i=0;i<4;i++)if(rx.id==0x180U+i*0x100U+NODE)++pdo_count;
    }
    printf("STATE_EXPECTED,0x%02X,consecutive=%u,tpdo_seen=%u\n",(unsigned)expected,consecutive,pdo_count);
    return consecutive>=3 && fresh() && (expected!=CANOPEN_HEARTBEAT_PRE_OPERATIONAL || pdo_count==0);
}
static bool transition(CanopenNmtCommand command,uint8_t expected){
    CanFrame tx={0};
    if(nmt_attempted||command!=CANOPEN_NMT_PRE_OPERATIONAL||expected!=CANOPEN_HEARTBEAT_PRE_OPERATIONAL||!drain()||!canopen_nmt_build(command,NODE,&tx))return false;
    nmt_attempted=true;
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
/* One upload per exceptional object. Timeout is evidence, not proof of unsupported OD. */
static bool probe(uint16_t idx){
    CanFrame tx={0};
    if((idx!=0x6061U && idx!=0x2620U)||expected_state!=0x7FU||!drain()||!canopen_sdo_build_read(NODE,idx,0,&tx))return false;
    trace("TX_REQUEST",&tx);
    if(can_backend_send(&bus,&tx)!=CAN_BACKEND_OK)return false;
    trace("TX_DONE_OBSERVED",&tx);
    int64_t end=esp_timer_get_time()+250000;
    while(esp_timer_get_time()<end){
        CanFrame rx={0};CanopenSdoResponse p={0};
        CanBackendResult r=can_backend_receive(&bus,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK||!guard_frame(&rx)||!fresh())return false;
        trace("RX_OBSERVED",&rx);
        if(rx.id==canopen_heartbeat_id(NODE)){
            if(rx.dlc!=1||rx.data[0]!=0x7F)return false;
        }
        for(unsigned i=0;i<4;i++)if(rx.id==0x180U+i*0x100U+NODE)return false;
        if(!is_sdo(&rx))continue;
        if(esp_timer_get_time()>=end||rx.id!=canopen_sdo_tx_id(NODE)||!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=idx||p.subindex!=0)return false;
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){
            ++probe_aborts;printf("PROBE,0x%04X,ABORT,0x%08" PRIX32 "\n",(unsigned)idx,p.abort_code);return true;
        }
        if(p.type!=CANOPEN_SDO_RESPONSE_READ)return false;
        ++probe_reads;printf("PROBE,0x%04X,READ,width=%u,value=0x%08" PRIX32 "\n",(unsigned)idx,(unsigned)p.data_size,p.value);
        return true;
    }
    if(!fresh()||!drain())return false;
    ++probe_timeouts;printf("PROBE,0x%04X,TIMEOUT_250MS\n",(unsigned)idx);
    return true;
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04I-J6: VERIFIED PRE-OP OD EXCEPTIONS =====\n");
    printf("Node %u only. Confirm model-specific terminal supply, secured unloaded fixture, verified brake, independently verified physical torque inhibition and independent stop; no other controller. If any prerequisite is missing, cancel.\n", (unsigned)NODE);
    printf("J6 existing baseline 100 ms heartbeat, RPDO4 type 1, requested mode 1. One PRE-OP command and read-only 6061/2620 probes. No START/reset/enable/targets/SYNC. Type r then Enter to confirm.\n");
    if(!test_confirm_run()){printf("D04I CANCELLED\n");return;}
    can_twai_init(&bus);
    if(!can_backend_valid(&bus)||!observe_state(CANOPEN_HEARTBEAT_OPERATIONAL)||!baseline())goto stop;
    if(!transition(CANOPEN_NMT_PRE_OPERATIONAL,CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||!baseline())goto stop;
    printf("PREOP_BASELINE,PASS\n");
    if(!probe(0x6061)||!read_eq(0x6041,0,2,0x0414)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL))goto stop;
    if(!probe(0x2620)||!read_eq(0x6041,0,2,0x0414)||!observe_state(CANOPEN_HEARTBEAT_PRE_OPERATIONAL)||!baseline())goto stop;
    can_twai_print_status();
    printf("D04I_J6_COUNTS,valid=%u,probe_timeouts=%u,probe_aborts=%u,probe_reads=%u,nmt_attempted=%u\n",valid_reads,probe_timeouts,probe_aborts,probe_reads,(unsigned)nmt_attempted);
    printf("D04I CHARACTERIZATION COMPLETE: review individual PROBE results. Left PRE-OP. No motion authorized.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04I_J6_COUNTS,valid=%u,probe_timeouts=%u,probe_aborts=%u,probe_reads=%u,nmt_attempted=%u\n",valid_reads,probe_timeouts,probe_aborts,probe_reads,(unsigned)nmt_attempted);
    printf("D04I STOPPED: unexpected state or transaction; no retries or further commands. No motion authorized.\n");
}
