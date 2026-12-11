/* D04B: one allowlisted RPDO4 transmission-type write and verification.
 * No target, controlword, mode, NMT, heartbeat, SYNC or save command.
 * Independently inhibit motion before powering/testing. Not safety-rated.
 */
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
        if(c=='\r'||c=='\n'){if(!n&&!over)continue;s[n]=0;return !over&&!strcmp(s,"CONFIG D04B");}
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
        if(rx.id==canopen_heartbeat_id(NODE)&&rx.dlc==1&&rx.data[0]==0)return false;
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
static bool read_type(uint32_t *value){
    CanFrame f={0};
    return canopen_sdo_build_read(NODE,0x1403,2,&f)&&exchange(&f,0x1403,2,1,false,value);
}
static bool precheck(void){
    /* These are observed baseline values, not proof of torque inhibition. */
    return read_eq(0x2615,0,2,NODE)&&read_eq(0x6040,0,2,2)&&
        read_eq(0x6041,0,2,0x0414)&&read_eq(0x260E,0,2,0)&&
        read_eq(0x6060,0,1,1)&&read_eq(0x1603,0,1,1)&&
        read_eq(0x1603,1,4,0x607A0020)&&read_eq(0x1403,1,4,0x502);
}
void app_main(void){
    CanFrame tx={0};uint32_t before=0,after=0;bool attempted=false;
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04B: RPDO4 CONFIGURATION ACK AND READBACK =====\n");
    printf("Node 2 only. Verify correct rated supply, secured actuator, independent motion inhibition and stop, no other CAN controller.\n");
    printf("One volatile SDO write 1403:02=1 only. No motion, save, NMT or SYNC. Type CONFIG D04B to confirm.\n");
    if(!confirm()){printf("D04B CANCELLED\n");return;}
    can_twai_init(&bus);
    if(!can_backend_valid(&bus)||!precheck()||!read_type(&before)||(before!=1&&before!=255))goto stop;
    printf("BEFORE,%" PRIu32 "\n",before);
    if(!canopen_sdo_build_write_u8(NODE,0x1403,2,1,&tx))goto stop;
    attempted=true;
    if(!exchange(&tx,0x1403,2,0,true,NULL))goto stop;
    printf("WRITE_ACK,PASS\n");
    vTaskDelay(pdMS_TO_TICKS(100));
    if(!read_type(&after)||after!=1||!precheck())goto stop;
    printf("AFTER,%" PRIu32 "\n",after);
    can_twai_print_status();
    printf("D04B CONFIGURATION ACK/READBACK: PASS; SYNC behavior and persistence NOT TESTED. No motion authorized.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04B STOPPED: %s; no retries. Verify configuration independently. No motion authorized.\n",attempted?"write effect may be unknown":"precheck did not authorize write");
}
