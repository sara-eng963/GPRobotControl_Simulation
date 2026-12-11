/* D04F: bounded post-NMT-stop SDO probe; one read only, no writes,
 * no NMT, no automatic recovery or retry. Maintain independent inhibition. */
#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#define NODE TEST_NODE
static void trace(const char *event,const CanFrame *f){
    printf("FRAME,%" PRId64 ",%s,0x%03X,%u,",esp_timer_get_time(),event,(unsigned)f->id,(unsigned)f->dlc);
    for(unsigned j=0;j<f->dlc&&j<8;++j)printf("%02X",(unsigned)f->data[j]);
    putchar('\n');
}
void app_main(void){
    CanBackend b={0}; CanFrame tx={0},rx={0}; CanopenSdoResponse p={0};
    const char *result="PRECHECK_FAILED";
    printf("\n===== D04F: SINGLE POST-STOP SDO READ =====\n");
    printf("Node %u; one read 6041:00 only. No NMT, writes, SYNC, or automatic recovery. Maintain independent motion inhibition.\n", (unsigned)NODE);
    can_twai_init(&b);
    if(!can_backend_valid(&b)){printf("D04F BLOCKED: backend\n");return;}
    /* Check for queued replies or boot/state activity before probing. */
    int64_t end=esp_timer_get_time()+200000;
    while(esp_timer_get_time()<end){
        CanBackendResult r=can_backend_receive(&b,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)goto done;
        trace("PREPROBE_RX",&rx);
        result="BUS_ACTIVITY_BEFORE_PROBE";goto done;
    }
    if(!canopen_sdo_build_read(NODE,0x6041,0,&tx))goto done;
    trace("TX_REQUEST",&tx);
    if(can_backend_send(&b,&tx)!=CAN_BACKEND_OK){result="TX_FAILED_OR_UNCONFIRMED";goto done;}
    trace("TX_DONE_OBSERVED",&tx);
    result="NO_SDO_RESPONSE";
    end=esp_timer_get_time()+250000;
    while(esp_timer_get_time()<end){
        CanBackendResult r=can_backend_receive(&b,&rx);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK){result="RX_ERROR";break;}
        trace("RX_OBSERVED",&rx);
        if(rx.id!=canopen_sdo_tx_id(NODE))continue;
        if(!canopen_sdo_parse_response(NODE,&rx,&p)||p.index!=0x6041||p.subindex!=0){result="UNEXPECTED_RESPONSE";break;}
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){printf("ABORT,0x%08" PRIX32 "\n",p.abort_code);result="EXPLICIT_ABORT";break;}
        if(p.type==CANOPEN_SDO_RESPONSE_READ&&p.data_size==2){
            printf("STATUSWORD,0x%04" PRIX32 "\n",p.value);result="VALID_SDO_RESPONSE";break;
        }
        result="UNEXPECTED_RESPONSE";break;
    }
done:
    can_twai_print_status();
    printf("D04F RESULT: %s; no retries, no recovery sent. No motion authorized.\n",result);
}
