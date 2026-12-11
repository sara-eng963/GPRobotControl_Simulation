/* D04E: passive application receive after NMT Stop. No application TX.
 * TWAI may acknowledge frames normally. Maintain independent motion inhibition. */
#include <stdio.h>
#include <stdint.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_heartbeat.h"
#define NODE TEST_NODE
void app_main(void){
    CanBackend b={0};
    printf("\n===== D04E: PASSIVE POST-STOP OBSERVATION =====\n");
    printf("Node %u; 10 s; no application TX, no SDO or NMT. Keep independent motion inhibition.\n", (unsigned)NODE);
    can_twai_init(&b);
    if(!can_backend_valid(&b)){printf("D04E BLOCKED: backend\n");return;}
    unsigned total=0,hb=0,pdo=0,other=0,invalid=0,errors=0;
    unsigned states[256]={0};
    int64_t end=esp_timer_get_time()+10000000;
    while(esp_timer_get_time()<end){
        CanFrame f={0};
        CanBackendResult r=can_backend_receive(&b,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK){++errors;break;}
        ++total;
        if(f.id==0x700U+NODE){
            CanopenHeartbeat h={0};
            if(canopen_heartbeat_parse(&f,&h)&&h.node_id==NODE){++hb;++states[h.state];}
            else ++invalid;
        }else{
            int is_pdo=0;
            for(unsigned i=0;i<4;i++)if(f.id==0x180U+0x100U*i+NODE)is_pdo=1;
            if(is_pdo)++pdo;else ++other;
        }
        if(total<=64){
            printf("RX,%" PRId64 ",0x%03X,%u,",esp_timer_get_time(),(unsigned)f.id,(unsigned)f.dlc);
            for(unsigned j=0;j<f.dlc&&j<8;++j)printf("%02X",(unsigned)f.data[j]);
            putchar('\n');
        }
    }
    for(unsigned i=0;i<256;i++)if(states[i])printf("HB_STATE,0x%02X,%u\n",i,states[i]);
    printf("SUMMARY,total=%u,hb=%u,pdo=%u,other=%u,invalid=%u,errors=%u\n",total,hb,pdo,other,invalid,errors);
    can_twai_print_status();
    printf("D04E: %s. State must be inferred only from received evidence. No motion authorized.\n",errors?"OBSERVATION INTERRUPTED":total?"FRAMES OBSERVED":"NO FRAMES OBSERVED");
}
