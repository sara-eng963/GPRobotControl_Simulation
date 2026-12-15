/* J6 ACK-independent self-test comparison candidate, derived from Sara DACK at 0a79188.
 * Standalone diagnostic only. Build against pinned Sara worktree.
 * No writes, heartbeat restoration, NMT, PDO, SYNC, retries or motion.
 * Not compiled/tested at authoring time. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"

#if TEST_NODE != 6 || TEST_JOINT != 6
#error "DACKS reviewed candidate restricted to J6/node6"
#endif

#define MAX_READS 222U
#define OBS_US 50000LL
#define PERIOD_US 100000LL
#define HB_FRESH_US 3000000LL

static unsigned hb_count;
static uint8_t hb_state=0xffU;
static int64_t hb_us;
static bool ambient_bad;
static int64_t now(void){return esp_timer_get_time();}

/* All time stamps here are application dequeue times, not wire times. */
static bool ambient(const CanFrame *f)
{
    if(f->id==0x706U && f->dlc==1U){
        uint8_t s=f->data[0];
        if((s!=4U && s!=5U && s!=0x7fU) ||
           (hb_state!=0xffU && s!=hb_state))return false;
        hb_state=s;hb_us=now();++hb_count;return true;
    }
    return (f->id==0x186U || f->id==0x286U ||
            f->id==0x386U || f->id==0x486U) &&
           f->dlc>0U && f->dlc<=8U;
}
static void raw(const char *label,unsigned seq,const CanFrame *f)
{
    printf("DACKS_%s,seq=%u,dequeue_us=%" PRId64 ",id=%03X,dlc=%u,data=",
           label,seq,now(),(unsigned)f->id,(unsigned)f->dlc);
    for(unsigned i=0;i<f->dlc && i<8U;++i)printf("%02X",f->data[i]);
    putchar('\n');
}
static bool idle(CanBackend *b,int64_t end)
{
    do {
        CanFrame f={0};
        CanBackendResult r=can_backend_receive(b,&f);
        if(r==CAN_BACKEND_ERROR)return false;
        if(r==CAN_BACKEND_OK){
            if(!ambient(&f)){raw("UNEXPECTED_IDLE",0,&f);return false;}
        }else vTaskDelay(1);
        if(!can_twai_diag_clean())return false;
    }while(now()<end);
    return true;
}
static bool fresh(void){return hb_us!=0 && now()-hb_us<=HB_FRESH_US;}

void app_main(void)
{
    CanBackend b={0};
    unsigned attempted=0,valid=0,failed_tx=0,reply_after_failed=0;
    const char *reason="NONE";
    printf("DACKS: J6/node6 self-test diagnostic (remote ACK not required; loopback OFF), max %u fixed position uploads.\n",MAX_READS);
    printf("Independently inhibit torque throughout, secure unloaded fixture, verify rated supply and termination, sole active controller and independent cutoff. No writes, NMT, heartbeat restoration, SYNC or motion. Enter R + Enter to authorize once.\n");
    setvbuf(stdin,NULL,_IONBF,0);
    unsigned count=0;int first=0;
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(count)break;continue;}
        if(!count)first=c;
        if(count<2U)++count;
    }
    if(count!=1U||first!='R'){puts("DACKS_CANCELLED");return;}
    can_twai_init(&b);
    if(!can_backend_valid(&b)){puts("DACKS_BLOCKED,INIT");return;}
    /* Stable selected-node heartbeat and clean receive-only baseline. */
    int64_t deadline=now()+8000000LL;
    while(hb_count<3U && now()<deadline)
        if(!idle(&b,now()+10000LL)){reason="ENTRY_RX_OR_TRANSPORT";goto finish;}
    if(hb_count<3U||!fresh()||!idle(&b,now()+500000LL)||!fresh()){
        reason="ENTRY_HEARTBEAT_OR_QUIET";goto finish;
    }
    printf("DACKS_ENTRY,PASS,hb_state=%02X,hb_count=%u\n",(unsigned)hb_state,hb_count);
    for(unsigned seq=1;seq<=MAX_READS;++seq){
        if(!fresh()||!can_twai_diag_clean()||!idle(&b,now()+1000LL)){
            reason="PRE_TX_GUARD";break;
        }
        CanFrame tx={0};
        if(!canopen_sdo_build_read(6U,0x6064U,0U,&tx)||
           tx.id!=0x606U||tx.dlc!=8U||tx.data[0]!=0x40U){
            reason="REQUEST_CONSTRUCTION";break;
        }
        int64_t start=now();
        ++attempted;
        CanBackendResult sent=can_backend_send(&b,&tx);
        int64_t returned=now();
        bool tx_ok=sent==CAN_BACKEND_OK;
        if(!tx_ok)++failed_tx;
        unsigned matched=0,other_sdo=0;
        bool rx_bad=false;
        ambient_bad=false;
        /* Deliberately drain after a failed TX. Never transmit again on
         * failure. Backend RX is independent of the latched TX block. */
        int64_t end=returned+OBS_US;
        while(now()<end){
            CanFrame f={0};
            CanBackendResult r=can_backend_receive(&b,&f);
            if(r==CAN_BACKEND_ERROR){rx_bad=true;break;}
            if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
            if(f.id>=0x581U && f.id<=0x5ffU){
                CanopenSdoResponse rep={0};
                bool exact=f.id==0x586U && f.dlc==8U &&
                    canopen_sdo_parse_response(6U,&f,&rep) &&
                    rep.index==0x6064U && rep.subindex==0U &&
                    rep.type==CANOPEN_SDO_RESPONSE_READ && rep.data_size==4U;
                raw(exact?"MATCHED_REPLY":"OTHER_SDO",seq,&f);
                if(exact)++matched;else ++other_sdo;
            }else if(!ambient(&f)){
                raw("UNEXPECTED_RX",seq,&f);ambient_bad=true;
            }
        }
        if(!tx_ok && matched==1U && !other_sdo && !rx_bad && !ambient_bad)
            ++reply_after_failed;
        printf("DACKS_READ,seq=%u,start_us=%" PRId64 ",return_us=%" PRId64 ",tx_ok=%u,matched=%u,other_sdo=%u,rx_error=%u,unexpected=%u\n",
               seq,start,returned,(unsigned)tx_ok,matched,other_sdo,(unsigned)rx_bad,(unsigned)ambient_bad);
        if(!tx_ok){reason="TX_FAILED_OBSERVATION_COMPLETE";break;}
        if(matched!=1U||other_sdo||rx_bad||ambient_bad||!fresh()||!can_twai_diag_clean()){
            reason="REPLY_OR_TRANSPORT_GUARD";break;
        }
        ++valid;
        if(!idle(&b,start+PERIOD_US)){
            reason="INTER_READ_IDLE_FAULT";break;
        }
    }
finish:
    printf("DACKS_END,attempted=%u,valid=%u,failed_tx=%u,reply_after_failed=%u,reason=%s\n",
           attempted,valid,failed_tx,reply_after_failed,reason);
    can_twai_print_status();
    puts("No further application TX. ACK-independent diagnostic only; no normal ACK qualification or motion release.");
}
