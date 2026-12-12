/* D08-T: read-only timing characterization, independent of locked streaming.
 * SDO uploads only. No heartbeat, NMT, PDO demand, SYNC, or downloads.
 * Software timestamps characterize this ESP32 backend, not wire latency. */
#include "d2d_stream.h"
#include "test_console.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#include "canopen_heartbeat.h"
#include "esp_timer.h"
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define NODE TEST_NODE
#define PERIOD_US 2000LL
#define N 1000U
#define BURST 100U
static CanBackend bus;
static const char *reason="NONE";
static unsigned hb,pdo1,pdo3,attempted,valid,late;
static int64_t last_hb;
static uint32_t cache,actual;
static int64_t latency[N],tx_latency[N],release_late[N];
static int64_t ordered[N];
static uint16_t bad_id;
static uint8_t bad_dlc,bad_data[8];
static uint16_t failed_index;
static uint32_t bad_value;
static bool fail(const char *s){if(!strcmp(reason,"NONE"))reason=s;return false;}
static int64_t now(void){return esp_timer_get_time();}
static bool reject(const CanFrame *f,const char *s){
    bad_id=f->id;bad_dlc=f->dlc;memcpy(bad_data,f->data,8);
    return fail(s);
}
static bool observe(const CanFrame *f){
    if(f->id==canopen_heartbeat_id(NODE)&&f->dlc==1U&&f->data[0]==4U){
        ++hb;last_hb=now();return true;
    }
    if(f->id==0x180U+NODE&&f->dlc==6U){
        ++pdo1;
        uint16_t sw=(uint16_t)f->data[4]|((uint16_t)f->data[5]<<8);
        if(sw!=0x0434U)return reject(f,"PDO_STATUS_CHANGED");
        return true;
    }
    if(f->id==0x380U+NODE&&f->dlc==8U){++pdo3;return true;}
    return reject(f,"UNEXPECTED_FRAME");
}
static bool drain(void){
    int64_t end=now()+2000;
    for(;;){
        CanFrame f={0};CanBackendResult q=can_backend_receive(&bus,&f);
        if(q==CAN_BACKEND_WOULD_BLOCK)return true;
        if(q!=CAN_BACKEND_OK||now()>=end)return fail("RX_BACKEND_OR_BACKLOG");
        if(!observe(&f))return false;
    }
}
static bool wait_idle(unsigned ms){
    int64_t end=now()+(int64_t)ms*1000;
    do{
        if(!drain())return false;
        vTaskDelay(1);
    }while(now()<end);
    return drain();
}
static bool fresh(void){
    return (last_hb&&now()-last_hb<=350000)||fail("ALARM_HEARTBEAT_NOT_FRESH");
}
/* No other application TX function exists in this test path. */
static bool read_od(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value,
                    int64_t deadline,int64_t *start,int64_t *done,int64_t *received){
    CanFrame f={0};CanopenSdoResponse reply={0};
    failed_index=idx;
    if(!drain()||!fresh())return false;
    if(!canopen_sdo_build_read(NODE,idx,sub,&f)||
       f.id!=canopen_sdo_rx_id(NODE)||f.dlc!=8U||f.data[0]!=0x40U)
        return fail("TX_ALLOWLIST");
    *start=now();
    if(*start>=deadline)return fail("RELEASE_DEADLINE");
    if(can_backend_send(&bus,&f)!=CAN_BACKEND_OK)return fail("TX_BACKEND");
    *done=now();
    if(*done>=deadline)return fail("TX_DEADLINE");
    while(now()<deadline){
        CanBackendResult q=can_backend_receive(&bus,&f);
        if(q==CAN_BACKEND_WOULD_BLOCK)continue;
        if(q!=CAN_BACKEND_OK)return fail("RX_BACKEND");
        int64_t t=now();
        if(f.id!=canopen_sdo_tx_id(NODE)){
            if(!observe(&f))return false;
            continue;
        }
        if(!canopen_sdo_parse_response(NODE,&f,&reply)||reply.index!=idx||
           reply.subindex!=sub||reply.type!=CANOPEN_SDO_RESPONSE_READ||
           reply.data_size!=width)return reject(&f,"SDO_REPLY_INVALID");
        *received=t;*value=reply.value;
        return (t<deadline)||fail("RX_DEADLINE");
    }
    return fail("RX_DEADLINE");
}
static bool read_slow(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *v){
    int64_t a=0,b=0,c=0;
    return read_od(idx,sub,width,v,now()+50000,&a,&b,&c);
}
static bool eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t v=0;
    if(!read_slow(idx,sub,width,&v))return false;
    if(v!=expected){bad_value=v;return fail("REGISTER_CHANGED");}
    return true;
}
static bool baseline(void){
    return eq(0x2615,0,2,NODE)&&eq(0x6040,0,2,0U)&&eq(0x6041,0,2,0x0434U)&&
           eq(0x260E,0,2,0x20U)&&eq(0x1017,0,2,100U)&&
           eq(0x1016,1,4,0x007F07D0U)&&eq(0x6081,0,4,0U)&&eq(0x60FF,0,4,0U)&&
           eq(0x6060,0,1,7U)&&eq(0x1403,2,1,1U)&&eq(0x261C,0,2,0U)&&
           read_slow(0x607A,0,4,&cache)&&read_slow(0x6064,0,4,&actual);
}
static bool benchmark(void){
    if(!wait_idle(1200)||hb<3U||!fresh()||!baseline())return fail("ENTRY");
    for(unsigned base=0;base<N;base+=BURST){
        /* One 200 ms burst, then scheduler/guard interval. No claim of
         * uninterrupted 2 s qualification. No console output in bursts. */
        int64_t release=now()+PERIOD_US;
        for(unsigned j=0;j<BURST;j++,release+=PERIOD_US){
            while(now()<release){if(!drain())return false;}
            unsigned i=base+j;
            uint16_t idx=(i&1U)?0x6041U:0x6064U;
            uint8_t width=(i&1U)?2U:4U;
            int64_t t=0,td=0,tr=0;
            uint32_t v=0;
            ++attempted;
            if(!read_od(idx,0,width,&v,release+PERIOD_US,&t,&td,&tr)){++late;return false;}
            if(idx==0x6041U&&v!=0x0434U){bad_value=v;return fail("STATUS_CHANGED");}
            release_late[i]=t-release;tx_latency[i]=td-t;latency[i]=tr-t;
            ++valid;
        }
        if(!wait_idle(30)||!fresh()||!baseline())return false;
    }
    return true;
}
static int cmp(const void *a,const void *b){
    int64_t x=*(const int64_t *)a,y=*(const int64_t *)b;
    return (x>y)-(x<y);
}
static void stats(const char *label,const int64_t *a,unsigned n){
    if(!n)return;
    memcpy(ordered,a,n*sizeof *a);qsort(ordered,n,sizeof *a,cmp);
    printf("D08_T_STATS,%s,n=%u,min=%" PRId64 ",median=%" PRId64
           ",p99=%" PRId64 ",max=%" PRId64 "\n",label,n,ordered[0],
           ordered[n/2],ordered[(99U*n+99U)/100U-1U],ordered[n-1]);
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D08: TIMING CHARACTERIZATION =====\n");
    printf("J%u node%u. t = read-only 2ms SDO benchmark; s = virtual six-joint scheduler and fault tests (no CAN); m = existing locked streaming path.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
    printf("Verify independent torque inhibition, secured fixture, rated supply, stop/brake and isolated controller. No heartbeat, NMT, RPDO, SYNC or SDO writes in t.\n");
    printf("10 bursts of 100 alternating position/status uploads at 2ms; guard/idle interval between bursts. Abort on first missing/late response or unexpected state.\n");
    int c=0;unsigned n=0;
    for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(n)break;continue;}if(!n)c=ch;if(n<2U)++n;}
    if(n!=1U)return;
    if(c=='s'){d2d_simulate();return;}
    if(c=='m'){d2d_run(8);return;}
    if(c!='t')return;
    if(TEST_JOINT!=2U||NODE!=2U){printf("D08_T_BLOCKED: reviewed J2/node2 baseline only.\n");return;}
    can_twai_init(&bus);
    bool ok=can_backend_valid(&bus)&&benchmark();
    can_twai_print_status();
    stats("REQUEST_TO_RX_US",latency,valid);stats("REQUEST_TO_TX_DONE_US",tx_latency,valid);
    stats("RELEASE_DELAY_US",release_late,valid);
    int64_t delta=(int64_t)cache-(int64_t)actual;
    printf("D08_T_BASELINE,cache=%08" PRIX32 ",actual=%08" PRIX32 ",raw_difference=%" PRId64 "\n",cache,actual,delta);
    printf("D08_T_DETAIL,last_index=%04X,bad_value=%08" PRIX32 ",bad_id=%03X,bad_dlc=%u,data=",(unsigned)failed_index,bad_value,(unsigned)bad_id,(unsigned)bad_dlc);
    for(unsigned i=0;i<bad_dlc&&i<8U;i++)printf("%02X",(unsigned)bad_data[i]);
    putchar('\n');
    printf("D08_T_END,%s,attempted=%u,valid=%u,deadline_or_read_fail=%u,hb=%u,tpdo1=%u,tpdo3=%u,reason=%s\n",
           ok?"COMPLETE_READ_ONLY":"STOPPED",attempted,valid,late,hb,pdo1,pdo3,reason);
    printf("SDO timing only; no PDO/SYNC streaming, physical motion, or six-node qualification inferred. No automatic advance.\n");
}
