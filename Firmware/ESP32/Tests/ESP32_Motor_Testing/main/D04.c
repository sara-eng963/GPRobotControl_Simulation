/* Volume 2D D04: heartbeat and feedback supervision, physical actuator.
 * Only SDO uploads during setup. No NMT, PDO, SYNC, heartbeat TX or writes.
 * Motor must be independently motion-inhibited throughout, even on loss/recovery.
 * Default TPDO4 mapping must be confirmed by D03. No assumption of periodic TPDO4.
 * Software dequeue timestamps; not a qualified real-time watchdog.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#include "canopen_heartbeat.h"
#include "avatar_m_pdo.h"

static uint8_t node;
#define HB_TRACE_CAP 128U
static struct { int64_t t; uint8_t state; } hb_trace[HB_TRACE_CAP];
static bool read_line(char *buf,size_t cap) {
    size_t n=0; bool overflow=false;
    for (;;) {
        int c=getchar();
        if(c==EOF) {clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n') {if(!n&&!overflow)continue;buf[n]='\0';return !overflow;}
        if(n+1<cap)buf[n++]=(char)c;else overflow=true;
    }
}
static bool number(const char *prompt,unsigned long min,unsigned long max,unsigned long *out) {
    char s[24],*end;
    printf("%s\n",prompt);
    if(!read_line(s,sizeof s)||s[0]<'0'||s[0]>'9')return false;
    unsigned long n=strtoul(s,&end,10);
    if(*end||n<min||n>max)return false;
    *out=n;return true;
}
/* One outstanding SDO. Return 1 valid, 0 abort, -1 transport/protocol failure. */
static int upload(CanBackend *b,uint16_t index,uint8_t sub,uint8_t width,uint32_t *value,uint32_t *abort) {
    CanFrame f={0}; CanopenSdoResponse p={0};
    *abort=0;
    /* Drain already queued traffic; reject orphan SDO replies for this node. */
    int64_t until=esp_timer_get_time()+10000;
    for (;;) {
        CanBackendResult r=can_backend_receive(b,&f);
        if(r==CAN_BACKEND_ERROR)return -1;
        if(r==CAN_BACKEND_WOULD_BLOCK)break;
        if(f.id==canopen_sdo_tx_id(node)||esp_timer_get_time()>=until)return -1;
    }
    if(!canopen_sdo_build_read(node,index,sub,&f)||can_backend_send(b,&f)!=CAN_BACKEND_OK)return -1;
    until=esp_timer_get_time()+50000;
    while(esp_timer_get_time()<until) {
        CanBackendResult r=can_backend_receive(b,&f);
        if(r==CAN_BACKEND_ERROR)return -1;
        if(r==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(f.id!=canopen_sdo_tx_id(node))continue;
        if(esp_timer_get_time()>=until||!canopen_sdo_parse_response(node,&f,&p)||p.index!=index||p.subindex!=sub)return -1;
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT){*abort=p.abort_code;return 0;}
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||(width&&p.data_size!=width))return -1;
        *value=p.value;
        printf("SDO,0x%04X,%u,0x%08" PRIX32 "\n",(unsigned)index,(unsigned)sub,*value);
        return 1;
    }
    return -1;
}
static bool unsupported(uint32_t a){return a==0x06020000U||a==0x06090011U;}
static bool consumer_config(CanBackend *b) {
    uint32_t count=0,raw=0,a=0;
    int r=upload(b,0x1016,0,1,&count,&a);
    if(r<0||(r==0&&!unsupported(a)))return false;
    if(r==0){printf("1016:00 unavailable; probing entry 1 only\n");count=1;}
    if(count>127)return false;
    for(uint32_t i=1;i<=count;i++){
        r=upload(b,0x1016,(uint8_t)i,4,&raw,&a);
        if(r<0||(r==0&&!unsupported(a)))return false;
        if(r==0){printf("CONSUMER,%" PRIu32 ",UNSUPPORTED,0x%08" PRIX32 "\n",i,a);continue;}
        printf("CONSUMER,%" PRIu32 ",monitored_node=%u,timeout_ms=%u\n",i,(unsigned)((raw>>16)&0xff),(unsigned)(raw&0xffff));
    }
    return true;
}

enum { F_HB=1, F_FB=2, F_ALARM=4, F_BOOT=8, F_RX=16, F_INVALID=32 };
typedef struct {
    int64_t last_hb,last_fb,first_fault,min_gap,max_gap;
    uint64_t sum_gap;
    unsigned hb_count,gaps,fb_count,malformed,latched;
    unsigned hb_loss,fb_loss,hb_return,fb_return;
    bool hb_stale,fb_stale;
    uint8_t state;
    uint16_t status;
    int32_t pos;
} Watch;
static void latch(Watch *w,unsigned bits,int64_t now,const char *why) {
    unsigned fresh=bits & ~w->latched;
    if(fresh){if(!w->latched)w->first_fault=now;w->latched|=fresh;printf("FAULT,%" PRId64 ",%s,mask=0x%02X\n",now,why,w->latched);}
}
static void freshness(Watch *w,int64_t now,int64_t start,int64_t hb_limit,int64_t fb_limit) {
    bool h=now-(w->last_hb?w->last_hb:start)>=hb_limit;
    bool f=now-(w->last_fb?w->last_fb:start)>=fb_limit;
    if(h&&!w->hb_stale){++w->hb_loss;printf("HB_TIMEOUT,%" PRId64 "\n",now);latch(w,F_HB,now,"heartbeat timeout");}
    if(f&&!w->fb_stale){++w->fb_loss;printf("FB_TIMEOUT,%" PRId64 "\n",now);latch(w,F_FB,now,"feedback timeout");}
    if(!h&&w->hb_stale){++w->hb_return;printf("HB_RETURN,%" PRId64 ",LATCH_RETAINED\n",now);}
    if(!f&&w->fb_stale){++w->fb_return;printf("FB_RETURN,%" PRId64 ",LATCH_RETAINED\n",now);}
    w->hb_stale=h;w->fb_stale=f;
}
void app_main(void) {
    unsigned long n,hb_ms,fb_ms,duration;char confirm[16];
    uint32_t producer=0,a=0,cob=0,count=0,m1=0,m2=0;CanBackend b={0};
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04: HEARTBEAT AND FEEDBACK FRESHNESS =====\n");
    printf("Volume 2A/D03 prerequisites: verified 1 Mbit/s, independent stop, motion inhibited.\n");
    printf("No movement, NMT or SYNC; only setup SDO reads.\n");
    if(!number("Confirmed node ID (1..127):",1,127,&n))goto blocked;
    node=(uint8_t)n;
    if(!number("Approved heartbeat timeout in ms:",1,600000,&hb_ms)||
       !number("Approved feedback timeout in ms:",1,600000,&fb_ms)||
       !number("Observation duration seconds (1..3600):",1,3600,&duration))goto blocked;
    printf("Enter r to confirm prerequisites and read configuration:\n");
    if(!read_line(confirm,sizeof confirm)||strcmp(confirm,"r"))goto blocked;
    can_twai_init(&b);
    if(!can_backend_valid(&b))goto blocked;
    if(upload(&b,0x1017,0,2,&producer,&a)!=1||!consumer_config(&b))goto blocked_status;
    printf("PRODUCER_MS,%" PRIu32 "\n",producer);
    if(!producer){printf("Producer disabled; alternative supervision requires approval.\n");goto blocked_status;}
    if(upload(&b,0x1803,1,4,&cob,&a)!=1||upload(&b,0x1A03,0,1,&count,&a)!=1||count!=2||
       upload(&b,0x1A03,1,4,&m1,&a)!=1||upload(&b,0x1A03,2,4,&m2,&a)!=1||
       cob!=0x480U+node||m1!=0x60640020U||m2!=0x60410010U){printf("TPDO4 mapping not verified.\n");goto blocked_status;}
    printf("Use approved controller-side timeouts, not the drive's consumer timeout.\n");
    printf("Set feedback timeout from measured/approved TPDO behavior. If not periodic, this test will flag missing feedback; never send RPDO/SYNC to force it.\n");
    if(hb_ms<=producer||duration*1000UL<11UL*producer||duration*1000UL<=hb_ms||duration*1000UL<=fb_ms)goto blocked_status;
    /* Remove queued setup frames: do not count them as fresh observations. */
    {
        CanFrame old={0}; int64_t limit=esp_timer_get_time()+10000;
        for(;;){CanBackendResult r=can_backend_receive(&b,&old);
            if(r==CAN_BACKEND_WOULD_BLOCK)break;
            if(r!=CAN_BACKEND_OK||esp_timer_get_time()>=limit)goto blocked_status;
        }
    }
    printf("MONITOR_START,heartbeat_ms=%lu,feedback_ms=%lu,duration_s=%lu\n",hb_ms,fb_ms,duration);
    Watch w={0};
    int64_t start=esp_timer_get_time(),end=start+(int64_t)duration*1000000,report=start+1000000;
    while(esp_timer_get_time()<end){
        CanFrame f={0};CanBackendResult r=can_backend_receive(&b,&f);int64_t now=esp_timer_get_time();
        freshness(&w,now,start,(int64_t)hb_ms*1000,(int64_t)fb_ms*1000);
        if(r==CAN_BACKEND_ERROR){latch(&w,F_RX,now,"RX backend/queue error");break;}
        if(r==CAN_BACKEND_OK){
            if(f.id==0x700U+node){
                CanopenHeartbeat h={0};
                if(!canopen_heartbeat_parse(&f,&h)||h.node_id!=node){++w.malformed;latch(&w,F_INVALID,now,"invalid heartbeat");}
                else if(h.state==CANOPEN_HEARTBEAT_BOOTUP){latch(&w,F_BOOT,now,"drive boot-up/restart");}
                else if(h.state==CANOPEN_HEARTBEAT_STOPPED||h.state==CANOPEN_HEARTBEAT_OPERATIONAL||h.state==CANOPEN_HEARTBEAT_PRE_OPERATIONAL){
                    if(w.last_hb&&!w.hb_stale){int64_t g=now-w.last_hb;if(!w.gaps||g<w.min_gap)w.min_gap=g;if(g>w.max_gap)w.max_gap=g;w.sum_gap+=(uint64_t)g;++w.gaps;}
                    if(w.hb_count<HB_TRACE_CAP){hb_trace[w.hb_count].t=now;hb_trace[w.hb_count].state=h.state;}
                    w.last_hb=now;w.state=h.state;++w.hb_count;
                }else{++w.malformed;latch(&w,F_INVALID,now,"unknown heartbeat state");}
            }else if(f.id==0x480U+node){
                AvatarMFeedback fb={0};
                if(f.dlc!=6||!avatar_m_parse_tpdo4(node,&f,&fb)){++w.malformed;latch(&w,F_INVALID,now,"invalid TPDO4");}
                else{w.last_fb=now;w.pos=fb.actual_position;w.status=fb.statusword;++w.fb_count;if(fb.statusword&8U)latch(&w,F_ALARM,now,"statusword fault");}
            }
            freshness(&w,now,start,(int64_t)hb_ms*1000,(int64_t)fb_ms*1000);
        }
        if(now>=report){
            printf("AGE,%" PRId64 ",hb_us=%" PRId64 ",fb_us=%" PRId64 ",nmt=0x%02X,pos=%" PRId32 ",status=0x%04X,latch=0x%02X\n",now,w.last_hb?now-w.last_hb:-1,w.last_fb?now-w.last_fb:-1,(unsigned)w.state,w.pos,(unsigned)w.status,w.latched);
            report=now+1000000;
        }
        if(r==CAN_BACKEND_WOULD_BLOCK)vTaskDelay(1);
    }
    can_twai_print_status();
    printf("SUMMARY,hb=%u,intervals=%u,fb=%u,malformed=%u,hb_loss=%u,hb_return=%u,fb_loss=%u,fb_return=%u,latch=0x%02X\n",w.hb_count,w.gaps,w.fb_count,w.malformed,w.hb_loss,w.hb_return,w.fb_loss,w.fb_return,w.latched);
    if(w.gaps)printf("HB_INTERVAL_US,min=%" PRId64 ",mean=%" PRIu64 ",max=%" PRId64 "\n",w.min_gap,w.sum_gap/w.gaps,w.max_gap);
    for(unsigned i=0;i<w.hb_count&&i<HB_TRACE_CAP;++i)
        printf("HEARTBEAT,%u,%" PRId64 ",0x%02X\n",i+1,hb_trace[i].t,(unsigned)hb_trace[i].state);
    if(w.hb_count>HB_TRACE_CAP)printf("HB_TRACE_TRUNCATED,%u\n",w.hb_count-HB_TRACE_CAP);
    printf("D04: REVIEW REQUIRED (>=10 healthy intervals, expected timing, counter review, controlled loss/return evidence).\n");
    printf("Motion authorization: NONE. Fault mask retained until explicit new run/reset; no automatic re-arm.\n");
    return;
blocked_status:
    can_twai_print_status();
blocked:
    printf("D04 BLOCKED: no motion authorized.\n");
}
