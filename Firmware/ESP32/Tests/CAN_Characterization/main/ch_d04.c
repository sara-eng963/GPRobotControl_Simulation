/* D04 setup sequence and freshness latch logic from shared cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "ch_transport.h"
#define HB_TRACE_CAP 128U
static struct {int64_t t;uint8_t state;} hb_trace[HB_TRACE_CAP];
static int upload(uint16_t idx,uint8_t sub,uint8_t width,bool optional,uint32_t *v){
    ChReply p={0};if(!ch_upload(idx,sub,width,optional,&p,5))return -1;
    if(p.abort)return 0;
    *v=p.value;return 1;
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

bool ch_d04(unsigned hb_ms,unsigned fb_ms,unsigned duration){
    uint32_t producer=0,count=0,raw=0,cob=0,m1=0,m2=0;
    if(upload(0x1017,0,2,false,&producer)!=1)return false;
    int r=upload(0x1016,0,1,true,&count);
    if(r<0)return false;
    if(!r)count=1;
    if(count>127)return false;
    for(unsigned i=1;i<=count;++i){
        r=upload(0x1016,(uint8_t)i,4,true,&raw);if(r<0)return false;
        if(r)printf("CONSUMER,%u,node=%u,timeout_ms=%u\n",i,(unsigned)((raw>>16)&255),(unsigned)(raw&65535));
    }
    if(!producer || upload(0x1803,1,4,false,&cob)!=1 ||
       upload(0x1a03,0,1,false,&count)!=1 || count!=2 ||
       upload(0x1a03,1,4,false,&m1)!=1 || upload(0x1a03,2,4,false,&m2)!=1 ||
       cob!=0x486||m1!=0x60640020U||m2!=0x60410010U)return false;
    if(hb_ms<=producer||duration*1000UL<11UL*producer||duration*1000UL<=hb_ms||duration*1000UL<=fb_ms)return false;
    if(!ch_monitor_begin())return false;
    printf("MONITOR_START,heartbeat_ms=%u,feedback_ms=%u,duration_s=%u\n",hb_ms,fb_ms,duration);
    Watch w={0};int64_t start=esp_timer_get_time(),end=start+(int64_t)duration*1000000,report=start+1000000;
    bool transport_ok=true;
    while(esp_timer_get_time()<end){
        ChFrame f={0};int rr=ch_monitor_receive(&f);int64_t now=esp_timer_get_time();
        freshness(&w,now,start,(int64_t)hb_ms*1000,(int64_t)fb_ms*1000);
        if(rr<0){latch(&w,F_RX,now,"RX backend/queue error");transport_ok=false;break;}
        if(rr==1){
            if(f.id==0x706){
                if(f.len!=1){++w.malformed;latch(&w,F_INVALID,now,"invalid heartbeat");}
                else if(f.data[0]==0){latch(&w,F_BOOT,now,"drive boot-up/restart");}
                else if(f.data[0]==4||f.data[0]==5||f.data[0]==0x7f){
                    if(w.last_hb&&!w.hb_stale){int64_t g=now-w.last_hb;if(!w.gaps||g<w.min_gap)w.min_gap=g;if(g>w.max_gap)w.max_gap=g;w.sum_gap+=(uint64_t)g;++w.gaps;}
                    if(w.hb_count<HB_TRACE_CAP){hb_trace[w.hb_count].t=now;hb_trace[w.hb_count].state=f.data[0];}
                    w.last_hb=now;w.state=f.data[0];++w.hb_count;
                }else{++w.malformed;latch(&w,F_INVALID,now,"unknown heartbeat state");}
            }else if(f.id==0x486){
                if(f.len!=6){++w.malformed;latch(&w,F_INVALID,now,"invalid TPDO4");}
                else{
                    uint32_t u=(uint32_t)f.data[0]|((uint32_t)f.data[1]<<8)|((uint32_t)f.data[2]<<16)|((uint32_t)f.data[3]<<24);
                    w.pos=(int32_t)u;w.status=(uint16_t)f.data[4]|((uint16_t)f.data[5]<<8);
                    w.last_fb=now;++w.fb_count;if(w.status&8U)latch(&w,F_ALARM,now,"statusword fault");
                }
            }
            freshness(&w,now,start,(int64_t)hb_ms*1000,(int64_t)fb_ms*1000);
        }
        if(now>=report){printf("AGE,%" PRId64 ",hb_us=%" PRId64 ",fb_us=%" PRId64 ",nmt=0x%02X,pos=%" PRId32 ",status=0x%04X,latch=0x%02X\n",now,w.last_hb?now-w.last_hb:-1,w.last_fb?now-w.last_fb:-1,(unsigned)w.state,w.pos,(unsigned)w.status,w.latched);report=now+1000000;}
        if(!rr)vTaskDelay(1);
    }
    printf("CH_D04_SUMMARY,hb=%u,intervals=%u,fb=%u,malformed=%u,hb_loss=%u,hb_return=%u,fb_loss=%u,fb_return=%u,latch=0x%02X\n",w.hb_count,w.gaps,w.fb_count,w.malformed,w.hb_loss,w.hb_return,w.fb_loss,w.fb_return,w.latched);
    if(w.gaps)printf("HB_INTERVAL_US,min=%" PRId64 ",mean=%" PRIu64 ",max=%" PRId64 "\n",w.min_gap,w.sum_gap/w.gaps,w.max_gap);
    for(unsigned i=0;i<w.hb_count&&i<HB_TRACE_CAP;++i)printf("HEARTBEAT,%u,%" PRId64 ",0x%02X\n",i+1,hb_trace[i].t,(unsigned)hb_trace[i].state);
    if(w.hb_count>HB_TRACE_CAP)printf("HB_TRACE_TRUNCATED,%u\n",w.hb_count-HB_TRACE_CAP);
    puts("D04 REVIEW REQUIRED: >=10 healthy intervals, expected timing, counters, controlled loss/return evidence. No motion authorization.");
    return transport_ok;
}
