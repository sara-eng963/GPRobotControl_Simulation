/* J3 address-only commissioning. No enable, target, heartbeat, NMT,
 * PDO/SYNC, auto reboot, or blind parameter copy. Save once only.
 * AVATAR v1.6: 2615:00 u16 address; 2614:00 u16 save flag 1, done 2.
 * Independent continuous torque isolation, single physical J3, known
 * clean cold history and review of persistent configuration required. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "esp_timer.h"
#include "test_console.h"
#include "drive_init.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include <limits.h>
#define NODE ((uint8_t)TEST_NODE)
static const char *why="NONE";
static int64_t deadline,last_hb,hb_limit=1500000LL;
static uint8_t state;
static unsigned hb,reads,requests,positions,disable_writes,address_writes,save_writes;
static unsigned phase;
static bool save_only_verified,legacy_sdo;
static uint8_t sdo_request_node,sdo_response_node,pdo_node;
static bool address_transition,new_heartbeat,route_probe,probe_timeout;
static int32_t pos_min=INT32_MAX,pos_max=INT32_MIN;
static int64_t now(void){return esp_timer_get_time();}
static bool fail(const char *s){if(!strcmp(why,"NONE"))why=s;return false;}
static bool clean(void){
    D2dBusInfo b={0};
    return (now()<deadline&&d2d_transport_ok()&&d2d_no_error_events()&&d2d_info(&b)&&
            b.state==0&&!b.tec&&!b.rec&&!b.errors&&!b.drops)||fail("TRANSPORT");
}
static bool fresh(void){return (hb&&now()-last_hb<=hb_limit)||fail("HEARTBEAT_STALE");}
static bool observe(const D2dRx *r){
    const CanFrame *f=&r->frame;
    const uint8_t rx_node=(address_transition&&(f->id==0x703U||f->id==0x183U||f->id==0x283U||f->id==0x383U||f->id==0x483U))?3U:pdo_node;
    if(f->id==(0x700U+rx_node)){
        if(f->dlc!=1U||(f->data[0]!=4U&&f->data[0]!=5U&&f->data[0]!=0x7FU))
            return fail("HEARTBEAT_STATE");
        if(hb&&state!=f->data[0])return fail("HEARTBEAT_CHANGED");
        if(address_transition&&rx_node==3U)new_heartbeat=true;
        state=f->data[0];last_hb=r->us;++hb;return true;
    }
    if(f->id==(0x180U+rx_node)&&f->dlc==6U){
        uint32_t raw=(uint32_t)f->data[0]|((uint32_t)f->data[1]<<8)|((uint32_t)f->data[2]<<16)|((uint32_t)f->data[3]<<24);
        int32_t p;memcpy(&p,&raw,sizeof p);
        if(p<pos_min)pos_min=p;
        if(p>pos_max)pos_max=p;
        ++positions;return true;
    }
    if((f->id==(0x280U+rx_node)&&f->dlc==6U)||(f->id==(0x380U+rx_node)&&(f->dlc==6U||f->dlc==8U))||
       (f->id==(0x480U+rx_node)&&f->dlc==6U))return true;
    printf("DADDR_UNEXPECTED_RX,id=%03" PRIX32 ",dlc=%u\n",(uint32_t)f->id,(unsigned)f->dlc);
    return fail("UNEXPECTED_RX");
}
static bool drain(void){
    D2dRx r;
    for(unsigned i=0;i<128U;++i){if(!d2d_pop(&r))return clean();if(!observe(&r))return false;}
    return fail("RX_BACKLOG");
}

static bool exchange(uint16_t idx,uint8_t sub,uint8_t width,bool write,uint32_t *value){
    CanFrame f={0};int64_t sent=0;
    if(!drain()||!fresh())return false;
    if(write){
        if(TEST_JOINT!=3U||state!=5U||sub!=0U||width!=2U)
            return fail("WRITE_GUARD");
        if(NODE==1U&&phase==1U&&idx==0x6040U&&*value==0U&&!disable_writes)++disable_writes;
        else if(phase==3U&&idx==0x2614U&&*value==1U&&!save_writes&&
                (save_only_verified&&pdo_node==3U&&((NODE==1U&&address_writes==1U)||(NODE==3U&&!address_writes&&!disable_writes))))++save_writes;
        else return fail("WRITE_ALLOWLIST");
        if(!canopen_sdo_build_write_u16(sdo_request_node,idx,sub,(uint16_t)*value,&f))return fail("BUILD");
    }else if(!canopen_sdo_build_read(sdo_request_node,idx,sub,&f))return fail("BUILD");
    const int64_t end=now()+50000LL;
    ++requests;
    if(!d2d_send(&f,end,&sent))return fail("SDO_TX");
    while(now()<end){
        D2dRx r;CanopenSdoResponse q={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        /* A legacy SDO request may receive its reply at either the old or
         * the new address. Learn the response ID from the first correlated
         * upload only; all following replies must use that exact ID. */
        uint8_t reply_node=sdo_response_node;
        if(legacy_sdo&&!reply_node&&!write&&
           (r.frame.id==0x581U||r.frame.id==0x583U))
            reply_node=(uint8_t)(r.frame.id-0x580U);
        if(!reply_node||r.frame.id!=(0x580U+reply_node)){
            if(!observe(&r))return false;
            continue;
        }
        if(r.us<=sent||!canopen_sdo_parse_response(reply_node,&r.frame,&q)||
           q.index!=idx||q.subindex!=sub||
           (write?q.type!=CANOPEN_SDO_RESPONSE_WRITE_OK:
             (q.type!=CANOPEN_SDO_RESPONSE_READ||q.data_size!=width)))
            return fail("SDO_CORRELATION_OR_REPLY");
        if(legacy_sdo&&!sdo_response_node){
            sdo_response_node=reply_node;
            printf("DADDR_SDO_ROUTE,request=%03X,response=%03X\n",(unsigned)(0x600U+sdo_request_node),(unsigned)(0x580U+sdo_response_node));
        }
        if(!write){*value=q.value;++reads;}
        return drain()&&fresh();
    }
    printf("DADDR_TIMEOUT,index=%04X,sub=%u,write=%u,request=%03X\n",(unsigned)idx,(unsigned)sub,(unsigned)write,(unsigned)(0x600U+sdo_request_node));
    if(route_probe&&clean()&&fresh()){probe_timeout=true;return false;}
    return fail("SDO_TIMEOUT");
}
static bool rd(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *v){return exchange(idx,sub,width,false,v);}
typedef DriveInitSnapshot Snapshot;
static int32_t signed32(uint32_t x){int32_t p;memcpy(&p,&x,sizeof p);return p;}
static int32_t signed16(uint32_t x){return x&0x8000U?(int32_t)(x&0xffffU)-65536:(int32_t)(x&0xffffU);}
static bool snapshot(Snapshot *s){
    return rd(0x6040,0,2,&s->cw)&&rd(0x6041,0,2,&s->sw)&&
        rd(0x2613,0,2,&s->pwm)&&rd(0x260E,0,2,&s->alarm)&&
        rd(0x6060,0,1,&s->mode)&&rd(0x261C,0,2,&s->sync)&&
        rd(0x607A,0,4,&s->cache)&&rd(0x60FF,0,4,&s->velocity_target)&&
        rd(0x6064,0,4,&s->position)&&rd(0x606C,0,2,&s->velocity)&&
        rd(0x6078,0,2,&s->current);
}
static void report(const char *tag,const Snapshot *s){
    printf("DADDR_SNAPSHOT,%s,nmt=%02X,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",pwm=%04" PRIX32 ",alarm=%04" PRIX32 ",sync=%" PRIu32 ",cache=%" PRId32 ",velocity_target=%" PRId32 ",position=%" PRId32 ",velocity_raw=%" PRId32 ",current_raw=%" PRIu32 "\n",
       tag,(unsigned)state,s->mode,s->cw,s->sw,s->pwm,s->alarm,s->sync,signed32(s->cache),signed32(s->velocity_target),signed32(s->position),signed16(s->velocity),s->current);
}
static bool read_profile(DriveInitProfile *p){
    return rd(0x2615,0,2,&p->node)&&rd(0x1017,0,2,&p->producer)&&
        rd(0x1016,1,4,&p->consumer)&&rd(0x261D,0,2,&p->current_limit)&&
        rd(0x6079,0,2,&p->voltage);
}
static int read_choice(void){
    unsigned count=0;int first=0;fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(count)return count==1U?first:0;continue;}
        if(!count)first=c;
        if(count<2U)++count;
    }
}

static bool eq(uint16_t i,uint8_t sub,uint8_t width,uint32_t expected){
    uint32_t x=0;if(!rd(i,sub,width,&x))return false;
    printf("DADDR_REGISTER,index=%04X,sub=%u,value=%08" PRIX32 ",expected=%08" PRIX32 "\n",
        (unsigned)i,(unsigned)sub,x,expected);
    return x==expected||fail("BASELINE_MISMATCH");
}
/* Live identifiers can change immediately while OD COB-ID readbacks
 * retain the old node until the saved configuration is reloaded.
 * Only a pre-save node1->node3 handoff permits either exact ID.
 * Post-restart audit remains strict and never writes PDO configuration. */
static bool pdo_id(uint16_t idx,uint32_t base,bool pre_save){
    uint32_t x=0;
    if(!rd(idx,1,4,&x))return false;
    const uint32_t expected=base+pdo_node;
    const bool deferred=pre_save&&pdo_node==3U&&x==base+1U;
    printf("DADDR_PDO_ID,index=%04X,value=%08" PRIX32 ",expected=%08" PRIX32 ",status=%s\n",
        (unsigned)idx,x,expected,x==expected?"MATCH":deferred?"DEFERRED_RESTART_CHECK":"MISMATCH");
    return x==expected||deferred||fail("BASELINE_MISMATCH");
}
static bool settings(bool pre_save){
    if(!eq(0x1016,0,1,1U)||!eq(0x6081,0,4,1500U)||
       !eq(0x6083,0,4,20000U)||!eq(0x260A,0,2,32768U)||
       !eq(0x260B,0,2,8192U)||!eq(0x1005,0,4,0x80U))return false;
    for(unsigned k=0;k<4U;++k){
        if(!pdo_id((uint16_t)(0x1400U+k),0x200U+0x100U*k,pre_save)||
           !pdo_id((uint16_t)(0x1800U+k),0x180U+0x100U*k,pre_save))return false;
    }
    return eq(0x1403,2,1,255U)&&eq(0x1803,2,1,255U)&&
           eq(0x1603,0,1,1U)&&eq(0x1603,1,4,0x607A0020U)&&
           eq(0x1A03,0,1,2U)&&eq(0x1A03,1,4,0x60640020U)&&eq(0x1A03,2,4,0x60410010U);
}
static bool baseline(Snapshot *s,DriveInitProfile *p,bool pre_save){
    if(!snapshot(s)||!read_profile(p))return false;
    report("ENTRY",s);
    DriveInitClass c=drive_init_classify(state,s,p,pdo_node);
    if(c==DRIVE_INIT_BLOCKED||s->mode!=1U||s->sync!=0U||s->cache!=0U||
       p->producer!=1000U||p->consumer!=0x007F03E8U||p->current_limit!=7003U)
        return fail("ENTRY_PROFILE");
    return settings(pre_save);
}
static bool stable_disabled(int32_t anchor,uint32_t address){
    for(unsigned i=0;i<3U;++i){
        Snapshot s={0};DriveInitProfile p={0};
        if(!snapshot(&s)||!read_profile(&p))return false;
        int64_t d=(int64_t)signed32(s.position)-anchor;
        if(d>32LL||d< -32LL||!drive_init_disabled(state,&s)||
           !drive_init_idle(&s)||!drive_init_profile_ok(&p,&s,(uint8_t)address)||
           s.mode!=1U||s.sync!=0U||s.cache!=0U||p.producer!=1000U||
           p.consumer!=0x007F03E8U||p.current_limit!=7003U)
            return fail("DISABLED_READBACK");
        vTaskDelay(pdMS_TO_TICKS(20)+1U);
    }
    return true;
}
static bool save_parameters(void){
    uint32_t flag=0;
    phase=3U;uint32_t one=1U;
    if(!exchange(0x2614,0,2,true,&one))return false;
    phase=0U;
    const int64_t end=now()+5000000LL;
    do{
        if(!rd(0x2614,0,2,&flag))return false;
        printf("DADDR_SAVE_FLAG,%" PRIu32 "\n",flag);
        if(flag==2U)return true;
        if(flag!=0U&&flag!=1U)return fail("SAVE_FLAG");
        vTaskDelay(pdMS_TO_TICKS(100)+1U);
    }while(now()<end);
    return fail("SAVE_TIMEOUT");
}

static bool save_only(void){
    Snapshot s={0};DriveInitProfile p={0};uint32_t flag=0;
    if(pdo_node!=3U||!baseline(&s,&p,true))return fail("SAVE_ONLY_BASELINE");
    if(state!=5U||!drive_init_disabled(state,&s)||
       !stable_disabled(signed32(s.position),3U)||!rd(0x2614,0,2,&flag))
        return fail("SAVE_ONLY_DISABLED");
    printf("DADDR_SAVE_PRECHECK,node=3,cw=0000,pwm=0000,flag=%" PRIu32 ",address_writes=%u\n",flag,address_writes);
    if(flag!=0U&&flag!=2U)return fail("SAVE_FLAG_OR_NMT");
    save_only_verified=true;
    return save_parameters();
}
/* Address download may switch the heartbeat/PDO address before
 * the SDO acknowledgement. Observe both known addresses only in this
 * narrow transition window, never resend the address download. */
static bool change_address_once(void){
    if(NODE!=1U||pdo_node!=1U||state!=5U||address_writes||
       !drain()||!fresh())return fail("ADDRESS_ENTRY");
    CanFrame f={0};int64_t sent=0;
    if(!canopen_sdo_build_write_u16(1U,0x2615U,0U,3U,&f))return fail("BUILD");
    address_transition=true;new_heartbeat=false;
    ++address_writes;++requests;
    if(!d2d_send(&f,now()+50000LL,&sent))return fail("ADDRESS_TX");
    bool ack=false;
    const int64_t end=now()+2500000LL;
    while(now()<end){
        if(!clean())return false;
        D2dRx rx;
        if(!d2d_pop(&rx)){
            if(new_heartbeat&&now()-sent>=100000LL)break;
            int64_t wake=now()+10000LL;if(wake>end)wake=end;
            (void)d2d_wait(wake);continue;
        }
        if(rx.frame.id==0x581U||rx.frame.id==0x583U){
            CanopenSdoResponse q={0};uint8_t n=(uint8_t)(rx.frame.id-0x580U);
            if(ack||rx.us<=sent||!canopen_sdo_parse_response(n,&rx.frame,&q)||
               q.type!=CANOPEN_SDO_RESPONSE_WRITE_OK||q.index!=0x2615U||q.subindex!=0U)
                return fail("ADDRESS_REPLY");
            ack=true;
        }else if(!observe(&rx))return false;
    }
    if(!new_heartbeat||!clean())return fail("ADDRESS_TRANSITION");
    pdo_node=3U;address_transition=false;
    printf("DADDR_TRANSITION,hb_node=3,address_ack=%u\n",(unsigned)ack);
    return drain()&&fresh();
}
/* Only uploads may probe the two possible SDO receive routes. A clean
 * no-reply timeout is distinct from an abort, malformed reply or bus fault.
 * No fallback on any other failure and no fallback for a download. */
static bool resolve_sdo_route(void){
    legacy_sdo=true;sdo_request_node=1U;sdo_response_node=0U;
    route_probe=true;probe_timeout=false;
    uint32_t value=0;
    bool ok=rd(0x2615U,0U,2U,&value);
    route_probe=false;
    if(ok)return value==3U||fail("ADDRESS_READBACK");
    if(!probe_timeout||strcmp(why,"NONE"))return false;
    sdo_request_node=3U;sdo_response_node=0U;
    if(!rd(0x6040U,0U,2U,&value)||value!=0U)return fail("SDO_ROUTE");
    return eq(0x2615U,0U,2U,3U);
}
static bool configure(void){
    Snapshot s={0};DriveInitProfile p={0};uint32_t flag=0;
    if(!baseline(&s,&p,false)||!rd(0x2614,0,2,&flag))return false;
    if(state!=5U||(flag!=0U&&flag!=2U))return fail("SAVE_FLAG_OR_NMT");
    const int32_t anchor=signed32(s.position);
    if(s.cw==2U){
        phase=1U;uint32_t zero=0;
        if(!exchange(0x6040,0,2,true,&zero))return false;
    }
    if(!stable_disabled(anchor,1U))return false;
    if(!change_address_once()||!resolve_sdo_route()||
       !stable_disabled(anchor,3U))return false;
    printf("DADDR_ADDRESS_READBACK,pdo_node=3,stored_candidate=3\n");
    return save_only();
}

void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DADDR_READY,joint=%u,node=%u; a = read-only baseline verification; r = one J3 node1 to node3 address change, resolve SDO route, verify and save; s = node3 save-only continuation after verified unsaved address change; l = same save-only continuation with legacy node1 SDO request and node3 heartbeat/PDO; d = legacy SDO read-only baseline. No address rewrite for s/l/d. ONLY J3 connected; independently verified continuous physical torque inhibition, known clean cold history, rated supply, sole controller and reviewed saved configuration. No enable, targets, SYNC, PDO, NMT, heartbeat or automatic restart. 0 cancels.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
    int command=read_choice();
    if(TEST_JOINT!=3U||(command!='a'&&command!='r'&&command!='s'&&command!='l'&&command!='d')||(command=='r'&&NODE!=1U)||((command=='s'||command=='l'||command=='d')&&NODE!=3U)||
       (NODE!=1U&&NODE!=3U)){puts("DADDR_END,CANCELLED");return;}
    legacy_sdo=command=='l'||command=='d';
    pdo_node=NODE;
    sdo_request_node=legacy_sdo?1U:NODE;
    sdo_response_node=legacy_sdo?0U:NODE;
    if(!d2d_bus_init()){puts("DADDR_END,BUS_INIT_FAIL");return;}
    deadline=now()+20000000LL;
    int64_t end=now()+3500000LL;
    bool ok=true;
    while(!hb&&now()<end&&ok){ok=drain();if(ok&&!hb&&now()<end)(void)d2d_wait(end);}
    ok=ok&&fresh();
    if(ok){
        if(command=='r')ok=configure();
        else if(command=='s'||command=='l')ok=save_only();
        else{Snapshot s={0};DriveInitProfile p={0};ok=baseline(&s,&p,false);}
    }
    D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
    ok=ok&&info&&quiet&&b.state==0&&!b.tec&&!b.rec&&!b.errors&&!b.drops&&d2d_no_error_events();
    d2d_print_errors();d2d_print_arbitration();
    printf("DADDR_END,%s,node=%u,requests=%u,reads=%u,disable_attempts=%u,address_attempts=%u,save_attempts=%u,tec=%" PRIu32 ",rec=%" PRIu32 ",errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
        ok?((command=='a'||command=='d')?"BASELINE_VERIFIED":"SAVE_CONFIRMED_RESTART_REQUIRED"):"INCOMPLETE",
        (unsigned)pdo_node,requests,reads,disable_writes,address_writes,save_writes,b.tec,b.rec,b.errors,b.drops,(unsigned)quiet,why);
    puts("Maintain independent isolation. On failure do not retry writes blindly; inspect actual address/save state. New address requires manual motor power cycle after confirmed save; no movement authorized.");
}
