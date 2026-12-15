/* DMODESW: one J1/node1 inhibited register-level mode-switch campaign.
 * Only requested modes 1,3,7; qualified cold-profile zero-only disable;
 * no enable, target changes, NMT, SYNC or reset. Explicit clean Mode7
 * watchdog restart candidate under continuous independent isolation only.
 * No recovery from interrupted streaming. Mode6 excluded because
 * selecting homing can initiate motion. Continuous independently
 * verified physical torque isolation required. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "canopen_heartbeat.h"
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
static unsigned hb,reads,requests,writes,positions,edges,disable_writes;
static bool disable_window;
static bool restart_requested,restart_transition,restart_verified,heartbeat_enabled;
static unsigned heartbeat_tx;
static int64_t heartbeat_due;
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
    if(f->id==(0x700U+NODE)){
        if(f->dlc!=1U||(f->data[0]!=4U&&f->data[0]!=5U&&f->data[0]!=0x7FU))
            return fail("HEARTBEAT_STATE");
        if(restart_requested&&restart_transition&&state==4U&&
           (f->data[0]==5U||f->data[0]==0x7FU)){
            restart_transition=false;state=f->data[0];
        }
        if(hb&&state!=f->data[0])return fail("HEARTBEAT_CHANGED");
        state=f->data[0];last_hb=r->us;++hb;return true;
    }
    if(f->id==(0x180U+NODE)&&f->dlc==6U){
        uint32_t raw=(uint32_t)f->data[0]|((uint32_t)f->data[1]<<8)|((uint32_t)f->data[2]<<16)|((uint32_t)f->data[3]<<24);
        int32_t p;memcpy(&p,&raw,sizeof p);
        if(p<pos_min)pos_min=p;
        if(p>pos_max)pos_max=p;
        ++positions;return true;
    }
    if((f->id==(0x280U+NODE)&&f->dlc==6U)||(f->id==(0x380U+NODE)&&(f->dlc==6U||f->dlc==8U))||
       (f->id==(0x480U+NODE)&&f->dlc==6U))return true;
    return fail("UNEXPECTED_RX");
}
static bool drain(void){
    D2dRx r;
    for(unsigned i=0;i<128U;++i){if(!d2d_pop(&r))return clean();if(!observe(&r))return false;}
    return fail("RX_BACKLOG");
}

/* Heartbeat is the only added frame class, and only after the explicit
 * clean-shutdown signature is established. Never restore on failure. */
static bool service(void){
    if(!heartbeat_enabled||now()<heartbeat_due)return true;
    if(!restart_requested||strcmp(why,"NONE")||!clean()||!fresh()||
       !(restart_transition||restart_verified||state==5U||state==0x7FU))
        return fail("RESTART_HEARTBEAT_GUARD");
    CanFrame f={0};int64_t sent=0;
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||
       !d2d_send(&f,now()+50000LL,&sent))return fail("RESTART_HEARTBEAT_TX");
    ++heartbeat_tx;heartbeat_due=sent+100000LL;
    return clean();
}
static bool exchange(uint16_t idx,uint8_t sub,uint8_t width,bool write,uint32_t *value){
    CanFrame f={0};int64_t sent=0;
    if(!drain()||!fresh()||!service())return false;
    if(write){
        if(restart_requested&&!restart_verified)return fail("RESTART_WRITE_GUARD");
        if(disable_window){
            if(state!=5U||idx!=0x6040U||sub!=0U||width!=2U||*value!=0U||disable_writes)
                return fail("DISABLE_WRITE_GUARD");
            if(!canopen_sdo_build_write_u16(NODE,idx,sub,0U,&f))return fail("BUILD");
        }else{
            if((state!=5U&&state!=0x7FU)||idx!=0x6060U||sub!=0U||width!=1U||
               (*value!=1U&&*value!=3U&&*value!=7U))
                return fail("WRITE_GUARD");
            if(!canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)*value,&f))return fail("BUILD");
        }
    }else if(!canopen_sdo_build_read(NODE,idx,sub,&f))return fail("BUILD");
    const int64_t end=now()+50000LL;
    ++requests;
    if(write){if(disable_window)++disable_writes;else ++writes;}
    if(!d2d_send(&f,end,&sent))return fail("SDO_TX");
    while(now()<end){
        D2dRx r;CanopenSdoResponse q={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id!=(0x580U+NODE)){if(!observe(&r))return false;continue;}
        if(r.us<=sent||!canopen_sdo_parse_response(NODE,&r.frame,&q)||
           q.index!=idx||q.subindex!=sub||
           (write?q.type!=CANOPEN_SDO_RESPONSE_WRITE_OK:
             (q.type!=CANOPEN_SDO_RESPONSE_READ||q.data_size!=width)))
            return fail("SDO_CORRELATION_OR_REPLY");
        if(!write){*value=q.value;++reads;}
        return drain()&&fresh()&&service();
    }
    printf("MODESW_TIMEOUT,index=%04X,sub=%u,write=%u\n",(unsigned)idx,(unsigned)sub,(unsigned)write);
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
    printf("MODESW_SNAPSHOT,%s,nmt=%02X,mode=%" PRIu32 ",cw=%04" PRIX32 ",sw=%04" PRIX32 ",pwm=%04" PRIX32 ",alarm=%04" PRIX32 ",sync=%" PRIu32 ",cache=%" PRId32 ",velocity_target=%" PRId32 ",position=%" PRId32 ",velocity_raw=%" PRId32 ",current_raw=%" PRIu32 "\n",
       tag,(unsigned)state,s->mode,s->cw,s->sw,s->pwm,s->alarm,s->sync,signed32(s->cache),signed32(s->velocity_target),signed32(s->position),signed16(s->velocity),s->current);
}
static bool disabled(const Snapshot *s){
    return drive_init_disabled(state,s)||fail("DISABLED_ENTRY_OR_STATE");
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
/* A separate clean Mode7 shutdown handoff; reuses prior observed heartbeat
 * recovery behavior but not the SDO-only profile. No demand or enable.
 * The c selection certifies independent clearance/history/isolation,
 * not inferred from matching registers or a previous terminal log. */
static bool restart_mode7(Snapshot *s,DriveInitProfile *p){
    const Snapshot initial=*s;const DriveInitProfile profile=*p;
    const int32_t anchor=signed32(initial.position);
    if(!restart_requested||(TEST_JOINT!=1U&&TEST_JOINT!=2U)||
       !drive_init_mode7_clean_watchdog_signature(state,s,p,NODE))
        return fail("MODE7_RESTART_SIGNATURE");
    for(unsigned i=0;i<2U;++i){
        vTaskDelay(pdMS_TO_TICKS(20)+1U);
        if(!snapshot(s)||!read_profile(p)||
           !drive_init_mode7_clean_watchdog_signature(state,s,p,NODE)||
           !drive_init_same_sdo_restart_profile(&initial,s,&profile,p))
            return fail("MODE7_RESTART_UNSTABLE");
        const int64_t d=(int64_t)signed32(s->position)-anchor;
        if(d>32LL||d< -32LL)return fail("MODE7_RESTART_POSITION");
    }
    restart_transition=true;heartbeat_enabled=true;heartbeat_due=now();
    if(!service())return false;
    const int64_t end=now()+2500000LL;
    while(restart_transition&&now()<end){
        if(!drain()||!fresh()||!service())return false;
        int64_t wake=now()+10000LL;if(wake>end)wake=end;
        if(restart_transition)(void)d2d_wait(wake);
    }
    if(restart_transition||(state!=5U&&state!=0x7FU))return fail("MODE7_RESTART_TRANSITION");
    for(unsigned i=0;i<3U;++i){
        if(!snapshot(s)||!read_profile(p)||
           drive_init_classify(state,s,p,NODE)!=DRIVE_INIT_DISABLED||
           !drive_init_same_sdo_restart_profile(&initial,s,&profile,p))
            return fail("MODE7_RESTART_READBACK");
        const int64_t d=(int64_t)signed32(s->position)-anchor;
        if(d>32LL||d< -32LL)return fail("MODE7_RESTART_POSITION");
        vTaskDelay(pdMS_TO_TICKS(20)+1U);
    }
    restart_verified=true;
    report("RESTART_DISABLED",s);
    printf("MODESW_RESTART_READY,communication=1,verified_disabled=1,retained_sync=1,pending_clearance=NOT_INFERRED\n");
    return true;
}
static bool initialize(Snapshot *s,bool audit_only){
    DriveInitProfile p={0};
    if(!snapshot(s)||!read_profile(&p))return false;
    report("ENTRY",s);
    printf("DRIVE_INIT_PROFILE,node=%" PRIu32 ",producer=%" PRIu32 ",consumer=%08" PRIX32 ",current_limit=%" PRIu32 ",voltage_raw=%" PRIu32 "\n",
        p.node,p.producer,p.consumer,p.current_limit,p.voltage);
    if(restart_requested){
        if(audit_only||!restart_mode7(s,&p))return false;
    }
    DriveInitClass c=drive_init_classify(state,s,&p,NODE);
    const int32_t anchor=signed32(s->position);
    const uint32_t initial_cache=s->cache;
    const uint32_t initial_mode=s->mode,initial_sync=s->sync;
    /* Qualify three stationary observations with the same entry class,
     * without any register download. No retry after a transport failure. */
    for(unsigned i=0;i<2U;++i){
        vTaskDelay(pdMS_TO_TICKS(20)+1U);
        if(!snapshot(s))return false;
        int64_t delta=(int64_t)signed32(s->position)-anchor;
        if(drive_init_classify(state,s,&p,NODE)!=c||delta>32LL||delta< -32LL||
           s->cache!=initial_cache||s->mode!=initial_mode||s->sync!=initial_sync)
            return fail("ENTRY_UNSTABLE");
    }
    printf("DRIVE_INIT_CLASS,%s,observations=3,qualified_stationary=%u,read_only=%u\n",
        drive_init_class_name(c),(unsigned)(c!=DRIVE_INIT_BLOCKED),(unsigned)audit_only);
    if(audit_only)return true; /* Diagnostic complete even when blocked. */
    if(c==DRIVE_INIT_BLOCKED)return fail("INIT_UNQUALIFIED_ENTRY");
    if(c==DRIVE_INIT_COLD_NEEDS_DISABLE){
        /* The initial 'r' separately certifies known cold entry or known
         * healthy disabled entry, independent pending-target clearance
         * and continuous physical isolation. No automatic fault recovery. */
        uint32_t zero=0;
        disable_window=true;
        bool ok=exchange(0x6040U,0U,2U,true,&zero);
        disable_window=false;
        if(!ok||!snapshot(s))return false;
        report("AFTER_DISABLE",s);
        if(drive_init_classify(state,s,&p,NODE)!=DRIVE_INIT_DISABLED||
           (int64_t)signed32(s->position)-anchor>32LL||
           (int64_t)signed32(s->position)-anchor< -32LL||
           s->cache!=initial_cache||s->mode!=initial_mode||s->sync!=initial_sync)
            return fail("INIT_DISABLE_READBACK");
        for(unsigned i=0;i<2U;++i){
            vTaskDelay(pdMS_TO_TICKS(20)+1U);
            if(!snapshot(s))return false;
            int64_t delta=(int64_t)signed32(s->position)-anchor;
            if(drive_init_classify(state,s,&p,NODE)!=DRIVE_INIT_DISABLED||
               delta>32LL||delta< -32LL||s->cache!=initial_cache||
               s->mode!=initial_mode||s->sync!=initial_sync)
                return fail("INIT_DISABLE_SETTLE");
        }
    }
    printf("DRIVE_INIT_READY,verified_disabled_registers=1,disable_writes=%u\n",disable_writes);
    return true;
}
static bool switch_campaign(bool audit_only){
    Snapshot prev={0},next={0};
    if(!initialize(&prev,audit_only))return false;
    if(audit_only)return true;
    /* Six directed edges of the three-mode graph, rotated to the
     * observed initial mode. No reset or automatic restart. */
    const uint32_t ring[]={7U,1U,3U,7U,3U,1U};
    unsigned start=0;
    while(start<6U&&ring[start]!=prev.mode)++start;
    if(start>=6U)return fail("START_MODE");
    const uint32_t initial=prev.mode;
    const int32_t anchor=signed32(prev.position);
    for(unsigned k=1;k<=6U;++k){
        if(!drain()||!fresh()||!service()||!disabled(&prev))return false;
        if(restart_requested){
            Snapshot check={0};DriveInitProfile p={0};
            if(!restart_verified||!snapshot(&check)||!read_profile(&p)||
               drive_init_classify(state,&check,&p,NODE)!=DRIVE_INIT_DISABLED||
               check.mode!=prev.mode||check.cache!=prev.cache||check.sync!=prev.sync||
               p.producer!=100U||p.consumer!=0x007F07D0U||p.current_limit!=3503U)
                return fail("RESTART_EDGE_ENTRY");
            const int64_t d=(int64_t)signed32(check.position)-anchor;
            if(d>32LL||d< -32LL)return fail("POSITION_CONTAINMENT");
        }
        int c=getchar();if(c==EOF)clearerr(stdin);else if(c=='0')return fail("OPERATOR_CANCEL");
        uint32_t mode=ring[(start+k)%6U];
        if(!exchange(0x6060U,0U,1U,true,&mode))return false;
        if(!snapshot(&next))return false;
        report("AFTER",&next);
        if(!disabled(&next)||next.mode!=mode)return fail("MODE_OR_DISABLE_READBACK");
        int64_t delta=(int64_t)signed32(next.position)-anchor;
        if(delta>32LL||delta< -32LL)return fail("POSITION_CONTAINMENT");
        if(next.cache!=prev.cache)return fail("CACHE_CHANGED");
        printf("MODESW_EDGE,from=%" PRIu32 ",to=%" PRIu32 ",status=PASS_REQUESTED_MODE,retained_sync_before=%" PRIu32 ",retained_sync_after=%" PRIu32 ",position_delta=%" PRId64 ",velocity_raw=%" PRId32 "\n",
            prev.mode,next.mode,prev.sync,next.sync,delta,signed16(next.velocity));
        ++edges;prev=next;
    }
    return (prev.mode==initial&&edges==6U)||fail("FINAL_MODE");
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("DMODESW_READY,joint=%u,node=%u; independently verified continuous physical torque isolation with CAN logic powered, rated supply, sole controller and independent cutoff required. a = read-only entry audit. r = known cold or healthy disabled entry with independently qualified pending-demand clearance; authorizes at most one CW0 preparation write on exact cold signature and six requested-mode changes. c = known completed Mode7 shutdown ONLY (pending=0, verified disable, clean full command history and independently qualified pending clearance), restore heartbeat then switch while continuously physically isolated. No enable, target, RPDO, SYNC, NMT or homing. 0 cancels.\n",(unsigned)TEST_JOINT,(unsigned)TEST_NODE);
    int command=read_choice();
    if((TEST_JOINT<1U||TEST_JOINT>6U)||(command!='r'&&command!='a'&&command!='c')){printf("DMODESW_END,CANCELLED,tx=0\n");return;}
    const bool audit_only=command=='a';restart_requested=command=='c';
    if(!d2d_bus_init()){printf("DMODESW_END,BUS_INIT_FAIL,tx=0\n");return;}
    deadline=now()+15000000LL;
    int64_t end=now()+3500000LL;
    bool ok=true;
    while(!hb&&now()<end&&ok){ok=drain();if(ok&&!hb&&now()<end)(void)d2d_wait(end);}
    ok=ok&&fresh();
    if(ok){
        uint32_t p=0;ok=rd(0x1017,0,2,&p);
        if(ok){if(p==100U)hb_limit=300000LL;else if(p==1000U)hb_limit=1500000LL;else ok=fail("HB_PERIOD");}
    }
    if(ok)ok=switch_campaign(audit_only);
    heartbeat_enabled=false;
    D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
    ok=ok&&info&&quiet&&!b.tec&&!b.rec&&!b.errors&&!b.drops&&b.state==0&&d2d_no_error_events();
    D2dTxDiagnostic tx=d2d_last_tx();
    printf("MODESW_LAST_TX,id=%03" PRIX32 ",stage=%u,submit_rc=%d,callback_seen=%u,callback_ok=%u\n",tx.id,tx.stage,tx.submit_rc,(unsigned)tx.callback_seen,(unsigned)tx.callback_ok);
    d2d_print_errors();d2d_print_arbitration();
    if(restart_requested)printf("MODESW_RESTART_RESULT,verified=%u,edges=%u\n",(unsigned)restart_verified,edges);
    printf("DMODESW_END,%s,edges=%u,expected=6,requests=%u,reads=%u,mode_write_attempts=%u,disable_write_attempts=%u,enable=0,hb_tx=%u,nmt=0,rpdo=0,sync=0,tec=%" PRIu32 ",rec=%" PRIu32 ",errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
       ok?(audit_only?"COMPLETE_READ_ONLY_ENTRY":"COMPLETE_REQUESTED_MODE_SWITCH"):"INCOMPLETE",edges,requests,reads,writes,disable_writes,heartbeat_tx,b.tec,b.rec,b.errors,b.drops,(unsigned)quiet,why);
    printf("Maintain independent isolation; no automatic rearm, motion, active-mode or pending-clearance proof.\n");
}
