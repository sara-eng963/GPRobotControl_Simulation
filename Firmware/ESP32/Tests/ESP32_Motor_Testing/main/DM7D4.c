/* M7-D4: J1/node1 read-only configuration audit.
 * Only expedited SDO uploads; no mode, controlword, heartbeat, NMT,
 * PDO or SYNC transmission. Continuous independent torque inhibition. */
#include "d2d_timed.h"
#include "canopen_sdo.h"
#include "esp_timer.h"
#include "test_console.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include <limits.h>
#define NODE 1U
static const char *why="NONE";
static int64_t deadline,last_hb,hb_limit=1500000LL;
static uint8_t state;
static unsigned hb,reads,requests,unsupported,positions;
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
    if(f->id==0x701U){
        if(f->dlc!=1U||(f->data[0]!=4U&&f->data[0]!=5U&&f->data[0]!=0x7FU))
            return fail("HEARTBEAT_STATE");
        if(hb&&state!=f->data[0])return fail("HEARTBEAT_CHANGED");
        state=f->data[0];last_hb=r->us;++hb;return true;
    }
    if(f->id==0x181U&&f->dlc==6U){
        uint32_t raw=(uint32_t)f->data[0]|((uint32_t)f->data[1]<<8)|((uint32_t)f->data[2]<<16)|((uint32_t)f->data[3]<<24);
        int32_t p;memcpy(&p,&raw,sizeof p);
        if(p<pos_min)pos_min=p;
        if(p>pos_max)pos_max=p;
        ++positions;return true;
    }
    if((f->id==0x281U&&f->dlc==6U)||(f->id==0x381U&&(f->dlc==6U||f->dlc==8U))||
       (f->id==0x481U&&f->dlc==6U))return true;
    return fail("UNEXPECTED_RX");
}
static bool drain(void){
    D2dRx r;
    for(unsigned i=0;i<128U;++i){if(!d2d_pop(&r))return clean();if(!observe(&r))return false;}
    return fail("RX_BACKLOG");
}
typedef struct {uint16_t idx;uint8_t sub,width;const char *name;bool optional;} Obj;
static bool upload(const Obj *o,uint32_t *val){
    CanFrame f={0};int64_t sent=0;
    if(!drain()||!fresh()||!canopen_sdo_build_read(NODE,o->idx,o->sub,&f))return fail("READ_PRE");
    const int64_t end=now()+50000LL;
    ++requests;
    if(!d2d_send(&f,end,&sent))return fail("READ_TX");
    while(now()<end){
        D2dRx r;CanopenSdoResponse q={0};
        if(!d2d_pop(&r)){(void)d2d_wait(end);continue;}
        if(r.frame.id!=0x581U){if(!observe(&r))return false;continue;}
        if(r.us<=sent||r.frame.dlc!=8U||r.frame.data[1]!=(uint8_t)o->idx||
           r.frame.data[2]!=(uint8_t)(o->idx>>8)||r.frame.data[3]!=o->sub)
            return fail("SDO_MATCH");
        /* A positively correlated explicit abort for an optional object
         * is reported, never interpreted as a value. No timeout retry. */
        if(r.frame.data[0]==0x80U){
            uint32_t code=(uint32_t)r.frame.data[4]|((uint32_t)r.frame.data[5]<<8)|((uint32_t)r.frame.data[6]<<16)|((uint32_t)r.frame.data[7]<<24);
            printf("M7D4_ABORT,%04X:%02X,%s,code=%08" PRIX32 "\n",(unsigned)o->idx,(unsigned)o->sub,o->name,code);
            if(!o->optional)return fail("REQUIRED_SDO_ABORT");
            ++unsupported;return drain()&&fresh();
        }
        if(!canopen_sdo_parse_response(NODE,&r.frame,&q)||q.index!=o->idx||q.subindex!=o->sub||
           q.type!=CANOPEN_SDO_RESPONSE_READ)return fail("SDO_PARSE");
        if(q.data_size!=o->width){
            printf("M7D4_WIDTH,%04X:%02X,expected=%u,actual=%u\n",(unsigned)o->idx,(unsigned)o->sub,(unsigned)o->width,(unsigned)q.data_size);
            if(!o->optional)return fail("REQUIRED_WIDTH");
            ++unsupported;
        }
        *val=q.value;++reads;
        printf("M7D4_VALUE,%04X:%02X,%s,width=%u,hex=%08" PRIX32 ",raw=%" PRIu32 "\n",
           (unsigned)o->idx,(unsigned)o->sub,o->name,(unsigned)q.data_size,q.value,q.value);
        return drain()&&fresh();
    }
    printf("M7D4_TIMEOUT,%04X:%02X,%s\n",(unsigned)o->idx,(unsigned)o->sub,o->name);
    return fail("SDO_TIMEOUT");
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("M7D4_READY,J1/node1,READ_ONLY; continuous independent torque inhibition, CAN logic powered, sole controller, rated supply. No downloads, heartbeat restoration, PDO or SYNC. Enter r.\n");
    if(TEST_JOINT!=1U||TEST_NODE!=1U||!test_confirm_run()){printf("M7D4_END,CANCELLED\n");return;}
    if(!d2d_bus_init()){printf("M7D4_END,BUS_INIT_FAIL\n");return;}
    deadline=now()+20000000LL;
    int64_t end=now()+3500000LL;
    bool ok=true;
    while(now()<end&&ok){ok=drain();if(ok&&now()<end)(void)d2d_wait(end);}
    ok=ok&&drain()&&hb>=3U&&fresh();
    if(!ok&&!strcmp(why,"NONE"))(void)fail("PASSIVE_ENTRY");
    printf("M7D4_PASSIVE,hb_state=%02X,hb=%u,tpdo1_samples=%u,pos_min=%" PRId32 ",pos_max=%" PRId32 ",tx=0\n",
        (unsigned)state,hb,positions,positions?pos_min:0,positions?pos_max:0);
    uint32_t period=0;
    const Obj p={0x1017,0,2,"heartbeat_ms",false};
    if(ok)ok=upload(&p,&period);
    if(ok){
        if(period==100U)hb_limit=300000LL;
        else if(period==1000U)hb_limit=1500000LL;
        else ok=fail("HB_PERIOD");
    }
    static const Obj items[]={
        {0x6040,0,2,"controlword",false},{0x6041,0,2,"statusword",false},
        {0x260E,0,2,"alarm",false},{0x6060,0,1,"mode",false},
        {0x261C,0,2,"sync_control",false},{0x607A,0,4,"target_cache",false},
        {0x6064,0,4,"actual_position",false},{0x606C,0,2,"velocity_raw",false},
        {0x2613,0,2,"pwm_raw",false},{0x6078,0,2,"current_raw",false},
        {0x6081,0,4,"profile_speed",false},{0x6083,0,4,"acceleration",false},
        {0x60F9,1,2,"velocity_KP",true},{0x60F9,2,2,"velocity_integration_ms",true},
        {0x60FB,1,2,"position_KP",true},{0x60FB,2,2,"rate_feedforward",true},
        {0x260A,0,2,"electronic_gear_numerator",true},{0x260B,0,2,"electronic_gear_denominator",true},
        {0x2601,0,2,"drive_output_setting",false},{0x2618,0,2,"stationary_output",false},
        {0x2619,0,2,"special_mode",false},{0x261D,0,2,"current_limit",false},
        {0x60FD,0,2,"inputs",false},{0x1403,2,1,"RPDO4_type",false},
        {0x1403,3,2,"RPDO4_inhibit",true},{0x1803,3,2,"TPDO4_inhibit",true},
        {0x1018,3,4,"device_revision",true},{0x6063,0,4,"alternate_position",true}
    };
    for(unsigned i=0;ok&&i<sizeof items/sizeof items[0];++i){uint32_t value=0;ok=upload(&items[i],&value);}
    D2dBusInfo b={0};bool info=d2d_info(&b),quiet=d2d_bus_quiet();
    ok=ok&&info&&quiet&&!b.tec&&!b.rec&&!b.errors&&!b.drops&&b.state==0&&d2d_no_error_events();
    d2d_print_errors();d2d_print_arbitration();
    printf("M7D4_END,%s,requests=%u,values=%u,optional_unsupported_or_width=%u,expected=%u,writes=0,hb_tx=0,rpdo=0,sync=0,tec=%" PRIu32 ",rec=%" PRIu32 ",errors=%" PRIu32 ",drops=%" PRIu32 ",quiet=%u,reason=%s\n",
       ok?"COMPLETE_READ_ONLY":"INCOMPLETE",requests,reads,unsupported,(unsigned)(1U+sizeof items/sizeof items[0]),b.tec,b.rec,b.errors,b.drops,(unsigned)quiet,why);
    printf("Maintain independent inhibition. No movement or pending-clearance qualification.\n");
}
