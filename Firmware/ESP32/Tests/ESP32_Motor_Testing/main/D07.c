/* D07: inhibited, bounded RPDO4/TPDO4 transport probe.
 * No controlword, enable, SYNC, new target value or persistent save.
 * NMT START is NOT a safety action. Requires independent physical torque
 * inhibition for entire session, including failure/cleanup. */
#include "d2d_stream.h"
#include "test_console.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include "canopen_ids.h"
#include "avatar_m_pdo.h"
#include "esp_timer.h"
#include <inttypes.h>
#include <stdint.h>
#include <string.h>

#define NODE TEST_NODE
static CanBackend bus={0};
static const char *reason="NONE";
static uint8_t state,allowed_a=4U,allowed_b=4U;
static bool hb_on,reply_window;
static int64_t last_hb,next_hb,session_end,reply_time;
static CanFrame reply;
static unsigned reply_count,other_pdo,hb_sent;
static uint32_t cache_raw,position_raw,sync_setting,initial_mode,initial_type;
static int32_t cache_signed;
static struct {int64_t tx,rx;int32_t pos;uint16_t sw;} obs[5];
static unsigned completed,requests;
/* Store every guard read in RAM, not the active heartbeat path. */
static struct {uint16_t idx;uint8_t sub,width;uint32_t expected,actual;unsigned step;} checks[160];
static unsigned check_n;
static bool check_overflow;
static uint16_t last_idx;static uint8_t last_sub;
static const char *stage="ENTRY";
static unsigned mismatch_step;
static uint16_t mismatch_idx;static uint8_t mismatch_sub;
static uint32_t mismatch_expected,mismatch_actual;
static bool mismatch_seen;
static bool entry_observation;
static unsigned entry_pdo_count,entry_hb_count;
static int64_t entry_last_pdo;
static struct {int64_t t;uint8_t state;CanFrame f;} entry_pdo[32];
static unsigned entry_pdo_n;
static struct {uint16_t idx;uint8_t sub,width;uint32_t raw;} entry_od[16];
static unsigned entry_od_n;
static CanFrame rejected_frame;
static bool rejected_valid;
static uint8_t rejected_state;
static bool reject(const CanFrame *f,const char *why);
static bool fail(const char *s){if(!strcmp(reason,"NONE"))reason=s;return false;}
static int64_t now(void){return esp_timer_get_time();}
static bool reject(const CanFrame *f,const char *why){
    if(!rejected_valid){rejected_frame=*f;rejected_state=state;rejected_valid=true;}
    return fail(why);
}
static bool send_frame(const CanFrame *f){return can_backend_send(&bus,f)==CAN_BACKEND_OK||fail("TX_FAILED");}
static bool heartbeat_service(void){
    if(!hb_on)return true;
    int64_t t=now();
    if(t>=session_end||t-last_hb>350000)return fail("SESSION_OR_HEARTBEAT_TIMEOUT");
    if(t<next_hb)return true;
    if(t-next_hb>25000)return fail("HEARTBEAT_LATE");
    CanFrame f={0};
    if(!canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&f)||!send_frame(&f))return false;
    ++hb_sent;next_hb+=100000;return true;
}
static bool observe(const CanFrame *f){
    if(f->id==canopen_heartbeat_id(NODE)){
        if(f->dlc!=1U||(f->data[0]!=allowed_a&&f->data[0]!=allowed_b))return reject(f,"UNEXPECTED_HEARTBEAT");
        if(state==allowed_b&&allowed_a!=allowed_b&&f->data[0]==allowed_a)return fail("HEARTBEAT_REVERSION");
        state=f->data[0];last_hb=now();if(entry_observation)++entry_hb_count;return true;
    }
    if((f->id==0x180U+NODE&&f->dlc==6U)||(f->id==0x380U+NODE&&f->dlc==8U)){
        if(entry_observation){
            ++entry_pdo_count;entry_last_pdo=now();
            if(entry_pdo_n<sizeof entry_pdo/sizeof entry_pdo[0]){
                entry_pdo[entry_pdo_n].t=entry_last_pdo;
                entry_pdo[entry_pdo_n].state=state;
                entry_pdo[entry_pdo_n++].f=*f;
            }
            return true;
        }
        if(state!=5U&&allowed_b!=5U&&allowed_a!=5U)return reject(f,"PDO_OUTSIDE_OPERATIONAL");
        ++other_pdo;return true;
    }
    if(f->id==canopen_tpdo4_id(NODE)){
        if(!reply_window||f->dlc!=6U||reply_count)return reject(f,"UNSOLICITED_OR_DUPLICATE_TPDO4");
        reply=*f;reply_time=now();++reply_count;return true;
    }
    return reject(f,"UNEXPECTED_BUS_FRAME");
}
static bool drain(void){
    int64_t end=now()+20000;
    for(;;){
        CanFrame f={0};CanBackendResult r=can_backend_receive(&bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK)return heartbeat_service();
        if(r!=CAN_BACKEND_OK||now()>=end)return fail("RX_BACKEND_OR_BACKLOG");
        if(!observe(&f)||!heartbeat_service())return false;
    }
}
static bool wait_ms(unsigned ms){
    int64_t end=now()+(int64_t)ms*1000;
    while(now()<end){if(!drain())return false;vTaskDelay(1);}
    return drain();
}
static bool exchange(uint16_t idx,uint8_t sub,uint8_t width,uint32_t *value,bool write){
    CanFrame f={0};CanopenSdoResponse p={0};
    last_idx=idx;last_sub=sub;
    if(!drain())return false;
    if(write){
        if(entry_observation)return fail("ENTRY_READ_ONLY");
        /* Only requested mode and RPDO4 transmission type; no controlword. */
        if((idx!=0x6060U||sub!=0U||*value!=7U)&&(idx!=0x1403U||sub!=2U||*value!=1U))return fail("WRITE_ALLOWLIST");
        if(!canopen_sdo_build_write_u8(NODE,idx,sub,(uint8_t)*value,&f))return fail("SDO_BUILD");
    }else if(!canopen_sdo_build_read(NODE,idx,sub,&f))return fail("SDO_BUILD");
    if(!send_frame(&f))return false;
    int64_t end=now()+250000;
    while(now()<end){
        CanBackendResult r=can_backend_receive(&bus,&f);
        if(r==CAN_BACKEND_WOULD_BLOCK){if(!heartbeat_service())return false;vTaskDelay(1);continue;}
        if(r!=CAN_BACKEND_OK)return fail("SDO_RX");
        if(f.id!=canopen_sdo_tx_id(NODE)){if(!observe(&f)||!heartbeat_service())return false;continue;}
        if(!canopen_sdo_parse_response(NODE,&f,&p)||p.index!=idx||p.subindex!=sub)return fail("SDO_MISMATCH");
        if(write)return p.type==CANOPEN_SDO_RESPONSE_WRITE_OK||fail("SDO_WRITE_NOT_ACKED");
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||p.data_size!=width)return fail("SDO_READ_TYPE_WIDTH");
        *value=p.value;return true;
    }
    return fail("SDO_TIMEOUT");
}
static bool rd(uint16_t i,uint8_t s,uint8_t w,uint32_t *v){return exchange(i,s,w,v,false);}
static bool eq(uint16_t i,uint8_t s,uint8_t w,uint32_t e){
    uint32_t v=0;
    if(!rd(i,s,w,&v))return false;
    if(check_n>=sizeof checks/sizeof checks[0]){check_overflow=true;return fail("GUARD_TRACE_OVERFLOW");}
    checks[check_n].idx=i;checks[check_n].sub=s;checks[check_n].width=w;
    checks[check_n].expected=e;checks[check_n].actual=v;checks[check_n++].step=requests;
    if(v==e)return true;
    mismatch_seen=true;mismatch_idx=i;mismatch_sub=s;mismatch_step=requests;
    mismatch_expected=e;mismatch_actual=v;
    return fail("REGISTER_MISMATCH");
}
static bool wr(uint16_t i,uint8_t s,uint32_t v){return exchange(i,s,1,&v,true)&&eq(i,s,1,v);}
static bool baseline(uint32_t alarm){
    return eq(0x2615,0,2,NODE)&&eq(0x6040,0,2,0U)&&eq(0x6041,0,2,0x0434U)&&
        eq(0x260E,0,2,alarm)&&eq(0x1017,0,2,100U)&&eq(0x1016,1,4,0x007F07D0U)&&
        eq(0x6081,0,4,0U)&&eq(0x60FF,0,4,0U);
}
static bool switch_state(CanopenNmtCommand cmd,uint8_t to){
    CanFrame f={0};
    if(!drain())return false;
    allowed_a=state;allowed_b=to;
    if(!canopen_nmt_build(cmd,NODE,&f)||!send_frame(&f))return false;
    if(!wait_ms(400)||state!=to)return fail("NMT_STATE_NOT_OBSERVED");
    allowed_a=allowed_b=to;return true;
}
static bool near_cache(int32_t pos){int64_t d=(int64_t)pos-cache_signed;return d>=-8&&d<=8;}
/* Entry observation never restores heartbeat or changes a register.
 * A known PDO while in alarm is evidence, not permission to recover.
 * If any such frame is observed, collect the complete read-only snapshot
 * and end this run without recovery/NMT/PDO writes. */
static bool entry_capture(void){
    static const struct {uint16_t idx;uint8_t sub,width;} od[]={
        {0x2615,0,2},{0x6040,0,2},{0x6041,0,2},{0x260E,0,2},
        {0x1017,0,2},{0x1016,1,4},{0x6081,0,4},{0x60FF,0,4},
        {0x6060,0,1},{0x1403,2,1},{0x261C,0,2},{0x607A,0,4},
        {0x6064,0,4},{0x606C,0,2}
    };
    entry_observation=true;
    if(!wait_ms(1500)||state!=4U||entry_hb_count<3U)
        return fail("ENTRY_HEARTBEAT_NOT_STABLE");
    for(unsigned i=0;i<sizeof od/sizeof od[0];i++){
        uint32_t v=0;
        if(!rd(od[i].idx,od[i].sub,od[i].width,&v))return false;
        entry_od[entry_od_n].idx=od[i].idx;entry_od[entry_od_n].sub=od[i].sub;
        entry_od[entry_od_n].width=od[i].width;entry_od[entry_od_n++].raw=v;
        if(i==0&&v!=NODE)return fail("ENTRY_NODE_MISMATCH");
    }
    if(!wait_ms(300))return false;
    entry_observation=false;
    if(entry_pdo_count)return fail("ALARM_PDO_CAPTURED_NO_RECOVERY");
    return true;
}

static bool probe(void){
    if(!entry_capture())return false;
    if(state!=4U||!baseline(0x20U))return fail("ENTRY_ALARM_BASELINE");
    if(!rd(0x6060,0,1,&initial_mode)||(initial_mode!=1U&&initial_mode!=7U)||
       !rd(0x1403,2,1,&initial_type)||(initial_type!=1U&&initial_type!=255U)||
       !rd(0x261C,0,2,&sync_setting))return fail("ENTRY_CONFIG");
    stage="RECOVERY";allowed_a=4U;allowed_b=0x7FU;
    hb_on=true;next_hb=now();session_end=now()+12000000;
    if(!wait_ms(500)||state!=0x7FU)return fail("RECOVERY_NOT_OBSERVED");
    allowed_a=allowed_b=0x7FU;
    stage="PREOP_CONFIGURATION";
    if(!baseline(0U)||!eq(0x1403,1,4,0x500U+NODE)||!eq(0x1603,0,1,1U)||
       !eq(0x1603,1,4,0x607A0020U)||!eq(0x1803,1,4,0x480U+NODE)||
       !eq(0x1803,2,1,255U)||!eq(0x1A03,0,1,2U)||
       !eq(0x1A03,1,4,0x60640020U)||!eq(0x1A03,2,4,0x60410010U)||
       !eq(0x1005,0,4,0x80U))return false;
    if(initial_type!=1U&&!wr(0x1403,2,1U))return false;
    if(initial_mode!=7U&&!wr(0x6060,0,7U))return false;
    if(!baseline(0U)||!eq(0x6060,0,1,7U)||!eq(0x1403,2,1,1U)||
       !rd(0x607A,0,4,&cache_raw)||!rd(0x6064,0,4,&position_raw))return false;
    memcpy(&cache_signed,&cache_raw,4);int32_t actual;memcpy(&actual,&position_raw,4);
    if(!near_cache(actual))return fail("EXISTING_CACHE_NOT_NEAR_ACTUAL");
    /* No new setpoint value. No SYNC under any circumstances in this probe. */
    stage="OPERATIONAL_ENTRY";
    if(!switch_state(CANOPEN_NMT_START,5U)||!baseline(0U)||
       !eq(0x607A,0,4,cache_raw)||!wait_ms(300))return false;
    for(unsigned i=0;i<5U;i++){
        CanFrame f={0};AvatarMFeedback fb={0};
        stage="BEFORE_RPDO";
        if(!drain()||!eq(0x6040,0,2,0U)||!eq(0x6041,0,2,0x0434U)||
           !eq(0x260E,0,2,0U)||!eq(0x6081,0,4,0U)||
           !eq(0x607A,0,4,cache_raw)||!rd(0x6064,0,4,&position_raw))return false;
        memcpy(&actual,&position_raw,4);
        if(!near_cache(actual))return fail("POSITION_CHANGED");
        if(!drain()||!avatar_m_build_rpdo4(NODE,cache_signed,&f))return false;
        stage="AWAIT_TPDO4";
        reply_count=0;reply_window=true;obs[i].tx=now();++requests;
        if(!send_frame(&f)||!wait_ms(100))return false;
        reply_window=false;
        if(reply_count!=1U||!avatar_m_parse_tpdo4(NODE,&reply,&fb))return fail("NO_MATCHED_TPDO4_BEFORE_SYNC");
        obs[i].rx=reply_time;obs[i].pos=fb.actual_position;obs[i].sw=fb.statusword;
        if(fb.statusword!=0x0434U||!near_cache(fb.actual_position))return fail("TPDO4_STATE_OR_POSITION");
        ++completed;
    }
    stage="PREOP_RETURN";
    if(!baseline(0U)||!switch_state(CANOPEN_NMT_PRE_OPERATIONAL,0x7FU)||!baseline(0U))return false;
    stage="WATCHDOG_RETURN";
    hb_on=false;allowed_a=0x7FU;allowed_b=4U;
    if(!wait_ms(3500)||state!=4U)return fail("WATCHDOG_RETURN_NOT_OBSERVED");
    allowed_a=allowed_b=4U;
    return baseline(0x20U);
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D07: INHIBITED PDO4 PRE-SYNC PROBE =====\n");
    printf("Physical J%u; confirmed CAN node %u. r = inhibited protocol probe; m = existing reviewed streaming test.\n",(unsigned)TEST_JOINT,(unsigned)NODE);
    printf("Probe requires independent physical torque inhibition continuously, secured unloaded fixture, approved supply, independent stop/brake, no other controller. Do not run if any prerequisite is unverified.\n");
    printf("Requires known alarm04, cw0000/sw0434, zero speed, heartbeat100ms, existing cache near actual. Configures volatile requested mode7 and RPDO4 type1 if needed, enters NMT operational, repeats existing cache only. No controlword/enable, SYNC or new target value. NMT is not a safety stop.\n");
    int c=0;unsigned n=0;fflush(stdout);
    for(;;){int ch=getchar();if(ch==EOF){clearerr(stdin);vTaskDelay(1);continue;}if(ch=='\r'||ch=='\n'){if(n)break;continue;}if(!n)c=ch;if(n<2U)++n;}
    if(n!=1U)return;
    if(c=='m'){d2d_run(7);return;}
    if(c!='r')return;
    can_twai_init(&bus);
    bool ok=can_backend_valid(&bus)&&probe();hb_on=false;reply_window=false;
    if(can_backend_valid(&bus))can_twai_print_status();
    printf("D07_ENTRY_CAPTURE,hb=%u,pdo=%u,stored_pdo=%u,valid_registers=%u\n",entry_hb_count,entry_pdo_count,entry_pdo_n,entry_od_n);
    for(unsigned i=0;i<entry_pdo_n;i++){
        const CanFrame *f=&entry_pdo[i].f;
        printf("D07_ENTRY_PDO,%" PRId64 ",state=%02X,id=%03X,dlc=%u,data=",entry_pdo[i].t,(unsigned)entry_pdo[i].state,(unsigned)f->id,(unsigned)f->dlc);
        for(unsigned j=0;j<f->dlc&&j<8U;j++)printf("%02X",(unsigned)f->data[j]);
        putchar('\n');
    }
    for(unsigned i=0;i<entry_od_n;i++)printf("D07_ENTRY_OD,%04X,%u,%u,%08" PRIX32 "\n",(unsigned)entry_od[i].idx,(unsigned)entry_od[i].sub,(unsigned)entry_od[i].width,entry_od[i].raw);
    if(rejected_valid){
        printf("D07_REJECTED_FRAME,state=%02X,id=%03X,dlc=%u,data=",(unsigned)rejected_state,(unsigned)rejected_frame.id,(unsigned)rejected_frame.dlc);
        for(unsigned j=0;j<rejected_frame.dlc&&j<8U;j++)printf("%02X",(unsigned)rejected_frame.data[j]);
        putchar('\n');
    }
    printf("D07_GUARD_COLUMNS,requests_sent,index,sub,width,expected_hex,actual_hex\n");
    for(unsigned i=0;i<check_n;i++)printf("D07_GUARD,%u,%04X,%u,%u,%08" PRIX32 ",%08" PRIX32 "\n",checks[i].step,(unsigned)checks[i].idx,(unsigned)checks[i].sub,(unsigned)checks[i].width,checks[i].expected,checks[i].actual);
    if(mismatch_seen)printf("D07_MISMATCH,stage=%s,requests_sent=%u,index=%04X,sub=%u,expected=%08" PRIX32 ",actual=%08" PRIX32 "\n",stage,mismatch_step,(unsigned)mismatch_idx,(unsigned)mismatch_sub,mismatch_expected,mismatch_actual);
    printf("D07_DIAGNOSTIC,stage=%s,last_sdo=%04X:%u,guard_count=%u,overflow=%u\n",stage,(unsigned)last_idx,(unsigned)last_sub,check_n,(unsigned)check_overflow);
    printf("D07_CONFIG,joint=%u,node=%u,initial_mode=%" PRIu32 ",initial_rpdo_type=%" PRIu32 ",sync_setting_raw=%" PRIu32 ",cache=%08" PRIX32 "\n",
        (unsigned)TEST_JOINT,(unsigned)NODE,initial_mode,initial_type,sync_setting,cache_raw);
    for(unsigned i=0;i<completed;i++)printf("PDO4,%u,reply_latency_from_request_us=%" PRId64 ",position=%" PRId32 ",sw=%04X\n",i+1,obs[i].rx-obs[i].tx,obs[i].pos,(unsigned)obs[i].sw);
    printf("D07_PRESYNC,%s,requests=%u,replies=%u,hb_tx=%u,other_pdo=%u,last_state=%02X,reason=%s\n",
        ok?"COMPLETE_REVIEW_REQUIRED":"STOPPED",requests,completed,hb_sent,other_pdo,(unsigned)state,reason);
    printf("No SYNC or logical enable sent. No movement, actual-mode, or 500Hz qualification inferred. Maintain independent inhibition; verify physical safe state before handling. No automatic restart.\n");
}
