/* Volume 2D D03: read-only physical actuator configuration and mapping audit.
 * Select the confirmed node at runtime. Never writes, enables or sends SYNC.
 * TWAI backend is fixed at 1 Mbit/s; verify the motor setting in Volume 2A.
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

#define RESPONSE_US 50000LL
#define SPACING_US 100000LL
#define MAP_LIMIT 64U
#define PDO_LOG_LIMIT 32U

typedef struct {
    uint16_t index;
    uint8_t sub, width; /* 0 = preserve actual width; verify against 2A */
    bool required;
    const char *name;
    const char *units;
} Object;

/* Supplemental probes record actual SDO width, without assuming PDO width. */
static const Object supplemental[] = {
    {0x606C,0,0,false,"actual_velocity","raw_unverified"},
    {0x6078,0,0,false,"actual_current","raw_unverified"},
    {0x6079,0,0,false,"system_voltage","raw_unverified"},
    {0x2612,0,0,false,"temperature","raw_unverified"},
    {0x2613,0,0,false,"pwm","raw_unverified"},
    {0x607A,0,0,false,"target_position","raw_unverified"},
    {0x60FF,0,0,false,"target_velocity","raw_unverified"},
    {0x1803,3,0,false,"tpdo4_inhibit_time","raw_unverified"},
    {0x1803,5,0,false,"tpdo4_event_timer","raw_unverified"},
    {0x6061,0,0,false,"mode_display","code"},
    {0x2620,0,0,false,"max_position","raw_counts"},
};
/* Manual v1.6 pp13–15: remaining non-destructive OD reads. */
static const Object extra_objects[] = {
    {0x2609,0,2,false,"external_DIR_polarity","raw"},
    {0x2614,0,2,false,"parameter_save_flag","raw"},
    {0x60FD,0,2,false,"input_port_state","bits"},
    {0x6098,0,1,false,"homing_method","code"},
    {0x6063,0,4,false,"alternate_actual_position","raw_counts"}
};
static const Object objects[] = {
    {0x6041,0,2,true,"statusword","bits"},
    {0x260E,0,2,true,"alarm_code","code"},
    {0x6064,0,4,true,"position","raw_counts"},
    {0x6040,0,2,true,"controlword","bits"},
    {0x6060,0,1,true,"mode","code"},
//    {0x6061,0,1,false,"mode_display","code"},
    {0x1000,0,4,false,"device_type","raw"},
    {0x1018,1,4,false,"vendor_id","raw"},
    {0x1018,2,4,false,"product_code","raw"},
    {0x1018,3,4,false,"revision","raw"},
    {0x1018,4,4,false,"serial_number","raw"},
    {0x1005,0,4,true,"sync_cob_id","raw"},
    {0x1017,0,2,true,"heartbeat_producer","ms"},
    {0x1016,0,0,false,"heartbeat_consumer_count","count"},
    {0x1016,1,4,true,"heartbeat_consumer","packed"},
    {0x2600,0,2,false,"communication_enable","raw"},
    {0x2601,0,2,false,"drive_enable","raw"},
    {0x260A,0,2,true,"gear_numerator","raw"},
    {0x260B,0,2,true,"gear_denominator","raw"},
    {0x6081,0,4,true,"profile_speed","raw"},
    {0x6083,0,4,true,"profile_acceleration","raw"},
    {0x60F9,1,2,false,"speed_Kp","raw"},
    {0x60F9,2,2,false,"speed_integration_time","raw"},
    {0x60FB,1,2,false,"position_Kp","raw"},
    {0x60FB,2,2,false,"feedforward","raw"},
    {0x2615,0,2,true,"node_address","raw"},
    {0x2619,0,2,true,"special_mode","raw"},
    {0x261C,0,2,true,"synchronization_setting","raw"},
    {0x261D,0,2,true,"current_limit","raw"},
    {0x261F,0,4,false,"min_position","raw"},
    {0x2620,0,4,false,"max_position","raw"},
    {0x606C,0,0,false,"actual_velocity","raw_unverified"},
    {0x6078,0,0,false,"actual_current","raw_unverified"},
    {0x6079,0,0,false,"system_voltage","raw_unverified"},
    {0x2612,0,0,false,"temperature","raw_unverified"},
    {0x2613,0,0,false,"pwm","raw_unverified"},
};

typedef enum { OK, UNSUPPORTED, STOP } Result;
static uint8_t node;
static unsigned seq, good, unsupported, errors, pdo_seen, other;
static bool discrepancy;
static int64_t response_timeout_us=RESPONSE_US;
static bool last_sdo_timeout;
#ifdef MOTOR_REGRESSION_READONLY
/* Warm Batch 1 acquisition is not drive readiness. Only the explicitly
 * observed disabled watchdog profile can admit a nonzero alarm. */
static bool reg_warm,reg_status_seen,reg_alarm_seen;
static uint32_t reg_status,reg_alarm;
#endif

static void hex_bytes(const CanFrame *f) {
    for (unsigned i=0; i<f->dlc && i<8; ++i) printf("%02X", (unsigned)f->data[i]);
}
static void trace(const char *event, const CanFrame *f, int64_t t) {
    printf("FRAME,%u,%" PRId64 ",%s,0x%03X,%u,",seq,t,event,(unsigned)f->id,(unsigned)f->dlc);
    hex_bytes(f); putchar('\n');
}
static bool is_sdo(const CanFrame *f) { return f->id >= 0x581 && f->id <= 0x5ff; }
static unsigned hb_count;
static uint8_t hb_last;
static void observe(const CanFrame *f) {
    if(f->id==0x700U+node && f->dlc==1){++hb_count;hb_last=f->data[0];trace("HEARTBEAT",f,esp_timer_get_time());}
    bool pdo=false;
    for (unsigned i=0;i<4;++i) if(f->id==0x180U+i*0x100U+node) pdo=true;
    if(pdo) {
        if(pdo_seen < PDO_LOG_LIMIT) trace("UNSOLICITED_TPDO",f,esp_timer_get_time());
        ++pdo_seen;
    } else ++other;
}
/* Drain unsolicited frames; an orphan SDO must never satisfy a new request. */
static bool idle(CanBackend *b, int64_t until) {
    do {
        CanFrame f={0};
        CanBackendResult r=can_backend_receive(b,&f);
        if(r==CAN_BACKEND_ERROR) return false;
        if(r==CAN_BACKEND_OK) {
            if(is_sdo(&f)) {trace("ORPHAN_SDO",&f,esp_timer_get_time()); return false;}
            observe(&f);
        } else if(esp_timer_get_time()<until) vTaskDelay(1);
    } while(esp_timer_get_time()<until);
    return true;
}
#ifdef MOTOR_REGRESSION_IMAGE
/* J2-only terminal timeout characterization. Receive-only quarantine in the
 * SAME driver instance; never discard a late SDO by resetting first.
 * A finite observation is bench evidence, not a proven late-response bound.
 * The original acquisition verdict and repetition counts remain unchanged. */
static bool reg_timeout_quarantine(CanBackend *b)
{
    const uint8_t state=hb_last;
    unsigned seen=0;
    bool permitted=state==0x05U||state==0x7FU;
#ifdef MOTOR_REGRESSION_READONLY
    permitted=permitted||(reg_warm&&reg_alarm_seen&&reg_alarm==0x20U&&state==0x04U);
#endif
    if(!hb_count||!permitted)return false;
    const int64_t end=esp_timer_get_time()+2500000LL;
    while(esp_timer_get_time()<end){
        CanFrame f={0};
        CanBackendResult rc=can_backend_receive(b,&f);
        if(rc==CAN_BACKEND_WOULD_BLOCK){vTaskDelay(1);continue;}
        if(rc!=CAN_BACKEND_OK)return false;
        if(is_sdo(&f)){trace("REG_ORPHAN_SDO",&f,esp_timer_get_time());return false;}
        if(f.id>=0x701U&&f.id<=0x77FU){
            if(f.id!=0x700U+node||f.dlc!=1U||f.data[0]!=state){
                trace("REG_UNEXPECTED_HEARTBEAT",&f,esp_timer_get_time());return false;
            }
            ++seen;
        }
#ifdef MOTOR_REGRESSION_READONLY
        if(state==0x04U&&f.id!=0x700U+node&&f.id!=0x180U+node&&
           f.id!=0x280U+node&&f.id!=0x380U+node&&f.id!=0x480U+node){
            trace("REG_UNEXPECTED_STOPPED_RX",&f,esp_timer_get_time());return false;
        }
#endif
        if(state==0x7FU && f.id!=0x700U+node){
            trace("REG_UNEXPECTED_PREOP_RX",&f,esp_timer_get_time());return false;
        }
        if(f.id>=0x081U&&f.id<=0x0FFU){
            trace("REG_UNEXPECTED_EMCY",&f,esp_timer_get_time());return false;
        }
        observe(&f);
    }
    return seen>=2U;
}
#endif
static int64_t signed_value(uint32_t v, uint8_t w) {
    unsigned bits=w*8U;
    return (v & (UINT32_C(1) << (bits-1))) ? (int64_t)v-(INT64_C(1)<<bits) : (int64_t)v;
}
/* The allowlist consists solely of the table above and bounded PDO metadata reads.
 * No arbitrary serial object entry or SDO download path is exposed. */
static Result read_object(CanBackend *b, Object o, uint32_t *value) {
    CanFrame tx={0},rx={0}; CanopenSdoResponse p={0};
    const char *result="BACKEND_ERROR";
    Result out=STOP;
    int64_t start=esp_timer_get_time(),done=0,observed=0;
    bool received=false;
    ++seq;
    last_sdo_timeout=false;
    if(!idle(b,start+1000)) goto finish;
    if(!canopen_sdo_build_read(node,o.index,o.sub,&tx)) goto finish;
    start=esp_timer_get_time();
    if(can_backend_send(b,&tx)!=CAN_BACKEND_OK) goto finish;
    done=esp_timer_get_time(); result="TIMEOUT";
    while(esp_timer_get_time()-done < response_timeout_us) {
        CanBackendResult r=can_backend_receive(b,&rx);
        if(r==CAN_BACKEND_ERROR) {result="BACKEND_ERROR"; break;}
        if(r==CAN_BACKEND_WOULD_BLOCK) {vTaskDelay(1); continue;}
        observed=esp_timer_get_time();
        if(!is_sdo(&rx)) {observe(&rx);continue;}
        received=true;
        if(observed-done >= response_timeout_us) break;
        if(rx.id!=canopen_sdo_tx_id(node)) {result="WRONG_NODE";break;}
        if(!canopen_sdo_parse_response(node,&rx,&p)) {result="MALFORMED";break;}
        if(p.index!=o.index||p.subindex!=o.sub) {result="WRONG_OBJECT";break;}
        if(p.type==CANOPEN_SDO_RESPONSE_ABORT) {
            result="ABORT";
            if(!o.required && (p.abort_code==0x06020000U||p.abort_code==0x06090011U)) out=UNSUPPORTED;
            break;
        }
        if(p.type!=CANOPEN_SDO_RESPONSE_READ||(o.width && p.data_size!=o.width)) {result="UNEXPECTED_TYPE_OR_WIDTH";break;}
        if(o.index==0x6041 && (p.value & 8U)) {result="DRIVE_ALARM";break;}
#ifdef MOTOR_REGRESSION_READONLY
        if(reg_warm&&o.index==0x6041){
            if(reg_status_seen&&reg_status!=p.value){result="REG_STATUS_CHANGED";break;}
            reg_status=p.value;reg_status_seen=true;
        }
        if(reg_warm&&o.index==0x260E){
            if(reg_alarm_seen&&reg_alarm!=p.value){result="REG_ALARM_CHANGED";break;}
            if(p.value!=0U&&!(p.value==0x20U&&reg_status_seen&&
               (reg_status==0x0414U||reg_status==0x0434U))){
                result="ALARM_CODE_NONZERO";break;
            }
            reg_alarm=p.value;reg_alarm_seen=true;
            if(reg_alarm==0x20U)
                printf("REG_D03_WATCHDOG,READ_ONLY,sw=%04" PRIX32 ",alarm=%04" PRIX32 "\n",reg_status,reg_alarm);
        }else
#endif
        if(o.index==0x260E && p.value!=0) {result="ALARM_CODE_NONZERO";break;}
        *value=p.value; result="OK"; out=OK; break;
    }
finish:
    last_sdo_timeout=done!=0 && !received && !strcmp(result,"TIMEOUT");
    if(tx.dlc) trace("TX_REQUEST",&tx,start);
    if(done) trace("TX_DONE_OBSERVED",&tx,done);
    if(received) trace("RX_OBSERVED",&rx,observed);
    printf("OBJECT,%u,%u,0x%04X,%u,%s,%s,%u,",seq,(unsigned)node,(unsigned)o.index,(unsigned)o.sub,o.name,result,(unsigned)p.data_size);
    if(received) hex_bytes(&rx);
    putchar(',');
    if(p.type==CANOPEN_SDO_RESPONSE_READ) printf("0x%08" PRIX32 ",%" PRIu32 ",%" PRId64,p.value,p.value,signed_value(p.value,p.data_size));
    else printf(",,");
    printf(",%s,0x%08" PRIX32 "\n",o.units,p.abort_code);
    if(out==OK) ++good; else if(out==UNSUPPORTED) ++unsupported; else ++errors;
    if(out!=STOP && !idle(b,start+SPACING_US)) {++errors;return STOP;}
    return out;
}

static bool pdo_group(CanBackend *b,bool tpdo,unsigned group) {
    const uint16_t map=(uint16_t)((tpdo?0x1A00:0x1600)+group);
    const uint16_t comm=(uint16_t)((tpdo?0x1800:0x1400)+group);
    const bool required=group==3;
    const char *kind=tpdo?"TPDO":"RPDO";
    uint32_t count=0,cob=0,type=0,v=0,entries[2]={0}; unsigned bits=0;
    Result r=read_object(b,(Object){map,0,1,required,"mapping_count","count"},&count);
    if(r==STOP) return false;
    if(r==UNSUPPORTED) {printf("MAP,%s%u,UNSUPPORTED\n",kind,group+1);return true;}
    if(count>MAP_LIMIT) {printf("BLOCKED: unexpected mapping count\n");return false;}
    for(unsigned i=1;i<=count;++i) {
        r=read_object(b,(Object){map,(uint8_t)i,4,true,"mapping_entry","packed"},&v);
        if(r!=OK) return false;
        if(i<=2) entries[i-1]=v;
        unsigned len=(unsigned)(v&0xffU); bits+=len;
        printf("MAP,%s%u,%u,0x%04X,%u,%u\n",kind,group+1,i,(unsigned)(v>>16),(unsigned)((v>>8)&0xffU),len);
        if(!len||bits>64) discrepancy=true;
    }
    if(read_object(b,(Object){comm,1,4,true,"pdo_cob_id","raw"},&cob)!=OK ||
       read_object(b,(Object){comm,2,1,true,"transmission_type","code"},&type)!=OK) return false;
    /* Core mapping acquisition deliberately excludes timers; audit separately. */
    printf("PDO,%s%u,0x%08" PRIX32 ",%" PRIu32 ",%u\n",kind,group+1,cob,type,bits);
    if(required) {
        uint32_t expected=(tpdo?0x480U:0x500U)+node;
        bool matches=(cob==expected && count==(tpdo?2U:1U) &&
            entries[0]==(tpdo?0x60640020U:0x607A0020U) &&
            (!tpdo || entries[1]==0x60410010U) && type==(tpdo?255U:1U));
        printf("DEFAULT_CHECK,%s4,%s\n",kind,matches?"MATCH":"RECONCILE_WITH_2A");
        if(!matches) discrepancy=true;
    }
    return true;
}

static bool read_line(char *buf,size_t cap) {
    size_t n=0; bool overflow=false;
    for(;;) {
        int c=getchar();
        if(c==EOF) {clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n') {if(n==0&&!overflow)continue;buf[n]='\0';return !overflow;}
        if(n+1<cap) buf[n++]=(char)c;else overflow=true;
    }
}
void app_main(void) {
    char input[16],*end=NULL; CanBackend b={0}; uint32_t v=0;
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D03: READ-ONLY CONFIGURATION AND PDO MAPPINGS =====\n");
    printf("Confirm Volume 2A, motion inhibition, independent stop and 1 Mbit/s bitrate.\n");
    printf("Enter confirmed node ID (decimal 1..127), then Enter:\n");
    if(!read_line(input,sizeof input)) {printf("D03 BLOCKED: input too long\n");return;}
    unsigned long n=strtoul(input,&end,10);
    if(end==input||*end||n<1||n>127) {printf("D03 BLOCKED: invalid node\n");return;}
    node=(uint8_t)n;
    printf("Node %u. Enter r for production PDO4, a for all PDO mappings, s for configuration snapshot, v for supplemental OD sweep, cold for startup readback, p for D05 preflight.\n",(unsigned)node);
    printf("Or select one supplemental read: 1=606C, 2=6078, 3=6079, 4=2612, 5=2613, 6=607A, 7=60FF, 8=1803:03, 9=1803:05, mode=6061, limit=2620, extra=remaining manual OD reads, abort=one read-only invalid identity subindex probe, modes=read supported drive modes 6502, recover=read-only post-timeout transaction recovery.\n");
    if(!read_line(input,sizeof input)) {printf("D03 BLOCKED\n");return;}
#ifdef MOTOR_REGRESSION_READONLY
    if(!strncmp(input,"warm-",5)){
        memmove(input,input+5,strlen(input+5)+1);
        /* Only the Batch 1 read-only selectors; never relax the Batch 2
         * recovery/abort/mode qualification or the cold baseline. */
        if(!strcmp(input,"cold")||!strcmp(input,"abort")||
           !strcmp(input,"modes")||!strcmp(input,"recover")){
            printf("D03 BLOCKED: invalid warm selector\n");return;
        }
        reg_warm=true;
    }
#endif
    const bool mode_probe=!strcmp(input,"mode");
    const bool limit_probe=!strcmp(input,"limit");
    const bool single = (input[0]>='1' && input[0]<='9' && input[1]=='\0') || mode_probe || limit_probe;
    const bool sweep = !strcmp(input,"v");
    const bool extra = !strcmp(input,"extra");
    const bool abort_probe = !strcmp(input,"abort");
    const bool modes_probe = !strcmp(input,"modes");
    const bool recovery_probe = !strcmp(input,"recover");
    const bool cold = !strcmp(input,"cold");
    const bool preflight = !strcmp(input,"p");
    if(strcmp(input,"r") && strcmp(input,"a") && strcmp(input,"s") && !single && !sweep && !cold && !preflight && !extra && !abort_probe && !modes_probe && !recovery_probe) {printf("D03 BLOCKED\n");return;}
    const bool snapshot = !strcmp(input,"s");
    const bool all_pdos = !strcmp(input,"a");
    can_twai_init(&b);
    if(!can_backend_valid(&b)) {printf("D03 BLOCKED: backend\n");return;}
    printf("FRAME,seq,t_us,event,id,dlc,data_hex\n");
    printf("OBJECT,seq,node,index,subindex,name,result,width,reply_hex,value_hex,unsigned_raw,signed_raw,units,abort_code\n");
    bool ok=true;
    if(recovery_probe) {
        /* Application timeout must not poison a later distinct transaction.
         * No retry of the timed-out request, no writes, no reset or NMT. */
        const Object identity={0x1018,1,4,true,"vendor_id","raw"};
        const Object invalid_sub={0x1018,5,0,false,"identity_subindex_5","raw"};
        const Object requested_mode={0x6060,0,1,true,"requested_mode","code"};
        uint32_t vendor=0,mode=0;
        unsigned hb_before=0;
        ok=idle(&b,esp_timer_get_time()+1500000);
        if(!hb_count||hb_last!=0x7FU)ok=false;
        if(ok)ok=read_object(&b,objects[0],&v)==OK && v==0x0414U &&
                 read_object(&b,objects[1],&v)==OK &&
                 read_object(&b,identity,&vendor)==OK && vendor==0x331U &&
                 read_object(&b,requested_mode,&mode)==OK && mode==7U;
        if(ok){
            hb_before=hb_count;
            response_timeout_us=250000LL;
            Result result=read_object(&b,invalid_sub,&v);
            bool timed_out=result==STOP&&last_sdo_timeout;
            printf("D03_RECOVER_PROBE,timeout=%u,hb_during=%u\n",
                (unsigned)timed_out,hb_count-hb_before);
            /* A 250ms quarantine is a bench diagnostic, not a proven
             * production response bound. Any orphan SDO stops recovery. */
            ok=timed_out&&hb_count>hb_before&&hb_last==0x7FU;
            hb_before=hb_count;
            if(ok)ok=idle(&b,esp_timer_get_time()+250000LL)&&
                hb_count>hb_before&&hb_last==0x7FU;
            response_timeout_us=RESPONSE_US;
            if(ok)ok=read_object(&b,objects[0],&v)==OK && v==0x0414U &&
                     read_object(&b,objects[1],&v)==OK &&
                     read_object(&b,identity,&v)==OK && v==vendor &&
                     read_object(&b,requested_mode,&v)==OK && v==mode &&
                     hb_last==0x7FU;
        }
        printf("D03_RECOVER_END,%s,valid=%u,expected_timeout_errors=%u\n",
            ok&&good==8U&&errors==1U?"COMPLETE_READ_ONLY":"STOPPED",good,errors);
    } else if(modes_probe) {
        /* Optional standard capability query, not listed in vendor OD table.
         * A reply is evidence of advertised capabilities, not active mode. */
        const Object requested_mode={0x6060,0,1,true,"requested_mode","code"};
        const Object supported_modes={0x6502,0,4,false,"supported_drive_modes","bitmask"};
        ok=idle(&b,esp_timer_get_time()+1500000);
        printf("NMT_OBSERVED,hb_count=%u,last_state=0x%02X\n",hb_count,(unsigned)hb_last);
        if(!hb_count||hb_last!=0x7FU)ok=false;
        if(ok)ok=read_object(&b,objects[0],&v)==OK &&
                 read_object(&b,objects[1],&v)==OK &&
                 read_object(&b,requested_mode,&v)==OK;
        if(ok){
            response_timeout_us=250000LL;
            Result result=read_object(&b,supported_modes,&v);
            if(result==OK)printf("D03_MODES,READ_OK,mask=0x%08" PRIX32 "\n",v);
            else printf("D03_MODES,%s\n",result==UNSUPPORTED?"EXPLICIT_UNSUPPORTED_ABORT":"STOPPED_REVIEW_RAW_RESULT");
            ok=result!=STOP;
        }else printf("D03_MODES,ENTRY_BLOCKED\n");
    } else if(abort_probe) {
        /* Known identity object; one subindex outside its standard 1..4 entries.
         * No malformed TX, SDO download, NMT, heartbeat TX or retry. */
        const Object identity={0x1018,1,4,true,"vendor_id","raw"};
        const Object invalid_sub={0x1018,5,0,false,"identity_subindex_5","raw"};
        ok=idle(&b,esp_timer_get_time()+1500000);
        printf("NMT_OBSERVED,hb_count=%u,last_state=0x%02X\n",hb_count,(unsigned)hb_last);
        if(!hb_count||hb_last!=0x7FU)ok=false;
        if(ok)ok=read_object(&b,objects[0],&v)==OK &&
                 read_object(&b,objects[1],&v)==OK &&
                 read_object(&b,identity,&v)==OK;
        if(ok){
            response_timeout_us=250000LL;
            Result result=read_object(&b,invalid_sub,&v);
            printf("D03_ABORT_PROBE,%s\n",result==UNSUPPORTED?"EXPLICIT_UNSUPPORTED_ABORT":
                result==OK?"UNEXPECTED_READ_SUCCESS":"STOPPED_REVIEW_RAW_RESULT");
            ok=result==UNSUPPORTED;
        }else printf("D03_ABORT_PROBE,ENTRY_BLOCKED\n");
    } else if(extra) {
        ok=idle(&b,esp_timer_get_time()+1500000);
        printf("NMT_OBSERVED,hb_count=%u,last_state=0x%02X\n",hb_count,(unsigned)hb_last);
        if(!hb_count)ok=false;
        if(ok)ok=read_object(&b,objects[0],&v)==OK &&
                 read_object(&b,objects[1],&v)==OK &&
                 read_object(&b,objects[2],&v)==OK;
        for(unsigned i=0;i<sizeof extra_objects/sizeof extra_objects[0]&&ok;++i)
            if(read_object(&b,extra_objects[i],&v)==STOP)ok=false;
        printf("D03_EXTRA_SCOPE,READ_ONLY,manual_pages=13-15\n");
    } else if(preflight) {
        /* Read-only D05 preparation. Never grants motion authorization. */
        static const Object checks[] = {
            {0x2615,0,2,true,"node_address","raw"},
            {0x6040,0,2,true,"controlword","bits"},
            {0x6041,0,2,true,"statusword","bits"},
            {0x260E,0,2,true,"alarm_code","code"},
            {0x6060,0,1,true,"requested_mode","code"},
            {0x6064,0,4,true,"actual_position","raw_counts"},
            {0x607A,0,4,true,"target_position","raw_counts"},
            {0x606C,0,0,true,"actual_velocity","raw_unverified"},
            {0x6078,0,0,true,"actual_current","raw_unverified"},
            {0x6079,0,0,true,"system_voltage","raw_unverified"},
            {0x6081,0,4,true,"profile_speed","raw"},
            {0x6083,0,4,true,"profile_acceleration","raw"},
            {0x1017,0,2,true,"heartbeat_producer","ms"},
            {0x1016,1,4,true,"heartbeat_consumer","packed"}
        };
        ok=idle(&b,esp_timer_get_time()+3500000);
        printf("NMT_OBSERVED,hb_count=%u,last_state=0x%02X\n",hb_count,(unsigned)hb_last);
        if(!hb_count)ok=false;
        uint32_t position=0,target=0;
        for(unsigned i=0;i<sizeof checks/sizeof checks[0]&&ok;++i){
            ok=read_object(&b,checks[i],&v)==OK;
            if(i==0&&v!=node)ok=false;
            if(ok&&checks[i].index==0x6064)position=v;
            if(ok&&checks[i].index==0x607A)target=v;
        }
        if(ok)printf("D05_PREFLIGHT,actual_raw=0x%08" PRIX32 ",target_raw=0x%08" PRIX32 ",equal=%u\n",
                     position,target,(unsigned)(position==target));
        printf("D05 profile remains locked. Compare raw values and approve physical limits independently.\n");
    } else if(cold) {
        static const Object startup[] = {
            {0x2615,0,2,true,"node_address","raw"},
            {0x6040,0,2,true,"controlword","bits"},
            {0x6041,0,2,true,"statusword","bits"},
            {0x260E,0,2,true,"alarm_code","code"},
            {0x6060,0,1,true,"mode","code"},
            {0x1017,0,2,true,"heartbeat_producer","ms"},
            {0x1016,0,0,true,"heartbeat_consumer_count","count"},
            {0x1016,1,4,true,"heartbeat_consumer","packed"}
        };
        ok=idle(&b,esp_timer_get_time()+2500000);
        printf("NMT_OBSERVED,hb_count=%u,last_state=0x%02X\n",hb_count,(unsigned)hb_last);
        for(unsigned i=0;i<sizeof startup/sizeof startup[0]&&ok;++i){
            ok=read_object(&b,startup[i],&v)==OK;
            if(i==0&&v!=node)ok=false;
        }
        if(ok)ok=pdo_group(&b,false,3);
        if(ok)ok=pdo_group(&b,true,3);
    } else if(single || sweep) {
        unsigned first=single?(mode_probe?9U:limit_probe?10U:(unsigned)(input[0]-'1')):0U;
        unsigned limit=single?first+1U:7U;
        if(single)printf("SELECTED,%s,0x%04X,%u\n",input,(unsigned)supplemental[first].index,(unsigned)supplemental[first].sub);
        if(mode_probe||limit_probe){
            ok=idle(&b,esp_timer_get_time()+1500000);
            printf("NMT_OBSERVED,hb_count=%u,last_state=0x%02X\n",hb_count,(unsigned)hb_last);
            if(!hb_count){printf("NMT state not observed; probe blocked\n");ok=false;}
        }
        if(ok)ok=read_object(&b,objects[0],&v)==OK && read_object(&b,objects[1],&v)==OK;
        for(unsigned i=first;i<limit&&ok;++i) if(read_object(&b,supplemental[i],&v)==STOP) ok=false;
    } else if(snapshot) {
        for(unsigned i=0;i<sizeof objects/sizeof objects[0] && ok;++i) {
            Result r=read_object(&b,objects[i],&v);
            if(r==STOP) ok=false;
            if(r==OK&&objects[i].index==0x2615&&v!=node) {printf("BLOCKED: node address mismatch\n");ok=false;}
        }
    } else {
        /* Read alarm/status before mapping; no writes or motion commands. */
        ok=read_object(&b,objects[0],&v)==OK && read_object(&b,objects[1],&v)==OK;
        if(ok) ok=pdo_group(&b,false,3);
        if(ok) ok=pdo_group(&b,true,3);
        if(all_pdos) {
            for(unsigned i=0;i<3&&ok;++i) ok=pdo_group(&b,false,i);
            for(unsigned i=0;i<3&&ok;++i) ok=pdo_group(&b,true,i);
        }
    }
    if(ok) ok=idle(&b,esp_timer_get_time()+1000000);
#ifdef MOTOR_REGRESSION_IMAGE
    if(TEST_JOINT==2U&&TEST_NODE==2U&&node==2U&&!ok&&last_sdo_timeout&&
       errors==1U&&unsupported==0U&&
       ((snapshot&&seq==30U&&good==29U)||
        ((mode_probe||limit_probe)&&seq==3U&&good==2U)||
        ((abort_probe||modes_probe)&&seq==4U&&good==3U&&hb_last==0x7FU))){
        const unsigned object=abort_probe?0x1018U:modes_probe?0x6502U:mode_probe?0x6061U:0x2620U;
        const bool quiet=reg_timeout_quarantine(&b);
        printf("REG_OD_TIMEOUT_QUARANTINE,index=%04X,seq=%u,good=%u,result=%s\n",
               object,seq,good,quiet?"PASS_RECEIVE_ONLY":"BLOCKED");
    }
#endif
    const bool acquisition_pass=ok&&errors==(recovery_probe?1U:0U)&&(!recovery_probe||good==8U);
    can_twai_print_status();
    printf("SUMMARY,valid=%u,optional_unsupported=%u,errors=%u,tpdo_seen=%u,tpdo_logged=%u,other=%u\n",good,unsupported,errors,pdo_seen,pdo_seen<PDO_LOG_LIMIT?pdo_seen:PDO_LOG_LIMIT,other);
    printf("D03 ACQUISITION: %s\n",acquisition_pass?"PASS":"FAIL/STOPPED");
    printf("D03 DEFAULT MAP CHECK: %s\n",(snapshot||single||sweep||preflight||extra||abort_probe||modes_probe||recovery_probe)?"NOT RUN":(!ok||errors)?"INCOMPLETE":discrepancy?"MISMATCH - RECONCILE":"PDO4 MATCH (other PDOs require manual comparison)");
    printf("D03 SCOPE: %s; PDO timers and functional behavior not qualified.\n",recovery_probe?"POST TIMEOUT RECOVERY":modes_probe?"SUPPORTED DRIVE MODES QUERY":abort_probe?"SDO INVALID SUBINDEX CHARACTERIZATION":extra?"MANUAL OD EXTENSION":preflight?"D05 PREFLIGHT":cold?"COLD START READBACK":(single||sweep)?"SUPPLEMENTAL OD":snapshot?"SNAPSHOT":all_pdos?"ALL PDO MAPPINGS":"PRODUCTION PDO4");
    printf("D03 LAB ACCEPTANCE: %s\n",acquisition_pass?"PENDING 2A COMPARISON - NO MOTION AUTHORIZED":"BLOCKED");
}
