/* D03 object tables and PDO acquisition sequence derived from shared cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include "ch_transport.h"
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


typedef enum {OK,UNSUPPORTED,STOP} Result;
static const unsigned node=6;
static bool discrepancy;
static unsigned good,unsupported;
static Result read_object(Object o,uint32_t *v) {
    ChReply p={0};
    if(!ch_upload(o.index,o.sub,o.width,!o.required,&p,5))return STOP;
    if(p.abort){++unsupported;printf("OBJECT,0x%04X,%u,%s,UNSUPPORTED,0x%08" PRIX32 "\n",(unsigned)o.index,(unsigned)o.sub,o.name,p.abort);return UNSUPPORTED;}
    *v=p.value;++good;
    printf("OBJECT,0x%04X,%u,%s,OK,%u,0x%08" PRIX32 ",%s\n",(unsigned)o.index,(unsigned)o.sub,o.name,(unsigned)p.width,p.value,o.units);
    return OK;
}
static bool pdo_group(bool tpdo,unsigned group) {
    const uint16_t map=(uint16_t)((tpdo?0x1A00:0x1600)+group);
    const uint16_t comm=(uint16_t)((tpdo?0x1800:0x1400)+group);
    const bool required=group==3;
    const char *kind=tpdo?"TPDO":"RPDO";
    uint32_t count=0,cob=0,type=0,v=0,entries[2]={0}; unsigned bits=0;
    Result r=read_object((Object){map,0,1,required,"mapping_count","count"},&count);
    if(r==STOP) return false;
    if(r==UNSUPPORTED) {printf("MAP,%s%u,UNSUPPORTED\n",kind,group+1);return true;}
    if(count>64U) {printf("BLOCKED: unexpected mapping count\n");return false;}
    for(unsigned i=1;i<=count;++i) {
        r=read_object((Object){map,(uint8_t)i,4,true,"mapping_entry","packed"},&v);
        if(r!=OK) return false;
        if(i<=2) entries[i-1]=v;
        unsigned len=(unsigned)(v&0xffU); bits+=len;
        printf("MAP,%s%u,%u,0x%04X,%u,%u\n",kind,group+1,i,(unsigned)(v>>16),(unsigned)((v>>8)&0xffU),len);
        if(!len||bits>64) discrepancy=true;
    }
    if(read_object((Object){comm,1,4,true,"pdo_cob_id","raw"},&cob)!=OK ||
       read_object((Object){comm,2,1,true,"transmission_type","code"},&type)!=OK) return false;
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


bool ch_d03(char selection) {
    uint32_t v=0;bool ok=true;good=unsupported=0;discrepancy=false;
    if(selection=='p'){
        /* D03 p equivalent: 14 fixed uploads, no state change or writes.
         * Main has already observed 1.5 s; add 2 s for original 3.5 s.
         * Existing transport guards are stricter than original D03. */
        static const Object checks[]={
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
        uint32_t position=0,target=0;
        bool position_seen=false,target_seen=false;
        ok=ch_wait_ms(2000);
        for(unsigned i=0;i<sizeof checks/sizeof checks[0]&&ok;++i){
            ok=read_object(checks[i],&v)==OK;
            if(ok&&checks[i].index==0x6064){position=v;position_seen=true;}
            if(ok&&checks[i].index==0x607A){target=v;target_seen=true;}
        }
        if(position_seen&&target_seen)
            printf("CH11_PREFLIGHT,actual_raw=0x%08" PRIX32 ",target_raw=0x%08" PRIX32 ",equal=%u\n",
                   position,target,(unsigned)(position==target));
        printf("CH11_PREFLIGHT_SCOPE,READ_ONLY,profile=LOCKED,motion=BLOCKED\n");
    }else if(selection=='t'){
        static const Object context[]={
            {0x6041,0,2,true,"statusword","bits"},
            {0x260E,0,2,true,"alarm","code"},
            {0x6040,0,2,true,"controlword","bits"},
            {0x1018,1,4,true,"vendor","raw"},
            {0x6060,0,1,true,"requested_mode","code"}
        };
        static const uint32_t expected[]={0x0414,0,2,0x331,1};
        for(unsigned i=0;i<5&&ok;++i)ok=read_object(context[i],&v)==OK&&v==expected[i];
        if(ok)ok=ch_timeout_probe();
        for(unsigned i=0;i<5&&ok;++i)ok=read_object(context[i],&v)==OK&&v==expected[i];
        printf("CH08_RESULT,%s,valid=%u,expected_timeouts=%u\n",
            ok&&good==10&&ch_stats().expected_timeouts==1?"COMPLETE_READ_ONLY":"STOPPED",good,ch_stats().expected_timeouts);
        ok=ok&&good==10&&ch_stats().expected_timeouts==1;
    }else if(selection=='3'){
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
        
        ok=ch_wait_ms(2500);
        for(unsigned i=0;i<sizeof startup/sizeof startup[0]&&ok;++i)ok=read_object(startup[i],&v)==OK;
        if(ok)ok=pdo_group(false,3);
        if(ok)ok=pdo_group(true,3);
    }else if(selection=='4'){
        for(unsigned i=0;i<sizeof objects/sizeof objects[0]&&ok;++i)ok=read_object(objects[i],&v)!=STOP;
    }else if(selection=='7'||selection=='8'){
        ok=read_object(objects[0],&v)==OK&&read_object(objects[1],&v)==OK;
        if(selection=='7'){for(unsigned i=0;i<7&&ok;++i)ok=read_object(supplemental[i],&v)!=STOP;}
        else{if(ok)ok=read_object(objects[2],&v)==OK;for(unsigned i=0;i<sizeof extra_objects/sizeof extra_objects[0]&&ok;++i)ok=read_object(extra_objects[i],&v)!=STOP;}
    }else{
        ok=read_object(objects[0],&v)==OK&&read_object(objects[1],&v)==OK;
        if(ok)ok=pdo_group(false,3);
        if(ok)ok=pdo_group(true,3);
        if(selection=='6'){for(unsigned i=0;i<3&&ok;++i)ok=pdo_group(false,i);for(unsigned i=0;i<3&&ok;++i)ok=pdo_group(true,i);}
    }
    if(ok)ok=ch_wait_ms(1000);
    printf("CH_D03_RESULT,acquisition=%s,valid=%u,optional_unsupported=%u,map_check=%s\n",ok?"COMPLETE":"INCOMPLETE",good,unsupported,(selection=='3'||selection=='5'||selection=='6')?(ok?(discrepancy?"MISMATCH":"PDO4_MATCH"):"INCOMPLETE"):"NOT_RUN");
    return ok;
}
