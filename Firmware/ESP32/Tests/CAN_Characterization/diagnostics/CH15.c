/* CH15: J6 read-only parameter acquisition; existing guarded ACK transport.
 * Derived from Sara D03 object definitions. No writes, NMT, SYNC, heartbeat
 * restoration, bit-error bypass, motion or automatic restart. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ch_transport.h"

static bool confirm(void) {
    char b[8]; unsigned n=0; bool overflow=false;
    for (;;) {
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!n&&!overflow)continue;
            b[n]=0;return !overflow&&!strcmp(b,"r");
        }
        if(n+1U<sizeof b)b[n++]=(char)c;else overflow=true;
    }
}
static bool read_value(uint16_t i,uint8_t width,uint32_t *v){
    ChReply p={0};
    if(!ch_upload(i,0,width,false,&p,5U)||p.abort||p.width!=width)return false;
    *v=p.value;return true;
}
void app_main(void){
    static const struct {uint16_t i;uint8_t width;uint32_t expected;} entry[]={
        {0x2615,2,6},{0x6040,2,2},{0x6041,2,0x0414},{0x260E,2,0},{0x6060,1,1}
    };
    static const struct {uint16_t i;uint8_t width;const char *name;} targets[]={
        {0x260A,2,"gear_numerator"},{0x260B,2,"gear_denominator"},
        {0x6081,4,"profile_speed"},{0x6083,4,"profile_acceleration"},
        {0x261C,2,"synchronization_setting"}
    };
    unsigned gates=0,valid=0; uint32_t v=0;
    bool ok=false;
    const char *local_reason="NONE";
    setvbuf(stdin,NULL,_IONBF,0);
    puts("CH15 | J6/node6 | five missing parameters | normal ACK, guarded read-only recovery");
    puts("Verify rated supply, correct termination, sole controller, secured unloaded fixture, independent continuous physical torque inhibition and cutoff. Other motors and vendor adapter disconnected. No writes or motion. Enter r to authorize:");
    if(!confirm()){puts("CH15_CANCELLED,no_CAN");return;}
    if(!ch_init(6U)||!ch_wait_ms(1500U))goto end;
    for(unsigned j=0;j<sizeof entry/sizeof entry[0];++j){
        if(!read_value(entry[j].i,entry[j].width,&v))goto end;
        if(v!=entry[j].expected){local_reason="ENTRY_MISMATCH";goto end;}
        ++gates;
    }
    for(unsigned j=0;j<sizeof targets/sizeof targets[0];++j){
        if(!read_value(targets[j].i,targets[j].width,&v))goto end;
        ++valid;
        printf("CH15_PARAMETER,0x%04X,0,%s,width=%u,value=0x%08" PRIX32 ",raw=%" PRIu32 "\n",(unsigned)targets[j].i,targets[j].name,(unsigned)targets[j].width,v,v);
    }
    ok=ch_wait_ms(1000U)&&ch_poll_idle();
end:;
    ChStats s=ch_stats();ch_summary();
    printf("CH15_RESULT,entry=%u/5,parameters=%u/5,acquisition=%s,strict_transport=%s,local_reason=%s,transport_reason=%s,motion=BLOCKED\n",gates,valid,ok?"COMPLETE":"INCOMPLETE",s.ack_errors||s.bit_errors||s.other_failures?"FAIL":ok?"NO_TX_ERRORS_OBSERVED":"NOT_QUALIFIED",local_reason,ch_stop_reason());
    puts("No further application TX. Preserve partial values. No automatic retry of session or motion release.");
}
