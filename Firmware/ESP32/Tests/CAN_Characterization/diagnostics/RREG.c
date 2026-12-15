/* RREG: one read-only D03 acquisition per boot; no automatic dispatch. */
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ch_transport.h"
bool ch_d03(char selection);
static void line(char *out, size_t cap, bool ready){
    size_t n=0; unsigned ticks=0; bool overflow=false;
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);
            if(ready&&!n&&!overflow&&++ticks>=100U){
                puts("RREG_READY,version=1,joint=6,node=6");fflush(stdout);ticks=0;}
            continue;}
        if(c=='\r'||c=='\n'){if(!n&&!overflow)continue;out[overflow?0:n]=0;return;}
        if(n+1U<cap)out[n++]=(char)c;else overflow=true;
    }
}
void app_main(void){
    static const struct {const char *id;char sel;} cases[]={
        {"D03-v",'7'},{"D03-extra",'8'},{"D03-p",'p'},
        {"D03-s",'4'},{"D03-r",'5'},{"D03-a",'6'}
    };
    char cmd[32]; unsigned i;
    setvbuf(stdin,NULL,_IONBF,0);
    puts("RREG_READY,version=1,joint=6,node=6");fflush(stdout);
    for(;;){
        line(cmd,sizeof cmd,true);
        for(i=0;i<sizeof cases/sizeof cases[0];++i)if(!strcmp(cmd,cases[i].id))break;
        if(i<sizeof cases/sizeof cases[0])break;
        puts("RREG_REJECTED");fflush(stdout);
    }
    printf("RREG_BEGIN,%s\n",cases[i].id);fflush(stdout);
    bool ok=ch_init(6U)&&ch_wait_ms(1500U)&&ch_d03(cases[i].sel)&&ch_poll_idle();
    ChStats s=ch_stats();ch_summary();
    bool eligible=ok&&!s.bit_errors&&!s.other_failures&&!s.expected_timeouts&&s.ack_errors<5U;
    printf("RREG_RESULT,%s,acquisition=%s,strict_transport=%s,motion=BLOCKED\n",
        cases[i].id,ok?"COMPLETE":"INCOMPLETE",
        s.ack_errors||s.bit_errors||s.other_failures?"FAIL":ok?"NO_TX_ERRORS_OBSERVED":"NOT_QUALIFIED");
    fflush(stdout);
    for(;;){line(cmd,sizeof cmd,false);
        if(eligible&&!strcmp(cmd,"NEXT")){puts("RREG_RESTART");fflush(stdout);vTaskDelay(2);esp_restart();}
        puts("RREG_IDLE");fflush(stdout);}
}
