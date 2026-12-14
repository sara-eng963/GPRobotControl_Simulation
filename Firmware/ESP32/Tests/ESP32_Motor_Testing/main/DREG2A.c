/* Batch 2A only: original D04B-H and passive D04 entry points.
 * Requires independently verified continuous torque inhibition. Each
 * write-capable original test retains its explicit confirmation.
 * No automatic dispatch, motor repower, enable, target or SYNC. */
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void reg_d04_main(void);
void reg_d05_discovery(void);
void reg_d04b_main(void);
void reg_d04c_main(void);
void reg_d04d_main(void);
void reg_d04e_main(void);
void reg_d04f_main(void);
void reg_d04g_main(void);
void reg_d04h_main(void);

static void read_command(char *out, size_t cap, bool ready)
{
    size_t n=0;
    bool overflow=false;
    unsigned ticks=0;
    for(;;){
        int ch=getchar();
        if(ch==EOF){
            clearerr(stdin);
            if(ready && !n && !overflow && ++ticks>=100U){
                printf("REG_READY,version=2a,joint=%u,node=%u\n",
                       (unsigned)TEST_JOINT,(unsigned)TEST_NODE);
                fflush(stdout);
                ticks=0;
            }
            vTaskDelay(pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1);
            continue;
        }
        if(ch=='\r'||ch=='\n'){
            if(!n&&!overflow)continue;
            out[overflow?0:n]='\0';
            return;
        }
        if(n+1U<cap)out[n++]=(char)ch;
        else overflow=true;
    }
}

void app_main(void)
{
    if(TEST_JOINT!=2U||TEST_NODE!=2U){
        printf("REG_BLOCKED,invalid_joint_or_node\n");return;
    }
    char command[24];
    setvbuf(stdin,NULL,_IONBF,0);
    printf("REG_READY,version=2a,joint=%u,node=%u\n",
           (unsigned)TEST_JOINT,(unsigned)TEST_NODE);
    fflush(stdout);
    for(;;){
        read_command(command,sizeof command,true);
        void (*run)(void)=NULL;
        if(!strcmp(command,"D05D"))run=reg_d05_discovery;
        else if(!strcmp(command,"D04"))run=reg_d04_main;
        else if(!strcmp(command,"D04B"))run=reg_d04b_main;
        else if(!strcmp(command,"D04C"))run=reg_d04c_main;
        else if(!strcmp(command,"D04D"))run=reg_d04d_main;
        else if(!strcmp(command,"D04E"))run=reg_d04e_main;
        else if(!strcmp(command,"D04F"))run=reg_d04f_main;
        else if(!strcmp(command,"D04G"))run=reg_d04g_main;
        else if(!strcmp(command,"D04H"))run=reg_d04h_main;
        if(!run){
            printf("REG_REJECTED\n");
            fflush(stdout);
            continue;
        }
        printf("REG_BEGIN,%s\n",command);
        fflush(stdout);
        run();
        /* Return is a transport marker, NOT a PASS. Host must evaluate
         * the original test's terminal evidence and counters. */
        printf("REG_RETURNED,%s\n",command);
        fflush(stdout);
        for(;;){
            read_command(command,sizeof command,false);
            if(!strcmp(command,"NEXT")){
                printf("REG_RESTART\n");
                fflush(stdout);
                esp_restart();
            }
            /* No additional test in the same boot. */
            printf("REG_IDLE\n");
            fflush(stdout);
        }
    }
}
