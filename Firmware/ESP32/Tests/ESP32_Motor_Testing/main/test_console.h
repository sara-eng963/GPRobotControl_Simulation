#ifndef MOTOR_TEST_CONSOLE_H
#define MOTOR_TEST_CONSOLE_H

#include <stdbool.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Single explicit run confirmation. Blank lines are ignored; any
 * nonempty input other than exactly 'r' cancels. Safety/profile checks
 * belong to each test and are not bypassed by this helper. */
static inline bool test_confirm_run(void)
{
    unsigned count = 0;
    int first = 0;
    fflush(stdout);
    for (;;) {
        int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(1);
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (!count) continue;
            return count == 1U && first == 'r';
        }
        if (!count) first = c;
        if (count < 2U) ++count;
    }
}

/* Explicit upload-only boot audit or normal preparation. */
static inline int test_confirm_boot(void)
{
    unsigned count=0;int first=0;
    fflush(stdout);
    for(;;){
        int c=getchar();
        if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(!count)continue;
            return count==1U&&(first=='a'||first=='r')?first:0;
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
}

#ifdef REG_MOTION_IMAGE
/* A newly flashed image can be ready before the host opens USB serial. */
static inline bool test_confirm_motion(void)
{
    unsigned count=0,ticks=100U;
    int first=0;
    for(;;){
        if(!count&&ticks>=100U){
            printf("%s_READY,joint=%u,node=%u\n",REG_MOTION_IMAGE,(unsigned)TEST_JOINT,(unsigned)TEST_NODE);
            fflush(stdout);
            ticks=0;
        }
        int c=getchar();
        if(c==EOF){clearerr(stdin);++ticks;vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){
            if(count)return count==1U&&first=='r';
            continue;
        }
        if(!count)first=c;
        if(count<2U)++count;
    }
}
#endif
#endif
