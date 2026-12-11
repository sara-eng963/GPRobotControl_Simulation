#include "test_console.h"
/* D04N: explicitly authorized, inhibited watchdog recovery characterization.
 * Controller heartbeat only; read-only SDOs, no NMT, enable, targets or SYNC. */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <inttypes.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "can_backend_twai.h"
#include "canopen_sdo.h"
#include "canopen_ids.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include "motor_test_inhibited_session.h"
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("\n===== D04N: WATCHDOG RECOVERY AND HEARTBEAT TIMING =====\n");
    printf("Node %u. Existing 04/0020 alarm from D04M required. Controller heartbeat may clear alarm automatically.\n",(unsigned)NODE);
    printf("Approved supply, secured unloaded actuator, independently verified physical torque inhibition and stop required; no other controller.\n");
    printf("30 controller heartbeats at absolute 100 ms deadlines, read-only D05 planning snapshot, then silence. No NMT, controlword, target, SYNC, reset or SDO writes. No motion authorized.\n");
    printf("Type r then Enter only after prerequisites are verified.\n");
    if(!test_confirm_run()){printf("CANCELLED\n");return;}
    can_twai_init(&prep_bus);
    CanFrame tx={0};
    bool preop=false,relatched=false;
    unsigned sent=0,received=0,after=0;
    int64_t first=0,last=0,next=0,min=INT64_MAX,max=0;
    uint32_t alarm=0,final_alarm=0;
    if(!can_backend_valid(&prep_bus)||!prep_observe_state(0x04U)||
       !prep_read_eq(0x260E,0,2,0x20)||!prep_unchanged()||
       !canopen_heartbeat_build(127U,CANOPEN_HEARTBEAT_OPERATIONAL,&tx)||
       !prep_drain())goto stop;
    next=esp_timer_get_time();
    for(unsigned i=0;i<30U;i++){
        if(!prep_monitor(next,&preop,&relatched,last,&received)||relatched)goto stop;
        int64_t now=esp_timer_get_time();
        if(now-next>20000 || (i && now-last<75000)){
            printf("HOST_SCHEDULE_OVERRUN\n");goto stop;
        }
        prep_trace("CONTROLLER_HB_TX_REQUEST",&tx);
        if(can_backend_send(&prep_bus,&tx)!=CAN_BACKEND_OK)goto stop;
        int64_t done=esp_timer_get_time();
        prep_trace("CONTROLLER_HB_TX_DONE",&tx);
        if(i){int64_t dt=done-last;if(dt<min)min=dt;if(dt>max)max=dt;}
        else first=done;
        last=done;
        ++sent;
        next+=100000;
    }
    printf("HEARTBEAT_TRAIN,tx=%u,drive_rx=%u,mean_us=%" PRId64 ",min_us=%" PRId64 ",max_us=%" PRId64 "\n",
           sent,received,(last-first)/29,min,max);
    if(received<20U||!prep_read_object(0x260E,0,2,&alarm)||!prep_unchanged())goto stop;
    const bool recovered=preop && alarm==0U;
    printf("RECOVERY_SNAPSHOT,preop_seen=%u,alarm=0x%04" PRIX32 "\n",(unsigned)preop,alarm);
    /* Gather the D05 planning inputs in the existing alarm-free window.
     * This remains requested mode 7, not a qualified mode-1 enable baseline.
     * Stop well before the configured 2 s consumer timeout if reads are slow. */
    static const struct {uint16_t idx;uint8_t width;} prep[]={
        {0x6064,4},{0x607A,4},{0x606C,2},{0x6078,2},
        {0x6079,2},{0x6081,4},{0x6083,4}
    };
    uint32_t actual=0,target=0,v=0;
    if(!recovered)goto stop;
    for(unsigned i=0;i<sizeof prep/sizeof prep[0];i++){
        if(esp_timer_get_time()-last>1000000 ||
           !prep_read_object(prep[i].idx,0,prep[i].width,&v))goto stop;
        if(prep[i].idx==0x6064)actual=v;
        if(prep[i].idx==0x607A)target=v;
    }
    if(esp_timer_get_time()-last>1250000 ||
       !prep_read_eq(0x260E,0,2,0U) ||
       !prep_read_eq(0x6040,0,2,2U) ||
       !prep_read_eq(0x6041,0,2,0x0414U) ||
       esp_timer_get_time()-last>1600000)goto stop;
    printf("D05_PLANNING_SNAPSHOT,actual_raw=0x%08" PRIX32 ",target_raw=0x%08" PRIX32 ",equal=%u,requested_mode=7\n",
           actual,target,(unsigned)(actual==target));
    printf("D05 profile remains locked. No enable, neutral-target write or physical approval.\n");

    if(!prep_monitor(last+3000000,&preop,&relatched,last,&after)||
       !prep_read_object(0x260E,0,2,&final_alarm)||!prep_unchanged())goto stop;
    printf("AFTER_SILENCE,drive_rx=%u,relatched=%u,alarm=0x%04" PRIX32 "\n",after,(unsigned)relatched,final_alarm);
    printf("D04N RECOVERY_OBSERVATION,%s\n",recovered?"ALARM_CLEARED_AND_PREOP_OBSERVED":"UNVERIFIED");
    printf("D04N WATCHDOG_RETURN,%s\n",recovered&&relatched&&final_alarm==0x20U?"OBSERVED":"UNVERIFIED");
    can_twai_print_status();
    printf("No more controller heartbeats. Maintain independent inhibition. No motion or restart permission granted.\n");
    return;
stop:
    can_twai_print_status();
    printf("D04N STOPPED,controller_heartbeats_sent=%u. No further commands. Maintain independent inhibition.\n",sent);
}
