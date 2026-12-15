/* M7-DT: offline real-clock SYNC slot wait comparison. No TWAI,
 * CAN frames, or drive commands. Motor OFF. The early-wakeup approach
 * is not a production scheduler or validated hardware timing. */
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "test_console.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <inttypes.h>
#include <limits.h>

#define CYCLES 4500U
#define PERIOD INT64_C(2000)
static TaskHandle_t owner;
static esp_timer_handle_t timer;
static void wake(void *arg){(void)arg;xTaskNotifyGive(owner);}
static int64_t now(void){return esp_timer_get_time();}
static bool wait_until(int64_t at){
    while(now()<at){
        int64_t left=at-now();
        if(left<=0)break;
        (void)esp_timer_stop(timer);
        if(esp_timer_start_once(timer,(uint64_t)left)!=ESP_OK)return false;
        (void)ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS((uint32_t)(left/1000)+20)+1);
        (void)esp_timer_stop(timer);
    }
    return true;
}
#define PHASE INT64_C(1400)
#define EARLY INT64_C(250)
#define LIMIT INT64_C(100)
static int64_t abs64(int64_t v){return v<0?-v:v;}
typedef struct {
    unsigned n,intervals,slot_late,release_late,phase_missed;
    int64_t max_release,max_slot_late,min_dt,max_dt,sum_dt,max_dev;
} Stats;
static bool replay(bool early,Stats *s){
    const int64_t stage_offsets[]={300,450,650,1000,500,350,800,400};
    int64_t previous=0,release=now()+PERIOD;
    s->min_dt=INT64_MAX;
    for(unsigned k=0;k<CYCLES;++k,release+=PERIOD){
        if(!wait_until(release))return false;
        int64_t r=now()-release;
        if(r>s->max_release)s->max_release=r;
        if(r>250)++s->release_late;
        /* Synthetic stage completion, not measured CAN work. */
        if(!wait_until(release+stage_offsets[k%8U]))return false;
        int64_t slot=release+PHASE;
        if(now()>=slot)++s->phase_missed;
        if(early){
            if(!wait_until(slot-EARLY))return false;
            /* Interrupts remain enabled. Short final busy wait only.
             * This can consume CPU and is not a hard real-time guarantee. */
            while(now()<slot){}
        }else if(!wait_until(slot))return false;
        int64_t t=now(),late=t-slot;
        if(late>s->max_slot_late)s->max_slot_late=late;
        if(late>LIMIT)++s->slot_late;
        if(previous){
            int64_t dt=t-previous,dev=abs64(dt-PERIOD);
            if(dt<s->min_dt)s->min_dt=dt;
            if(dt>s->max_dt)s->max_dt=dt;
            s->sum_dt+=dt;++s->intervals;
            if(dev>s->max_dev)s->max_dev=dev;
        }
        previous=t;++s->n;
    }
    return true;
}
static void report(const char *name,const Stats *s,bool ok){
    printf("M7DT_RESULT,%s,complete=%u,cycles=%u,intervals=%u,release_max_us=%" PRId64 ",slot_late_max_us=%" PRId64 ",slot_over100=%u,release_over250=%u,stage_missed_slot=%u,interval_min_us=%" PRId64 ",interval_mean_us=%" PRId64 ",interval_max_us=%" PRId64 ",max_abs_dev_us=%" PRId64 "\n",
        name,(unsigned)ok,s->n,s->intervals,s->max_release,s->max_slot_late,s->slot_late,s->release_late,s->phase_missed,s->intervals?s->min_dt:0,s->intervals?s->sum_dt/(int64_t)s->intervals:0,s->max_dt,s->max_dev);
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("M7DT_READY,OFFLINE_ONLY,motor_OFF,can_tx=0; two 4500-cycle phase-wait comparisons. Enter r.\n");
    if(!test_confirm_run()){printf("M7DT_END,CANCELLED,can_tx=0\n");return;}
    owner=xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t args={.callback=wake,.name="m7dt_wait"};
    if(esp_timer_create(&args,&timer)!=ESP_OK){printf("M7DT_END,TIMER_INIT_FAIL,can_tx=0\n");return;}
    Stats a={0},b={0};
    bool x=replay(false,&a);report("CURRENT_WAIT",&a,x);
    bool y=replay(true,&b);report("EARLY_WAKE_250US",&b,y);
    (void)esp_timer_stop(timer);(void)esp_timer_delete(timer);
    printf("M7DT_END,%s,can_tx=0,wire_timing=NOT_MEASURED,motion=NOT_TESTED\n",
        x&&y&&a.n==CYCLES&&b.n==CYCLES?"COMPLETE_OFFLINE":"INCOMPLETE");
}
