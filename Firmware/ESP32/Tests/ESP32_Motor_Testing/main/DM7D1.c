/* M7-D1A: real ESP32 timer replay, synthetic completion delays only.
 * No TWAI initialization, CAN frames, SDO, NMT, or motor control.
 * A fixed 2ms release does not guarantee equally spaced completions.
 * Keep motor power OFF. This is not wire or drive qualification. */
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
static int64_t abs64(int64_t v){return v<0?-v:v;}
typedef struct {unsigned cycles,intervals,late,release_over;
    int64_t release_max,cycle_max,min_dt,max_dt,sum_dt,max_dev;
} Stats;
static bool replay(bool variable,Stats *s){
    /* Deliberately synthetic completion offsets. Include a periodic
     * 1000us case near the previously observed 1043us cycle maximum.
     * Not measured bus latency, and no claim to emulate the drive. */
    const int64_t offsets[]={300,450,650,1000,500,350,800,400};
    int64_t last=0,release=now()+PERIOD;s->min_dt=INT64_MAX;
    for(unsigned k=0;k<CYCLES;++k,release+=PERIOD){
        if(!wait_until(release))return false;
        int64_t jitter=now()-release;
        if(jitter>s->release_max)s->release_max=jitter;
        if(jitter>250)++s->release_over;
        int64_t delay=variable?offsets[k%8]:600;
        if(!wait_until(release+delay))return false;
        int64_t completed=now(),elapsed=completed-release;
        if(elapsed>s->cycle_max)s->cycle_max=elapsed;
        if(elapsed>=PERIOD)++s->late;
        if(last){
            int64_t dt=completed-last,dev=abs64(dt-PERIOD);
            if(dt<s->min_dt)s->min_dt=dt;
            if(dt>s->max_dt)s->max_dt=dt;
            if(dev>s->max_dev)s->max_dev=dev;
            s->sum_dt+=dt;++s->intervals;
        }
        last=completed;++s->cycles;
    }
    return true;
}
static void report(const char *tag,const Stats *s,bool ran){
    printf("M7D1_REPLAY,%s,complete=%u,cycles=%u,intervals=%u,release_max_us=%" PRId64 ",cycle_max_us=%" PRId64 ",interval_min_us=%" PRId64 ",interval_mean_us=%" PRId64 ",interval_max_us=%" PRId64 ",max_abs_dev_us=%" PRId64 ",release_over250=%u,deadline_misses=%u\n",
        tag,(unsigned)ran,s->cycles,s->intervals,s->release_max,s->cycle_max,
        s->intervals?s->min_dt:0,s->intervals?s->sum_dt/(int64_t)s->intervals:0,s->max_dt,s->max_dev,s->release_over,s->late);
}
void app_main(void){
    setvbuf(stdin,NULL,_IONBF,0);
    printf("M7D1_READY,OFFLINE_ONLY,can_tx=0; motor OFF. Enter r to run both timer replays.\n");
    if(!test_confirm_run()){printf("M7D1_END,CANCELLED,can_tx=0\n");return;}
    owner=xTaskGetCurrentTaskHandle();
    esp_timer_create_args_t args={.callback=wake,.name="m7d1_wait"};
    if(esp_timer_create(&args,&timer)!=ESP_OK){printf("M7D1_END,TIMER_INIT_FAIL,can_tx=0\n");return;}
    Stats fixed={0},variable={0};
    bool a=replay(false,&fixed);
    report("FIXED_OFFSET",&fixed,a);
    bool b=replay(true,&variable);
    report("VARIABLE_OFFSET",&variable,b);
    (void)esp_timer_stop(timer);(void)esp_timer_delete(timer);
    printf("M7D1_END,%s,can_tx=0,wire_timing=NOT_MEASURED,motion=NOT_TESTED\n",
        a&&b&&fixed.cycles==CYCLES&&variable.cycles==CYCLES?"COMPLETE_OFFLINE":"INCOMPLETE");
}
