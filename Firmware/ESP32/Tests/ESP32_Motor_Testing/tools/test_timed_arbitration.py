"""Host-only deterministic exercise of the actual d2d_timed.c retry path.
Run with Python 3 and a host C compiler (cc/gcc/clang). No ESP32 or motor IO.
Fake SDK callbacks/counters are synchronous; this does not establish real ISR ordering.
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
STUB = r"""
#ifndef MOCK_SDK_H
#define MOCK_SDK_H
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
typedef int BaseType_t;
typedef unsigned UBaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdMS_TO_TICKS(x) (x)
#define ESP_OK 0
typedef void *TaskHandle_t;
typedef void *twai_node_handle_t;
typedef void *esp_timer_handle_t;
typedef struct { unsigned cap,size,n; unsigned char items[64][128]; } MockQueue;
typedef MockQueue *QueueHandle_t;
static QueueHandle_t xQueueCreate(unsigned cap,unsigned size){
    assert(cap<=64 && size<=128); QueueHandle_t q=calloc(1,sizeof *q);
    assert(q); q->cap=cap; q->size=size; return q;
}
static int xQueueSendFromISR(QueueHandle_t q,const void *v,BaseType_t *wake){
    (void)wake; if(q->n==q->cap)return 0;
    memcpy(q->items[q->n++],v,q->size);return 1;
}
static int xQueuePeek(QueueHandle_t q,void *v,unsigned ticks){
    (void)ticks;if(!q->n)return 0;memcpy(v,q->items[0],q->size);return 1;
}
static int xQueueReceive(QueueHandle_t q,void *v,unsigned ticks){
    if(!xQueuePeek(q,v,ticks))return 0;
    --q->n;memmove(q->items,q->items+1,q->n*sizeof q->items[0]);return 1;
}
static unsigned uxQueueMessagesWaitingFromISR(QueueHandle_t q){return q->n;}
static TaskHandle_t xTaskGetCurrentTaskHandle(void){return (void*)1;}
static void vTaskNotifyGiveFromISR(TaskHandle_t t,BaseType_t *w){(void)t;(void)w;}
static void xTaskNotifyGive(TaskHandle_t t){(void)t;}
static int64_t clock_us=10000,timer_due;
static int64_t esp_timer_get_time(void){return clock_us;}
static unsigned ulTaskNotifyTake(int clear,unsigned ticks){
    (void)clear;(void)ticks;clock_us=timer_due;return 0;
}
typedef struct {void (*callback)(void*);const char *name;} esp_timer_create_args_t;
static int esp_timer_create(const esp_timer_create_args_t *a,esp_timer_handle_t *h){
    (void)a;*h=(void*)1;return 0;
}
static int esp_timer_stop(esp_timer_handle_t h){(void)h;return 0;}
static int esp_timer_start_once(esp_timer_handle_t h,uint64_t us){
    (void)h;timer_due=clock_us+(int64_t)us;return 0;
}
typedef union {uint32_t val;struct {
    unsigned arb_lost:1,bit_err:1,form_err:1,stuff_err:1,ack_err:1;
};} twai_error_flags_t;
typedef struct {twai_error_flags_t err_flags;} twai_error_event_data_t;
typedef struct {struct {unsigned id,dlc,ide,rtr,fdf;} header;
    uint8_t *buffer;unsigned buffer_len;} twai_frame_t;
typedef struct {bool is_tx_success;const twai_frame_t *done_tx_frame;} twai_tx_done_event_data_t;
typedef struct {unsigned unused;} twai_rx_done_event_data_t;
typedef struct {
    bool (*on_rx_done)(twai_node_handle_t,const twai_rx_done_event_data_t*,void*);
    bool (*on_tx_done)(twai_node_handle_t,const twai_tx_done_event_data_t*,void*);
    bool (*on_error)(twai_node_handle_t,const twai_error_event_data_t*,void*);
} twai_event_callbacks_t;
typedef struct {struct {int tx,rx,quanta_clk_out,bus_off_indicator;} io_cfg;
    struct {unsigned bitrate;} bit_timing;int fail_retry_cnt,tx_queue_depth;
    struct {unsigned enable_self_test,enable_loopback;} flags;
} twai_onchip_node_config_t;
typedef struct {unsigned tx_error_count,rx_error_count;int state;} twai_node_status_t;
typedef struct {unsigned bus_err_num;} twai_node_record_t;
static twai_event_callbacks_t callbacks;
static twai_node_status_t status;
static twai_node_record_t record;
static unsigned sends,scenario;
static int twai_new_node_onchip(const twai_onchip_node_config_t *c,twai_node_handle_t *h){
    assert(c->fail_retry_cnt==0&&!c->flags.enable_self_test&&!c->flags.enable_loopback);*h=(void*)1;return 0;
}
static int twai_node_register_event_callbacks(twai_node_handle_t h,const twai_event_callbacks_t *c,void *ctx){
    (void)h;(void)ctx;callbacks=*c;return 0;
}
static int twai_node_enable(twai_node_handle_t h){(void)h;return 0;}
static int twai_node_disable(twai_node_handle_t h){(void)h;return 0;}
static int twai_node_receive_from_isr(twai_node_handle_t h,twai_frame_t *f){(void)h;(void)f;return -1;}
static int twai_node_get_info(twai_node_handle_t h,twai_node_status_t *s,twai_node_record_t *r){
    (void)h;*s=status;*r=record;return 0;
}
static void mock_error(twai_node_handle_t h,unsigned flags){
    twai_error_event_data_t e={.err_flags.val=flags};
    ++record.bus_err_num;callbacks.on_error(h,&e,NULL);
}
static int twai_node_transmit(twai_node_handle_t h,twai_frame_t *f,unsigned ticks){
    (void)ticks;++sends;clock_us+=50;
    if(scenario==7)return -1; /* submit reject */
    if(scenario==6)return 0;  /* absent completion */
    bool success=scenario==0||scenario==15||(sends==2&&scenario!=2);
    if(scenario==15)mock_error(h,16); /* success callback with an ACK event */
    if(!success){
        if(scenario==4)mock_error(h,1|16);
        else if(scenario==3)mock_error(h,16);
        else if(scenario==5){mock_error(h,1);mock_error(h,1);}
        else if(scenario!=8)mock_error(h,1);
        if(scenario==9)status.tx_error_count=1;
        if(scenario==10)status.state=1;
        if(scenario==11)clock_us+=7400; /* insufficient deadline margin */
    }
    clock_us+=20;
    twai_tx_done_event_data_t done={success,scenario==12?NULL:f};
    callbacks.on_tx_done(h,&done,NULL);return 0;
}
#endif
"""
HARNESS = r"""
#include <stdio.h>
#include "d2d_timed.c"
int main(int argc,char **argv){
    assert(argc==2);
    scenario=(unsigned)atoi(argv[1]);
    assert(d2d_bus_init());
    CanFrame f={.id=0x602,.dlc=8,.data={0x40,0x6c,0x60,0,0,0,0,0}};
    if(scenario==13)f.data[0]=0x2b; /* download must not transmit */
    if(scenario==14)f.id=0x402;    /* PDO must not transmit */
    if(scenario==16)mock_error(node,16); /* delayed ACK event before next single-shot command */
    int64_t done=0;
    bool ok=scenario==16?d2d_send(&f,clock_us+8000,&done):d2d_send_read_retry(&f,clock_us+8000,&done);
    unsigned want_sends=scenario==13||scenario==14||scenario==16?0:scenario==1||scenario==2?2:1;
    bool want_ok=scenario==0||scenario==1;
    unsigned want_classified=scenario==1||scenario==2?1:0;
    if(ok!=want_ok||sends!=want_sends||d2d_arbitration_recovered()!=want_classified||
       d2d_transport_ok()!=want_ok){
        fprintf(stderr,"FAIL case=%u ok=%d sends=%u classified=%u transport_ok=%d stage=%u\n",
            scenario,ok,sends,d2d_arbitration_recovered(),d2d_transport_ok(),d2d_last_tx().stage);
        return 1;
    }
    printf("PASS case=%u sends=%u classified=%u stage=%u\n",
        scenario,sends,d2d_arbitration_recovered(),d2d_last_tx().stage);
    return 0;
}
"""
CASES = [
    "nominal read", "pure arbitration loss then success", "second loss no third send",
    "ACK error", "mixed arbitration and ACK", "multiple error events",
    "missing TX callback", "submit reject", "failure without error event",
    "TEC changed", "bus state changed", "insufficient deadline margin",
    "unmatched TX callback", "reject SDO download", "reject PDO",
    "ACK with nominal callback", "late ACK blocks next command",
]

def main():
    cc = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc:
        raise SystemExit("Host C compiler not found; run under WSL with gcc installed.")
    with tempfile.TemporaryDirectory(prefix="d2d_arb_") as d:
        p = Path(d)
        (p / "mock_sdk.h").write_text(STUB, encoding="utf-8")
        for name in ("freertos/FreeRTOS.h", "freertos/task.h", "freertos/queue.h",
                     "esp_timer.h", "esp_twai.h", "esp_twai_onchip.h"):
            h = p / name
            h.parent.mkdir(parents=True, exist_ok=True)
            h.write_text('#include "mock_sdk.h"\n', encoding="utf-8")
        (p / "harness.c").write_text(HARNESS, encoding="utf-8")
        exe = p / ("harness.exe" if os.name == "nt" else "harness")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", str(p), "-I", str(ROOT / "main"),
                        "-I", str(ROOT.parents[3] / "CANComm"),
                        str(p / "harness.c"), "-o", str(exe)], check=True)
        for i, name in enumerate(CASES):
            print(f"CASE {i}: {name}", flush=True)
            subprocess.run([str(exe), str(i)], check=True)
    print(f"D08_ARB_HOST_END,PASS,cases={len(CASES)},physical_can_tx=0")

if __name__ == "__main__":
    main()
