/* Separate deadline-aware transport for D07-D12. Original component unchanged.
 * Uses the same ESP-IDF 6.1 TWAI API and pinout as the tested backend.
 * Callback timestamps are software timestamps, not hardware bus timestamps. */
#include "d2d_timed.h"
#include <string.h>
#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#define RX_CAP 64
static twai_node_handle_t node;
static QueueHandle_t rxq,txq,errorq;
typedef struct {int64_t us;twai_error_flags_t flags;} D2dErrorEvent;
static volatile uint32_t error_events,error_trace_drops;
#ifdef D2D_TX_IDLE_FENCE
static uint32_t fence_before,fence_after,fence_fail;
#endif
static bool error_cb(twai_node_handle_t h,const twai_error_event_data_t *e,void *ctx){
    (void)h;(void)ctx;BaseType_t wake=pdFALSE;
    D2dErrorEvent event={.us=esp_timer_get_time(),.flags=e->err_flags};
    ++error_events;
    if(xQueueSendFromISR(errorq,&event,&wake)!=pdTRUE)++error_trace_drops;
    return wake==pdTRUE;
}
static void print_tx_failure(void);
/* Called only after the experiment has stopped; no ISR or motion-loop prints. */
void d2d_print_errors(void){
#ifdef D2D_TX_IDLE_FENCE
    printf("D2D_TX_FENCE,enabled=1,before=%" PRIu32 ",after=%" PRIu32 ",fail=%" PRIu32 "\n",fence_before,fence_after,fence_fail);
#endif
    printf("D2D_ERROR_SUMMARY,events=%" PRIu32 ",trace_drops=%" PRIu32 "\n",error_events,error_trace_drops);
    print_tx_failure();
    D2dErrorEvent e;
    while(errorq&&xQueueReceive(errorq,&e,0)==pdTRUE){
        printf("D2D_BUS_ERROR,t_us=%" PRId64 ",flags=%08" PRIX32 ",arb_lost=%u,bit_err=%u,form_err=%u,stuff_err=%u,ack_err=%u\n",e.us,(uint32_t)e.flags.val,(unsigned)e.flags.arb_lost,(unsigned)e.flags.bit_err,(unsigned)e.flags.form_err,(unsigned)e.flags.stuff_err,(unsigned)e.flags.ack_err);
    }
}
static TaskHandle_t owner;
static esp_timer_handle_t timer;
static volatile uint32_t drops,high_water;
static bool failed;
static uint32_t arbitration_recovered;
static int64_t arbitration_last_us;
uint32_t d2d_arbitration_recovered(void){return arbitration_recovered;}
static D2dTxDiagnostic last_tx,last_submitted;
static CanFrame last_submitted_frame;
static bool submit_called,have_submitted;
D2dTxDiagnostic d2d_last_tx(void){return last_tx;}
static bool tx_result(unsigned stage,bool ok){
    last_tx.stage=stage;last_tx.return_us=esp_timer_get_time();
    if(submit_called){last_submitted=last_tx;have_submitted=true;}
    return ok;
}
static void print_tx_failure(void){
    if(!failed&&!drops&&error_events==arbitration_recovered&&!error_trace_drops)return;
    printf("D2D_TX_FAILURE,attempt_id=%03" PRIX32 ",stage=%u,submitted=%u,errors=%" PRIu32 ",classified_arb=%" PRIu32 "\n",
        last_tx.id,last_tx.stage,(unsigned)have_submitted,error_events,arbitration_recovered);
    if(!have_submitted)return;
    printf("D2D_LAST_SUBMITTED,id=%03X,dlc=%u,data=",
        (unsigned)last_submitted_frame.id,(unsigned)last_submitted_frame.dlc);
    for(unsigned i=0;i<last_submitted_frame.dlc;++i)
        printf("%02X",(unsigned)last_submitted_frame.data[i]);
    printf(",stage=%u,submit_rc=%d,start_us=%" PRId64 ",deadline_us=%" PRId64
        ",callback_seen=%u,callback_ok=%u,callback_us=%" PRId64 ",return_us=%" PRId64 "\n",
        last_submitted.stage,last_submitted.submit_rc,last_submitted.start_us,last_submitted.deadline_us,
        (unsigned)last_submitted.callback_seen,(unsigned)last_submitted.callback_ok,
        last_submitted.callback_us,last_submitted.return_us);
}
static twai_frame_t tx;
static uint8_t data[8];
typedef struct {int64_t us; bool ok,matched;} TxDone;
static bool rx_cb(twai_node_handle_t h,const twai_rx_done_event_data_t *e,void *ctx){
    (void)e;(void)ctx; D2dRx r={0}; BaseType_t wake=pdFALSE;
    twai_frame_t f={.buffer=r.frame.data,.buffer_len=8};
    if(twai_node_receive_from_isr(h,&f)!=ESP_OK){drops++;return false;}
    if(f.header.ide||f.header.rtr||f.header.fdf||f.header.dlc>8||f.header.id>0x7ff){drops++;return false;}
    r.us=esp_timer_get_time();r.frame.id=f.header.id;r.frame.dlc=f.header.dlc;
    if(xQueueSendFromISR(rxq,&r,&wake)!=pdTRUE) drops++;
    UBaseType_t n=uxQueueMessagesWaitingFromISR(rxq);if(n>high_water)high_water=n;
    vTaskNotifyGiveFromISR(owner,&wake);return wake==pdTRUE;
}
static bool tx_cb(twai_node_handle_t h,const twai_tx_done_event_data_t *e,void *ctx){
    (void)h;(void)ctx;BaseType_t wake=pdFALSE;TxDone d={esp_timer_get_time(),e->is_tx_success,e->done_tx_frame==&tx};
    if(xQueueSendFromISR(txq,&d,&wake)!=pdTRUE)drops++;
    vTaskNotifyGiveFromISR(owner,&wake);return wake==pdTRUE;
}
static void timer_cb(void *arg){(void)arg;xTaskNotifyGive(owner);}
static bool bus_init(bool loopback){
    owner=xTaskGetCurrentTaskHandle();rxq=xQueueCreate(RX_CAP,sizeof(D2dRx));txq=xQueueCreate(1,sizeof(TxDone));
    errorq=xQueueCreate(32,sizeof(D2dErrorEvent));
    if(!rxq||!txq||!errorq)return false;
    esp_timer_create_args_t t={.callback=timer_cb,.name="d2d_wait"};
    if(esp_timer_create(&t,&timer)!=ESP_OK)return false;
    twai_onchip_node_config_t cfg={.io_cfg.tx=21,.io_cfg.rx=22,.io_cfg.quanta_clk_out=-1,.io_cfg.bus_off_indicator=-1,.bit_timing.bitrate=1000000,.fail_retry_cnt=0,.tx_queue_depth=1};
    cfg.flags.enable_self_test=loopback;
    cfg.flags.enable_loopback=loopback;
    if(twai_new_node_onchip(&cfg,&node)!=ESP_OK)return false;
    twai_event_callbacks_t cb={.on_rx_done=rx_cb,.on_tx_done=tx_cb,.on_error=error_cb};
    return twai_node_register_event_callbacks(node,&cb,NULL)==ESP_OK&&twai_node_enable(node)==ESP_OK;
}
bool d2d_bus_init(void){return bus_init(false);}
bool d2d_bus_init_loopback(void){return bus_init(true);}
/* During a single in-flight upload, error classification is deferred
 * until its matching TX callback. Outside that window, an unexplained
 * error must be visible immediately, not only on the next submission. */
static bool transport_base_ok(void){return !failed&&!drops;}
bool d2d_transport_ok(void){
    return transport_base_ok()&&error_events==arbitration_recovered&&!error_trace_drops;
}
bool d2d_no_error_events(void){return !error_events&&!error_trace_drops;}
bool d2d_pop(D2dRx *r){return xQueueReceive(rxq,r,0)==pdTRUE;}
static bool wait_event(int64_t deadline,bool in_tx){
    int64_t left=deadline-esp_timer_get_time();if(left<=0)return false;
    (void)esp_timer_stop(timer);
    if(esp_timer_start_once(timer,(uint64_t)left)!=ESP_OK){failed=true;return false;}
    /* Notifications are retained if an ISR runs between queue check and wait.
     * Timer task delay is measured, not assumed to be zero. */
    (void)ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS((uint32_t)(left/1000)+20)+1);
    (void)esp_timer_stop(timer);
    return (in_tx?transport_base_ok():d2d_transport_ok())&&esp_timer_get_time()<deadline;
}
bool d2d_wait(int64_t deadline){return wait_event(deadline,false);}
static bool send_once(const CanFrame *f,int64_t deadline,int64_t *done,bool allow_arb){
    submit_called=false;
    last_tx=(D2dTxDiagnostic){.start_us=esp_timer_get_time(),.deadline_us=deadline,.id=f?f->id:0,.submit_rc=-1};
    if(!f||!done||!d2d_transport_ok()||xTaskGetCurrentTaskHandle()!=owner||
       esp_timer_get_time()>=deadline||f->dlc>8||f->id>0x7ff){
        failed=true;return tx_result(1,false);
    }
    TxDone d;if(xQueueReceive(txq,&d,0)==pdTRUE){failed=true;return tx_result(2,false);}
    D2dBusInfo before={0};
    const uint32_t event_before=error_events;
    /* An unexplained error between requests can arrive after TX-done.
     * In particular, never follow an ACK failure with a new demand or SYNC. */
    if(event_before!=arbitration_recovered||error_trace_drops){failed=true;return tx_result(1,false);}
    if(allow_arb&&(!d2d_info(&before)||before.tec||before.rec||before.drops||before.errors!=arbitration_recovered||event_before!=arbitration_recovered||error_trace_drops)){failed=true;return tx_result(1,false);}
#ifdef D2D_TX_IDLE_FENCE
    /* Candidate: driver TX callback alone does not certify idle.
     * Nonblocking query; never extend transaction deadline or retry
     * if the internal TX lifecycle is still outstanding. */
    if(twai_node_transmit_wait_all_done(node,0)!=ESP_OK||esp_timer_get_time()>=deadline){
        ++fence_fail;failed=true;return tx_result(9,false);
    }
    ++fence_before;
#endif
    memset(&tx,0,sizeof tx);memcpy(data,f->data,f->dlc);tx.header.id=f->id;tx.header.dlc=f->dlc;tx.buffer=data;tx.buffer_len=f->dlc;
    last_submitted_frame=*f;submit_called=true;
    last_tx.submit_rc=twai_node_transmit(node,&tx,0);
    if(last_tx.submit_rc!=ESP_OK){failed=true;return tx_result(3,false);}
    do {
        if(xQueueReceive(txq,&d,0)==pdTRUE){
            *done=d.us;last_tx.callback_seen=true;last_tx.callback_ok=d.ok;last_tx.callback_us=d.us;
#ifdef D2D_TX_IDLE_FENCE
            if(!d.matched||twai_node_transmit_wait_all_done(node,0)!=ESP_OK||
               esp_timer_get_time()>=deadline){
                ++fence_fail;failed=true;return tx_result(10,false);
            }
            ++fence_after;
#endif
            if(d.matched&&d.ok&&d.us<=deadline&&esp_timer_get_time()<deadline&&transport_base_ok()&&
               error_events==event_before&&!error_trace_drops)return tx_result(7,true);
            /* Single-shot failed before a full frame was transmitted.
             * Accept only one positively correlated pure arbitration loss.
             * Never clear failed after an ambiguous timeout or bus error. */
            if(allow_arb&&d.matched&&!d.ok&&transport_base_ok()&&
               esp_timer_get_time()+1000LL<deadline&&error_events==event_before+1U&&!error_trace_drops){
                D2dBusInfo after={0};D2dErrorEvent e;
                if(d2d_info(&after)&&!after.tec&&!after.rec&&!after.drops&&after.state==before.state&&
                   after.errors==before.errors+1U&&xQueuePeek(errorq,&e,0)==pdTRUE&&
                   e.flags.val==1U&&e.us>=last_tx.start_us&&e.us<=d.us&&
                   xQueueReceive(errorq,&e,0)==pdTRUE){
                    ++arbitration_recovered;arbitration_last_us=e.us;
                    return tx_result(8,false);
                }
            }
            failed=true;return tx_result(d.ok?5:4,false);
        }
    }while(wait_event(deadline,true));
    /* Outstanding frame may still complete. Never reuse its buffer or retry. */
    failed=true;return tx_result(6,false);
}
bool d2d_send(const CanFrame *f,int64_t deadline,int64_t *done){
    return send_once(f,deadline,done,false);
}
bool d2d_send_read_retry(const CanFrame *f,int64_t deadline,int64_t *done){
    /* Exact expedited SDO upload request only; never a write, PDO or NMT. */
    if(!f||!done||f->id<0x601U||f->id>0x67FU||f->dlc!=8U||f->data[0]!=0x40U||
       f->data[4]||f->data[5]||f->data[6]||f->data[7]){failed=true;return false;}
    if(send_once(f,deadline,done,true))return true;
    if(last_tx.stage!=8U)return false;
    return send_once(f,deadline,done,false);
}
void d2d_print_arbitration(void){
    printf("D2D_ARB,recovered=%" PRIu32 ",last_us=%" PRId64 "\n",arbitration_recovered,arbitration_last_us);
}
bool d2d_info(D2dBusInfo *o){
    twai_node_status_t s={0};twai_node_record_t r={0};if(twai_node_get_info(node,&s,&r)!=ESP_OK)return false;
    *o=(D2dBusInfo){s.tx_error_count,s.rx_error_count,r.bus_err_num,drops,high_water,(int)s.state};return true;
}

bool d2d_bus_quiet(void){ (void)esp_timer_stop(timer); return twai_node_disable(node)==ESP_OK; }
