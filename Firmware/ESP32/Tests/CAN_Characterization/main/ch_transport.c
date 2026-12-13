#include "ch_transport.h"
#include "retry_policy.h"
#include "ch_d04i_policy.h"
#include "ch_commission_policy.h"
#include "ch_watchdog_policy.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "esp_timer.h"
#include "esp_err.h"

#define RESPONSE_US 50000LL
#define GUARD_US 70000LL
#define LOGICAL_US 400000LL
#define TX_WAIT_US 100000LL
#define INTERVAL_US 100000LL
#define HB_MAX_US 1500000LL

typedef ChFrame Rx;
typedef struct { bool ok, match; int64_t us; } Done;
typedef struct { uint32_t flags; int64_t us; } Err;

static twai_node_handle_t dev;
static QueueHandle_t rxq, doneq, errq;
static volatile uint32_t rx_drops, tx_drops, err_drops, events;
static twai_frame_t tx;
static uint8_t bytes[8];
static unsigned address, logical;
static ChStats stats;
static ChHealth baseline;
static int64_t last_hb, not_before;
static const char *reason = "NONE";
static bool stopped, initial_ready;
static bool monitoring;
static bool bit_candidate, timeout_probe, probe_timed_out;
static unsigned heartbeat_count;
/* CH12 only. Legacy selections stay operational-only. */
static bool d04i_scope, d04i_nmt_attempted, d04i_cold;
static int64_t d04i_hb_limit=300000LL;
static uint8_t d04i_state=0x05U;
static uint16_t d04i_exception;
static unsigned d04i_probe_read,d04i_probe_abort,d04i_probe_silent;
static bool d04i_actual_mode7;
static bool commission_scope, commission_measure, commission_continue;
static unsigned commission_probe_recovered;
static unsigned commission_phase, commission_attempts, commission_acks, commission_gaps;
static int64_t commission_last,commission_min,commission_max;
static const char *d04i_nmt_result="UNSENT";
static bool wd_scope, wd_readonly_pair, wd_recovery, wd_tolerate, wd_gap_pending;
static unsigned wd_misses;
static bool wd_phase_compare;
static int64_t wd_phase_min,wd_phase_max;
static int64_t wd_miss_us,wd_last_confirmed;
static int64_t wd_first_tx,wd_first7f,wd_snapshot_deadline;
static unsigned wd_attempts,wd_sent;
static int64_t wd_first04;
void ch_enable_bit_candidate(void) { if(!initial_ready) bit_candidate=true; }

static bool stop(const char *why) {
    if (!stopped) { reason = why; stopped = true; printf("CH_STOP,%s\n", why); }
    return false;
}
static int64_t now(void) { return esp_timer_get_time(); }

static bool on_rx(twai_node_handle_t h, const twai_rx_done_event_data_t *e, void *ctx) {
    (void)e; (void)ctx;
    Rx r = {0};
    twai_frame_t f = {.buffer=r.data,.buffer_len=sizeof r.data};
    BaseType_t wake = pdFALSE;
    if (twai_node_receive_from_isr(h,&f) != ESP_OK) { ++rx_drops; return false; }
    if (f.header.ide || f.header.rtr || f.header.fdf || f.header.dlc>8) {
        ++rx_drops; return false;
    }
    r.id=f.header.id; r.len=f.header.dlc; r.us=now();
    if (xQueueSendFromISR(rxq,&r,&wake)!=pdTRUE) ++rx_drops;
    return wake==pdTRUE;
}
static bool on_done(twai_node_handle_t h, const twai_tx_done_event_data_t *e, void *ctx) {
    (void)h; (void)ctx;
    Done d={.ok=e->is_tx_success,.match=e->done_tx_frame==&tx,.us=now()};
    BaseType_t wake=pdFALSE;
    if(xQueueSendFromISR(doneq,&d,&wake)!=pdTRUE) ++tx_drops;
    return wake==pdTRUE;
}
static bool on_err(twai_node_handle_t h, const twai_error_event_data_t *e, void *ctx) {
    (void)h; (void)ctx;
    Err v={.flags=e->err_flags.val,.us=now()};
    BaseType_t wake=pdFALSE;
    ++events;
    if(xQueueSendFromISR(errq,&v,&wake)!=pdTRUE) ++err_drops;
    return wake==pdTRUE;
}
static bool health(ChHealth *v) {
    twai_node_status_t s={0}; twai_node_record_t r={0};
    if(twai_node_get_info(dev,&s,&r)!=ESP_OK) return stop("GET_INFO");
    *v=(ChHealth){.state=(uint32_t)s.state,.tec=s.tx_error_count,
        .rec=s.rx_error_count,.bus_errors=r.bus_err_num,.events=events,
        .rx_drops=rx_drops,.tx_drops=tx_drops,.error_drops=err_drops,
        .tx_free=s.tx_queue_remaining};
    return true;
}
static void print_health(const char *tag, ChHealth h) {
    printf("CH_HEALTH,%s,state=%" PRIu32 ",tec=%" PRIu32 ",rec=%" PRIu32
           ",bus=%" PRIu32 ",events=%" PRIu32 ",rx_drop=%" PRIu32
           ",callback_drop=%" PRIu32 ",error_drop=%" PRIu32 ",tx_free=%" PRIu32 "\n",
           tag,h.state,h.tec,h.rec,h.bus_errors,h.events,h.rx_drops,h.tx_drops,h.error_drops,h.tx_free);
}
static void frame_log(const char *tag, uint32_t id, uint8_t len, const uint8_t *d, int64_t us) {
    printf("CH_FRAME,%u,%s,%" PRId64 ",%03" PRIX32 ",%u,",logical,tag,us,id,(unsigned)len);
    for(unsigned i=0;i<len;++i) printf("%02X",(unsigned)d[i]);
    putchar('\n');
}
static bool is_sdo(uint32_t id) { return id>=0x580U && id<=0x5ffU; }
static bool other(const Rx *r) {
    if(r->id==0x700U+address) {
        if(r->len!=1 || r->data[0]!=(d04i_scope?d04i_state:0x05U)) {
            frame_log("UNEXPECTED_HEARTBEAT",r->id,r->len,r->data,r->us);
            return stop("HEARTBEAT_NOT_OPERATIONAL");
        }
        if(d04i_scope && last_hb && (r->us<=last_hb || r->us-last_hb>d04i_hb_limit)) return stop("CH12_HEARTBEAT_GAP");
        if(commission_measure){
            if(commission_last){int64_t gap=r->us-commission_last;
                if(!commission_gaps||gap<commission_min)commission_min=gap;
                if(!commission_gaps||gap>commission_max)commission_max=gap;
                ++commission_gaps;}
            commission_last=r->us;
        }
        last_hb=r->us; ++heartbeat_count;
    }
    if(d04i_scope && r->id!=0x700U+address){
        bool pdo=r->id==0x186U||r->id==0x286U||r->id==0x386U||r->id==0x486U;
        if(!pdo||d04i_state!=0x05U){frame_log("CH12_UNEXPECTED",r->id,r->len,r->data,r->us);return stop("CH12_UNEXPECTED_TRAFFIC");}
    }
    if(r->id==0x80U+address) {
        frame_log("EMCY",r->id,r->len,r->data,r->us);
        return stop("EMERGENCY_FRAME");
    }
    return true;
}
static bool check_idle(void) {
    ChHealth h;
    if(!health(&h)) return false;
    if(!ch_no_new_error(baseline,h) || uxQueueMessagesWaiting(doneq) ||
       uxQueueMessagesWaiting(errq)) {
        print_health("IDLE_FAULT",h); return stop("UNEXPECTED_IDLE_TRANSPORT_EVENT");
    }
    baseline=h;
    if(!monitoring && last_hb && now()-last_hb>(d04i_scope?d04i_hb_limit:HB_MAX_US)) return stop("HEARTBEAT_STALE");
    return true;
}
bool ch_poll_idle(void) {
    if(stopped) return false;
    Rx r;
    while(xQueueReceive(rxq,&r,0)==pdTRUE) {
        if(is_sdo(r.id)) {
            frame_log("IDLE_SDO",r.id,r.len,r.data,r.us);
            return stop("UNEXPECTED_OR_LATE_SDO");
        }
        if(!other(&r)) return false;
    }
    return check_idle();
}
static bool quiet_until(int64_t end) {
    do {
        if(!ch_poll_idle()) return false;
        if(now()>=end) return true;
        vTaskDelay(1);
    } while(!stopped);
    return false;
}
bool ch_init(unsigned node) {
    if(node!=6U) return stop("CH01_ONLY_NODE6");
    address=node;
    rxq=xQueueCreate(128,sizeof(Rx)); doneq=xQueueCreate(2,sizeof(Done)); errq=xQueueCreate(16,sizeof(Err));
    if(!rxq || !doneq || !errq) return stop("QUEUE_ALLOC");
    twai_onchip_node_config_t cfg={
        .io_cfg.tx=21,.io_cfg.rx=22,.io_cfg.quanta_clk_out=-1,.io_cfg.bus_off_indicator=-1,
        .bit_timing.bitrate=1000000,.fail_retry_cnt=0,.tx_queue_depth=CH_TX_QUEUE_DEPTH};
    if(twai_new_node_onchip(&cfg,&dev)!=ESP_OK) return stop("TWAI_CREATE");
    twai_event_callbacks_t cb={.on_rx_done=on_rx,.on_tx_done=on_done,.on_error=on_err};
    if(twai_node_register_event_callbacks(dev,&cb,NULL)!=ESP_OK ||
       twai_node_enable(dev)!=ESP_OK) return stop("TWAI_ENABLE");
    if(!health(&baseline) || !ch_healthy(baseline) || baseline.tec || baseline.bus_errors)
        return stop("START_HEALTH");
    initial_ready=true;
    print_health("START",baseline);
    printf("CH_READY,node=6,bitrate=1000000,tx=21,rx=22,single_shot=1\n");
    return true;
}
static bool allowed(uint16_t i,uint8_t s) {
    if(timeout_probe && i==0x1018U && s==5U) return true;
    if((i>=0x1600 && i<=0x1603)||(i>=0x1a00 && i<=0x1a03)) return s<=64;
    if((i>=0x1400 && i<=0x1403)||(i>=0x1800 && i<=0x1803)) return s==1||s==2||(i==0x1803&&(s==3||s==5));
    if(i==0x1016) return s<=127;
    static const struct {uint16_t i;uint8_t s;} list[]={{0x606C,0},{0x6078,0},{0x6079,0},{0x2612,0},{0x2613,0},{0x607A,0},{0x60FF,0},{0x1803,3},{0x1803,5},{0x6061,0},{0x2620,0},{0x2609,0},{0x2614,0},{0x60FD,0},{0x6098,0},{0x6063,0},{0x6041,0},{0x260E,0},{0x6064,0},{0x6040,0},{0x6060,0},{0x1000,0},{0x1018,1},{0x1018,2},{0x1018,3},{0x1018,4},{0x1005,0},{0x1017,0},{0x1016,0},{0x1016,1},{0x2600,0},{0x2601,0},{0x260A,0},{0x260B,0},{0x6081,0},{0x6083,0},{0x60F9,1},{0x60F9,2},{0x60FB,1},{0x60FB,2},{0x2615,0},{0x2619,0},{0x261C,0},{0x261D,0},{0x261F,0}};
    for(unsigned j=0;j<sizeof list/sizeof list[0];++j)if(list[j].i==i&&list[j].s==s)return true;
    return false;
}
static bool wait_reply(uint16_t index,uint8_t sub,uint8_t width,bool optional,int64_t submitted,int64_t end,ChReply *reply) {
    while(now()<end) {
        if(!check_idle()) return false;
        Rx r;
        if(xQueueReceive(rxq,&r,0)!=pdTRUE) {vTaskDelay(1); continue;}
        if(!is_sdo(r.id)) {if(!other(&r)) return false; continue;}
        frame_log("RX",r.id,r.len,r.data,r.us);
        if(r.us<submitted || r.us>=end || r.id!=0x580U+address || r.len!=8 ||
           r.data[1]!=(uint8_t)index ||
           r.data[2]!=(uint8_t)(index>>8) || r.data[3]!=sub)
            return stop("INVALID_ABORT_OR_LATE_SDO");
        uint32_t v=(uint32_t)r.data[4]|((uint32_t)r.data[5]<<8)|((uint32_t)r.data[6]<<16)|((uint32_t)r.data[7]<<24);
        if(r.data[0]==0x80U) {
            if(!(d04i_exception==index && sub==0U && v!=0U) && (!optional || (v!=0x06020000U && v!=0x06090011U))) return stop("SDO_ABORT");
            reply->abort=v; reply->width=0; return true;
        }
        uint8_t w=0;
        switch(r.data[0]) {case 0x4f:w=1;break;case 0x4b:w=2;break;case 0x47:w=3;break;case 0x43:w=4;break;default:return stop("SDO_TYPE");}
        if(width && width!=w) return stop("SDO_WIDTH");
        if(w<4)v&=(UINT32_C(1)<<(8U*w))-1U;
        if(index==0x6041U && v!=0x0414U) return stop("STATUS_NOT_EXPECTED_0414");
        if(index==0x260eU && !ch_wd_alarm_allowed(wd_scope,d04i_state,v)) return stop("ALARM_NONZERO");
        if(index==0x6040U && v!=2U) return stop("CONTROLWORD_NOT_EXPECTED_0002");
        if(index==0x2615U && v!=address) return stop("NODE_MISMATCH");
        reply->value=v;reply->width=w;return true;
    }
    if(!stopped && ((timeout_probe && index==0x1018U && sub==5U)||(d04i_exception && index==d04i_exception && sub==0U))) {
        probe_timed_out=true; return true;
    }
    return stop("SDO_RESPONSE_TIMEOUT");
}
bool ch_upload(uint16_t index,uint8_t sub,uint8_t width,bool optional,ChReply *reply,unsigned budget) {
    if(!initial_ready || stopped || !reply || !allowed(index,sub) || width>4 || monitoring)
        return stop("READ_NOT_ALLOWED");
    const bool one_shot_probe=timeout_probe||d04i_exception!=0U;
    const bool alarm_pair=wd_scope&&d04i_state==4U&&
        ((wd_readonly_pair&&sub==0U&&(index==0x260eU||index==0x6041U||index==0x6040U||index==0x6060U))||
         (wd_recovery&&((sub==0U&&(index==0x260eU||index==0x2615U||index==0x6040U||index==0x6041U||index==0x6060U||index==0x1017U))||
                       (index==0x1016U&&sub==1U)||(index==0x1403U&&sub==2U))));
    const bool probe_ack_candidate=d04i_exception==0x6061U&&index==0x6061U&&sub==0U&&commission_scope&&commission_continue&&!timeout_probe;
    if(d04i_exception && (!d04i_scope||d04i_state!=0x7FU||index!=d04i_exception||sub!=0U)) return stop("CH12_PROBE_SCOPE");
    if(!quiet_until(not_before)) return false;
    if(wd_snapshot_deadline&&!ch_wd_snapshot_room(now(),wd_snapshot_deadline))return stop("CH14N_SNAPSHOT_TIME_BUDGET");
    if(!last_hb || now()-last_hb>(d04i_scope?d04i_hb_limit:HB_MAX_US)) return stop("NO_FRESH_HEARTBEAT");
    *reply=(ChReply){0};
    ++logical;
    bool bit_retried=false;
    int64_t begin=now(), deadline=begin+((probe_ack_candidate||alarm_pair)?1200000LL:LOGICAL_US);
    if(wd_snapshot_deadline&&deadline>wd_snapshot_deadline)deadline=wd_snapshot_deadline;
    for(unsigned attempt=1;attempt<=CH_MAX_ATTEMPTS;++attempt) {
        if(now()>=deadline || !ch_poll_idle()) return stop("PRE_TX_GUARD");
        ChHealth before=baseline, after;
        print_health("BEFORE_TX",before);
        memset(bytes,0,sizeof bytes);
        bytes[0]=0x40; bytes[1]=(uint8_t)index; bytes[2]=(uint8_t)(index>>8); bytes[3]=sub;
        memset(&tx,0,sizeof tx);
        tx.header.id=0x600U+address; tx.header.dlc=8;
        tx.buffer=bytes; tx.buffer_len=8;
        ++stats.attempts;
        int64_t sent=now();
        esp_err_t rc=twai_node_transmit(dev,&tx,0);
        frame_log("TX",tx.header.id,8,bytes,sent);
        printf("CH_ATTEMPT,%u,%u,submit=%s\n",logical,attempt,esp_err_to_name(rc));
        if(rc!=ESP_OK) {++stats.other_failures; return stop("SUBMIT_REJECTED");}
        Done d={0};
        int64_t limit=sent+TX_WAIT_US;
        if(limit>deadline) limit=deadline;
        bool received=false;
        while(now()<limit) {
            if(xQueueReceive(doneq,&d,0)==pdTRUE) {received=true;break;}
            vTaskDelay(1);
        }
        if(!received || !d.match || d.us<sent || d.us>=limit) {
            ++stats.other_failures; return stop("AMBIGUOUS_TX_COMPLETION_NO_REUSE");
        }
        printf("CH_TX_DONE,%u,%u,ok=%u,match=%u,us=%" PRId64 "\n",
               logical,attempt,(unsigned)d.ok,(unsigned)d.match,d.us);
        if(!health(&after)) return false;
        print_health("AFTER_TX",after);
        if(d.ok) {
            ++stats.tx_successes;
            if(!ch_no_new_error(before,after) || uxQueueMessagesWaiting(errq) ||
               uxQueueMessagesWaiting(doneq)) return stop("TX_SUCCESS_WITH_OTHER_ERROR");
            baseline=after;
            int64_t end=d.us+((one_shot_probe||(wd_scope&&d04i_state==0x04U))?250000LL:RESPONSE_US);
            if(one_shot_probe && end>=deadline) return stop("PROBE_WINDOW_DEADLINE");
            if(wd_snapshot_deadline&&end>=deadline)return stop("CH14N_FULL_REPLY_WINDOW_UNAVAILABLE");
            if(end>deadline) end=deadline;
            if(!wait_reply(index,sub,width,optional,sent,end,reply)) return false;
            /* Catch duplicates and unexpected SDO before committing this sample. */
            if(!quiet_until(end)) return false;
            if(now()>=deadline) return stop("LOGICAL_DEADLINE");
            if(d04i_exception) {
                if(!d04i_cold && (last_hb<sent || last_hb>=end)) return stop("CH12_PROBE_NO_HEARTBEAT");
                if(probe_ack_candidate&&attempt==2U){++commission_probe_recovered;puts("CH13_PROBE_ACK_RECOVERED");}
                not_before=begin+INTERVAL_US;
                return true;
            }
            if(timeout_probe) {
                if(!probe_timed_out) return stop("PROBE_UNEXPECTED_REPLY");
                if(last_hb<sent || last_hb>=end) return stop("PROBE_NO_HEARTBEAT_IN_WINDOW");
                printf("CH_EXPECTED_TIMEOUT,index=0x1018,sub=5,window_us=250000\n");
                ++stats.expected_timeouts;
                return true;
            }
            if(bit_retried && !reply->abort) ++stats.bit_recovered;
            if(reply->abort) ++stats.optional_aborts; else ++stats.valid_reads;
            if(attempt==1U) ++stats.first_attempt_reads; else ++stats.recovered_reads;
            int64_t elapsed=now()-begin;
            if(elapsed>stats.max_transaction_us) stats.max_transaction_us=elapsed;
            printf("CH_OBJECT,%u,0x%04X,%u,width=%u,value=0x%08" PRIX32 ",abort=0x%08" PRIX32 ",attempts=%u,elapsed_us=%" PRId64 "\n",logical,(unsigned)index,(unsigned)sub,(unsigned)reply->width,reply->value,reply->abort,attempt,elapsed);
            not_before=begin+INTERVAL_US;
            return true;
        }
        Err e={0};
        bool one=xQueueReceive(errq,&e,0)==pdTRUE && !uxQueueMessagesWaiting(errq);
        if(one) printf("CH_ERROR,%u,%u,flags=0x%08" PRIX32 ",us=%" PRId64 "\n",logical,attempt,e.flags,e.us);
        bool probe_retry=probe_ack_candidate&&ch_commission_probe_retry(commission_scope,commission_continue,index,sub,attempt,e.flags);
        if(!one || e.us<sent || e.us>d.us || (one_shot_probe&&!probe_retry) || (e.flags!=CH_ACK_FLAG && (!bit_candidate || e.flags!=CH_BIT_FLAG))) {
            ++stats.other_failures; return stop("NON_ACK_OR_AMBIGUOUS_ERROR");
        }
        if(e.flags==CH_BIT_FLAG) {
            ++stats.bit_errors;
            if(!ch_bit_retry_allowed(before,after,e.flags,d.match,attempt,stats.bit_errors,stats.ack_errors+stats.bit_errors,budget))
                return stop("BIT_RETRY_BUDGET_OR_HEALTH");
            bit_retried=true;
        } else {
            ++stats.ack_errors;
            if(bit_retried || !ch_ack_retry_allowed(before,after,e.flags,d.match,attempt,stats.ack_errors+stats.bit_errors,budget))
                return stop("ACK_RETRY_BUDGET_OR_HEALTH");
        }
        baseline=after;
        if(uxQueueMessagesWaiting(doneq)) return stop("EXTRA_CALLBACK");
        /* Entire 50 ms normal reply window plus 20 ms guard. Any SDO here
           is ambiguous; stop rather than accepting it or retrying. */
        int64_t guard=d.us+((probe_retry||alarm_pair)?270000LL:GUARD_US);
        if(guard>=deadline || !quiet_until(guard)) return stop("RECOVERY_GUARD");
        if(now()>=deadline) return stop("LOGICAL_DEADLINE");
        printf("CH_RETRY_ALLOWED,%u,next=%u,guard_us=%lld\n",logical,attempt+1,(long long)((probe_retry||alarm_pair)?270000LL:GUARD_US));
    }
    return stop("ATTEMPT_EXHAUSTED");
}
/* Only this fixed probe may continue after an application timeout.
 * No retries of the invalid request; no other SDO accepted during quarantine. */
bool ch_timeout_probe(void) {
    ChReply p={0};
    if(stopped || timeout_probe || stats.expected_timeouts) return stop("PROBE_GUARD");
    unsigned hb=heartbeat_count;
    timeout_probe=true; probe_timed_out=false;
    bool ok=ch_upload(0x1018U,5U,0U,false,&p,0U);
    timeout_probe=false;
    if(!ok || !probe_timed_out || heartbeat_count==hb) return stop("PROBE_TIMEOUT_OR_HEARTBEAT");
    hb=heartbeat_count;
    if(!quiet_until(now()+250000LL) || heartbeat_count==hb) return stop("PROBE_QUARANTINE");
    printf("CH_EXPECTED_TIMEOUT_QUARANTINE_COMPLETE\n");
    return true;
}
bool ch_read(uint16_t index,uint32_t *value,unsigned budget) {
    ChReply p={0};
    if(!value || (index!=0x6064U && index!=0x6041U))return stop("CH01_ALLOWLIST");
    if(!ch_upload(index,0,index==0x6064U?4:2,false,&p,budget))return false;
    *value=p.value;return true;
}
bool ch_wait_ms(unsigned ms) {return quiet_until(now()+(int64_t)ms*1000);}
bool ch_monitor_begin(void) {
    if(!ch_poll_idle())return false;
    monitoring=true;return true;
}
int ch_monitor_receive(ChFrame *r) {
    if(!monitoring||stopped||!check_idle())return -1;
    if(xQueueReceive(rxq,r,0)!=pdTRUE)return 0;
    if(is_sdo(r->id)){frame_log("MONITOR_ORPHAN",r->id,r->len,r->data,r->us);stop("MONITOR_ORPHAN_SDO");return -1;}
    return 1;
}
ChStats ch_stats(void) {return stats;}
const char *ch_stop_reason(void) {return reason;}
void ch_summary(void) {
    if(initial_ready) {
        ChHealth h;if(health(&h)) print_health("FINAL",h);
        Err e;
        while(xQueueReceive(errq,&e,0)==pdTRUE)
            printf("CH_PENDING_ERROR,flags=0x%08" PRIX32 ",us=%" PRId64 "\n",e.flags,e.us);
    }
    printf("CH_EXTENDED,bit_errors=%u,bit_recovered=%u,expected_timeouts=%u\n",stats.bit_errors,stats.bit_recovered,stats.expected_timeouts);
    printf("CH_SUMMARY,logical=%u,attempts=%u,tx_success=%u,valid=%u,optional_aborts=%u,first=%u,recovered=%u,ack_errors=%u,other_failures=%u,max_us=%" PRId64 ",reason=%s\n",
           logical,stats.attempts,stats.tx_successes,stats.valid_reads,stats.optional_aborts,stats.first_attempt_reads,
           stats.recovered_reads,stats.ack_errors,stats.other_failures,stats.max_transaction_us,reason);
}

/* CH12: fixed D04I sequence. No generic state-changing API, no NMT retries. */
static bool d04i_observe_window(uint8_t state) {
    if(d04i_state!=state)return stop("CH12_STATE_GUARD");
    unsigned before=heartbeat_count;
    int64_t start=now();
    if(!ch_wait_ms(3500))return false;
    printf("CH12_OBS,state=0x%02X,hb=%u,elapsed_us=%" PRId64 "\n",(unsigned)state,heartbeat_count-before,now()-start);
    if(heartbeat_count-before<3U || !last_hb || now()-last_hb>d04i_hb_limit)
        return stop("CH12_NO_FRESH_HEARTBEAT");
    return true;
}
static bool d04i_eq(uint16_t i,uint8_t s,uint8_t w,uint32_t expected) {
    ChReply p={0};
    if(!ch_upload(i,s,w,false,&p,5))return false;
    if(p.width!=w||p.abort||p.value!=expected) {
        printf("CH12_MISMATCH,0x%04X,%u,expected=0x%08" PRIX32 ",actual=0x%08" PRIX32 "\n",(unsigned)i,(unsigned)s,expected,p.value);
        return stop("CH12_BASELINE_MISMATCH");
    }
    return true;
}
static bool d04i_baseline(void) {
    return d04i_eq(0x2615,0,2,6)&&d04i_eq(0x6040,0,2,2)&&
           d04i_eq(0x6041,0,2,0x0414)&&d04i_eq(0x260E,0,2,0)&&
           d04i_eq(0x6060,0,1,1)&&d04i_eq(0x1017,0,2,d04i_cold?1000U:100U)&&d04i_eq(0x1403,2,1,d04i_cold?255U:1U);
}
static bool d04i_preop_once(void) {
    if(stopped||!d04i_scope||d04i_state!=0x05U||d04i_nmt_attempted||
       !quiet_until(not_before)||!last_hb||now()-last_hb>d04i_hb_limit)
        return stop("CH12_NMT_PRECHECK");
    ChHealth before=baseline,after={0};
    d04i_nmt_attempted=true;
    memset(bytes,0,sizeof bytes);bytes[0]=0x80;bytes[1]=6;
    memset(&tx,0,sizeof tx);tx.header.id=0;tx.header.dlc=2;tx.buffer=bytes;tx.buffer_len=2;
    int64_t sent=now();esp_err_t rc=twai_node_transmit(dev,&tx,0);
    frame_log("CH12_NMT_TX",0,2,bytes,sent);
    Done d={0};bool received=false;
    if(rc==ESP_OK){
        while(now()<sent+TX_WAIT_US){
            if(xQueueReceive(doneq,&d,0)==pdTRUE){received=true;break;}
            vTaskDelay(1);
        }
    }
    bool got_health=health(&after);
    bool confirmed=rc==ESP_OK&&received&&d.ok&&d.match&&d.us>=sent&&d.us<sent+TX_WAIT_US;
    bool clean=got_health&&ch_no_new_error(before,after)&&!uxQueueMessagesWaiting(doneq)&&!uxQueueMessagesWaiting(errq);
    printf("CH12_NMT,submit=%s,callback=%u,ok=%u,match=%u,us=%" PRId64 ",clean=%u\n",esp_err_to_name(rc),(unsigned)received,(unsigned)d.ok,(unsigned)d.match,d.us,(unsigned)clean);
    if(got_health)print_health("CH12_NMT_AFTER",after);
    if(!confirmed||!clean){++stats.other_failures;d04i_nmt_result="UNCONFIRMED";stop("CH12_NMT_UNCONFIRMED_NO_REPLAY");}
    else {d04i_nmt_result="TX_CONFIRMED";baseline=after;}
    /* On any ambiguity, stopped is already latched. Observe only new frames.
       No application TX occurs in this bounded raw observer. */
    int64_t start=confirmed&&clean?d.us:now(),end=start+3500000LL;
    ChD04iObservation o={.max_gap_us=d04i_hb_limit};
    do{
        Rx r;
        while(now()<end && xQueueReceive(rxq,&r,0)==pdTRUE){
            if(r.us<start){
                if(confirmed&&clean && (is_sdo(r.id)||r.id==0x86U||r.id==0x77fU))++o.unexpected;
                continue;
            }
            if(r.us>=end){++o.unexpected;continue;}
            ch_d04i_observe_frame(&o,r.id,r.len,r.data[0],r.us);
        }
        if(now()<end)vTaskDelay(1);
    }while(now()<end);
    ChHealth final={0};
    bool post_health=health(&final)&&confirmed&&clean&&ch_no_new_error(baseline,final)&&
        !uxQueueMessagesWaiting(doneq)&&!uxQueueMessagesWaiting(errq);
    printf("CH12_NMT_OBS,hb05=%u,hb7f=%u,hb04=%u,hb00=%u,hb_other=%u,pdo=%u,unexpected=%u,gap=%u,post_health=%u\n",o.hb05,o.hb7f,o.hb04,o.hb00,o.hb_other,o.pdo,o.unexpected,(unsigned)o.gap,(unsigned)post_health);
    if(!confirmed||!clean)return false;
    if(!post_health){++stats.other_failures;return stop("CH12_POST_NMT_TRANSPORT");}
    if(!ch_d04i_can_continue(confirmed,post_health,o,start,end))return stop("CH12_PREOP_UNVERIFIED");
    baseline=final;d04i_state=0x7FU;last_hb=o.last7f;heartbeat_count+=o.hb7f;
    d04i_nmt_result="PREOP_VERIFIED";
    return ch_poll_idle();
}
static bool d04i_probe(uint16_t i) {
    if(stopped||d04i_state!=0x7FU||(i!=0x6061U&&i!=0x2620U))return stop("CH12_PROBE_GUARD");
    ChReply p={0};unsigned hb=heartbeat_count;
    d04i_exception=i;probe_timed_out=false;
    bool ok=ch_upload(i,0,0,false,&p,(commission_scope&&commission_continue&&i==0x6061U)?5U:0U);
    d04i_exception=0;
    if(!ok||(!d04i_cold&&heartbeat_count==hb))return stop("CH12_PROBE_INCOMPLETE");
    if(probe_timed_out){
        ++d04i_probe_silent;++stats.expected_timeouts;
        printf("CH12_PROBE,0x%04X,TIMEOUT_250MS\n",(unsigned)i);
        hb=heartbeat_count;
        if(!quiet_until(now()+250000LL)||(!d04i_cold&&heartbeat_count==hb))return stop("CH12_PROBE_QUARANTINE");
    }else if(p.abort){
        ++d04i_probe_abort;
        printf("CH12_PROBE,0x%04X,ABORT,0x%08" PRIX32 "\n",(unsigned)i,p.abort);
    }else if(p.width){
        ++d04i_probe_read;
        if(i==0x6061U)d04i_actual_mode7=p.width==1U&&p.value==7U;
        printf("CH12_PROBE,0x%04X,READ,width=%u,value=0x%08" PRIX32 "\n",(unsigned)i,(unsigned)p.width,p.value);
    }else return stop("CH12_PROBE_NO_VERDICT");
    return true;
}
bool ch_d04i(char selection) {
    if(!initial_ready||stopped||(selection!='i'&&selection!='j'&&selection!='k'&&selection!='l'))return stop("CH12_ENTRY");
    const bool full=selection=='i'||selection=='k';
    d04i_cold=selection=='k'||selection=='l';
    d04i_hb_limit=d04i_cold?1500000LL:300000LL;
    d04i_scope=true;d04i_state=full?0x05U:0x7FU;
    unsigned expected=full?23U:16U;
    printf("CH12_PROFILE,producer_ms=%u,rpdo4_type=%u,heartbeat_limit_us=%" PRId64 "\n",d04i_cold?1000U:100U,d04i_cold?255U:1U,d04i_hb_limit);
    bool ok=d04i_observe_window(d04i_state);
    if(ok&&full)ok=d04i_baseline()&&d04i_preop_once();
    if(ok)ok=d04i_baseline();
    if(ok)ok=d04i_probe(0x6061)&&d04i_eq(0x6041,0,2,0x0414)&&d04i_observe_window(0x7FU);
    if(ok)ok=d04i_probe(0x2620)&&d04i_eq(0x6041,0,2,0x0414)&&d04i_observe_window(0x7FU)&&d04i_baseline();
    if(ok)ok=ch_poll_idle();
    ok=ok&&stats.valid_reads==expected&&d04i_probe_read+d04i_probe_abort+d04i_probe_silent==2U;
    printf("CH12_RESULT,entry=%s,acquisition=%s,known=%u,expected=%u,probe_read=%u,probe_abort=%u,probe_silent=%u,nmt=%s,nmt_attempted=%u,motion=BLOCKED\n",
       full?"FULL":"PREOP_ONLY",ok?"COMPLETE":"INCOMPLETE",stats.valid_reads,expected,d04i_probe_read,d04i_probe_abort,d04i_probe_silent,d04i_nmt_result,(unsigned)d04i_nmt_attempted);
    return ok;
}

/* CH13: D04J then D04K, fixed non-motion volatile configuration only.
 * Write failures latch stopped; no replay, no automatic continuation. */
static bool commission_fail(const char *why){
    ++stats.other_failures;
    return stop(why);
}
static bool commission_write(uint16_t idx,uint8_t sub,uint8_t width,uint32_t value){
    if(!commission_scope||!d04i_scope||d04i_state!=0x7FU||stopped||
       !ch_commission_allowed(commission_phase,idx,sub,width,value)||
       !quiet_until(not_before)||!last_hb||now()-last_hb>d04i_hb_limit)
        return stop("CH13_WRITE_GUARD");
    ChHealth before=baseline,after={0};
    memset(bytes,0,sizeof bytes);
    bytes[0]=width==1?0x2f:0x2b;bytes[1]=(uint8_t)idx;bytes[2]=(uint8_t)(idx>>8);
    bytes[3]=sub;bytes[4]=(uint8_t)value;bytes[5]=(uint8_t)(value>>8);
    memset(&tx,0,sizeof tx);tx.header.id=0x606;tx.header.dlc=8;tx.buffer=bytes;tx.buffer_len=8;
    ++commission_attempts;
    int64_t sent=now();
    esp_err_t rc=twai_node_transmit(dev,&tx,0);
    frame_log("CH13_WRITE_TX",0x606,8,bytes,sent);
    if(rc!=ESP_OK)return commission_fail("CH13_WRITE_SUBMIT_NO_REPLAY");
    Done d={0};bool received=false;
    while(now()<sent+TX_WAIT_US){
        if(xQueueReceive(doneq,&d,0)==pdTRUE){received=true;break;}
        vTaskDelay(1);
    }
    printf("CH13_WRITE_TX_DONE,index=0x%04X,received=%u,ok=%u,match=%u,us=%" PRId64 "\n",(unsigned)idx,(unsigned)received,(unsigned)d.ok,(unsigned)d.match,d.us);
    if(!health(&after)||!received||!d.match||!d.ok||d.us<sent||d.us>=sent+TX_WAIT_US||
       !ch_no_new_error(before,after)||uxQueueMessagesWaiting(doneq)||uxQueueMessagesWaiting(errq))
        return commission_fail("CH13_WRITE_COMPLETION_UNCONFIRMED_NO_REPLAY");
    baseline=after;
    int64_t end=d.us+RESPONSE_US;
    bool ack=false;
    while(now()<end){
        if(!check_idle())return commission_fail("CH13_WRITE_ACK_TRANSPORT");
        Rx f={0};
        if(xQueueReceive(rxq,&f,0)!=pdTRUE){vTaskDelay(1);continue;}
        if(!is_sdo(f.id)){if(!other(&f))return commission_fail("CH13_WRITE_STATE");continue;}
        frame_log("CH13_WRITE_RX",f.id,f.len,f.data,f.us);
        if(f.us<sent||f.us>=end||!ch_commission_ack(f.id,f.len,f.data,idx,sub))
            return commission_fail("CH13_WRITE_ACK_INVALID_NO_REPLAY");
        ack=true;break;
    }
    if(!ack)return commission_fail("CH13_WRITE_ACK_TIMEOUT_NO_REPLAY");
    if(!quiet_until(end))return commission_fail("CH13_WRITE_ACK_GUARD");
    ++commission_acks;++commission_phase;
    not_before=sent+INTERVAL_US;
    printf("CH13_WRITE_ACK,index=0x%04X,sub=%u,value=%" PRIu32 ",PASS\n",(unsigned)idx,(unsigned)sub,value);
    return true;
}
static bool commission_j_baseline(unsigned mode){
    return d04i_eq(0x2615,0,2,6)&&d04i_eq(0x6040,0,2,2)&&
        d04i_eq(0x6041,0,2,0x0414)&&d04i_eq(0x260E,0,2,0)&&
        d04i_eq(0x6060,0,1,mode)&&d04i_eq(0x1017,0,2,1000)&&d04i_eq(0x1403,2,1,255);
}
static bool commission_k_baseline(void){
    return d04i_eq(0x2615,0,2,6)&&d04i_eq(0x6040,0,2,2)&&
        d04i_eq(0x6041,0,2,0x0414)&&d04i_eq(0x260E,0,2,0)&&
        d04i_eq(0x6060,0,1,7)&&d04i_eq(0x1016,0,1,1)&&
        d04i_eq(0x1016,1,4,0x007f03e8);
}
static bool commission_profile(bool before){
    return d04i_eq(0x1017,0,2,before?1000:100)&&d04i_eq(0x1005,0,4,0x80)&&
        d04i_eq(0x1403,1,4,0x506)&&d04i_eq(0x1403,2,1,before?255:1)&&
        d04i_eq(0x1603,0,1,1)&&d04i_eq(0x1603,1,4,0x607a0020)&&
        d04i_eq(0x1803,1,4,0x486)&&d04i_eq(0x1803,2,1,255)&&
        d04i_eq(0x1a03,0,1,2)&&d04i_eq(0x1a03,1,4,0x60640020)&&d04i_eq(0x1a03,2,4,0x60410010);
}
static bool commission_cadence(void){
    /* RX-only window: don't compare the first new heartbeat to the
       pre-change timestamp. Existing state/health/freshness guards run. */
    commission_last=commission_min=commission_max=0;commission_gaps=0;
    commission_measure=true;
    bool ok=ch_wait_ms(3500);
    commission_measure=false;
    int64_t age=last_hb?now()-last_hb:-1;
    printf("CH13_CADENCE,gaps=%u,min_us=%" PRId64 ",max_us=%" PRId64 ",age_us=%" PRId64 "\n",commission_gaps,commission_min,commission_max,age);
    if(!ok||!ch_commission_cadence(commission_gaps,commission_min,commission_max,age))
        return stop("CH13_CADENCE_UNVERIFIED");
    d04i_hb_limit=300000LL;d04i_cold=false;
    return true;
}
bool ch_commission(char selection){
    if(!initial_ready||stopped||commission_scope||(selection!='m'&&selection!='n'))return stop("CH13_ENTRY");
    commission_scope=true;commission_continue=selection=='n';d04i_scope=true;d04i_state=0x7f;
    d04i_cold=true;d04i_hb_limit=1500000LL;
    bool j=false,k=false;
    bool ok=d04i_observe_window(0x7f)&&commission_j_baseline(commission_continue?7U:1U);
    /* Consumer is independently rechecked before any write; not changed. */
    if(ok)ok=d04i_eq(0x1016,0,1,1)&&d04i_eq(0x1016,1,4,0x007f03e8);
    if(ok&&commission_continue){
        commission_phase=1U; /* Fresh mode-7 baseline verified, never replay mode write. */
        puts("CH13_CONTINUATION,mode7_readback_verified,mode_write=NOT_REPLAYED");
    }
    if(ok&&!commission_continue)ok=commission_write(0x6060,0,1,7)&&commission_j_baseline(7)&&d04i_observe_window(0x7f);
    if(ok)ok=d04i_probe(0x6061)&&commission_j_baseline(7)&&d04i_observe_window(0x7f);
    const unsigned j_acks=commission_continue?0U:1U;
    j=ok&&commission_acks==j_acks&&stats.valid_reads==(commission_continue?16U:23U)&&
        d04i_probe_read+d04i_probe_abort+d04i_probe_silent==1U;
    printf("CH13_ENTRY,continuation=%u,probe_ack_recovered=%u\n",(unsigned)commission_continue,commission_probe_recovered);
    printf("CH13_D04J,requested=%s,actual=%s,known=%u,write_acks=%u,probe_read=%u,probe_abort=%u,probe_silent=%u\n",
        j?"PASS":"INCOMPLETE",j&&d04i_actual_mode7?"VERIFIED":"UNVERIFIED",stats.valid_reads,commission_acks,d04i_probe_read,d04i_probe_abort,d04i_probe_silent);
    if(j&&d04i_probe_read&&!d04i_actual_mode7)ok=stop("CH13_ACTUAL_MODE_CONTRADICTION");
    if(j&&ok){
        unsigned before=stats.valid_reads;
        ok=commission_k_baseline()&&commission_profile(true)&&
            commission_write(0x1017,0,2,100)&&d04i_eq(0x1017,0,2,100)&&
            commission_k_baseline()&&commission_cadence()&&
            commission_write(0x1403,2,1,1)&&d04i_eq(0x1403,2,1,1)&&
            commission_profile(false)&&commission_k_baseline()&&commission_cadence()&&ch_poll_idle();
        k=ok&&stats.valid_reads-before==45U&&commission_acks==j_acks+2U;
        printf("CH13_D04K,configuration=%s,known=%u,write_acks=%u,consumer_ms=1000\n",k?"PASS":"INCOMPLETE",stats.valid_reads-before,commission_acks-j_acks);
    }else puts("CH13_D04K,configuration=NOT_RUN");
    printf("CH13_RESULT,acquisition=%s,known=%u,write_attempts=%u,write_acks=%u,actual_mode=%s,motion=BLOCKED\n",
        j&&k?"COMPLETE":"INCOMPLETE",stats.valid_reads,commission_attempts,commission_acks,
        j&&d04i_actual_mode7?"VERIFIED":"UNVERIFIED");
    return j&&k;
}

/* CH14 D04L/M: bounded heartbeat train from verified inhibited PRE-OP.
 * No automatic recovery from 04, no controlword/configuration/NMT/SYNC/target
 * writes. Only this scope can observe the expected 04 transition. */
static bool wd_fail(const char *why){
    ++stats.other_failures;
    return stop(why);
}
static bool wd_monitor_until(int64_t end,bool withdrawal,int64_t last_tx){
    if(!wd_scope||stopped)return false;
    do{
        Rx f;
        while(xQueueReceive(rxq,&f,0)==pdTRUE){
            if(is_sdo(f.id)){frame_log("CH14_ORPHAN",f.id,f.len,f.data,f.us);return stop("CH14_ORPHAN_SDO");}
            if(f.id==0x706U&&f.len==1U){
                bool restoring=ch_wd_recovery_transition(wd_recovery,withdrawal,d04i_state,f.data[0],wd_sent,f.us,wd_first_tx)&&!wd_first7f;
                if(!restoring&&!ch_wd_state_allowed(d04i_state,f.data[0],withdrawal,f.us,last_tx)){
                    frame_log("CH14_UNEXPECTED_HB",f.id,f.len,f.data,f.us);return stop("CH14_STATE");
                }
                if(f.data[0]!=d04i_state){
                    d04i_state=f.data[0];
                    if(restoring){wd_first7f=f.us;printf("CH14N_OBSERVED_7F,rx_us=%" PRId64 ",since_first_tx_us=%" PRId64 "\n",f.us,f.us-wd_first_tx);}
                    else{wd_first04=f.us;printf("CH14_OBSERVED_04,rx_us=%" PRId64 ",since_last_tx_us=%" PRId64 "\n",f.us,f.us-last_tx);}
                }
            }
            if(!other(&f))return false;
        }
        if(!check_idle())return false;
        if(now()>=end)return true;
        vTaskDelay(1);
    }while(!stopped);
    return false;
}
static bool wd_send(int64_t due,int64_t previous,int64_t *completed){
    if(!wd_scope||stopped||wd_attempts>=30U||
       !wd_monitor_until(due,false,previous)||
       (d04i_state!=0x7fU&&!(wd_recovery&&d04i_state==4U&&!wd_first7f))||
       !last_hb||now()-last_hb>300000LL||
       (wd_recovery&&wd_first_tx&&!wd_first7f&&now()-wd_first_tx>500000LL))
        return stop("CH14_HB_PRECHECK");
    if(!ch_wd_release_ok(now(),due,previous))return stop("CH14_RELEASE_OVERRUN");
    if(wd_gap_pending&&(d04i_state!=0x7fU||!ch_wd_next_slot_allowed(now(),previous,wd_miss_us,last_hb)))return stop("CH14_HB_MISSED_SLOT_GUARD");
    if(wd_phase_compare){
        int64_t phase=now()-last_hb;
        if(phase<40000LL||phase>70000LL){
            printf("CH14_PHASE_OUTSIDE_WINDOW,phase_us=%" PRId64 "\n",phase);
            return stop("CH14_PHASE_COMPARISON_GUARD");
        }
    }
    ChHealth before=baseline,after={0};
    memset(bytes,0,sizeof bytes);bytes[0]=0x05;
    memset(&tx,0,sizeof tx);tx.header.id=0x77f;tx.header.dlc=1;tx.buffer=bytes;tx.buffer_len=1;
    ++wd_attempts;
    int64_t sent=now();
    esp_err_t rc=twai_node_transmit(dev,&tx,0);
    frame_log("CH14_CONTROLLER_HB_TX",0x77f,1,bytes,sent);
    if(wd_tolerate||wd_phase_compare){
        int64_t phase=sent-last_hb;
        if(!wd_phase_min||phase<wd_phase_min)wd_phase_min=phase;
        if(phase>wd_phase_max)wd_phase_max=phase;
        printf("CH14_HB_PHASE,slot=%u,due_us=%" PRId64 ",last_drive_us=%" PRId64 ",phase_us=%" PRId64 ",lateness_us=%" PRId64 ",tec_before=%" PRIu32 "\n",wd_attempts,due,last_hb,phase,sent-due,before.tec);
    }
    if(rc!=ESP_OK)return wd_fail("CH14_HB_SUBMIT_NO_REPLAY");
    Done d={0};bool received=false;
    int64_t limit=sent+20000LL;
    while(now()<limit){
        if(xQueueReceive(doneq,&d,0)==pdTRUE){received=true;break;}
        vTaskDelay(1);
    }
    printf("CH14_HB_CALLBACK,n=%u,received=%u,match=%u,ok=%u,us=%" PRId64 "\n",wd_attempts,(unsigned)received,(unsigned)d.match,(unsigned)d.ok,d.us);
    bool got_health=health(&after);
    bool matched=received&&d.match&&d.us>=sent&&d.us<limit;
    if(got_health&&matched&&!d.ok&&wd_tolerate&&d04i_state==0x7fU&&wd_first7f&&
       !wd_gap_pending&&!wd_misses&&wd_attempts<30U&&before.tec==0U&&
       stats.ack_errors+stats.bit_errors<4U&&!uxQueueMessagesWaiting(doneq)&&uxQueueMessagesWaiting(errq)==1U){
        Err e={0};
        if(xQueueReceive(errq,&e,0)==pdTRUE){
            printf("CH14_HB_ERROR,slot=%u,flags=0x%08" PRIx32 ",us=%" PRId64 "\n",wd_attempts,e.flags,e.us);
            if(e.us>=sent&&e.us<=d.us&&!uxQueueMessagesWaiting(errq)&&
               ch_wd_miss_allowed(true,d04i_state,wd_first7f!=0,wd_misses,wd_attempts,previous,d.us,e.flags)&&
               ch_ack_retry_allowed(before,after,e.flags,d.match,1U,stats.ack_errors+stats.bit_errors+1U,5U)){
                /* Never replay. Only the next absolute slot may be considered. */
                ++stats.other_failures;++wd_misses;wd_gap_pending=true;wd_miss_us=d.us;baseline=after;
                *completed=0;
                printf("CH14_HB_MISSED_SLOT,slot=%u,last_confirmed_us=%" PRId64 ",failed_us=%" PRId64 ",replay=0\n",wd_attempts,previous,d.us);
                return true;
            }
        }
    }
    if(!got_health||!matched||!d.ok||
       !ch_no_new_error(before,after)||uxQueueMessagesWaiting(doneq)||uxQueueMessagesWaiting(errq)){
        print_health("CH14_HB_FAILED",after);
        return wd_fail("CH14_HB_TX_UNCONFIRMED_NO_REPLAY");
    }
    baseline=after;++wd_sent;*completed=d.us;wd_last_confirmed=d.us;if(wd_sent==1U)wd_first_tx=d.us;
    printf("CH14_CONTROLLER_HB_DONE,n=%u,us=%" PRId64 "\n",wd_sent,d.us);
    if(wd_gap_pending){
        if(!ch_wd_gap_after_miss(d.us-previous))return stop("CH14_HB_MISSED_SLOT_INTERVAL");
        printf("CH14_HB_NEXT_SLOT_CONFIRMED,gap_us=%" PRId64 ",replay=0\n",d.us-previous);
        wd_gap_pending=false;
    }else if(previous&&!ch_wd_interval_ok(d.us-previous))return stop("CH14_HB_INTERVAL");
    return true;
}
static bool wd_entry(void){
    return d04i_eq(0x2615,0,2,6)&&d04i_eq(0x6040,0,2,2)&&
        d04i_eq(0x6041,0,2,0x0414)&&d04i_eq(0x260e,0,2,0)&&
        d04i_eq(0x6060,0,1,7)&&d04i_eq(0x1016,0,1,1)&&
        d04i_eq(0x1016,1,4,0x007f03e8)&&d04i_eq(0x1017,0,2,100)&&d04i_eq(0x1403,2,1,1);
}
static bool wd_alarm_read(uint16_t idx,uint8_t width,uint32_t expected){
    ChReply p={0};
    /* Match D04M: one upload per object, 250 ms reply window, no retry. */
    if(!wd_scope||d04i_state!=4U||!ch_upload(idx,0,width,false,&p,0))return false;
    if(p.width!=width||p.abort||p.value!=expected){
        printf("CH14_ALARM_MISMATCH,0x%04X,actual=0x%08" PRIX32 ",expected=0x%08" PRIX32 "\n",(unsigned)idx,p.value,expected);
        return stop("CH14_ALARM_BASELINE");
    }
    return true;
}
bool ch_watchdog(void){
    if(!initial_ready||stopped||wd_scope)return stop("CH14_ENTRY");
    wd_scope=true;d04i_scope=true;d04i_state=0x7fU;d04i_hb_limit=300000LL;
    bool ok=d04i_observe_window(0x7fU)&&wd_entry()&&ch_poll_idle();
    int64_t first=0,last=0,min=0,max=0;
    unsigned hb_before=heartbeat_count;
    if(ok){
        int64_t due=now()+20000LL;
        for(unsigned i=0;i<30U&&ok;++i){
            int64_t done=0;
            ok=wd_send(due,last,&done);
            if(ok){
                if(!i)first=done;
                else{int64_t gap=done-last;if(i==1U||gap<min)min=gap;if(i==1U||gap>max)max=gap;}
                last=done;due+=100000LL;
            }
        }
    }
    unsigned hb_train=heartbeat_count-hb_before;
    printf("CH14_TRAIN,attempts=%u,tx=%u,drive_hb=%u,min_us=%" PRId64 ",mean_us=%" PRId64 ",max_us=%" PRId64 "\n",wd_attempts,wd_sent,hb_train,min,wd_sent>1?(last-first)/(int64_t)(wd_sent-1U):0,max);
    if(ok&&(wd_sent!=30U||hb_train<20U))ok=stop("CH14_TRAIN_INCOMPLETE");
    if(ok){
        printf("CH14_WITHDRAWAL,last_tx_us=%" PRId64 ",consumer_ms=1000\n",last);
        ok=wd_monitor_until(last+3000000LL,true,last);
    }
    bool l=ok&&wd_first04>0&&d04i_state==4U;
    printf("CH14_D04L,watchdog=%s,elapsed_us=%" PRId64 "\n",l?"04_OBSERVED":"UNVERIFIED",wd_first04?wd_first04-last:(int64_t)-1);
    bool m=false;
    if(l){
        unsigned before=stats.valid_reads;
        ok=d04i_observe_window(4U)&&wd_alarm_read(0x260e,2,0x20)&&
            wd_alarm_read(0x6041,2,0x0414)&&wd_alarm_read(0x6040,2,2)&&
            wd_alarm_read(0x6060,1,7)&&d04i_observe_window(4U)&&ch_poll_idle();
        m=ok&&stats.valid_reads-before==4U;
        printf("CH14_D04M,alarm_snapshot=%s,known=%u\n",m?"PASS":"INCOMPLETE",stats.valid_reads-before);
    }else puts("CH14_D04M,alarm_snapshot=NOT_RUN");
    printf("CH14_RESULT,acquisition=%s,known=%u,hb_attempts=%u,hb_tx=%u,state_expected=0x%02X,recovery=NOT_RUN,motion=BLOCKED\n",
        l&&m?"COMPLETE":"INCOMPLETE",stats.valid_reads,wd_attempts,wd_sent,(unsigned)d04i_state);
    return l&&m;
}

/* Read-only D04M pair; no heartbeat producer and no recovery of drive state.
 * Preserve the four-read paired result independently of the extension. */
static bool wd_pair_snapshot(void){
    return d04i_eq(0x260e,0,2,0x20)&&d04i_eq(0x6041,0,2,0x0414)&&
        d04i_eq(0x6040,0,2,2)&&d04i_eq(0x6060,0,1,7);
}
bool ch_watchdog_alarm_pair(void){
    if(!initial_ready||stopped||wd_scope)return stop("CH14M_ENTRY");
    wd_scope=true;wd_readonly_pair=true;d04i_scope=true;d04i_state=4U;d04i_hb_limit=300000LL;
    bool ok=d04i_observe_window(4U)&&wd_pair_snapshot()&&d04i_observe_window(4U)&&ch_poll_idle();
    bool paired=ok&&stats.valid_reads==4U;
    printf("CH14M_PAIR,acquisition=%s,known=%u,first=%u,recovered=%u,ack_errors=%u\n",
        paired?"COMPLETE":"INCOMPLETE",stats.valid_reads,stats.first_attempt_reads,stats.recovered_reads,stats.ack_errors);
    unsigned before=stats.valid_reads,first=stats.first_attempt_reads,recovered=stats.recovered_reads,acks=stats.ack_errors,cycles=0;
    if(paired){
        for(unsigned i=0;i<10U&&ok;++i){
            ok=wd_pair_snapshot()&&ch_poll_idle();
            if(ok){++cycles;printf("CH14M_REPEAT,cycle=%u,COMPLETE\n",cycles);}
        }
        if(ok)ok=d04i_observe_window(4U)&&ch_poll_idle();
    }
    bool ext=paired&&ok&&cycles==10U&&stats.valid_reads-before==40U;
    printf("CH14M_EXTENSION,acquisition=%s,cycles=%u,known=%u,first=%u,recovered=%u,ack_errors=%u\n",
        !paired?"NOT_RUN":ext?"COMPLETE":"INCOMPLETE",cycles,stats.valid_reads-before,
        stats.first_attempt_reads-first,stats.recovered_reads-recovered,stats.ack_errors-acks);
    printf("CH14M_RESULT,paired=%s,extension=%s,controller_hb=0,drive_recovery=NOT_RUN,motion=BLOCKED\n",
        paired?"COMPLETE":"INCOMPLETE",ext?"COMPLETE":paired?"INCOMPLETE":"NOT_RUN");
    return paired&&ext;
}

/* D04N paired strict heartbeat train with bounded upload recovery in alarm
 * state only. No retransmission of heartbeat after a fault, no auto re-arm.
 * Second explicit operator confirmation is required after clean entry. */
static bool wd_n_eq(uint16_t i,uint8_t s,uint8_t w,uint32_t expected,unsigned budget){
    ChReply p={0};
    if(!ch_upload(i,s,w,false,&p,budget))return false;
    if(p.abort||p.width!=w||p.value!=expected){
        printf("CH14N_MISMATCH,0x%04X,%u,actual=0x%08" PRIX32 ",expected=0x%08" PRIX32 "\n",(unsigned)i,(unsigned)s,p.value,expected);
        return stop("CH14N_BASELINE_MISMATCH");
    }
    return true;
}
static bool wd_n_snapshot(uint32_t alarm,unsigned budget){
    return wd_n_eq(0x260e,0,2,alarm,budget)&&wd_n_eq(0x2615,0,2,6,budget)&&
        wd_n_eq(0x6040,0,2,2,budget)&&wd_n_eq(0x6041,0,2,0x0414,budget)&&
        wd_n_eq(0x6060,0,1,7,budget)&&wd_n_eq(0x1016,1,4,0x007f03e8,budget)&&
        wd_n_eq(0x1017,0,2,100,budget)&&wd_n_eq(0x1403,2,1,1,budget);
}
/* Once a transport stop latches, receive only; never reuse the TX buffer or
 * treat this observation as an authorization to restore heartbeats. */
static void wd_n_passive(void){
    int64_t end=now()+3500000LL;
    unsigned pre=0,alarm=0,unexpected=0;
    int64_t first04=0;
    do{
        Rx f;
        while(now()<end&&xQueueReceive(rxq,&f,0)==pdTRUE){
            if(f.id==0x706U&&f.len==1U&&f.data[0]==0x7fU)++pre;
            else if(f.id==0x706U&&f.len==1U&&f.data[0]==4U){++alarm;if(!first04)first04=f.us;}
            else ++unexpected;
            frame_log("CH14N_STOP_RX",f.id,f.len,f.data,f.us);
        }
        if(now()>=end)break;
        vTaskDelay(1);
    }while(true);
    printf("CH14N_STOP_OBS,preop=%u,state04=%u,unexpected=%u,tx=0\n",pre,alarm,unexpected);
    printf("CH14N_STOP_TIMING,last_confirmed_us=%" PRId64 ",first04_us=%" PRId64 ",observed_delta_us=%" PRId64 "\n",
        wd_last_confirmed,first04,first04&&wd_last_confirmed?first04-wd_last_confirmed:(int64_t)-1);
}
/* Anchor only the initial release to a newly received heartbeat. The
 * remaining absolute 100ms schedule and all recovery/stop limits remain
 * identical to y. No per-slot adjustment or catch-up. */
static bool wd_phase_start(int64_t *due){
    int64_t previous=last_hb,end=now()+300000LL;
    while(now()<end){
        if(!ch_poll_idle()||d04i_state!=4U)return false;
        if(last_hb>previous){
            *due=last_hb+50000LL;
            if(*due-now()<20000LL)return stop("CH14_PHASE_ANCHOR_TOO_LATE");
            printf("CH14_PHASE_ANCHOR,drive_us=%" PRId64 ",due_us=%" PRId64 ",target_us=50000\n",last_hb,*due);
            return true;
        }
        vTaskDelay(1);
    }
    return stop("CH14_PHASE_ANCHOR_TIMEOUT");
}
bool ch_watchdog_recovery_pair(bool (*confirm)(void),bool candidate,bool phase_compare){
    if(!initial_ready||stopped||wd_scope||!confirm)return stop("CH14N_ENTRY");
    wd_scope=true;wd_recovery=true;wd_tolerate=candidate;wd_phase_compare=phase_compare;d04i_scope=true;d04i_state=4U;d04i_hb_limit=300000LL;
    bool entry=d04i_observe_window(4U)&&wd_n_snapshot(0x20,5)&&ch_poll_idle();
    printf("CH14N_ENTRY,acquisition=%s,known=%u\n",entry?"COMPLETE":"INCOMPLETE",stats.valid_reads);
    bool armed=false,train=false,recovered=false,withdrawal=false,final=false;
    int64_t last=0,first=0,min=0,max=0;
    unsigned hb_before=heartbeat_count;
    if(entry){
        armed=confirm()&&ch_poll_idle()&&d04i_state==4U&&d04i_observe_window(4U);
        if(!armed&&!stopped)stop("CH14N_RECOVERY_NOT_CONFIRMED");
    }
    if(armed){
        hb_before=heartbeat_count;
        bool ok=true;
        int64_t due=now()+20000LL;
        if(phase_compare)ok=wd_phase_start(&due);
        for(unsigned i=0;i<30U&&ok;++i){
            int64_t done=0;ok=wd_send(due,last,&done);
            if(ok){
                if(done){if(!first)first=done;else{int64_t gap=done-last;if(!min||gap<min)min=gap;if(gap>max)max=gap;}last=done;}
                due+=100000LL;
            }
        }
        train=ok&&wd_attempts==30U&&wd_sent+wd_misses==30U&&!wd_gap_pending&&
            (!wd_misses||candidate)&&heartbeat_count-hb_before>=20U&&wd_first7f&&d04i_state==0x7fU;
        if(!train&&!stopped)stop("CH14N_TRAIN_INCOMPLETE");
    }
    printf("CH14N_TRAIN,acquisition=%s,attempts=%u,tx=%u,drive_hb=%u,min_us=%" PRId64 ",mean_us=%" PRId64 ",max_us=%" PRId64 "\n",
        train?"COMPLETE":armed?"INCOMPLETE":"NOT_RUN",wd_attempts,wd_sent,heartbeat_count-hb_before,min,wd_sent>1U&&last>first?(last-first)/(int64_t)(wd_sent-1U):0,max);
    printf("CH14N_SLOT_POLICY,candidate=%u,missed=%u,confirmed=%u,pending=%u,strict_30=%u\n",(unsigned)candidate,wd_misses,wd_sent,(unsigned)wd_gap_pending,(unsigned)(train&&wd_sent==30U));
    if(phase_compare)printf("CH14_PHASE_SUMMARY,target_us=50000,min_us=%" PRId64 ",max_us=%" PRId64 ",attempts=%u,confirmed=%u,missed=%u\n",wd_phase_min,wd_phase_max,wd_attempts,wd_sent,wd_misses);
    if(train){
        unsigned before=stats.valid_reads;
        wd_snapshot_deadline=last+900000LL;
        /* No retry inside recovered window; eight normal 50ms reply windows
         * spaced at 100ms. Never issue additional heartbeats to finish reads. */
        recovered=wd_n_snapshot(0,0)&&ch_poll_idle()&&now()<wd_snapshot_deadline&&stats.valid_reads-before==8U;
        printf("CH14N_RECOVERY_SNAPSHOT,acquisition=%s,known=%u,elapsed_us=%" PRId64 "\n",
            recovered?"COMPLETE":"INCOMPLETE",stats.valid_reads-before,now()-last);
        wd_snapshot_deadline=0;
        if(!recovered&&!stopped)stop("CH14N_RECOVERY_UNVERIFIED");
    }else puts("CH14N_RECOVERY_SNAPSHOT,acquisition=NOT_RUN");
    if(recovered){
        withdrawal=wd_monitor_until(last+3000000LL,true,last)&&wd_first04&&d04i_state==4U;
        if(!withdrawal&&!stopped)stop("CH14N_WITHDRAWAL_UNVERIFIED");
        printf("CH14N_WITHDRAWAL,observed04=%u,elapsed_us=%" PRId64 ",intervening_sdo=8\n",
            (unsigned)withdrawal,wd_first04?wd_first04-last:(int64_t)-1);
    }
    if(withdrawal){
        unsigned before=stats.valid_reads;
        final=d04i_observe_window(4U)&&wd_n_snapshot(0x20,5)&&d04i_observe_window(4U)&&ch_poll_idle()&&stats.valid_reads-before==8U;
        printf("CH14N_FINAL_SNAPSHOT,acquisition=%s,known=%u\n",final?"COMPLETE":"INCOMPLETE",stats.valid_reads-before);
    }
    if(!final&&wd_attempts)wd_n_passive();
    printf("CH14N_RESULT,acquisition=%s,known=%u,hb_tx=%u,recovered=%u,relatched=%u,final=%u,motion=BLOCKED\n",
        final&&recovered&&train&&entry?"COMPLETE":"INCOMPLETE",stats.valid_reads,wd_sent,(unsigned)recovered,(unsigned)withdrawal,(unsigned)final);
    return final&&recovered&&train&&entry;
}

/* Controlled omission: no CAN error injection, no retry or catch-up.
 * Existing inhibited recovery confirmation, then one deliberately omitted
 * scheduled slot and pure passive withdrawal (no intervening uploads). */
bool ch_watchdog_omission(bool (*confirm)(void)){
    if(!initial_ready||stopped||wd_scope||!confirm)return stop("CH14Z_ENTRY");
    wd_scope=true;wd_recovery=true;wd_tolerate=false;
    d04i_scope=true;d04i_state=4U;d04i_hb_limit=300000LL;
    bool entry=d04i_observe_window(4U)&&wd_n_snapshot(0x20,5)&&ch_poll_idle();
    printf("CH14Z_ENTRY,acquisition=%s,known=%u\n",entry?"COMPLETE":"INCOMPLETE",stats.valid_reads);
    bool armed=false,train=false,withdrawal=false,final=false;
    unsigned omitted=0,slots=0;
    int64_t last=0,first=0,min=0,max=0,skip_gap=0;
    if(entry){
        armed=confirm()&&ch_poll_idle()&&d04i_state==4U&&d04i_observe_window(4U);
        if(!armed&&!stopped)stop("CH14Z_NOT_CONFIRMED");
    }
    unsigned hb_before=heartbeat_count;
    if(armed){
        bool ok=true;
        int64_t due=now()+20000LL;
        for(unsigned slot=1U;slot<=30U&&ok;++slot){
            if(slot==15U){
                ok=wd_monitor_until(due,false,last)&&d04i_state==0x7fU&&
                    wd_first7f&&wd_sent==14U&&last&&last_hb&&
                    now()-last_hb<=150000LL&&ch_wd_release_ok(now(),due,last);
                if(!ok){if(!stopped)stop("CH14Z_OMISSION_PRECHECK");break;}
                wd_miss_us=now();wd_gap_pending=true;++omitted;++slots;
                printf("CH14Z_OMITTED,slot=15,us=%" PRId64 ",last_confirmed_us=%" PRId64 ",tx=0\n",wd_miss_us,last);
            }else{
                int64_t done=0;ok=wd_send(due,last,&done);
                if(ok&&done){
                    ++slots;
                    if(!first)first=done;
                    else{
                        int64_t gap=done-last;
                        if(!min||gap<min)min=gap;
                        if(gap>max)max=gap;
                        if(slot==16U)skip_gap=gap;
                    }
                    last=done;
                }else if(ok){ok=stop("CH14Z_UNEXPECTED_MISS");}
            }
            due+=100000LL;
        }
        train=ok&&slots==30U&&omitted==1U&&wd_attempts==29U&&wd_sent==29U&&
            !wd_gap_pending&&ch_wd_gap_after_miss(skip_gap)&&
            heartbeat_count-hb_before>=20U&&wd_first7f&&d04i_state==0x7fU;
        if(!train&&!stopped)stop("CH14Z_TRAIN_INCOMPLETE");
    }
    printf("CH14Z_TRAIN,acquisition=%s,slots=%u,planned_omissions=%u,attempts=%u,confirmed=%u,drive_hb=%u,min_us=%" PRId64 ",mean_us=%" PRId64 ",max_us=%" PRId64 ",omission_gap_us=%" PRId64 "\n",
        train?"COMPLETE":armed?"INCOMPLETE":"NOT_RUN",slots,omitted,wd_attempts,wd_sent,heartbeat_count-hb_before,min,
        wd_sent>1U&&last>first?(last-first)/(int64_t)(wd_sent-1U):0,max,skip_gap);
    if(train){
        withdrawal=wd_monitor_until(last+3000000LL,true,last)&&wd_first04&&d04i_state==4U;
        if(!withdrawal&&!stopped)stop("CH14Z_WITHDRAWAL_UNVERIFIED");
        printf("CH14Z_WITHDRAWAL,observed04=%u,last_confirmed_us=%" PRId64 ",first04_us=%" PRId64 ",elapsed_us=%" PRId64 ",intervening_sdo=0\n",
            (unsigned)withdrawal,last,wd_first04,wd_first04?wd_first04-last:(int64_t)-1);
    }
    if(withdrawal){
        unsigned before=stats.valid_reads;
        final=d04i_observe_window(4U)&&wd_n_snapshot(0x20,5)&&d04i_observe_window(4U)&&ch_poll_idle()&&stats.valid_reads-before==8U;
        printf("CH14Z_FINAL,acquisition=%s,known=%u\n",final?"COMPLETE":"INCOMPLETE",stats.valid_reads-before);
    }
    if(!final&&wd_attempts)wd_n_passive();
    printf("CH14Z_RESULT,acquisition=%s,known=%u,planned_omissions=%u,confirmed=%u,preop_seen=%u,withdrawal=%u,final=%u,actual_ack_tolerance=NOT_TESTED,alarm_free_snapshot=NOT_RUN,motion=BLOCKED\n",
        entry&&train&&withdrawal&&final?"COMPLETE":"INCOMPLETE",stats.valid_reads,omitted,wd_sent,(unsigned)(wd_first7f!=0),(unsigned)withdrawal,(unsigned)final);
    return entry&&train&&withdrawal&&final;
}

/* Matched withdrawal diagnostic: 10 strictly confirmed periodic heartbeats,
 * then no application TX, except one fixed read-only probe in the probe arm.
 * Independent physical inhibition is required throughout. Never use SDO
 * traffic as a heartbeat substitute, never extend or restart the train. */
bool ch_watchdog_probe_compare(bool (*confirm)(void),bool probe,unsigned slots){
    if(!initial_ready||stopped||wd_scope||!confirm||(slots!=5U&&slots!=10U))return stop("CH14P_ENTRY");
    printf("CH14P_CONFIG,slots=%u,probe=%u,strict=1\n",slots,(unsigned)probe);
    wd_scope=true;wd_recovery=true;wd_tolerate=false;wd_phase_compare=true;
    d04i_scope=true;d04i_state=4U;d04i_hb_limit=300000LL;
    bool entry=d04i_observe_window(4U)&&wd_n_snapshot(0x20,5)&&ch_poll_idle();
    printf("CH14P_ENTRY,probe=%u,acquisition=%s,known=%u\n",(unsigned)probe,entry?"COMPLETE":"INCOMPLETE",stats.valid_reads);
    bool armed=false,train=false,probe_ok=false,withdrawal=false,final=false;
    int64_t last=0,due=0,probe_start=0,probe_end=0;
    if(entry){
        armed=confirm()&&ch_poll_idle()&&d04i_state==4U&&d04i_observe_window(4U);
        if(!armed&&!stopped)stop("CH14P_NOT_CONFIRMED");
    }
    unsigned hb_before=heartbeat_count;
    if(armed){
        bool ok=wd_phase_start(&due);
        for(unsigned i=0;i<slots&&ok;++i){
            int64_t done=0;
            ok=wd_send(due,last,&done);
            if(ok&&done){last=done;due+=100000LL;}
            else if(ok)ok=stop("CH14P_UNEXPECTED_MISS");
        }
        train=ok&&wd_attempts==slots&&wd_sent==slots&&wd_first7f&&
            d04i_state==0x7fU&&heartbeat_count-hb_before>=(slots==5U?3U:6U);
        if(!train&&!stopped)stop("CH14P_TRAIN_INCOMPLETE");
    }
    printf("CH14P_TRAIN,acquisition=%s,attempts=%u,confirmed=%u,last_confirmed_us=%" PRId64 ",phase_min_us=%" PRId64 ",phase_max_us=%" PRId64 "\n",
        train?"COMPLETE":armed?"INCOMPLETE":"NOT_RUN",wd_attempts,wd_sent,last,wd_phase_min,wd_phase_max);
    if(train&&probe){
        /* Exactly one upload scheduled 400ms after final confirmed HB;
         * no retry, no further probe, no additional heartbeat. */
        bool ready=wd_monitor_until(last+400000LL,false,last)&&d04i_state==0x7fU;
        if(ready&&now()<=last+420000LL){
            probe_start=now();
            wd_snapshot_deadline=last+550000LL;
            probe_ok=wd_n_eq(0x260e,0,2,0,0)&&ch_poll_idle();
            probe_end=now();wd_snapshot_deadline=0;
        }else if(!stopped)stop("CH14P_PROBE_SCHEDULE");
        printf("CH14P_PROBE,acquisition=%s,start_us=%" PRId64 ",end_us=%" PRId64 ",since_last_hb_us=%" PRId64 ",retry=0\n",
            probe_ok?"COMPLETE":"INCOMPLETE",probe_start,probe_end,probe_start?probe_start-last:(int64_t)-1);
    }
    if(train&&(!probe||probe_ok)){
        withdrawal=wd_monitor_until(last+3000000LL,true,last)&&wd_first04&&d04i_state==4U;
        if(!withdrawal&&!stopped)stop("CH14P_WITHDRAWAL_UNVERIFIED");
        printf("CH14P_WITHDRAWAL,observed04=%u,last_confirmed_us=%" PRId64 ",first04_us=%" PRId64 ",elapsed_us=%" PRId64 ",probe=%u\n",
            (unsigned)withdrawal,last,wd_first04,wd_first04?wd_first04-last:(int64_t)-1,(unsigned)probe);
    }
    if(withdrawal){
        unsigned before=stats.valid_reads;
        final=d04i_observe_window(4U)&&wd_n_snapshot(0x20,5)&&d04i_observe_window(4U)&&
            ch_poll_idle()&&stats.valid_reads-before==8U;
        printf("CH14P_FINAL,acquisition=%s,known=%u\n",final?"COMPLETE":"INCOMPLETE",stats.valid_reads-before);
    }
    if(!final&&wd_attempts)wd_n_passive();
    bool complete=entry&&train&&(!probe||probe_ok)&&withdrawal&&final;
    printf("CH14P_RESULT,acquisition=%s,probe=%u,known=%u,hb_tx=%u,withdrawal=%u,final=%u,motion=BLOCKED\n",
        complete?"COMPLETE":"INCOMPLETE",(unsigned)probe,stats.valid_reads,wd_sent,(unsigned)withdrawal,(unsigned)final);
    return complete;
}
