#ifndef CH_WATCHDOG_POLICY_H
#define CH_WATCHDOG_POLICY_H
#include <stdbool.h>
#include <stdint.h>
/* Only one expected transition, during intentional withdrawal. */
static inline bool ch_wd_state_allowed(uint8_t expected,uint8_t actual,bool withdrawal,int64_t rx_us,int64_t last_tx){
    return actual==expected||(withdrawal&&expected==0x7fU&&actual==0x04U&&last_tx>0&&rx_us>=last_tx);
}
static inline bool ch_wd_release_ok(int64_t now_us,int64_t due,int64_t last_tx){
    return now_us>=due&&now_us-due<=20000LL&&(!last_tx||now_us-last_tx>=75000LL);
}
static inline bool ch_wd_interval_ok(int64_t gap){return gap>=80000LL&&gap<=120000LL;}
static inline bool ch_wd_alarm_allowed(bool scope,uint8_t state,uint32_t value){
    return value==0U||(scope&&state==0x04U&&value==0x20U);
}
static inline bool ch_wd_recovery_transition(bool scope,bool withdrawal,uint8_t state,uint8_t actual,unsigned confirmed,int64_t rx,int64_t first_tx){
    return scope&&!withdrawal&&state==4U&&actual==0x7fU&&confirmed>0U&&first_tx>0&&rx>=first_tx;
}
static inline bool ch_wd_snapshot_room(int64_t current,int64_t deadline){
    return deadline>current&&deadline-current>=80000LL;
}
/* Experimental inhibited single missed slot, never a heartbeat replay.
 * Caller separately verifies timestamp-correlated sole event and callback. */
static inline bool ch_wd_miss_allowed(bool candidate,uint8_t state,bool preop_seen,
    unsigned misses,unsigned slot,int64_t last,int64_t failed,uint32_t flags){
    return candidate&&state==0x7fU&&preop_seen&&misses==0U&&slot>1U&&slot<30U&&
        last>0&&failed>=last&&failed-last<=120000LL&&flags==0x10U;
}
static inline bool ch_wd_next_slot_allowed(int64_t now_us,int64_t last,
    int64_t failure,int64_t fresh_hb){
    return last>0&&failure>last&&fresh_hb>failure&&fresh_hb<=now_us&&
        now_us-last>=175000LL&&now_us-last<=215000LL&&now_us-fresh_hb<=150000LL;
}
static inline bool ch_wd_gap_after_miss(int64_t gap){return gap>=180000LL&&gap<=220000LL;}
#endif
