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
#endif
