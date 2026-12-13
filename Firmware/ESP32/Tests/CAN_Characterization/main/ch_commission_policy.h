#ifndef CH_COMMISSION_POLICY_H
#define CH_COMMISSION_POLICY_H
#include <stdbool.h>
#include <stdint.h>
static inline bool ch_commission_allowed(unsigned phase,uint16_t idx,uint8_t sub,uint8_t width,uint32_t value){
    return (phase==0U&&idx==0x6060U&&sub==0U&&width==1U&&value==7U)||
           (phase==1U&&idx==0x1017U&&sub==0U&&width==2U&&value==100U)||
           (phase==2U&&idx==0x1403U&&sub==2U&&width==1U&&value==1U);
}
static inline bool ch_commission_ack(uint32_t id,uint8_t len,const uint8_t *d,uint16_t idx,uint8_t sub){
    return id==0x586U&&len==8U&&d&&d[0]==0x60U&&d[1]==(uint8_t)idx&&
        d[2]==(uint8_t)(idx>>8)&&d[3]==sub&&!d[4]&&!d[5]&&!d[6]&&!d[7];
}
static inline bool ch_commission_cadence(unsigned gaps,int64_t min_us,int64_t max_us,int64_t age_us){
    return gaps>=30U&&min_us>=80000LL&&max_us<=120000LL&&max_us>=min_us&&age_us>=0&&age_us<=300000LL;
}
/* Only the mode display upload, before any successful TX, may recover
 * once from a pure, matched ACK error. No write or timeout replay. */
static inline bool ch_commission_probe_retry(bool scope,bool continuation,uint16_t idx,uint8_t sub,unsigned attempt,uint32_t flags){
    return scope&&continuation&&idx==0x6061U&&sub==0U&&attempt==1U&&flags==0x10U;
}
#endif
