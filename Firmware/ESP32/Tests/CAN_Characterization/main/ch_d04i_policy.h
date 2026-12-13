#ifndef CH_D04I_POLICY_H
#define CH_D04I_POLICY_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    unsigned hb05,hb7f,hb04,hb00,hb_other,pdo,unexpected;
    int64_t first7f,last7f,max_gap_us;
    bool gap;
} ChD04iObservation;
static inline void ch_d04i_observe_frame(ChD04iObservation *o,uint32_t id,uint8_t len,uint8_t data0,int64_t us) {
    if(id==0x706U) {
        if(len!=1U){++o->unexpected;return;}
        switch(data0){
        case 0x05:++o->hb05;break;
        case 0x7f:
            if(!o->hb7f)o->first7f=us;
            else if(us<=o->last7f||us-o->last7f>(o->max_gap_us?o->max_gap_us:300000LL))o->gap=true;
            ++o->hb7f;o->last7f=us;break;
        case 0x04:++o->hb04;break;
        case 0x00:++o->hb00;break;
        default:++o->hb_other;break;
        }
    }else if(id==0x186U||id==0x286U||id==0x386U||id==0x486U)++o->pdo;
    else ++o->unexpected;
}
static inline bool ch_d04i_preop_clean(ChD04iObservation o,int64_t start,int64_t end) {
    int64_t limit=o.max_gap_us?o.max_gap_us:300000LL;
    return o.hb7f>=3U&&!o.hb05&&!o.hb04&&!o.hb00&&!o.hb_other&&!o.pdo&&!o.unexpected&&!o.gap&&
        o.first7f>=start&&o.first7f-start<=limit&&o.last7f<=end&&end-o.last7f<=limit;
}
static inline bool ch_d04i_can_continue(bool tx_confirmed,bool health_clean,ChD04iObservation o,int64_t start,int64_t end){
    return tx_confirmed&&health_clean&&ch_d04i_preop_clean(o,start,end);
}
#endif
