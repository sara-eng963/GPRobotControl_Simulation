#include <assert.h>
#include <stdio.h>
#include "../main/ch_d04i_policy.h"
static ChD04iObservation clean(void){
    ChD04iObservation o={0};
    for(int i=0;i<35;++i)ch_d04i_observe_frame(&o,0x706,1,0x7f,100000LL+100000LL*i);
    return o;
}
int main(void){
    ChD04iObservation o=clean();
    assert(ch_d04i_can_continue(true,true,o,0,3500000));
    assert(!ch_d04i_can_continue(false,true,o,0,3500000));
    assert(!ch_d04i_can_continue(true,false,o,0,3500000));
    assert(!ch_d04i_preop_clean((ChD04iObservation){0},0,3500000));
    assert(!ch_d04i_preop_clean(o,0,3900000));
    assert(!ch_d04i_preop_clean(o,-300000,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x706,1,5,3500000);assert(!ch_d04i_preop_clean(o,0,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x706,1,4,3500000);assert(!ch_d04i_preop_clean(o,0,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x706,1,0,3500000);assert(!ch_d04i_preop_clean(o,0,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x706,2,0x7f,3500000);assert(!ch_d04i_preop_clean(o,0,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x386,8,0,3500000);assert(!ch_d04i_preop_clean(o,0,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x586,8,0,3500000);assert(!ch_d04i_preop_clean(o,0,3500000));
    o=clean();ch_d04i_observe_frame(&o,0x706,1,0x7f,3800001);assert(o.gap&&!ch_d04i_preop_clean(o,0,3900000));
    o=(ChD04iObservation){.max_gap_us=1500000};
    for(int i=0;i<3;++i)ch_d04i_observe_frame(&o,0x706,1,0x7f,500000LL+1000000LL*i);
    assert(ch_d04i_can_continue(true,true,o,0,3500000));
    assert(!ch_d04i_can_continue(false,true,o,0,3500000));
    o.max_gap_us=0;assert(!ch_d04i_preop_clean(o,0,3500000));
    o.max_gap_us=1500000;ch_d04i_observe_frame(&o,0x706,1,0x7f,4100000);
    assert(o.gap&&!ch_d04i_preop_clean(o,0,4500000));
    puts("CH12 observer policy: 17 assertions passed");
}
