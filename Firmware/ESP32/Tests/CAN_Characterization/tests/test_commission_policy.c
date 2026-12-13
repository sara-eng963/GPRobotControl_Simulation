#include <assert.h>
#include <stdio.h>
#include "../main/ch_commission_policy.h"
int main(void){
    assert(ch_commission_allowed(0,0x6060,0,1,7));
    assert(ch_commission_allowed(1,0x1017,0,2,100));
    assert(ch_commission_allowed(2,0x1403,2,1,1));
    assert(!ch_commission_allowed(0,0x6040,0,2,15));
    assert(!ch_commission_allowed(0,0x607a,0,4,0));
    assert(!ch_commission_allowed(1,0x6060,0,1,7));
    assert(!ch_commission_allowed(1,0x1016,1,4,0x007f07d0));
    assert(!ch_commission_allowed(2,0x1403,2,1,255));
    assert(!ch_commission_allowed(3,0x1403,2,1,1));
    uint8_t a[8]={0x60,0x60,0x60,0,0,0,0,0};
    assert(ch_commission_ack(0x586,8,a,0x6060,0));
    assert(!ch_commission_ack(0x582,8,a,0x6060,0));
    assert(!ch_commission_ack(0x586,7,a,0x6060,0));
    assert(!ch_commission_ack(0x586,8,a,0x1017,0));
    a[0]=0x80;assert(!ch_commission_ack(0x586,8,a,0x6060,0));
    assert(ch_commission_cadence(34,99000,101000,100000));
    assert(!ch_commission_cadence(3,990000,1010000,100000));
    assert(!ch_commission_cadence(34,99000,130000,100000));
    assert(!ch_commission_cadence(34,99000,101000,300001));
    assert(ch_commission_probe_retry(true,true,0x6061,0,1,0x10));
    assert(!ch_commission_probe_retry(true,false,0x6061,0,1,0x10));
    assert(!ch_commission_probe_retry(false,true,0x6061,0,1,0x10));
    assert(!ch_commission_probe_retry(true,true,0x6061,0,2,0x10));
    assert(!ch_commission_probe_retry(true,true,0x6061,0,1,0x02));
    assert(!ch_commission_probe_retry(true,true,0x2620,0,1,0x10));
    assert(!ch_commission_probe_retry(true,true,0x6061,1,1,0x10));
    puts("CH13 commissioning policy: 25 assertions specified");
}
