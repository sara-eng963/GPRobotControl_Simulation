#include <assert.h>
#include <stdio.h>
#include "../main/retry_policy.h"
int main(void) {
    ChHealth a={.tx_free=1}, b={.tx_free=1,.tec=8,.bus_errors=1,.events=1};
    assert(ch_healthy(a));
    assert(ch_no_new_error(a,a));
    assert(!ch_no_new_error(a,b));
    assert(ch_ack_retry_allowed(a,b,0x10,true,1,1,5));
    assert(!ch_ack_retry_allowed(a,b,0x02,true,1,1,5));
    assert(!ch_ack_retry_allowed(a,b,0x11,true,1,1,5));
    assert(!ch_ack_retry_allowed(a,b,0x10,false,1,1,5));
    assert(!ch_ack_retry_allowed(a,b,0x10,true,3,1,5));
    assert(!ch_ack_retry_allowed(a,b,0x10,true,1,5,5));
    ChHealth c=b; c.rx_drops=1;
    assert(!ch_ack_retry_allowed(a,c,0x10,true,1,1,5));
    c=b; c.rec=1; assert(!ch_healthy(c));
    c=b; c.tec=32; assert(!ch_healthy(c));
    c=b; c.events=2; assert(!ch_healthy(c));
    c=b; c.tx_free=0; assert(!ch_healthy(c));
    c=b; c.state=1; assert(!ch_healthy(c));
    c=b; c.tec=7; assert(!ch_ack_retry_allowed(a,c,0x10,true,1,1,5));
    puts("16 policy assertions PASS");
    return 0;
}
