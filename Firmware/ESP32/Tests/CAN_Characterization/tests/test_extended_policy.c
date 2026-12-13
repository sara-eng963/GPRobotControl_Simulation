#include <assert.h>
#include <stdio.h>
#include "../main/retry_policy.h"
int main(void){
 ChHealth a={.tx_free=1}, b={.tx_free=1,.tec=8,.bus_errors=1,.events=1};
 assert(ch_bit_retry_allowed(a,b,2,true,1,1,1,5));
 assert(!ch_bit_retry_allowed(a,b,3,true,1,1,1,5));
 assert(!ch_bit_retry_allowed(a,b,16,true,1,1,1,5));
 assert(!ch_bit_retry_allowed(a,b,2,false,1,1,1,5));
 assert(!ch_bit_retry_allowed(a,b,2,true,2,1,1,5));
 assert(!ch_bit_retry_allowed(a,b,2,true,1,2,2,5));
 assert(!ch_bit_retry_allowed(a,b,2,true,1,1,5,5));
 ChHealth c=b;c.rec=1;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.rx_drops=1;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.events=2;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.tec=7;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.state=1;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.tx_free=0;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.tx_drops=1;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 c=b;c.error_drops=1;assert(!ch_bit_retry_allowed(a,c,2,true,1,1,1,5));
 a.tec=8;b.tec=16;assert(!ch_bit_retry_allowed(a,b,2,true,1,1,1,5));
 puts("16 extended policy assertions PASS");
 return 0;
}
