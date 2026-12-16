#include "twai_tx_policy.h"
#include <assert.h>
#include <stdio.h>
int main(void)
{
    unsigned n=0;
    for(int owner=0;owner<3;++owner)
      for(unsigned bits=0;bits<32;++bits) {
        bool cb=bits&1,queue=bits&2,idle=bits&4,off=bits&8,loss=bits&16;
        bool expected=owner!=TWAI_TX_OWNED && cb && queue && !loss && (idle||off);
        assert(twai_recovery_allowed((TwaiTxOwnership)owner,cb,queue,idle,off,loss)==expected);
        ++n;
      }
    printf("TWAI_TX_POLICY PASS %u\n",n);
    return 0;
}
