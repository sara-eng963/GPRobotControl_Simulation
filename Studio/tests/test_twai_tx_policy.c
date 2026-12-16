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
    for(unsigned mask=0;mask<16;++mask) {
        assert(twai_epoch_history_clean(10+(!!(mask&1)),20+(!!(mask&2)),
            30+(!!(mask&4)),10,20,30,!!(mask&8))==(mask==0));
        ++n;
    }
    uint8_t request[8]={0x40,0x60,0x60,0};
    uint8_t reply[8]={0x4f,0x60,0x60,0,1};
    assert(twai_sdo_discard_matches(0x605,8,request,0x585,8,reply));++n;
    assert(!twai_sdo_discard_matches(0x605,8,request,0x586,8,reply));++n;
    reply[3]=1;assert(!twai_sdo_discard_matches(0x605,8,request,0x585,8,reply));++n;
    reply[3]=0;reply[0]=0x80;assert(!twai_sdo_discard_matches(0x605,8,request,0x585,8,reply));++n;
    request[0]=0x2b;reply[0]=0x60;assert(twai_sdo_discard_matches(0x605,8,request,0x585,8,reply));++n;
    reply[0]=0x4f;assert(!twai_sdo_discard_matches(0x605,8,request,0x585,8,reply));++n;
    assert(!twai_sdo_request(0x67f,8,0x40));++n;
    for(unsigned stale=0;stale<4;++stale)for(unsigned matched=0;matched<4;++matched) {
        assert(twai_sdo_disposal_qualified(stale,matched)==(stale==matched && stale<=1));++n;
    }
    assert(twai_ack_recovery_eligible(false,false,true,1,1,true,8,0));++n;
    assert(twai_ack_recovery_eligible(true,true,true,1,1,true,7,0));++n;
    assert(twai_ack_recovery_eligible(true,true,true,2,2,true,15,0));++n;
    assert(!twai_ack_recovery_eligible(true,true,false,1,1,true,7,0));++n;
    assert(!twai_ack_recovery_eligible(true,true,true,1,2,true,7,0));++n;
    assert(!twai_ack_recovery_eligible(true,false,true,1,1,true,7,0));++n;
    assert(!twai_ack_recovery_eligible(false,false,true,2,2,true,16,0));++n;
    assert(!twai_ack_recovery_eligible(true,true,true,1,1,false,7,0));++n;
    assert(!twai_ack_recovery_eligible(true,true,true,1,1,true,7,1));++n;
    uint8_t disable[8]={0x2b,0x40,0x60,0,0,0,0,0};
    assert(twai_native_isolated_frame(0x605,8,disable));++n;
    disable[4]=15;assert(!twai_native_isolated_frame(0x605,8,disable));++n;
    disable[4]=0;disable[1]=0x7a;assert(!twai_native_isolated_frame(0x605,8,disable));++n;
    uint8_t nmt[2]={0x80,5};
    assert(twai_native_isolated_frame(0,2,nmt));++n;
    nmt[0]=1;assert(!twai_native_isolated_frame(0,2,nmt));++n;
    assert(!twai_native_isolated_frame(0x505,8,request));++n;
    assert(!twai_native_isolated_frame(0x80,0,request));++n;
    uint8_t hb[1]={5};
    for(unsigned mask=0;mask<128;++mask) {
        bool native=(mask&1)==0,confirmed=(mask&2)==0,callback=(mask&4)==0,
             pure=(mask&8)==0,active=(mask&16)==0,no_sdo=(mask&32)==0,
             on_time=(mask&64)==0;
        assert(twai_confirmed_heartbeat_recovery(native,0x77f,1,hb,confirmed,callback,
            pure,1,1,active,7,0,no_sdo,on_time)==(mask==0));++n;
    }
    assert(twai_confirmed_heartbeat_recovery(true,0x77f,1,hb,true,true,true,2,2,true,15,0,true,true));++n;
    assert(!twai_confirmed_heartbeat_recovery(true,0x605,1,hb,true,true,true,1,1,true,7,0,true,true));++n;
    assert(!twai_confirmed_heartbeat_recovery(true,0x77f,1,hb,true,true,true,2,1,true,15,0,true,true));++n;
    assert(!twai_confirmed_heartbeat_recovery(true,0x77f,1,hb,true,true,true,1,1,true,7,1,true,true));++n;
    printf("TWAI_TX_POLICY PASS %u\n",n);
    return 0;
}
