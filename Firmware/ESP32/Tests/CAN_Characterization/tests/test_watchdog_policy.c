#include <assert.h>
#include <stdio.h>
#include "../main/ch_watchdog_policy.h"
int main(void){
    assert(ch_wd_state_allowed(0x7f,0x7f,false,100,0));
    assert(!ch_wd_state_allowed(0x7f,4,false,200,100));
    assert(ch_wd_state_allowed(0x7f,4,true,200,100));
    assert(!ch_wd_state_allowed(0x7f,4,true,99,100));
    assert(!ch_wd_state_allowed(0x7f,5,true,200,100));
    assert(!ch_wd_state_allowed(4,0x7f,true,200,100));
    assert(!ch_wd_state_allowed(4,0,true,200,100));
    assert(ch_wd_release_ok(100000,100000,0));
    assert(ch_wd_release_ok(200000,200000,100000));
    assert(!ch_wd_release_ok(199999,200000,100000));
    assert(!ch_wd_release_ok(220001,200000,100000));
    assert(!ch_wd_release_ok(200000,200000,130000));
    assert(ch_wd_interval_ok(100000));
    assert(!ch_wd_interval_ok(79999));
    assert(!ch_wd_interval_ok(120001));
    assert(ch_wd_alarm_allowed(false,5,0));
    assert(!ch_wd_alarm_allowed(false,4,0x20));
    assert(!ch_wd_alarm_allowed(true,0x7f,0x20));
    assert(ch_wd_alarm_allowed(true,4,0x20));
    assert(!ch_wd_alarm_allowed(true,4,0x21));
    assert(ch_wd_recovery_transition(true,false,4,0x7f,1,101,100));
    assert(!ch_wd_recovery_transition(false,false,4,0x7f,1,101,100));
    assert(!ch_wd_recovery_transition(true,true,4,0x7f,1,101,100));
    assert(!ch_wd_recovery_transition(true,false,4,0x7f,0,101,100));
    assert(!ch_wd_recovery_transition(true,false,4,0x7f,1,99,100));
    assert(!ch_wd_recovery_transition(true,false,0x7f,4,1,101,100));
    assert(ch_wd_snapshot_room(100000,180000));
    assert(!ch_wd_snapshot_room(100001,180000));
    assert(!ch_wd_snapshot_room(180001,180000));
    puts("CH14 watchdog policy: 29 assertions specified");
}
