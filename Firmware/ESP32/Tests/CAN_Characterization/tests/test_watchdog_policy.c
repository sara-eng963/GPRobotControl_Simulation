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
    assert(ch_wd_miss_allowed(true,0x7f,true,0,13,100000,200000,0x10));
    assert(!ch_wd_miss_allowed(false,0x7f,true,0,13,100000,200000,0x10));
    assert(!ch_wd_miss_allowed(true,4,true,0,13,100000,200000,0x10));
    assert(!ch_wd_miss_allowed(true,0x7f,false,0,13,100000,200000,0x10));
    assert(!ch_wd_miss_allowed(true,0x7f,true,1,13,100000,200000,0x10));
    assert(!ch_wd_miss_allowed(true,0x7f,true,0,30,100000,200000,0x10));
    assert(!ch_wd_miss_allowed(true,0x7f,true,0,13,100000,220001,0x10));
    assert(!ch_wd_miss_allowed(true,0x7f,true,0,13,100000,200000,0x02));
    assert(ch_wd_next_slot_allowed(300000,100000,200000,250000));
    assert(!ch_wd_next_slot_allowed(300000,100000,200000,200000));
    assert(!ch_wd_next_slot_allowed(316000,100000,200000,250000));
    assert(!ch_wd_next_slot_allowed(274000,100000,200000,250000));
    assert(!ch_wd_next_slot_allowed(300000,100000,200000,300001));
    assert(ch_wd_gap_after_miss(200000));
    assert(!ch_wd_gap_after_miss(179999));
    assert(!ch_wd_gap_after_miss(220001));
    puts("CH14 watchdog policy: 45 assertions specified");
}
