#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ch_transport.h"
#include "esp_timer.h"
bool ch_d03(char selection);
bool ch_d04(unsigned hb_ms,unsigned fb_ms,unsigned duration);
static bool line(char *b,unsigned cap){
    unsigned n=0;bool overflow=false;
    for(;;){int c=getchar();if(c==EOF){clearerr(stdin);vTaskDelay(1);continue;}
        if(c=='\r'||c=='\n'){if(!n&&!overflow)continue;b[n]=0;return !overflow;}
        if(n+1<cap)b[n++]=(char)c;else overflow=true;}
}
static bool number(const char *prompt,unsigned min,unsigned max,unsigned *out){
    char b[24],*end;puts(prompt);if(!line(b,sizeof b)||b[0]<'0'||b[0]>'9')return false;
    unsigned long v=strtoul(b,&end,10);if(*end||v<min||v>max)return false;*out=(unsigned)v;return true;
}
static bool initial_confirm(void){
    puts("Compare initial position/status with current vendor reference; enter c to continue, other key stops.");
    for(;;){if(!ch_poll_idle())return false;int c=getchar();if(c=='c')return true;
        if(c==EOF)clearerr(stdin);else if(c!='\n'&&c!='\r')return false;vTaskDelay(1);}
}
static bool confirm_wd_recovery(void){
    puts("CH14N entry verified. Only if independent physical torque inhibition and stop remain verified, explicitly authorize bounded heartbeat restoration: enter c. Any other key cancels.");
    int64_t deadline=esp_timer_get_time()+30000000LL;
    while(esp_timer_get_time()<deadline){
        if(!ch_poll_idle())return false;
        int ch=getchar();if(ch=='c')return true;
        if(ch==EOF)clearerr(stdin);else if(ch!='\r'&&ch!='\n')return false;
        vTaskDelay(1);
    }
    return false;
}
static bool d02(unsigned count){
    for(unsigned i=0;i<count;++i){uint32_t v;
        if(!ch_read(i%2?0x6041:0x6064,&v,5))return false;
        printf("CH_D02_READ,%u,index=0x%04X,value=0x%08" PRIX32 "\n",i+1,i%2?0x6041:0x6064,v);
        if(count==222&&i==1&&!initial_confirm())return false;
        if(count==222&&(i==1||i==21||i==221))printf("CH_D02_PHASE,%u,COMPLETE\n",i+1);
    }return true;
}
void app_main(void){
    char b[64],test,ref[64],original[16];unsigned hb=0,fb=0,duration=0;
    setvbuf(stdin,NULL,_IONBF,0);
    puts("CAN CHARACTERIZATION | J6 node6 | single-shot | one selection per boot");
    puts("1 CH01-A (20 reads)  2 CH01-B (D02 222 reads)");
    puts("3 CH03-COLD (D03 cold)  4 CH02-S (D03 s)");
    puts("5 CH04-R (D03 r)  6 CH04-A (D03 a)");
    puts("7 CH06-V (D03 v)  8 CH06-EXTRA (D03 extra)");
    puts("9 CH05 (D04)  0 Exit");
    puts("b CH07 (20 reads, bit candidate)  t CH08 (timeout isolation)");
    puts("d CH09 (222 reads, bit candidate)  s/v CH10 (snapshot/feedback, bit candidate)");
    puts("p CH11-P (D03 read-only preflight, ACK-only)");
    puts("i CH12 (D04I full, one PRE-OP attempt)  j CH12-P (already PRE-OP, read-only)");
    puts("k CH12 cold (1000ms/type255)  l CH12 cold PRE-OP continuation");
    puts("m CH13 (D04J+K PRE-OP mode and commissioning; three volatile writes)");
    puts("n CH13 continuation (verified mode7 PRE-OP; two volatile writes)");
    puts("o CH14 (D04L/M inhibited watchdog withdrawal and alarm readback; no recovery)");
    puts("q CH14M (D04M paired read-only plus 40-read repeatability; no drive recovery)");
    puts("w CH14M-B (same alarm-state reads, ACK + one guarded bit-error retry)");
    puts("x CH14N (D04N paired inhibited recovery, strict heartbeat train, 24 reads)");
    puts("y CH14N-B (inhibited diagnostic: one guarded missed periodic slot; no replay)");
    puts("z CH14Z (inhibited deliberate omission, passive watchdog timing; no CAN fault injection)");
    puts("f CH14N-F (same y candidate; 50ms initial phase-offset comparison)");
    puts("g CH14P-0 (10 strict heartbeats; passive withdrawal control)");
    puts("h CH14P-1 (same control plus one read-only alarm probe at 400ms)");
    puts("e CH14P-S0 (5 strict heartbeats; matched passive control)");
    puts("u CH14P-S1 (5 strict heartbeats; one read-only alarm probe at 400ms)");
    puts("Select experiment:");
    if(!line(b,sizeof b)||strlen(b)!=1||!strchr("123456789btdsvpijklmnoqwxyzfgheu",b[0]))return;
    test=b[0];
    puts("Enter original test evidence label (e.g. J6-D02-20261213-A; no spaces):");
    if(!line(ref,sizeof ref)||!ref[0]||strpbrk(ref," ,\t"))return;
    puts("Original result: PASS / FAIL / BLOCKED / INCOMPLETE (must have run original first):");
    if(!line(original,sizeof original)||(strcmp(original,"PASS")&&strcmp(original,"FAIL")&&strcmp(original,"BLOCKED")&&strcmp(original,"INCOMPLETE")))return;
    if(test=='9'){
        if(!number("Same approved heartbeat timeout as original D04 (ms):",1,600000,&hb)||
           !number("Same approved feedback timeout as original D04 (ms):",1,600000,&fb)||
           !number("Same observation duration as original D04 (s):",1,3600,&duration))return;
    }
    if(test=='i'||test=='j'||test=='k'||test=='l')puts("CH12: independently verify rated terminal supply, secure unloaded fixture, brake, torque inhibition, independent stop and exclusion zone. i/k permit one PRE-OP attempt; j/l are read-only and require reviewed PRE-OP evidence. No automatic replay.");
    if(test=='m'||test=='n'){
        puts("CH13 requires verified PRE-OP, rated terminal supply, secure unloaded fixture, brake, independent physical torque inhibition and independent stop, exclusion zone and sole controller. No motion commands or automatic write replay. Do not confirm without independent physical safeguards.");
        puts(test=='m'?"Confirm three fixed volatile writes: mode7, producer100ms, RPDO4 type1.":"Continuation: verified mode7, producer1000ms/type255 required. Confirm two fixed volatile writes: producer100ms, RPDO4 type1. No mode write.");
    }
    if(test=='o')puts("CH14: verified PRE-OP, mode7, producer100ms, consumer127/1000ms, type1. Requires rated supply, secured unloaded fixture, brake, independent physical torque inhibition, independent stop/cutoff, exclusion and sole controller. Confirm one bounded 30-frame controller heartbeat train followed by withdrawal and read-only alarm observation. Heartbeat may affect drive state; an alarm may latch. No automatic recovery or motion commands. Do not confirm unless physical safeguards are verified.");
    if(test=='q'||test=='w')puts("CH14M requires existing stable 04/0020, independently verified physical torque inhibition, approved supply, secured unloaded fixture, brake, independent stop and sole controller. Read-only four-register comparison and bounded 40-read extension. No controller heartbeat, alarm clear, writes, NMT or motion.");
    if(test=='x'||test=='y'||test=='z'||test=='f')puts("CH14N starts with read-only verification of stable 04/0020, node6 mode7 producer100 consumer127/1000 type1. Independent physical torque inhibition, secured unloaded fixture, brake, rated supply, independent stop and sole controller required. Later c explicitly authorizes a bounded heartbeat train which may clear the alarm. No motion, writes, NMT, SYNC, automatic restart or heartbeat replay.");
    if(test=='y'||test=='f')puts("Experimental single missed slot tolerance only in verified PRE-OP, no replay, no continuation after state04, second error or stale heartbeat. Independent physical inhibition required throughout. Not a production supervisor.");
    if(test=='z')puts("CH14Z: deliberately omit scheduled slot 15, only if PRE-OP is confirmed. No replay, no induced CAN error. Stop on any actual heartbeat TX fault, stale or unexpected drive state. After final heartbeat, receive only for 3s before final alarm reads. Independent physical inhibition required throughout.");
    if(test=='f')puts("CH14N-F: same bounded y experiment, one initial 50ms phase anchor from a fresh motor heartbeat. Guard actual phase 40-70ms, no change to error budget, watchdog or absolute 100ms cadence.");
    if(test=='g'||test=='h')puts("CH14P: fresh stable04/0020 and verified independent physical inhibition, secured unloaded fixture, approved supply, independent stop and sole controller. Separate c authorizes 10 strict heartbeat slots. g then silence; h one alarm read at 400ms then silence. No heartbeat replay, retries in probe, automatic restart or motion. Stop on any fault. Do not use SDO as heartbeat substitute.");
    if(test=='e'||test=='u')puts("CH14P-S: fresh stable04/0020 and verified independent physical inhibition, secured unloaded fixture, approved supply, independent stop and sole controller. Separate c authorizes only five strict heartbeat slots. e then silence; u one alarm read at 400ms then silence. No replay, probe retry, automatic restart or motion. Stop on any fault; never substitute SDO for heartbeat.");
    puts("Confirm isolated J6, verified supply/termination, independent physical torque inhibition and stop, vendor adapter disconnected. Enter r to run:");
    if(!line(b,sizeof b)||strcmp(b,"r"))return;
    printf("CH_PAIR,selection=%c,original=%s,original_result=%s,node=6\n",test,ref,original);
    if(test=='b'||test=='d'||test=='s'||test=='v'||test=='w') ch_enable_bit_candidate();
    if(!ch_init(6)){ch_summary();return;}
    bool ok;
    if(test=='i'||test=='j'||test=='k'||test=='l')ok=ch_d04i(test);
    else if(test=='m'||test=='n')ok=ch_commission(test);
    else if(test=='o')ok=ch_watchdog();
    else if(test=='q'||test=='w')ok=ch_watchdog_alarm_pair();
    else if(test=='x'||test=='y'||test=='f')ok=ch_watchdog_recovery_pair(confirm_wd_recovery,test!='x',test=='f');
    else if(test=='z')ok=ch_watchdog_omission(confirm_wd_recovery);
    else if(test=='g'||test=='h'||test=='e'||test=='u')ok=ch_watchdog_probe_compare(confirm_wd_recovery,test=='h'||test=='u',(test=='e'||test=='u')?5U:10U);
    else if((ok=ch_wait_ms(1500))){
        if(test=='1'||test=='2'||test=='b'||test=='d')ok=d02((test=='1'||test=='b')?20:222);
        else if(test=='t')ok=ch_d03('t');
        else if(test=='s'||test=='v')ok=ch_d03(test=='s'?'4':'7');
        else if(test=='9')ok=ch_d04(hb,fb,duration);
        else ok=ch_d03(test);
    }
    if(ok&&test!='9')ok=ch_poll_idle();
    ChStats s=ch_stats();ch_summary();
    printf("CH_RESULT,selection=%c,acquisition=%s,strict_transport=%s,motion=BLOCKED\n",test,ok?"COMPLETE":"INCOMPLETE",
        s.ack_errors||s.bit_errors||s.other_failures?"FAIL":ok?"NO_TX_ERRORS_OBSERVED":"NOT_QUALIFIED");
    puts("No further application TX. Review result; reset only after review. No motion authorization.");
}
