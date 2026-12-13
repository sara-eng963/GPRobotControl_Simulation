#!/usr/bin/env python3
"""Offline D06 move/trigger/supervision regression using actual source."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

src=(Path(__file__).resolve().parents[1]/"main"/"D06.c").read_text()
def section(a,b):
    i=src.index(a)
    return src[i:src.index(b,i)]
code=r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#define MAX_STEPS 4U
#define ALARM_BIT 8U
#define SAMPLE_PERIOD_US 40000LL
"""+section("typedef struct {","/* Replace all placeholders")+r"""
static Profile p;
static int32_t command_target[3]={20000,20400,19600},feedback_target[3]={10000,10200,9800};
static struct { int32_t target,expected,start,actual;int64_t peak_error;unsigned settled;bool ok; } moves[8];
static unsigned move_n,scenario,writes,reads,triggers,samples;
static int32_t tolerance_raw=20,move_start,move_expected,actual=10000;
static int64_t clock_us=1000;
static bool movement_active,hold_neutral=false,trace_overflow,fault_latched,communication_ok=true,triggered;
static int64_t esp_timer_get_time(void){return clock_us;}
static void vTaskDelay(unsigned n){clock_us+=(int64_t)n*1000;}
static bool heartbeat_fresh(void){return scenario!=1&&!(scenario==12&&triggered);}
static bool sample(uint16_t *st,int32_t *pos){
    ++samples;
    *st=0x0037;*pos=actual;
    if(scenario==2)*st|=8;
    if(scenario==3)*pos=10050;
    if(triggered){
        if(scenario==8)return false;
        if(scenario==9)*pos=12000;
        if(scenario==10)*pos=move_start-50;
        if(scenario==11)*st|=8;
        if(scenario==13)*pos=move_start;
        if(scenario==14)*st=0x0033;
        if(scenario==15)trace_overflow=true;
    }
    return true;
}
static bool write_target(int32_t v){
    ++writes;assert(movement_active&&v==command_target[scenario==16?2: (move_n==1||move_n==3?0:move_n==2?2:1)]);
    triggered=false;
    if(scenario==4){communication_ok=false;return false;}return true;
}
static bool read_object(uint16_t idx,uint8_t width,uint32_t *out){
    ++reads;assert(idx==0x607a&&width==4&&writes==reads&&triggers+1==reads);
    *out=(uint32_t)moves[move_n].target+(scenario==6?1U:0U);
    if(scenario==5){communication_ok=false;return false;}return true;
}
static bool write_control(uint16_t word){
    ++triggers;assert(word==0x001f&&writes==reads&&reads==triggers&&movement_active);
    if(scenario==7){communication_ok=false;return false;}
    triggered=true;
    if(scenario!=13)actual=move_expected;
    return true;
}
"""+section("static bool position_ok(","static bool sample(")+section("static bool supervise(","/* Read-only stationary")+r"""
int main(int argc,char **argv){
    assert(argc==2);scenario=(unsigned)atoi(argv[1]);
    p.reference_raw=10000;p.lower_raw=9000;p.upper_raw=11000;p.max_displacement_raw=1000;
    p.enable_n=p.trigger_n=1;p.move_ms=200;
    p.enable[0]=(Step){.word=15,.status_mask=0x003f,.status_expected=0x0037,.settle_ms=40};
    p.trigger[0]=(Step){.word=31,.status_mask=0x003f,.status_expected=0x0037,.settle_ms=40};
    bool ok=move(scenario==16?2:1);
    assert(ok==(scenario==0||scenario==16));
    if(scenario==0){
        assert(move(0));assert(move(2));assert(move(0));
        assert(writes==4&&reads==4&&triggers==4&&move_n==4&&actual==10000);
        for(unsigned i=0;i<move_n;++i)assert(moves[i].ok&&moves[i].settled>=3);
    }else if(scenario==16){
        assert(writes==1&&reads==1&&triggers==1&&actual==9800&&moves[0].settled>=3);
    }else if(scenario<=3){
        assert(writes==0&&reads==0&&triggers==0&&move_n==0);
    }else{
        assert(fault_latched&&!movement_active&&move_n==1&&!moves[0].ok);
        assert(writes==1&&reads==(scenario==4?0U:1U)&&triggers==(scenario<=6?0U:1U));
        unsigned old=writes;assert(!move(0)&&writes==old);
    }
    printf("PASS D06_MOVE case=%u moves=%u writes=%u reads=%u triggers=%u fault=%u samples=%u\n",
        scenario,move_n,writes,reads,triggers,fault_latched,samples);
    return 0;
}
"""
cc=os.environ.get("CC") or shutil.which("cc")
if not cc: raise SystemExit("Host C compiler required")
with tempfile.TemporaryDirectory(prefix="d06_move_") as d:
    c=Path(d)/"move.c";exe=Path(d)/"move"
    c.write_text(code)
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",str(c),"-o",str(exe)],check=True)
    for i in range(17): subprocess.run([str(exe),str(i)],check=True)
print("D06_MOVE_HOST_END,PASS,cases=17,physical_can_tx=0")
