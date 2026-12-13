#!/usr/bin/env python3
"""D06 offline actual-source profile and signed target arithmetic regression."""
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
#include <math.h>
#include <limits.h>
#define MAX_STEPS 4U
#define ALARM_BIT 0x0008U
#define TEST_NODE 2U
static bool canopen_node_id_valid(uint8_t n){return n>=1&&n<=127;}
"""+section("typedef struct {","/* Replace all placeholders")+r"""
static Profile p;
static int32_t command_target[3],feedback_target[3],tolerance_raw;
"""+section("static bool valid_steps(","static bool heartbeat_frame(")+section("static bool position_ok(","static bool sample(")+section("static bool round_raw(","static bool await_heartbeat(")+r"""
static void fixture(void){
    /* Synthetic offline values only; never publish as a physical profile. */
    memset(&p,0,sizeof p);
    p.approved=true;p.node=2;p.mode=1;p.neutral_index=0x607a;
    p.initial_mask=8;p.reference_raw=10000;p.neutral_raw=20000;
    p.lower_raw=9000;p.upper_raw=11000;p.max_displacement_raw=1000;
    p.command_lower_raw=19000;p.command_upper_raw=21000;
    p.raw_only=true;p.command_step_raw=400;p.feedback_step_raw=200;
    p.raw_tolerance=20;p.hold_ms=500;p.move_ms=500;
    p.heartbeat_ms=100;p.heartbeat_timeout_ms=300;
    p.enable_n=p.stop_n=p.disable_n=p.trigger_n=1;
    p.enable[0]=(Step){.word=15,.status_mask=8,.settle_ms=100};
    p.stop[0]=p.disable[0]=(Step){.word=2,.status_mask=8,.settle_ms=100};
    p.trigger[0]=(Step){.word=31,.status_mask=8,.settle_ms=100};
}
int main(int argc,char **argv){
    assert(argc==2);unsigned n=(unsigned)atoi(argv[1]);fixture();
    bool valid=true,targets=true;
    switch(n){
        case 0: break;
        case 1: p.command_step_raw=-400;break;
        case 2: p.feedback_step_raw=-200;break;
        case 3: p.approved=false;valid=false;break;
        case 4: p.node=3;valid=false;break;
        case 5: p.trigger[0].word|=0x40;valid=false;break;
        case 6: p.enable[0].word|=0x80;valid=false;break;
        case 7: p.heartbeat_timeout_ms=100;valid=false;break;
        case 8: p.raw_tolerance=100;valid=false;break;
        case 9: p.command_upper_raw=20399;targets=false;break;
        case 10:p.lower_raw=9801;targets=false;break;
        case 11:p.max_displacement_raw=199;targets=false;break;
        case 12:p.neutral_raw=INT32_MAX-10;p.command_upper_raw=INT32_MAX;targets=false;break;
        case 13:p.reference_raw=INT32_MAX-10;p.upper_raw=INT32_MAX;p.lower_raw=INT32_MAX-1000;targets=false;break;
        case 14:p.raw_only=false;p.command_gain=400;p.feedback_gain=-200;p.move_deg=1;p.tolerance_deg=.1;break;
        case 15:p.raw_only=false;p.command_gain=NAN;p.feedback_gain=200;p.move_deg=1;p.tolerance_deg=.1;valid=false;break;
        case 16:p.raw_only=false;p.command_gain=.01;p.feedback_gain=200;p.move_deg=1;p.tolerance_deg=.1;targets=false;break;
        case 17:p.raw_only=false;p.command_gain=400;p.feedback_gain=200;p.move_deg=1;p.tolerance_deg=.0001;targets=false;break;
        default:abort();
    }
    assert(valid_profile()==valid);
    if(valid){
        assert(calculate_targets()==targets);
        if(targets){
            assert(command_target[0]==20000&&feedback_target[0]==10000);
            int32_t dc=n==1?-400:400,df=(n==2||n==14)?-200:200;
            assert(command_target[1]==20000+dc&&command_target[2]==20000-dc);
            assert(feedback_target[1]==10000+df&&feedback_target[2]==10000-df);
            assert(tolerance_raw==20);
        }
    }
    printf("PASS D06 case=%u profile_valid=%u targets_valid=%u\n",n,valid,valid&&targets);
    return 0;
}
"""
cc=os.environ.get("CC") or shutil.which("cc")
if not cc: raise SystemExit("Host C compiler required")
with tempfile.TemporaryDirectory(prefix="d06_host_") as d:
    c=Path(d)/"position.c"; exe=Path(d)/"position"
    c.write_text(code)
    subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",str(c),"-lm","-o",str(exe)],check=True)
    for i in range(18): subprocess.run([str(exe),str(i)],check=True)
print("D06_PROFILE_HOST_END,PASS,cases=18,physical_can_tx=0")
