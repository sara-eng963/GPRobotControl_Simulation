"""Deterministic host regression of actual D08 WL feedback dispatch and live loop.
The D08 functions are extracted verbatim from the checked-out source and compiled
with explicit mocks. No physical CAN or motor I/O. Not a test of the real ISR,
normal stop sequence, actuator mechanics, or production firmware.
"""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
SOURCE = (ROOT / "main" / "D08.c").read_text(encoding="utf-8")

def section(start, stop):
    i = SOURCE.index(start)
    return SOURCE[i:SOURCE.index(stop, i + len(start))]

SDO_MOCK = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#define NODE 2U
#define U_PREOP 2U
#define CANOPEN_SDO_RESPONSE_READ 1
#define CANOPEN_SDO_RESPONSE_WRITE_OK 2
typedef struct {uint16_t id;uint8_t dlc,data[8];} CanFrame;
typedef struct {int64_t us;CanFrame frame;} D2dRx;
typedef struct {uint16_t index;uint8_t subindex,data_size,type;uint32_t value;} CanopenSdoResponse;
typedef struct {unsigned dummy;} D2dTxDiagnostic;
typedef struct {unsigned tec,rec,errors,drops;} D2dBusInfo;
static D2dBusInfo u_bus;
static bool g_silent,g_fault,a_position_readonly,r_disable_authorized,r_disable_attempted;
static bool w_mode=true,w_live=true,w_live_changes=true,k_arb,k_stress,u_neutral_valid;
static unsigned u_phase=U_PREOP,u_config,k_reads,g_state;
static uint32_t u_neutral,recovered;
static uint16_t failed_index,k_sdo_index;
static int64_t clock_us=10000,w_end=210000,u_hb_due,z_read_deadline,k_sdo_start,k_sdo_reply,k_max_sdo_us;
static D2dTxDiagnostic k_tx;
static const char *reason="NONE";
static unsigned single,retry,scenario;
static bool pending,transport_ok=true;
static int64_t tx_deadline,tx_done;
static CanFrame last;
static bool fail(const char *s){reason=s;return false;}
static bool reject(const CanFrame *f,const char *s){(void)f;return fail(s);}
static int64_t now(void){return clock_us;}
static bool u_drain(void){return true;}
static bool u_fresh(void){return true;}
static bool d2d_info(D2dBusInfo *out){*out=u_bus;return true;}
static bool d2d_transport_ok(void){return transport_ok;}
static uint32_t d2d_arbitration_recovered(void){return recovered;}
static bool u_wait(int64_t t){clock_us=t;return true;}
static bool u_service(int64_t t){(void)t;u_hb_due=0;return true;}
static bool build(unsigned n,uint16_t idx,uint8_t sub,uint8_t op,CanFrame *f){
    f->id=0x600+n;f->dlc=8;f->data[0]=op;f->data[1]=idx;f->data[2]=idx>>8;f->data[3]=sub;return true;
}
static bool canopen_sdo_build_read(unsigned n,uint16_t idx,uint8_t sub,CanFrame *f){return build(n,idx,sub,0x40,f);}
static bool canopen_sdo_build_write_u8(unsigned n,uint16_t idx,uint8_t sub,uint8_t v,CanFrame *f){(void)v;return build(n,idx,sub,0x2f,f);}
static bool canopen_sdo_build_write_u16(unsigned n,uint16_t idx,uint8_t sub,uint16_t v,CanFrame *f){(void)v;return build(n,idx,sub,0x2b,f);}
static bool canopen_sdo_build_write_u32(unsigned n,uint16_t idx,uint8_t sub,uint32_t v,CanFrame *f){(void)v;return build(n,idx,sub,0x23,f);}
static bool send_mock(const CanFrame *f,int64_t deadline,int64_t *done){
    last=*f;tx_deadline=deadline;clock_us+=100;*done=tx_done=clock_us;
    if(scenario==5){transport_ok=false;return false;}
    pending=scenario!=7;return true;
}
static bool d2d_send(const CanFrame *f,int64_t d,int64_t *done){++single;return send_mock(f,d,done);}
static bool d2d_send_read_retry(const CanFrame *f,int64_t d,int64_t *done){
    ++retry;assert(f->data[0]==0x40);
    if(scenario==1){++recovered;++u_bus.errors;}
    return send_mock(f,d,done);
}
static D2dTxDiagnostic d2d_last_tx(void){return (D2dTxDiagnostic){0};}
static bool d2d_pop(D2dRx *r){
    if(!pending)return false;
    pending=false;clock_us+=100;r->us=clock_us;r->frame.id=0x582;
    if(scenario==8)r->us=tx_done-1;
    if(scenario==9)r->us=tx_deadline;
    return true;
}
static bool d2d_wait(int64_t t){clock_us=t;return false;}
static unsigned canopen_sdo_tx_id(unsigned n){return 0x580+n;}
static bool canopen_sdo_parse_response(unsigned n,const CanFrame *f,CanopenSdoResponse *p){
    (void)n;(void)f;p->index=(uint16_t)(last.data[1]|(last.data[2]<<8));
    p->subindex=last.data[3];p->data_size=scenario==10?4:2;
    p->type=last.data[0]==0x40?CANOPEN_SDO_RESPONSE_READ:CANOPEN_SDO_RESPONSE_WRITE_OK;
    if(scenario==6)++p->index;
    p->value=0x0437;return true;
}
static bool u_observe(const D2dRx *r){(void)r;return false;}
"""
SDO_MAIN = r"""
int main(int argc,char **argv){
    assert(argc==2);scenario=(unsigned)atoi(argv[1]);
    if(scenario==2){recovered=1;u_bus.errors=1;}
    if(scenario==3)w_live=false;
    if(scenario==4)w_live_changes=false;
    if(scenario==11)w_end=now()+8000;
    if(scenario==12){u_bus.errors=1;}
    if(scenario==13){k_arb=true;k_stress=true;w_live=false;w_live_changes=false;}
    if(scenario==14){w_live=false;}
    if(scenario==15){recovered=1;u_bus.errors=2;}
    uint32_t value=0;
    bool write=scenario==14;
    bool ok=u_sdo(write?0x6081:0x6041,0,write?4:2,&value,write);
    bool expected_ok=scenario<=4||scenario==13||scenario==14;
    unsigned expected_retry=(scenario==0||scenario==1||(scenario>=5&&scenario<=10)||scenario==13);
    unsigned expected_single=(scenario>=2&&scenario<=4)||scenario==14;
    assert(ok==expected_ok);assert(retry==expected_retry);assert(single==expected_single);
    if(retry)assert(tx_deadline==18000);
    if(scenario==1)assert(recovered==1&&u_bus.errors==1&&u_clean());
    if(!ok)assert(strcmp(reason,"NONE"));
    printf("PASS SDO case=%u single=%u retry=%u reason=%s\n",scenario,single,retry,reason);
    return 0;
}
"""
LOOP_MOCK = r"""
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#define WL_RUN_LIMIT_MS 60000U
static unsigned w_stage,w_samples,w_live_steps,w_live_settled,w_live_mask,w_live_changes_ok;
static int64_t clock_us=10000,w_end,w_cont_start,w_cont_stop_seen,w_cmd_time[8];
static int32_t w_live_request,w_target;
static bool w_manual_reached,w_manual_early_stop,w_timeout_stop,stop,w_auto,w_auto_complete;
static struct {int32_t rpm;int64_t command_us,settled_us;unsigned samples;int32_t min,max;int64_t sum;} w_live_trace[16];
static struct {int32_t speed;} w_log[512];
static unsigned scenario,commands;
static int32_t command_log[16];
static const char *reason="NONE";
static bool fail(const char *s){reason=s;return false;}
static int64_t now(void){return clock_us;}
static bool w_stop(void){return stop;}
static bool w_command(uint16_t cw,int32_t target){
    assert(cw==0x000f&&target>0&&!stop);
    assert(commands<16);command_log[commands++]=target;
    w_target=target;w_cmd_time[2]=now();return true;
}
static bool u_wait(int64_t t){clock_us=t;return true;}
static bool w_sample(bool *zero,bool *reached){
    assert(now()<w_end);clock_us+=500;
    *zero=false;*reached=scenario!=3&&scenario!=8;
    w_log[w_samples++%512].speed=w_target*10;
    if((scenario==2||scenario==9)&&w_samples==5)return fail("MOCK_FEEDBACK_FAULT");
    if(scenario==7&&w_samples==15){stop=true;w_live_request=100;}
    if(scenario==10&&now()-w_cmd_time[2]>=1000000&&w_samples%2==0)*reached=false;
    if(scenario==11&&commands==1&&now()-w_cmd_time[2]>=3000000&&now()-w_cmd_time[2]<3041000)*reached=false;
    if(scenario==4&&w_samples>=20)*reached=false;
    if(scenario==5&&w_samples==15){w_live_request=100;stop=true;}
    if(scenario==0&&now()-w_cmd_time[2]>=700000){
        if(commands==1)w_live_request=250;
        else if(commands==2)w_live_request=100;
        else if(commands==3)w_live_request=500;
        else stop=true;
    }
    return true;
}
"""
LOOP_MAIN = r"""
int main(int argc,char **argv){
    assert(argc==2);scenario=(unsigned)atoi(argv[1]);
    w_auto=scenario>=6;
    bool ok=w_live_segment();
    assert(ok==(scenario==0||scenario==1||scenario==5||scenario==6||scenario==7||scenario==10||scenario==11));
    if(scenario==0){assert(commands==4&&command_log[0]==500&&command_log[1]==250&&command_log[2]==100&&command_log[3]==500);
        assert(w_live_settled==4&&w_live_mask==7&&w_live_changes_ok==3&&w_manual_early_stop&&!w_timeout_stop);}
    if(scenario==1){assert(commands==1&&w_timeout_stop&&!w_manual_early_stop);
        assert(w_cont_stop_seen-w_cont_start>=60000000&&w_cont_stop_seen-w_cont_start<60100000);}
    if(scenario==2){assert(commands==1&&!strcmp(reason,"MOCK_FEEDBACK_FAULT"));}
    if(scenario==3){assert(commands==1&&!strcmp(reason,"WL_ACQUIRE"));}
    if(scenario==4){assert(commands==1&&!strcmp(reason,"WL_TRACKING"));}
    if(scenario==5){assert(commands==1&&w_manual_early_stop&&!w_timeout_stop);}
    if(scenario==6||scenario==11){
        assert(w_auto_complete&&commands==4&&w_live_settled==4&&w_live_changes_ok==3&&w_live_mask==7&&!w_timeout_stop&&!w_manual_early_stop);
        assert(command_log[0]==500&&command_log[1]==250&&command_log[2]==100&&command_log[3]==500);
        for(unsigned i=0;i<4;++i){
            int64_t end=i<3?w_live_trace[i+1].command_us:w_cont_stop_seen;
            assert(end-w_live_trace[i].settled_us>=5000000);
        }
        if(scenario==11)assert(w_live_trace[1].command_us-w_live_trace[0].command_us>=8500000);
    }
    if(scenario==7)assert(commands==1&&!w_auto_complete&&w_manual_early_stop&&!w_timeout_stop);
    if(scenario==8)assert(commands==1&&!w_auto_complete&&!strcmp(reason,"WL_ACQUIRE"));
    if(scenario==9)assert(commands==1&&!w_auto_complete&&!strcmp(reason,"MOCK_FEEDBACK_FAULT"));
    if(scenario==10)assert(commands==1&&!w_auto_complete&&w_timeout_stop);
    printf("PASS WL case=%u commands=%u mask=%u timeout=%u auto_complete=%u reason=%s\n",scenario,commands,w_live_mask,w_timeout_stop,w_auto_complete,reason);
    return 0;
}
"""
def run():
    cc=os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("clang")
    if not cc: raise SystemExit("Host C compiler required")
    # Compile the actual functions from D08.c, not copies of their logic.
    sdo=SDO_MOCK+section("static bool u_clean(void){","static uint32_t u_le32")+section("static bool u_sdo(","static bool u_read(")+SDO_MAIN
    loop=LOOP_MOCK+section("static bool w_live_segment(void){","static bool w_run(void){")+LOOP_MAIN
    # Match the actual configured limit rather than silently testing a different one.
    assert "#define WL_RUN_LIMIT_MS 60000U" in SOURCE
    with tempfile.TemporaryDirectory(prefix="wl_host_") as d:
        p=Path(d)
        for name,code,n in [("sdo",sdo,16),("loop",loop,12)]:
            src=p/(name+".c");exe=p/(name+(".exe" if os.name=="nt" else ""))
            src.write_text(code,encoding="utf-8")
            subprocess.run([cc,"-std=c11","-Wall","-Wextra","-Werror",str(src),"-o",str(exe)],check=True)
            for i in range(n):
                subprocess.run([str(exe),str(i)],check=True)
    print("D08_WL_HOST_END,PASS,cases=28,physical_can_tx=0")

if __name__=="__main__":
    run()
