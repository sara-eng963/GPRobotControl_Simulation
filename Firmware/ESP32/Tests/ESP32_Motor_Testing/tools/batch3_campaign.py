"""Host integration for the existing J2 DREG3R read-only campaign.

No motion, heartbeat restoration, mode writes, automatic recovery or inferred
PASS. Every inventory case is reported; only evidence-backed cases can pass.
"""
import csv
import datetime
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
import time
import uuid

READ_IDS=("DREG3R-entry","DREG3R-paired","DREG3R-stress")
HOST_CASES={
    "HOST-test_d06_profile.py":"D06_PROFILE_HOST_END",
    "HOST-test_d06_move.py":"D06_MOVE_HOST_END",
    "HOST-test_timed_arbitration.py":"D08_ARB_HOST_END",
    "HOST-test_wl_integration.py":"D08_WL_HOST_END",
}

def assess_readonly(lines):
    """Strict terminal evidence, not just a firmware return or PASS substring."""
    def one(prefix):
        rows=[l for l in lines if l.startswith(prefix)]
        return rows[0] if len(rows)==1 else ""
    out={cid:("NOT RUN","No accepted terminal evidence") for cid in READ_IDS}
    entry=one("REG3_RESULT,ENTRY,")
    pair=one("REG3_RESULT,PAIRED,")
    stress=one("REG3_RESULT,STRESS,")
    end=one("REG3_END,")
    if re.fullmatch(r"REG3_RESULT,ENTRY,PASS,mode=1,rpdo4_type=\d+,sync_control=\d+,cache=[0-9A-Fa-f]{8}",entry):
        out[READ_IDS[0]]=("PASS","Read-only entry and snapshot verified")
    elif entry.startswith("REG3_RESULT,ENTRY,BLOCKED,"):
        out[READ_IDS[0]]=("BLOCKED",entry)
    else:
        out[READ_IDS[0]]=("FAIL","Missing or invalid entry evidence")
    clean=all([l for l in lines if l.startswith(k)]==[k+v] for k,v in (
        ("State: ","0"),("TEC: ","0"),("REC: ","0"),("Bus errors: ","0"),
        ("RX drops: ","0"),("TX blocked: ","NO")))
    diag=re.fullmatch(r"TWAI_DIAG,attempts=(\d+),successes=(\d+),failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=\d+",one("TWAI_DIAG,"))
    pair_match=re.fullmatch(r"REG3_RESULT,PAIRED,PASS,cycles=5000,reads=10000,max_release_to_pair_us=(\d+),reason=NONE",pair)
    stress_match=re.fullmatch(r"REG3_RESULT,STRESS,PASS,reads=4000,max_request_to_rx_us=(\d+),reason=NONE",stress)
    terminal=re.fullmatch(r"REG3_END,COMPLETE_READ_ONLY,hb=(\d+),cache=([0-9A-Fa-f]{8}),actual=[0-9A-Fa-f]{8}",end)
    config=one("TWAI_DIAG_CONFIG,")=="TWAI_DIAG_CONFIG,sample_requested_permill=0,tx_fence=0,retry=0"
    fault=any(l.startswith(("rst:","Guru Meditation","assert failed:","abort()")) for l in lines)
    complete=bool(clean and diag and int(diag[1])==int(diag[2])>=14000 and terminal and
                  int(terminal[1])>=3 and entry.endswith("cache="+terminal[2]) and config and not fault)
    if out[READ_IDS[0]][0]=="PASS":
        out[READ_IDS[1]]=("PASS","5000 paired cycles within 2ms") if complete and pair_match and 0<int(pair_match[1])<2000 else ("FAIL","Pair or clean terminal evidence missing")
        if stress and stress!="REG3_RESULT,STRESS,NOT_RUN":
            out[READ_IDS[2]]=("PASS","4000 mixed reads within 2ms") if out[READ_IDS[1]][0]=="PASS" and stress_match and 0<int(stress_match[1])<=2000 else ("FAIL","Stress or clean terminal evidence missing")
    if fault or (entry.startswith("REG3_RESULT,ENTRY,PASS") and not complete):
        out[READ_IDS[0]]=("FAIL","Campaign integrity or terminal transport evidence failed")
    return out

def run_batch3(args,root,cases):
    if (args.joint,args.node)!=(2,2):
        print("Reviewed hardware profile is J2/node2 only; no hardware accessed.")
        return 2
    revision=subprocess.check_output(["git","rev-parse","HEAD"],cwd=root,text=True).strip()
    if subprocess.check_output(["git","status","--porcelain","--untracked-files=no"],cwd=root,text=True).strip():
        print("Tracked changes detected; no campaign executed.")
        return 2
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=root/"regression-results"/("campaign_J2_batch3_"+stamp+"_"+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True,exist_ok=False)
    rows={c["id"]:("BLOCKED","Not integrated: "+c["reason"]) for c in cases}
    for cid in READ_IDS+tuple(HOST_CASES):
        rows[cid]=("NOT RUN","Not reached")
    def save():
        with (folder/"results.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.writer(f)
            writer.writerow(["joint","node","revision","batch","test_id","status","reason","log"])
            for c in cases:
                cid=c["id"]
                status,why=rows[cid]
                log="DREG3R.log" if cid in READ_IDS else cid+".log" if cid in HOST_CASES else ""
                writer.writerow([2,2,revision,3,cid,status,why,log])
    def finish():
        save()
        print("Campaign evidence:",folder)
        for cid,(status,why) in rows.items():
            print(f"{cid:28} {status:12} {why}")
        full=all(status=="PASS" for status,_ in rows.values())
        print("Full Batch 3:", "PASS" if full else "NOT QUALIFIED")
        return 0 if full else 1
    (folder/"metadata.json").write_text(json.dumps({"joint":2,"node":2,"batch":3,"revision":revision,"port":args.port,"scope":"J2 reviewed mode1 alarm read-only and offline cases"},indent=2),encoding="utf-8")
    save()
    if subprocess.run([sys.executable,str(root/"tools"/"run_regression.py"),"--check"],cwd=root).returncode:
        print("Offline runner checks failed; no hardware access.")
        return finish()
    cc=os.environ.get("CC") or next((p for n in ("cc","gcc","clang") if (p:=shutil.which(n))),None)
    for cid,marker in HOST_CASES.items():
        if not cc:
            rows[cid]=("BLOCKED","Native host C compiler unavailable")
            continue
        env=dict(os.environ,CC=cc)
        try:
            proc=subprocess.run([sys.executable,str(root/"tools"/cid.removeprefix("HOST-"))],cwd=root,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding="utf-8",errors="replace",timeout=180)
            (folder/(cid+".log")).write_text(proc.stdout,encoding="utf-8")
            matched=[l for l in proc.stdout.splitlines() if re.fullmatch(re.escape(marker)+r",PASS,cases=[1-9]\d*,physical_can_tx=0",l)]
            rows[cid]=("PASS","Offline host regression only") if proc.returncode==0 and len(matched)==1 else ("FAIL","Host test failed or missing terminal evidence")
        except (OSError,subprocess.TimeoutExpired) as exc:
            rows[cid]=("FAIL",str(exc))
        save()
    if any(rows[cid][0]=="FAIL" for cid in HOST_CASES):
        print("Host test failure; no hardware access.")
        return finish()
    print("DREG3R requires independently verified stopped, continuously torque-inhibited J2, known mode1 watchdog-alarm baseline, rated measured supply, secure unloaded fixture and sole CAN controller. No state restoration is performed.")
    if input("Confirm actual physical stop, unchanged reviewed alarm entry, independent inhibition and cutoff. Type INHIBITED3: ").strip()!="INHIBITED3":
        return finish()
    idf=os.environ.get("IDF_PATH")
    if not idf:
        print("IDF_PATH missing; no hardware access.")
        return finish()
    build=(args.build_dir or Path(tempfile.gettempdir())/"gp-dreg3").resolve()
    if build==root or build in root.parents or (os.name=="nt" and len(str(build))>90):
        print("Invalid build directory; use a short external directory.")
        return finish()
    from run_regression import Bench
    try:
        import serial
    except ImportError:
        print("PySerial unavailable; no hardware access.")
        return finish()
    cmd=[sys.executable,str(Path(idf)/"tools"/"idf.py"),"-B",str(build),"-DTEST=DREG3R","-DTEST_JOINT=2","-DTEST_NODE=2","-DTWAI_DIAG_SAMPLE_PERMILL=0","-DTWAI_DIAG_TX_FENCE=OFF","-DD2D_TX_IDLE_FENCE=OFF","-p",args.port,"build","flash"]
    lines=[]
    bench=None
    try:
        subprocess.run(cmd,cwd=root,check=True)
        with (folder/"DREG3R.log").open("w",encoding="utf-8",buffering=1) as log:
            bench=Bench(args.port,log,2,2)
            print("Waiting for DREG3R authorization banner. If startup text was missed, reset only the ESP32 while keeping motor torque independently inhibited.")
            end=time.monotonic()+60
            while True:
                line=bench.line(end)
                if "Enter R to authorize." in line:
                    break
                if line.startswith(("Guru Meditation","assert failed:","abort()","REG3_RESULT,")):
                    raise RuntimeError("Unexpected firmware state before authorization")
            bench.send("R")
            deadline=time.monotonic()+180
            while True:
                line=bench.line(deadline)
                lines.append(line)
                if line.startswith(("rst:","Guru Meditation","assert failed:","abort()")):
                    raise RuntimeError("Unexpected controller reset/fault")
                if line.startswith("REG3_END,"):
                    break
        rows.update(assess_readonly(lines))
    except (OSError,RuntimeError,TimeoutError,subprocess.CalledProcessError,KeyboardInterrupt) as exc:
        rows[READ_IDS[0]]=("FAIL",str(exc) or "Operator interrupted")
        print("Campaign stopped; no retry or automatic continuation.")
    finally:
        if bench is not None: bench.close()
    return finish()
