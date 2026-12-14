"""Host integration for selected-node read-only and offline Batch 3.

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
OFFLINE_CASES={
    "D05-offline-x":("D05_CODEC_END","pass=43,fail=0"),
    "D05-offline-y":("D05_NODE_CODEC_END","pass=45,fail=0"),
    "D05-offline-w":("D05_SDO_CODEC_END","pass=22,fail=0"),
    "D08-offline-s":("D08_S_END","PASS,passed=9,total=9"),
    "D08-offline-h":("D08_H_END","PASS,passed=5,total=5"),
    "D08-offline-q":("D08_Q_END","PASS,passed=3,total=3"),
    "D08-offline-j":("D08_J_END","PASS,passed=2,total=2"),
    "D08-offline-r":("D08_R_END","PASS,pass=15,fail=0"),
}

def assess_offline(lines):
    complete=lines.count("REG3O_END,COMPLETE_OFFLINE,physical_can_tx=0")==1 and lines.count("REG3O_BEGIN")==1
    fault=any(l.startswith(("rst:","Guru Meditation","assert failed:","abort()","TWAI BACKEND READY")) for l in lines)
    result={}
    for cid,(marker,expected) in OFFLINE_CASES.items():
        records=[l for l in lines if l.startswith(marker+",")]
        ok=complete and not fault and records==[marker+","+expected+",physical_can_tx=0"]
        result[cid]=("PASS","Original offline firmware cases; no physical CAN TX") if ok else ("FAIL","Missing, incorrect or incomplete offline evidence")
    return result

HOST_CASES={
    "HOST-test_d06_profile.py":"D06_PROFILE_HOST_END",
    "HOST-test_d06_move.py":"D06_MOVE_HOST_END",
    "HOST-test_timed_arbitration.py":"D08_ARB_HOST_END",
    "HOST-test_wl_integration.py":"D08_WL_HOST_END",
}

def assess_readonly(lines, joint=None, node=None):
    """Strict terminal evidence, not just a firmware return or PASS substring."""
    def one(prefix):
        rows=[l for l in lines if l.startswith(prefix)]
        return rows[0] if len(rows)==1 else ""
    out={cid:("NOT RUN","No accepted terminal evidence") for cid in READ_IDS}
    entry=one("REG3_RESULT,ENTRY,")
    pair=one("REG3_RESULT,PAIRED,")
    stress=one("REG3_RESULT,STRESS,")
    end=one("REG3_END,")
    if re.fullmatch(r"REG3_RESULT,ENTRY,PASS,mode=\d+,rpdo4_type=\d+,sync_control=\d+,cache=[0-9A-Fa-f]{8}",entry):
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
    profile=one("REG3_PROFILE,")
    identity=True
    if joint is not None or node is not None:
        match=re.fullmatch(r"REG3_PROFILE,joint=(\d+),node=(\d+),nmt=(04|05|7F),cw=(0000|0002),sw=(0414|0434),alarm=(0000|0020),producer_ms=(\d+)",profile)
        identity=bool(match and (int(match[1]),int(match[2]))==(joint,node) and 1<=int(match[7])<=2000)
    complete=bool(identity and clean and diag and int(diag[1])==int(diag[2])>=14000 and terminal and
                  int(terminal[1])>=3 and entry.endswith("cache="+terminal[2]) and config and not fault)
    if out[READ_IDS[0]][0]=="PASS":
        out[READ_IDS[1]]=("PASS","5000 paired cycles within 2ms") if complete and pair_match and 0<int(pair_match[1])<2000 else ("FAIL","Pair or clean terminal evidence missing")
        if stress and stress!="REG3_RESULT,STRESS,NOT_RUN":
            out[READ_IDS[2]]=("PASS","4000 mixed reads within 2ms") if out[READ_IDS[1]][0]=="PASS" and stress_match and 0<int(stress_match[1])<=2000 else ("FAIL","Stress or clean terminal evidence missing")
    if fault or (entry.startswith("REG3_RESULT,ENTRY,PASS") and not complete):
        out[READ_IDS[0]]=("FAIL","Campaign integrity or terminal transport evidence failed")
    return out

def run_batch3(args,root,cases):
    if not (1<=args.joint<=6 and 1<=args.node<=126):
        return 2
    read_only_retest=getattr(args,"only",None)=="DREG3R"
    revision=subprocess.check_output(["git","rev-parse","HEAD"],cwd=root,text=True).strip()
    if subprocess.check_output(["git","status","--porcelain","--untracked-files=no"],cwd=root,text=True).strip():
        print("Tracked changes detected; no campaign executed.")
        return 2
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=root/"regression-results"/(f"campaign_J{args.joint}_batch3_"+stamp+"_"+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True,exist_ok=False)
    rows={c["id"]:("BLOCKED","Not integrated: "+c["reason"]) for c in cases}
    for cid in READ_IDS+tuple(HOST_CASES)+tuple(OFFLINE_CASES):
        rows[cid]=("NOT RUN","Excluded from standalone read-only retest" if read_only_retest and cid not in READ_IDS else "Not reached")
    def save():
        with (folder/"results.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.writer(f)
            writer.writerow(["joint","node","revision","batch","test_id","status","reason","log"])
            for c in cases:
                cid=c["id"]
                status,why=rows[cid]
                log="DREG3R.log" if cid in READ_IDS else "DREG3O.log" if cid in OFFLINE_CASES else cid+".log" if cid in HOST_CASES else ""
                writer.writerow([args.joint,args.node,revision,3,cid,status,why,log])
    def finish():
        save()
        print("Campaign evidence:",folder)
        for cid,(status,why) in rows.items():
            print(f"{cid:28} {status:12} {why}")
        full=all(status=="PASS" for status,_ in rows.values())
        print("Full Batch 3:", "PASS" if full else "NOT QUALIFIED")
        if read_only_retest:
            ok=all(rows[cid][0]=="PASS" for cid in READ_IDS)
            print("Standalone DREG3R:", "PASS" if ok else "FAIL")
            return 0 if ok else 1
        return 0 if full else 1
    (folder/"metadata.json").write_text(json.dumps({"joint":args.joint,"node":args.node,"batch":3,"revision":revision,"port":args.port,"power_state":args.power_state,"scope":"Selected-node disabled-state read-only and offline cases"},indent=2),encoding="utf-8")
    save()
    if subprocess.run([sys.executable,str(root/"tools"/"run_regression.py"),"--check"],cwd=root).returncode:
        print("Offline runner checks failed; no hardware access.")
        return finish()
    cc=os.environ.get("CC") or next((p for n in ("cc","gcc","clang") if (p:=shutil.which(n))),None)
    for cid,marker in (() if read_only_retest else HOST_CASES.items()):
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
    print("Standalone selected-node read-only transport retest; prior results unchanged." if read_only_retest else "Batch 3 includes eight original offline firmware tests followed by selected-node read-only transport.")
    print("No state restoration, torque enable, configuration writes or motion.")
    model=input("Actual actuator nameplate/model: ").strip()
    supply=input("Measured model-rated supply (value and units): ").strip()
    if not model or not supply:
        return finish()
    metadata=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    metadata.update(model=model,supply=supply)
    (folder/"metadata.json").write_text(json.dumps(metadata,indent=2),encoding="utf-8")
    if input("Confirm physical stop, continuous independent inhibition, rated supply, sole controller and actual selected motor/node. Type INHIBITED3: ").strip()!="INHIBITED3":
        return finish()
    from campaign_io import build_and_capture
    try:
        if not read_only_retest:
            offline=build_and_capture(args,root,folder,"DREG3O",
                f"REG3O_READY,joint={args.joint},node={args.node},physical_can_tx=0",
                "O","REG3O_END,")
            rows.update(assess_offline(offline))
            save()
            if any(rows[cid][0]!="PASS" for cid in OFFLINE_CASES):
                print("Offline firmware checks failed; no motor CAN test executed.")
                return finish()
        live=build_and_capture(args,root,folder,"DREG3R",
            f"REG3R_READY,joint={args.joint},node={args.node}","R","REG3_END,")
        rows.update(assess_readonly(live,args.joint,args.node))
    except (OSError,RuntimeError,TimeoutError,subprocess.CalledProcessError,KeyboardInterrupt) as exc:
        print("Campaign stopped:",exc,"No retry or automatic continuation.")
        if not read_only_retest:
            for cid in OFFLINE_CASES:
                if rows[cid][0]=="NOT RUN":
                    rows[cid]=("FAIL","Offline execution incomplete")
        if read_only_retest or all(rows[cid][0]=="PASS" for cid in OFFLINE_CASES):
            rows[READ_IDS[0]]=("FAIL",str(exc) or "Operator interrupted")
    return finish()
