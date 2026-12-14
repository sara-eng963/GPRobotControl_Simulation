"""Common Batch 4 entry. Existing firmware only; never auto-rearm after fault."""
import csv
import datetime
import json
from pathlib import Path
import re
import subprocess
import sys
import uuid
from campaign_io import build_and_capture
from batch4_evidence import assess_motion_log

def _one(lines,prefix):
    rows=[l for l in lines if l.startswith(prefix)]
    return rows[0] if len(rows)==1 else ""

def _clean_fence(lines):
    if any(l.startswith(('rst:','Guru Meditation','assert failed:','abort()')) for l in lines):
        return False
    m=re.fullmatch(r"D2D_TX_FENCE,enabled=1,before=([1-9]\d*),after=([1-9]\d*),fail=0",_one(lines,"D2D_TX_FENCE,"))
    return bool(m and m[1]==m[2] and
        _one(lines,"D2D_ERROR_SUMMARY,")=="D2D_ERROR_SUMMARY,events=0,trace_drops=0" and
        re.fullmatch(r"D2D_ARB,recovered=0,last_us=0",_one(lines,"D2D_ARB,")))

def assess_preflight(lines):
    if _one(lines,"REG4P_RESULT,ENTRY,").startswith("REG4P_RESULT,ENTRY,BLOCKED,"):
        return "BLOCKED","Live disabled-state entry not accepted"
    match=re.fullmatch(r"REG4P_RESULT,W_FEEDBACK_ORDER,PASS,groups=2000,reads=16000,max_read_us=(\d+),max_group_us=(\d+)",_one(lines,"REG4P_RESULT,W_FEEDBACK_ORDER,"))
    if (match and 0<int(match[1])<8000 and int(match[2])>0 and _clean_fence(lines) and
        _one(lines,"REG4P_RESULT,ENTRY,")=="REG4P_RESULT,ENTRY,PASS,reason=NONE" and
        _one(lines,"REG4P_END,")=="REG4P_END,COMPLETE_READ_ONLY,tec=0,rec=0,errors=0,drops=0,arb=0,quiet=1,reason=NONE"):
        return "PASS","16000 motion-order read-only uploads; clean timed transport"
    return "FAIL","Incomplete, unclean or uncorrelated preflight evidence"

def assess_stationary(lines):
    end=re.fullmatch(r"D08_K_END,COMPLETE,groups=500,reads=4000,max_sdo_us=(\d+),max_group_us=(\d+),hb=(\d+),hb_max_gap_us=(\d+),rpdo=0,sync=0,reason=NONE",_one(lines,"D08_K_END,"))
    bus=re.fullmatch(r"D08_K_BUS,tec=0,rec=0,errors=0,drops=0,quiet=1,phase=6,config=\d+,index=[0-9A-Fa-f]{4}",_one(lines,"D08_K_BUS,"))
    if end and bus and 0<int(end[1])<8000 and int(end[3])>0 and 0<int(end[4])<=102000 and _clean_fence(lines) and _one(lines,"REG4K_END,")=="REG4K_END,RETURNED":
        return "PASS","Original K: active controller heartbeat and 4000 stationary feedback reads; disabled final state"
    return "FAIL","Active-mode transport or final disabled-state evidence not accepted"

def run_batch4(args,root,cases):
    if subprocess.check_output(["git","status","--porcelain","--untracked-files=no"],cwd=root,text=True).strip():
        print("Tracked changes detected; no campaign executed.")
        return 2
    revision=subprocess.check_output(["git","rev-parse","HEAD"],cwd=root,text=True).strip()
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=root/"regression-results"/(f"campaign_J{args.joint}_batch4_"+stamp+"_"+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True,exist_ok=False)
    rows={c["id"]:("BLOCKED",c["reason"] or "Independent physical evidence required") for c in cases}
    active=("DREG4P","DREG4K","DREG4W")
    for cid in active:
        rows[cid]=("NOT RUN","Not reached")
    model=input("Actual actuator nameplate/model: ").strip()
    supply=input("Measured model-rated motor supply (value and units): ").strip()
    (folder/"metadata.json").write_text(json.dumps({"joint":args.joint,"node":args.node,"batch":4,"revision":revision,
        "power_state":args.power_state,"model":model,"supply":supply,"scope":"Read-only transport, inhibited active-mode stress, separately authorized bounded motion candidate"},indent=2),encoding="utf-8")
    def finish():
        with (folder/"results.csv").open("w",newline="",encoding="utf-8") as f:
            w=csv.writer(f);w.writerow(["joint","node","revision","batch","test_id","status","reason","log"])
            for c in cases:
                cid=c["id"];status,why=rows[cid]
                w.writerow([args.joint,args.node,revision,4,cid,status,why,cid+".log" if cid in active else ""])
                print(cid,status,why)
        print("Campaign evidence:",folder)
        full=all(status=="PASS" for status,_ in rows.values())
        print("Full Batch 4:", "PASS" if full else "NOT QUALIFIED")
        return 0 if full else 1
    if not model or not supply:
        return finish()
    if subprocess.run([sys.executable,str(root/"tools"/"run_regression.py"),"--check"],cwd=root).returncode:
        print("Offline runner checks failed; no hardware access.")
        return finish()
    if input("Verify actual physical stop, independent continuous torque inhibition, rated supply, secured unloaded fixture, sole controller and independent cutoff. Type INHIBITED4: ").strip()!="INHIBITED4":
        return finish()
    current="DREG4P"
    try:
        def capture(image,key,terminal,**options):
            return build_and_capture(args,root,folder,image,
                f"{image.replace('DREG','REG')}_READY,joint={args.joint},node={args.node}",key,terminal,fence=True,**options)
        rows[current]=assess_preflight(capture(current,"P","REG4P_END,",timeout=240))
        if rows[current][0]!="PASS":
            return finish()
        if (args.joint,args.node)!=(2,2) or model.upper()!="M8025B":
            for cid in active[1:]:
                rows[cid]=("BLOCKED","State-changing/actuation profile reviewed for J2 M8025B node2 only")
            return finish()
        current="DREG4K"
        rows[current]=assess_stationary(capture(current,"K","REG4K_END,"))
        if rows[current][0]!="PASS":
            print("Active-mode fault: keep independent inhibition, do not arm or automatically recover.")
            return finish()
        print("Stationary active-mode transport passed. DREG4W previously had an ACK failure with unverified stop; this does not prove the fault fixed.")
        print("Only an attended bounded 100 RPM trial is available. Safely switch motor power off as K requires. Re-establish a known cold disabled state using the approved bench procedure, with verified rated supply and independent cutoff.")
        if input("Confirm physical stop, guarded unloaded free rotation, travel clearance, verified cold disabled state and tested independent cutoff within reach; type ARM100 to authorize this one bounded motion trial, or anything else to finish: ").strip()!="ARM100":
            rows["DREG4W"]=("BLOCKED","Separate physical motion authorization not supplied")
            return finish()
        current="DREG4W"
        lines=capture(current,"W","REG4W_EVIDENCE,",allow_stop=True)
        result=assess_motion_log(lines)
        (folder/"motion_assessment.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
        rows[current]=(result["DREG4W"],result["reason"])
        if result["DREG4W"]!="REVIEW":
            print("Motion not qualified. Use independent cutoff immediately if motor is not physically stopped; no continuation.")
        else:
            print("Use independent cutoff as specified by firmware. Physical stop remains independently unverified; no automatic re-arm.")
    except (OSError,RuntimeError,TimeoutError,subprocess.CalledProcessError,KeyboardInterrupt) as exc:
        rows[current]=("FAIL",str(exc) or "Interrupted")
        print("Campaign stopped. If motion was armed, use the independent cutoff; no automatic retry or re-arm.")
    return finish()
