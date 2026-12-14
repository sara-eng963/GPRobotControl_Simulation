"""Common Batch 4 entry. Existing firmware only; never auto-rearm after fault."""
import datetime
import json
import re
import subprocess
import uuid
from campaign_io import build_and_capture
from batch4_evidence import assess_motion_log, normal_stop_trace, assess_reviewed_motion, REVIEWED_PHASES
from motor_profiles import PROFILES, bench_details
from motion_profile import load_profile
from production_probe import run_production
from regression_report import atomic_text, git_provenance, write_reports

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

def run_reviewed_motion(args,root,cases):
    """Exactly one prepared mode and one attended arming per invocation."""
    kind=args.motion_step
    image,ids=REVIEWED_PHASES[kind]
    metadata={**git_provenance(root),"joint":args.joint,"node":args.node,"batch":4,
              "power_state":args.power_state,"port":args.port,"motion_step":kind}
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=root/"regression-results"/(f"campaign_J2_batch4_{stamp}_{uuid.uuid4().hex[:8]}")
    folder.mkdir(parents=True,exist_ok=False)
    rows={cid:("BLOCKED","Reviewed motion has not been authorized") for cid in ids}
    scheduled=[case for case in cases if case["id"] in ids]
    dispatched=False
    try:
        metadata.update(bench_details(args))
        if not PROFILES[args.joint].is_j2_reference(args.node,args.model):
            raise ValueError("J2 nameplate and node must match the selected actuator")
        header,review=load_profile(root,args.motion_profile,kind)
        metadata["motion_review"]=review
        (folder/"j2_motion_profile.h").write_text(header,encoding="utf-8")
        args.motion_profile_dir=folder
        if kind=="velocity":
            prompt=("With independent inhibition active, perform the safe J2 motor power cycle now. "
                    "Type cold when the secured fixture and cold disabled entry are ready: ")
            required="cold"
        else:
            mode=1 if kind=="position" else 7
            prompt=(f"Prepare the reviewed disabled operational mode {mode} and neutral cache under independent inhibition. "
                    "This test does not change mode or heartbeat configuration. Type prepared when ready: ")
            required="prepared"
        if input(prompt).strip().lower()==required:
            if kind=="velocity":
                metadata["power_state"]="cold"
            identity=run_production(args,root,folder)["PROD-identity"]
            if identity[0]!="PASS":
                raise ValueError("Live J2 identity rejected")
            if input(f"Confirm an attended {kind} trial, approved travel and a verified independent cutoff at hand. Enter ARM: ").strip()=="ARM":
                dispatched=True
                lines=build_and_capture(args,root,folder,image,f"{image}_READY,joint=2,node=2",
                    "r",f"{image}_END,",fence=True,allow_stop=kind=="velocity")
                rows.update(assess_reviewed_motion(kind,lines))
    except (OSError,RuntimeError,ValueError,KeyError,subprocess.SubprocessError,KeyboardInterrupt,EOFError) as exc:
        rows=dict.fromkeys(ids,("FAIL" if dispatched else "BLOCKED",str(exc) or "Interrupted"))
        if dispatched:
            print("Use independent shutdown and verify the actual safe state. No further steps will run.")
    finally:
        atomic_text(folder/"metadata.json",json.dumps(metadata,indent=2)+"\n")
        write_reports(folder,scheduled,rows,metadata,{cid:folder/(image+".log") for cid in ids})
    print("Motion evidence",folder)
    for cid in ids:
        print(cid,*rows[cid])
    return int(any(status!="PASS" for status,_ in rows.values()))


def run_batch4(args,root,cases):
    metadata={**git_provenance(root),"joint":args.joint,"node":args.node,"batch":4,
              "power_state":args.power_state,"port":args.port}
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=root/"regression-results"/(f"campaign_J{args.joint}_batch4_"+stamp+"_"+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True,exist_ok=False)
    rows={c["id"]:(("BLOCKED",c["reason"] or "Independent physical evidence required")
                   if c.get("qualification_scope","per-motor")=="per-motor" else
                   ("NOT APPLICABLE","Outside per-motor qualification")) for c in cases}
    active=("DREG4P","DREG4K","DREG4W")
    for cid in active:
        rows[cid]=("NOT RUN","Not reached")
    def finish():
        atomic_text(folder/"metadata.json",json.dumps(metadata,indent=2)+"\n")
        totals=write_reports(folder,cases,rows,metadata,{"PHYSICAL-NORMAL-STOP":folder/"DREG4W.log"})
        for cid in active:
            print(cid,*rows[cid])
        print(dict(totals))
        print("Campaign evidence:",folder)
        full=all(status in ("PASS","NOT APPLICABLE") for status,_ in rows.values())
        print("Full Batch 4:", "PASS" if full else "NOT QUALIFIED")
        return 0 if full else 1
    current="DREG4P"
    try:
        metadata.update(bench_details(args))
        if input(f"Confirm {args.power_state.upper()} history, stationary fixture, continuous independent torque inhibition, rated supply, sole controller and tested independent cutoff. Enter INHIBITED4: ").strip()!="INHIBITED4":
            return finish()
        def capture(image,key,terminal,**options):
            return build_and_capture(args,root,folder,image,
                f"{image.replace('DREG','REG')}_READY,joint={args.joint},node={args.node}",key,terminal,fence=True,**options)
        rows[current]=assess_preflight(capture(current,"P","REG4P_END,",timeout=240))
        if rows[current][0]!="PASS":
            return finish()
        if not PROFILES[args.joint].is_j2_reference(args.node,args.model):
            for cid in active[1:]:
                rows[cid]=("BLOCKED","State-changing/actuation profile reviewed for J2 M8025B node2 only")
            return finish()
        current="DREG4K"
        identity=run_production(args,root,folder)["PROD-identity"]
        metadata["production_identity"]={"verdict":identity[0],"reason":identity[1],"log":"DPROD.log"}
        if identity[0]!="PASS":
            rows[current]=("BLOCKED","Live identity probe failed; see DPROD.log")
            rows["DREG4W"]=("BLOCKED","Selected actuator identity could not be confirmed")
            return finish()
        rows[current]=assess_stationary(capture(current,"K","REG4K_END,"))
        if rows[current][0]!="PASS":
            print("Active-mode fault: keep independent inhibition, do not arm or automatically recover.")
            return finish()
        print("Stationary active-mode transport passed. DREG4W previously had an ACK failure with unverified stop; this does not prove the fault fixed.")
        print("Only an attended bounded 100 RPM trial is available. Safely switch motor power off as K requires. Re-establish a known cold disabled state using the approved bench procedure, with verified rated supply and independent cutoff.")
        if input("After the actual safe motor power cycle, type cold, or leave blank to finish without moving: ").strip().lower()!="cold":
            rows["DREG4W"]=("BLOCKED","Cold motion checkpoint declined")
            return finish()
        if input("Confirm physical stop, guarded unloaded free rotation, travel clearance, verified cold disabled state and tested independent cutoff within reach; type ARM100 to authorize this one bounded motion trial, or anything else to finish: ").strip()!="ARM100":
            rows["DREG4W"]=("BLOCKED","Separate physical motion authorization not supplied")
            return finish()
        current="DREG4W"
        lines=capture(current,"W","REG4W_EVIDENCE,",allow_stop=True)
        result=assess_motion_log(lines)
        stop_trace=normal_stop_trace(lines)
        result["normal_stop_trace"]=stop_trace
        if stop_trace:
            rows["PHYSICAL-NORMAL-STOP"]=("REVIEW","Zero demand and disabled feedback verified; independent physical observations required")
        (folder/"motion_assessment.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
        rows[current]=(result["DREG4W"],result["reason"])
        if result["DREG4W"]!="REVIEW":
            print("Motion not qualified. Use independent cutoff immediately if motor is not physically stopped; no continuation.")
        else:
            print("Use independent cutoff as specified by firmware. Physical stop remains independently unverified; no automatic re-arm.")
    except (OSError,ValueError,RuntimeError,subprocess.CalledProcessError,KeyboardInterrupt,EOFError) as exc:
        rows[current]=("FAIL",str(exc) or "Interrupted")
        print("Campaign stopped. If motion was armed, use the independent cutoff; no automatic retry or re-arm.")
    return finish()
