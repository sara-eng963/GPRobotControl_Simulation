"""Single-command campaign coordination, separate from stateful test execution.

No automatic motor power cycling, no new CAN commands and no inferred PASS.
Each child phase retains its original firmware, confirmation and state guards.
"""
import csv
import datetime
import json
from pathlib import Path
import re
import subprocess
import uuid
from campaign_io import build_and_capture
from motor_profiles import PROFILES, bench_details
from regression_report import git_provenance, verify_manifest, write_reports

PHASES = ("2A", "2B-full", "2C-profile", "2C-control")
REMAINING_PHASES = PHASES[1:]
VENDOR_CASES = frozenset(("D04D","D04I","D04J","D03-abort","D03-modes"))


def assess_position_audit(lines):
    maps=lines.count("D08_A_MAP_SUMMARY,matched=20,mismatched=0,observed=5")==1
    end=[line for line in lines if line.startswith("D08_A_END,")]
    if maps and len(end)==1 and re.fullmatch(
            r"D08_A_END,POSITION_MAPPING_READ_ONLY,config_writes=0,hb_tx=0,rpdo=0,sync=0,tec=0,rec=0,errors=0,drops=0,index=[0-9A-F]{4},bad_value=[0-9A-F]{8},reason=NONE",end[0]):
        return "PASS","Position interface acquired with 20 matching map values and five observed types; no actuation"
    return "FAIL","Position map, disabled baseline or clean read-only completion missing"


def capture_position_audit(args,root,folder):
    lines=build_and_capture(args,root,folder,"DREG2R","DREG2R_READY,joint=2,node=2",
                            "r","DREG2R_END,",fence=True)
    return assess_position_audit(lines)


def run_position_audit(args,root,cases):
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=root/"regression-results"/(f"campaign_J{args.joint}_batch2_"+stamp+"_"+uuid.uuid4().hex[:8])
    folder.mkdir(parents=True)
    metadata={**git_provenance(root),"joint":args.joint,"node":args.node,"batch":2,
              "power_state":args.power_state,"port":args.port}
    cid="D08-a"
    rows={case["id"]:("BLOCKED","Outside the selected position-interface audit") for case in cases}
    try:
        metadata.update(bench_details(args))
        if PROFILES[args.joint].is_j2_reference(args.node,args.model) and input(
                "Verify actual cold motor startup, stationary secured fixture, rated supply, sole controller and continuous independent torque inhibition. Enter INHIBITED: ").strip()=="INHIBITED":
            rows[cid]=capture_position_audit(args,root,folder)
        else:
            rows[cid]=("BLOCKED","Reviewed J2 and the independent inhibited cold checkpoint are required")
    except (OSError,RuntimeError,ValueError,subprocess.SubprocessError,EOFError,KeyboardInterrupt) as exc:
        rows[cid]=("FAIL",str(exc) or "Interrupted")
    (folder/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
    write_reports(folder,cases,rows,metadata,{cid:folder/"DREG2R.log"})
    print(cid,*rows[cid],"Evidence",folder)
    return int(rows[cid][0]!="PASS")

def eligible_for_next(phase, ids, rows, complete, rc):
    if not complete or rc not in (0,1) or not ids:
        return False
    if len(set(ids)) != len(ids):
        return False
    for cid in ids:
        status=rows.get(cid,{}).get("status")
        if status=="PASS":
            continue
        if status=="VENDOR_SPECIFIC" and cid in VENDOR_CASES:
            continue
        if phase=="2A" and cid=="D04-fast" and status=="REVIEW":
            continue
        return False
    return True

def read_phase_result(pointer, root, phase, provenance, joint, node, ids, model, expected_power):
    """No scanning for latest files, no reuse of stale phase output."""
    record=json.loads(pointer.read_text(encoding="utf-8"))
    folder=Path(record["folder"]).resolve()
    if folder.parent!=(root/"regression-results").resolve():
        raise ValueError("Phase output is outside the evidence root")
    meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    if (meta.get("phase"),meta.get("revision"),meta.get("joint"),meta.get("node"),meta.get("batch"))!=(phase,provenance["revision"],joint,node,2):
        raise ValueError("Phase identity mismatch")
    if meta.get("source_sha256")!=provenance["source_sha256"] or meta.get("model")!=model or meta.get("power_state")!=expected_power:
        raise ValueError("Phase provenance mismatch")
    with (folder/"results.csv").open(newline="",encoding="utf-8") as f:
        raw=list(csv.DictReader(f))
    if len({r["test_id"] for r in raw})!=len(raw):
        raise ValueError("Duplicate test result")
    rows={r["test_id"]:r for r in raw}
    for cid in ids:
        r=rows[cid]
        if (r["joint"],r["node"],r["revision"],r["batch"])!=(str(joint),str(node),provenance["revision"],"2"):
            raise ValueError("Case identity mismatch: "+cid)
    accepted={cid:rows[cid]["status"] for cid in ids if rows[cid]["status"] in ("PASS","REVIEW","VENDOR_SPECIFIC")}
    verify_manifest(folder,meta,accepted,accepted)
    return folder,rows,record.get("complete") is True

def run_batch2(args, root, cases, phase_ids, run_phase):
    """Run available complete chains in order, stop on any unexpected result.

    All other inventory rows remain BLOCKED, not silently omitted. This is
    a campaign candidate, NOT release or complete hardware qualification.
    """
    try:
        details=bench_details(args)
    except (ValueError,EOFError) as exc:
        print("Motor profile rejected:",exc)
        return 2
    provenance=git_provenance(root)
    revision=provenance["revision"]
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    campaign=root/"regression-results"/(f"campaign_J{args.joint}_batch2_"+stamp+"_"+uuid.uuid4().hex[:8])
    campaign.mkdir(parents=True,exist_ok=False)
    metadata={**provenance,**details,"joint":args.joint,"node":args.node,"batch":2,
              "power_state":args.power_state,"port":args.port}
    (campaign/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
    if not PROFILES[args.joint].is_j2_reference(args.node,args.model):
        results=dict.fromkeys((c["id"] for c in cases),("BLOCKED","No reviewed state-changing profile for this unit"))
        write_reports(campaign,cases,results,metadata)
        print("Batch 2 state changes blocked. Evidence:",campaign)
        return 1
    remaining=args.remaining_j2
    only_2c=getattr(args,"phase",None)=="2C-remaining"
    phases=("2C-profile","2C-control") if only_2c else REMAINING_PHASES if remaining else PHASES
    if args.resume_from:
        from run_regression import reviewed_2b_resume, reviewed_2c_resume, reviewed_control_resume
        try:
            meta=json.loads((args.resume_from/"metadata.json").read_text(encoding="utf-8"))
            if meta.get("phase")=="2B-full":
                try:
                    reviewed_2c_resume(args.resume_from)
                except (OSError,ValueError,KeyError):
                    reviewed_2b_resume(args.resume_from)
                    phases=("2B-tail","2C-profile","2C-control")
                else:
                    phases=("2C-profile","2C-control")
            elif meta.get("phase")=="2B-config":
                reviewed_2b_resume(args.resume_from)
                phases=("2B-tail","2C-profile","2C-control")
            elif meta.get("phase")=="2B-tail":
                reviewed_2c_resume(args.resume_from)
                phases=("2C-profile","2C-control")
            elif meta.get("phase")=="2C-profile":
                reviewed_control_resume(args.resume_from)
                phases=("2C-control",)
            else:
                raise ValueError("Unsupported resume checkpoint")
        except (OSError,ValueError,KeyError) as exc:
            print("Resume rejected:",exc)
            write_reports(campaign,cases,
                          dict.fromkeys((c["id"] for c in cases),("BLOCKED","Resume evidence rejected: "+str(exc))),
                          metadata)
            return 2
    scheduled=(["D08-a"] if remaining else [])+[cid for phase in phases for cid in phase_ids[phase]]
    all_ids={c["id"] for c in cases}
    if len(scheduled)!=len(set(scheduled)) or not set(scheduled)<=all_ids:
        raise ValueError("Invalid campaign inventory")
    integrated={"D08-a"} | {cid for phase in PHASES for cid in phase_ids[phase]}
    rows={c["id"]:{"status":"NOT RUN" if c["id"] in integrated else "BLOCKED",
                   "reason":("Not reached" if c["id"] in scheduled else "Outside current continuation; prior evidence not inherited") if c["id"] in integrated else "Not yet integrated: "+c["reason"],
                   "source":""} for c in cases}
    def save():
        with (campaign/"results.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.writer(f)
            writer.writerow(["joint","node","revision","batch","test_id","status","reason","source"])
            for c in cases:
                row=rows[c["id"]]
                writer.writerow([args.joint,args.node,revision,2,c["id"],row["status"],row["reason"],row["source"]])
    save()
    print(f"Batch 2 candidate: {len(scheduled)} scheduled now; {len(integrated)}/{len(cases)} integrated; {len(cases)-len(integrated)} not integrated.")
    print("Independent physical inhibition, rated supply, secured unloaded fixture, sole controller and independent stop required throughout.")
    reached_all=True
    try:
        last_folder=None
        previous_ok=False
        for phase in phases:
            if phase=="2C-control" and not (previous_ok or phases==("2C-control",)):
                rows["D05-t"]={"status":"BLOCKED","reason":"D05 profile/readiness evidence failed","source":""}
                reached_all=False
                continue
            warm=phase in ("2B-tail","2C-control") or (phase=="2A" and args.power_state=="warm")
            confirmed=False
            if phase=="2C-profile":
                startup=input("2C: maintain independent physical inhibition. After actual motor repower and before any commands, type cold. For unchanged disabled mode1, type warm. Otherwise type skip: ").strip().lower()
                if startup not in ("cold","warm"):
                    reached_all=False
                    break
                warm=startup=="warm"
                confirmed=True
            if warm:
                if phase=="2A":
                    print("\nWarm start: the live read-only entry must match the original reviewed 2A mode1 baseline. No automatic recovery.")
                elif phase=="2C-profile":
                    print("2C accepts the exact retained disabled mode1 profile after live discovery. Maintain independent inhibition.")
                else:
                    print("\nContinuation: retain the configuration established by "+("D05-r" if phase=="2C-control" else "D04K")+". Do not power-cycle.")
                prompt="Confirm unchanged motor power/state, no intervening commands and continuous independent inhibition. Enter r: "
            else:
                print(f"\nCheckpoint: {phase}. Actual cold motor startup required.")
                print("Use your approved safe power-cycle procedure; maintain independent torque inhibition. No automated power cycle.")
                prompt="Perform the safe motor power cycle now, with stationary fixture, rated supply, sole controller, independent cutoff and continuous inhibition. Type cold when ready: "
            if not confirmed and input(prompt).strip().lower()!=("r" if warm else "cold"):
                reached_all=False
                break
            if remaining and phase=="2B-full":
                try:
                    status,reason=capture_position_audit(args,root,campaign)
                except (OSError,RuntimeError,subprocess.SubprocessError) as exc:
                    status,reason="FAIL",str(exc)
                rows["D08-a"]={"status":status,"reason":reason,"source":str(campaign/"DREG2R.log")}
                save()
                print("D08-a",status,reason)
                if status!="PASS":
                    print("Cold mapping prerequisite not met. No commissioning commands will be sent.")
                    reached_all=False
                    break
                print("Retain the same cold motor power and inhibition. 2B rechecks the entry before any write.")
            pointer=campaign/(phase+".json")
            cmd=["--batch","2","--phase",phase,
                 "--joint",str(args.joint),"--node",str(args.node),"--port",args.port,
                 "--model",args.model,"--supply-v",str(args.supply_v),
                 "--power-state","warm" if warm else "cold","--phase-result",str(pointer)]
            if phase=="2C-control":
                prior=last_folder or args.resume_from
                if prior is None:
                    raise ValueError("Missing D05 profile/readiness evidence")
                cmd+=["--resume-from",str(prior.resolve())]
            elif phase=="2B-tail":
                cmd+=["--resume-from",str(args.resume_from.resolve())]
            elif phase=="2C-profile" and args.resume_from:
                prior=last_folder if previous_ok else None
                if prior is None and phase==phases[0]:
                    prior=args.resume_from
                if prior is not None:
                    cmd+=["--resume-from",str(prior.resolve())]
            if args.build_dir is not None:
                cmd+=["--build-dir",str(args.build_dir.resolve())]
            if phase=="2A":
                cmd+=["--hb-timeout","300","--feedback-timeout","3000","--observe-seconds","10"]
            rc=run_phase(cmd,authorized_phase=True)
            if not pointer.is_file():
                print("No terminal phase result; campaign stopped.")
                reached_all=False
                break
            folder,phase_rows,complete=read_phase_result(pointer,root,phase,provenance,args.joint,args.node,
                                                         phase_ids[phase],args.model,"warm" if warm else "cold")
            last_folder=folder
            for cid in phase_ids[phase]:
                r=phase_rows[cid]
                rows[cid]={"status":r["status"],"reason":r["reason"],"source":str(folder/(cid+".log"))}
            save()
            previous_ok=eligible_for_next(phase,phase_ids[phase],phase_rows,complete,rc)
            if not previous_ok:
                print("Phase continuation blocked. Any independent cold phase requires a fresh physical checkpoint.")
                reached_all=False
    except (OSError,ValueError,KeyError,KeyboardInterrupt,EOFError,SystemExit) as exc:
        print("Campaign stopped:",exc)
        reached_all=False
    finally:
        save()
        write_reports(campaign,cases,{cid:(row["status"],row["reason"]) for cid,row in rows.items()},
                      metadata,{cid:Path(row["source"]) if row["source"] else None for cid,row in rows.items()})
    counts={}
    for row in rows.values():
        counts[row["status"]]=counts.get(row["status"],0)+1
    print("Campaign results:",campaign/"results.csv")
    print("Status counts:",json.dumps(counts,sort_keys=True))
    print("Scheduled chains:", "EXECUTED" if reached_all else "INCOMPLETE")
    print("Full Batch 2:", "PASS" if all(r["status"]=="PASS" for r in rows.values()) else "NOT QUALIFIED")
    return 0 if all(r["status"]=="PASS" for r in rows.values()) else 1
