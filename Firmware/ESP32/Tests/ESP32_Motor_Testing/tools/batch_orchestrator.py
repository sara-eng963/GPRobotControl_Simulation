"""Single-command campaign coordination, separate from stateful test execution.

No automatic motor power cycling, no new CAN commands and no inferred PASS.
Each child phase retains its original firmware, confirmation and state guards.
"""
import csv
import datetime
import json
from pathlib import Path
import subprocess
import sys
import uuid

PHASES = ("2A", "2B-full")
VENDOR_CASES = frozenset(("D04D","D04I","D04J","D03-abort","D03-modes"))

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

def read_phase_result(pointer, root, phase, revision, joint, node, ids):
    """No scanning for latest files, no reuse of stale phase output."""
    record=json.loads(pointer.read_text(encoding="utf-8"))
    folder=Path(record["folder"]).resolve()
    if folder.parent!=(root/"regression-results").resolve():
        raise ValueError("Phase output is outside the evidence root")
    meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    if (meta.get("phase"),meta.get("revision"),meta.get("joint"),meta.get("node"),meta.get("batch"))!=(phase,revision,joint,node,2):
        raise ValueError("Phase identity mismatch")
    if meta.get("tracked_changes") or str(meta.get("model","")).upper()!="M8025B" or meta.get("power_state")!="cold":
        raise ValueError("Phase provenance mismatch")
    with (folder/"results.csv").open(newline="",encoding="utf-8") as f:
        raw=list(csv.DictReader(f))
    if len({r["test_id"] for r in raw})!=len(raw):
        raise ValueError("Duplicate test result")
    rows={r["test_id"]:r for r in raw}
    for cid in ids:
        r=rows[cid]
        if (r["joint"],r["node"],r["revision"],r["batch"])!=(str(joint),str(node),revision,"2"):
            raise ValueError("Case identity mismatch: "+cid)
    return folder,rows,record.get("complete") is True

def run_batch2(args, root, cases, phase_ids):
    """Run available complete chains in order, stop on any unexpected result.

    All other inventory rows remain BLOCKED, not silently omitted. This is
    a campaign candidate, NOT release or complete hardware qualification.
    """
    if (args.joint,args.node)!=(2,2):
        print("Batch 2 campaign currently has a reviewed J2/node2 profile only.")
        return 2
    revision=subprocess.check_output(["git","rev-parse","HEAD"],cwd=root,text=True).strip()
    dirty=subprocess.check_output(["git","status","--porcelain","--untracked-files=no"],cwd=root,text=True).strip()
    if dirty:
        print("Tracked working tree changes detected; no campaign executed.")
        return 2
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    campaign=root/"regression-results"/("campaign_J2_batch2_"+stamp+"_"+uuid.uuid4().hex[:8])
    campaign.mkdir(parents=True,exist_ok=False)
    scheduled=[cid for phase in PHASES for cid in phase_ids[phase]]
    all_ids={c["id"] for c in cases}
    if len(scheduled)!=len(set(scheduled)) or not set(scheduled)<=all_ids:
        raise ValueError("Invalid campaign inventory")
    rows={c["id"]:{"status":"NOT RUN" if c["id"] in scheduled else "BLOCKED",
                   "reason":"Not reached" if c["id"] in scheduled else "Not yet integrated: "+c["reason"],
                   "source":""} for c in cases}
    def save():
        with (campaign/"results.csv").open("w",newline="",encoding="utf-8") as f:
            writer=csv.writer(f)
            writer.writerow(["joint","node","revision","batch","test_id","status","reason","source"])
            for c in cases:
                row=rows[c["id"]]
                writer.writerow([args.joint,args.node,revision,2,c["id"],row["status"],row["reason"],row["source"]])
    save()
    print(f"Batch 2 candidate: {len(scheduled)}/{len(cases)} inventory cases scheduled; {len(cases)-len(scheduled)} not integrated.")
    print("Independent physical inhibition, rated supply, secured unloaded fixture, sole controller and independent stop required throughout.")
    reached_all=True
    try:
        for phase in PHASES:
            print(f"\nCheckpoint: {phase}. Actual cold motor startup required.")
            print("Use your approved safe power-cycle procedure; maintain independent torque inhibition. No automated power cycle.")
            if input("Confirm actual cold startup and unchanged configuration since startup; enter r to proceed: ").strip()!="r":
                reached_all=False
                break
            pointer=campaign/(phase+".json")
            cmd=[sys.executable,str(root/"tools"/"run_regression.py"),"--batch","2","--phase",phase,
                 "--joint",str(args.joint),"--node",str(args.node),"--port",args.port,
                 "--power-state","cold","--phase-result",str(pointer)]
            if args.build_dir is not None:
                cmd+=["--build-dir",str(args.build_dir.resolve())]
            if phase=="2A":
                cmd+=["--hb-timeout","300","--feedback-timeout","3000","--observe-seconds","10"]
            rc=subprocess.run(cmd,cwd=root).returncode
            if not pointer.is_file():
                print("No terminal phase result; campaign stopped.")
                reached_all=False
                break
            folder,phase_rows,complete=read_phase_result(pointer,root,phase,revision,args.joint,args.node,phase_ids[phase])
            for cid in phase_ids[phase]:
                r=phase_rows[cid]
                rows[cid]={"status":r["status"],"reason":r["reason"],"source":str(folder/(cid+".log"))}
            save()
            if not eligible_for_next(phase,phase_ids[phase],phase_rows,complete,rc):
                print("Phase did not meet its continuation contract; no next phase.")
                reached_all=False
                break
    except (OSError,ValueError,KeyError,KeyboardInterrupt) as exc:
        print("Campaign stopped:",exc)
        reached_all=False
    finally:
        save()
    counts={}
    for row in rows.values():
        counts[row["status"]]=counts.get(row["status"],0)+1
    print("Campaign results:",campaign/"results.csv")
    print("Status counts:",json.dumps(counts,sort_keys=True))
    print("Scheduled chains:", "EXECUTED" if reached_all else "INCOMPLETE")
    print("Full Batch 2:", "PASS" if all(r["status"]=="PASS" for r in rows.values()) else "NOT QUALIFIED")
    return 0 if all(r["status"]=="PASS" for r in rows.values()) else 1
