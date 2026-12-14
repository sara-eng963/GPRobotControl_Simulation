"""Consolidate captured J2 evidence offline while retaining source outcomes."""
from datetime import datetime, timezone
import json
from pathlib import Path
import re
from uuid import uuid4
from zipfile import ZIP_DEFLATED, ZipFile

from batch4_evidence import normal_stop_trace, verify_observation, verify_fault_observation, verify_motion_observation
from j2_evidence import cold_diagnostics
from motor_profiles import PROFILES
from regression_report import atomic_text, evidence_digest, git_provenance, write_reports

BASELINE = "20261214T210558Z"


def explain_open(case):
    cid=case["id"]
    groups=(
        (("D04I","D04J","D04K"),"2B cold baseline rejected. Complete the inhibited cold commissioning chain."),
        (("D03-abort","D03-modes","D03-recover","D04L","D04M","D04N"),
         "No accepted 2B mode7/PRE-OP configuration from which to run the OD and watchdog tail."),
        (("D05-p","D05-r","D05-t"),"2C entry rejected in the captured run. Verify live mode1 and complete inhibited profile/readiness before separate controlword consent."),
        (("D05-k","D05-a","D05-o","D05-g","D05-s","D05-m","D05-v"),
         "State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition."),
        (("D08-i","D08-c","D08-n","D08-v","D08-A","D08-p"),
         "Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria."),
        (("D07-r","D07-x","D07-y","D07-z","D08-AS","D08-AT","D08-AF","D08-u"),
         "RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit."),
        (("D08-t","D08-z","D08-K","D08-KA","D08-KP"),
         "Legacy timing capture remains outside this evidence window. Contemporary DREG3R and DREG4K cover their stated workloads without awarding legacy variant credit."),
        (("D08-b","D08-KT","D08-G","D08-GP","D08-RH"),
         "Requires the specific timed, watchdog or recovery stimulus and clean terminal evidence; burst reads alone do not exercise it."),
        (("D06-m","D07-m","D08-m","D11","D12"),
         "Missing released J2 travel, command/feedback calibration, control sequence and verified stop profile."),
    )
    for ids,reason in groups:
        if cid in ids:
            return reason
    return {
        "2A-UI":"Missing a paired operator nameplate/UI and fixture check record for the selected run.",
        "2A-PERSISTENCE":"No controlled presave and post-repower pair establishes persistence of each configuration field.",
        "D08-x":"Fenced no-peer ACK diagnostic is available in the separate isolated scope. A new correlated capture is pending.",
        "D08-y":"Fenced real-driver self-reception is available in the separate isolated scope. A new correlated capture is pending.",
        "D08-AR":"Inhibited intentional reset candidate is available. Pending correlated reset and post-watchdog evidence for this build.",
        "D13.01":"No timed independent cutoff measurement and reset-latch observation for this fixture in the selected runs.",
    }.get(cid,case["reason"] or "No qualifying capture for this case in the selected runs")


def checked_file(root, folder, ref):
    path = (folder / ref["path"]).resolve()
    if not path.is_relative_to(root) or not path.is_file() or evidence_digest(path) != ref["sha256"]:
        raise ValueError("Missing, changed or out-of-scope evidence " + ref["path"])
    return path


def consolidate(root, cases, assess_case, *, since=BASELINE, observation=None, export=None,
                fault_observation=None, restart_observation=None, motion_observations=()):
    evidence_root = (root / "regression-results").resolve()
    if export and Path(export).exists():
        raise ValueError("ZIP destination already exists")
    candidate_dirs = []
    for folder in evidence_root.iterdir():
        if not folder.name.startswith(("J2_node2_","campaign_J2_batch")):
            continue
        match = re.search(r"_(\d{8}T\d{6}Z)(?:_|$)", folder.name)
        if folder.is_dir() and match and match[1] >= since and (folder / "report.json").is_file():
            candidate_dirs.append((match[1], folder))
    by_id = {case["id"]: case for case in cases}
    rows = {}
    sources = {}
    attempts = []
    issues = []
    archive_files = set()
    motion = None
    for _, folder in sorted(candidate_dirs):
        try:
            report_path = folder / "report.json"
            meta_path = folder / "metadata.json"
            report=json.loads(report_path.read_text(encoding="utf-8"))
            meta=json.loads(meta_path.read_text(encoding="utf-8"))
            if (meta.get("joint"),meta.get("node")) != (2,2) or not meta.get("model"):
                continue
            if not PROFILES[2].is_j2_reference(2, meta["model"]):
                continue
            fields=("joint","node","model","revision","source_sha256","batch","power_state","phase")
            if report.get("schema")!=1 or any(report["metadata"].get(key)!=meta.get(key) for key in fields):
                raise ValueError("Run and report provenance differ")
            selected={}
            logs={}
            paths={}
            for row in report["tests"]:
                cid=row["test_id"]
                if cid in selected or cid not in by_id or by_id[cid]["batch"]!=meta["batch"]:
                    raise ValueError("Invalid or repeated test "+cid)
                status=row["verdict"]
                selected[cid]=(status,row["reason"])
                if row["evidence"] and status!="NOT APPLICABLE":
                    path=checked_file(evidence_root,folder,row["evidence"])
                    content=path.read_text(encoding="utf-8")
                    if "\x00" in content:
                        raise ValueError("NUL byte in "+path.name)
                    paths[cid]=path
                    logs[cid]=content.splitlines()
                elif status in ("PASS","REVIEW","VENDOR_SPECIFIC"):
                    raise ValueError("Missing evidence for "+cid)
            artifacts={checked_file(evidence_root,folder,ref) for ref in report.get("artifacts",[])}
        except (OSError,ValueError,KeyError,TypeError) as exc:
            issues.append(f"{folder.name}: {exc}")
            continue
        archive_files.update(artifacts | {report_path,meta_path} | set(paths.values()))
        if meta["batch"]==1 and meta["power_state"]=="cold":
            cold_diagnostics(selected,logs)
        for cid in ("2B-entry","2C-entry"):
            if selected.get(cid,("",))[0] in ("FAIL","BLOCKED") and cid in logs:
                status,reason=assess_case({**by_id[cid],"live_power":meta["power_state"]},logs[cid])
                if status=="BLOCKED":
                    selected[cid]=(status,reason)
        for cid,(status,reason) in selected.items():
            attempts.append({"run":folder.name,"test":cid,"original_verdict":
                             next(row["verdict"] for row in report["tests"] if row["test_id"]==cid),
                             "assessment":status,"reason":reason,"revision":meta["revision"]})
            if status not in ("NOT APPLICABLE","BLOCKED") or cid not in rows or (
                    cid in paths and (rows[cid][0] in ("BLOCKED","NOT APPLICABLE") or
                                     cid in ("2B-entry","2C-entry"))):
                rows[cid]=status,reason
                if cid in paths:
                    sources[cid]=paths[cid]
                else:
                    sources.pop(cid,None)
        if "DREG4W" in logs:
            motion=(paths["DREG4W"],normal_stop_trace(logs["DREG4W"]),
                    any(line.startswith("D08_W_ENTRY,warm=1,") for line in logs["DREG4W"]))
    if not attempts:
        raise ValueError("No matching J2 evidence reports")

    physical={"state":"UNVERIFIED"}
    if motion and motion[1]:
        log,trace,_=motion
        physical.update(trace)
        sources["PHYSICAL-NORMAL-STOP"]=log
        rows["PHYSICAL-NORMAL-STOP"]=("REVIEW","Zero demand and disabled feedback verified in the serial trace; independent measured stop and stationary dwell missing")
        if observation:
            verified=verify_observation(log,observation)
            physical={**verified,"state":"OPERATOR_ATTESTED_INDEPENDENT_MEASUREMENT"}
            archive_files.update((observation.resolve(),(observation.parent/verified["capture"]).resolve()))
            rows["PHYSICAL-NORMAL-STOP"]=("PASS","Correlated independent measured normal stop and stationary dwell for this bounded trial")
            if motion[2]:
                rows["DREG4W"]=("REVIEW","Independent stop corroborated for the retained-entry trial. Cold-entry trial remains open.")
            else:
                rows["DREG4W"]=("REVIEW","Independent stop corroborated. Transport fault closure and motion release remain open.")
    elif observation:
        raise ValueError("No complete latest bounded motion trace matches an independent observation")

    isolated={}
    for cid,record,restart in (("PHYSICAL-FAULT-STOP",fault_observation,False),
                               ("PHYSICAL-RESTART-INHIBIT",restart_observation,True)):
        if record:
            checked,attachments=verify_fault_observation(record,evidence_root,restart=restart)
            isolated[cid]=checked
            archive_files.update(attachments)
            sources[cid]=(record.resolve().parent/checked["log"]).resolve()
            scope="inhibited intentional reset" if restart else checked["fault_type"]
            rows[cid]=("PASS",f"Independent evidence met the reviewed fixture criteria for {scope}. Credit applies only to this stimulus.")

    motion_measurements={}
    for record in motion_observations:
        checked,accepted,attachments=verify_motion_observation(record,evidence_root)
        log=(record.resolve().parent/checked["log"]).resolve()
        for cid in accepted:
            if sources.get(cid)!=log or rows.get(cid,("",))[0]!="REVIEW":
                raise ValueError("Motion observation must match the latest clean capture and an open review: "+cid)
            rows[cid]=("PASS","Reviewed motion sequence and independent tracking, travel and stopping criteria met. See the associated measurement.")
            motion_measurements[cid]=checked
        archive_files.update(attachments)

    gaps={
        "PHYSICAL-CALIBRATION":"Missing independently measured direction, scale, calibrated travel and reviewed stop limits",
        "PHYSICAL-500HZ-POSITION":"Needs released position profile, changed-target/SYNC qualification in motion, and transport fault containment",
        "PHYSICAL-FAULT-STOP":"Separate isolated physical fault-stop fixture and independently measured stopping limits required",
        "PHYSICAL-RESTART-INHIBIT":"Separate isolated reset/watchdog containment and independently observed no-restart evidence required",
    }
    for case in cases:
        cid=case["id"]
        default_scope=case.get("qualification_scope","per-motor")
        if default_scope=="out-of-scope":
            rows[cid]=("NOT APPLICABLE","Multi-actuator and robot coordination are outside single-actuator ESP32 qualification.")
            sources.pop(cid,None)
            continue
        if rows.get(cid,("",))[0] in ("","BLOCKED","NOT APPLICABLE") and cid not in sources:
            if cid=="D08-K" and rows.get("DREG4K",("",))[0]=="PASS":
                rows[cid]=("NOT APPLICABLE","The current DREG4K campaign already captured the original K stationary workload. No standalone replay is required.")
                continue
            if default_scope!="per-motor" and cid not in {
                    "D08-x","D08-y","D08-AR","PHYSICAL-FAULT-STOP","PHYSICAL-RESTART-INHIBIT"}:
                rows[cid]=("NOT APPLICABLE",f"{default_scope} scope is separate from the J2 motor verdict. {explain_open(case)}")
            else:
                rows[cid]=("BLOCKED",gaps.get(cid) or explain_open(case))

    stamp=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output=evidence_root/f"qualification_J2_{stamp}_{uuid4().hex[:8]}"
    output.mkdir()
    metadata={**git_provenance(root),"joint":2,"node":2,"batch":"1–4","model":"M8025B",
              "power_state":"consolidated","evidence_since":since,"physical_stop":physical,"isolated_observations":isolated,
              "motion_measurements":motion_measurements,
              "qualification_scope":"Single J2 actuator, CAN and joint-drive behavior through ESP32 TWAI",
              "out_of_scope":["STM32 FDCAN","Six-axis integration","Robot-level coordination"],
              "motion_release":"BLOCKED: WL-PANIC-01 and intermittent ACK remain unresolved for expanded motion",
              "historical_fault_audit":"ESP32_TWAI_BACKEND_AUDIT.md",
              "attempts":attempts,"evidence_rejections":issues}
    totals=write_reports(output,cases,rows,metadata,sources)
    report=output/"report.md"
    heading="# J2 qualification evidence\n\n"
    text=report.read_text(encoding="utf-8").split("\n",1)[1]
    entry_note=(" The latest bounded trace shows retained warm entry. Cold-entry credit is withheld."
                if motion and motion[2] else "")
    atomic_text(report,heading+"**Qualification incomplete.** Expanded motion remains locked while the "
                "historical ISR assertion and ACK failure are open."+entry_note+"\n\n"
                "Scope covers one J2 actuator through ESP32 TWAI. STM32 FDCAN, six-axis integration "
                "and robot-level coordination are out of scope. They do not gate J2 qualification.\n"
                +text)
    if export:
        with ZipFile(export,"x",compression=ZIP_DEFLATED) as archive:
            for path in sorted(archive_files | set(output.glob("report.*"))):
                archive.write(path,path.relative_to(evidence_root).as_posix())
    print("J2 consolidated evidence",output)
    print(dict(totals))
    return int(bool(issues))
