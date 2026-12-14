"""Host integration for selected-node read-only and offline Batch 3.

No motion, heartbeat restoration, mode writes, automatic recovery or inferred
PASS. Every inventory case is reported; only evidence-backed cases can pass.
"""
import datetime
import json
import os
import re
import shutil
import subprocess
import sys
import uuid
from campaign_io import build_and_capture
from motor_profiles import bench_details
from regression_report import atomic_text, git_provenance, write_reports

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

def run_batch3(args, root, cases):
    offline = args.offline
    metadata = {**git_provenance(root), "joint": args.joint, "node": args.node,
                "batch": 3, "port": args.port, "power_state": args.power_state,
                "execution_scope": offline or "per-motor"}
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder = root / "regression-results" / (f"campaign_J{args.joint}_batch3_" + stamp + "_" + uuid.uuid4().hex[:8])
    folder.mkdir(parents=True, exist_ok=False)
    selected = set(HOST_CASES if offline == "host" else OFFLINE_CASES if offline == "esp32" else READ_IDS)
    rows = {c["id"]: ("BLOCKED", c["reason"] or "No automated evidence acquired") for c in cases}
    for case in cases:
        cid = case["id"]
        if cid in selected:
            rows[cid] = ("BLOCKED", "Case was not reached")
        elif offline or case.get("qualification_scope", "per-motor") != "per-motor":
            rows[cid] = ("NOT APPLICABLE", "Outside the selected qualification scope")
        elif args.only:
            rows[cid] = ("BLOCKED", "Outside this selected-node retest")
    paths = {cid: folder / "DREG3R.log" for cid in READ_IDS}
    paths.update({cid: folder / "DREG3O.log" for cid in OFFLINE_CASES})
    current = next(iter(sorted(selected)))
    try:
        if offline == "host":
            cc = os.environ.get("CC") or next((path for name in ("cc", "gcc", "clang")
                                               if (path := shutil.which(name))), None)
            if not cc:
                raise RuntimeError("Native host C compiler unavailable")
            for cid, marker in HOST_CASES.items():
                current = cid
                try:
                    proc = subprocess.run([sys.executable, str(root / "tools" / cid.removeprefix("HOST-"))],
                                          cwd=root, env=dict(os.environ, CC=cc), capture_output=True,
                                          text=True, encoding="utf-8", timeout=180)
                    (folder / (cid + ".log")).write_text(proc.stdout + proc.stderr, encoding="utf-8")
                    matched = re.findall(r"^" + re.escape(marker) + r",PASS,cases=[1-9]\d*,physical_can_tx=0$",
                                         proc.stdout, re.MULTILINE)
                    rows[cid] = (("PASS", "Host test completed with exact terminal evidence")
                                 if proc.returncode == 0 and len(matched) == 1 else
                                 ("FAIL", "Host test failed or did not produce terminal evidence"))
                except (OSError, subprocess.TimeoutExpired) as exc:
                    rows[cid] = ("FAIL", str(exc))
        elif offline == "esp32":
            if input("Disconnect motor CAN and confirm an isolated ESP32. Enter ISOLATED: ").strip() == "ISOLATED":
                lines = build_and_capture(args, root, folder, "DREG3O",
                                          f"REG3O_READY,joint={args.joint},node={args.node},physical_can_tx=0",
                                          "O", "REG3O_END,")
                rows.update(assess_offline(lines))
        else:
            metadata.update(bench_details(args))
            current = READ_IDS[0]
            if input(f"Confirm {args.power_state.upper()} history, stationary fixture, rated supply, actual node, "
                     "sole controller and continuous independent inhibition. Enter INHIBITED3: ").strip() == "INHIBITED3":
                lines = build_and_capture(args, root, folder, "DREG3R",
                                          f"REG3R_READY,joint={args.joint},node={args.node}", "R", "REG3_END,")
                rows.update(assess_readonly(lines, args.joint, args.node))
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError, KeyboardInterrupt, EOFError) as exc:
        rows[current] = ("FAIL", str(exc) or "Operator interrupted")
    finally:
        atomic_text(folder / "metadata.json", json.dumps(metadata, indent=2) + "\n")
        totals = write_reports(folder, cases, rows, metadata, paths)
    print("Batch 3 evidence", folder)
    for cid in sorted(selected):
        print(cid, *rows[cid])
    print(dict(totals))
    if args.only or offline:
        return int(any(rows[cid][0] != "PASS" for cid in selected))
    return int(any(verdict not in ("PASS", "NOT APPLICABLE") for verdict, _ in rows.values()))
