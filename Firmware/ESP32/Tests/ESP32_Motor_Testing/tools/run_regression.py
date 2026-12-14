#!/usr/bin/env python3
"""Run motor regression from a common CLI; individual test scope is preserved.
A returned
test is NOT a pass. Unintegrated cases remain explicit in the inventory.
Run from the ESP-IDF Python environment on the bench PC.
"""
import argparse
import csv
import datetime
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from campaign_io import SerialSession, build_and_flash
from motor_profiles import PROFILES, bench_details
from regression_report import git_provenance, verify_manifest, write_reports
from production_probe import CASES as PRODUCTION_IDS, run_production

ROOT = Path(__file__).resolve().parents[1]
INVENTORY = Path(__file__).with_name("regression_inventory.json")
CASES = json.loads(INVENTORY.read_text(encoding="utf-8"))["cases"]
CHAIN_2A = ("2A-entry","D04B","D04C","D04-fast","D04D","D04E","D04F","D04G","D04H")
OBSERVE_2A = ("D04E","D04F")
RECOVER_2A = ("D04G","D04H")
CHAIN_2B = ("2B-entry","D04I","D04J","D04K")
TAIL_2B = ("D03-abort","D03-modes","D03-recover","D04L","D04M","D04N")
CHAIN_2B_FULL = CHAIN_2B + TAIL_2B
CONFIRM_2B = frozenset(CHAIN_2B[1:] + ("D04L","D04M","D04N"))
CONFIRM_2A = frozenset(("D04B","D04C","D04D","D04G","D04H"))
CHAIN_2C = ("2C-entry","D05-p","D05-r")
CONFIRM_2C = frozenset(CHAIN_2C[1:])
CHAIN_2T = ("D05-t",)

def discovery_reference(lines, node):
    """Fresh same-drive raw reference; not an independent physical measurement."""
    values={}
    for line in lines:
        match=re.fullmatch(r"DISCOVERY,(\d+),0x(6064|6041|1017),0,(\d+),0x([0-9A-Fa-f]{8})",line)
        if match and int(match[1])==node:
            idx=int(match[2],16)
            if idx in values or int(match[3])!=(4 if idx==0x6064 else 2):
                return {}
            values[idx]=int(match[4],16)
    return values

def reference_matches(lines, reference, tolerance=8):
    if not reference or not {0x6064,0x6041}<=reference.keys():
        return False
    reads={}
    for line in lines:
        m=re.fullmatch(r"READ,\d+,INITIAL,0x(6064|6041),OK,([^,]+),0x00000000,\d+",line)
        if not m:
            continue
        idx=int(m[1],16)
        if idx in reads:
            return False
        try:
            reads[idx]=int(m[2],16 if idx==0x6041 else 10)
        except ValueError:
            return False
    raw=reference[0x6064]
    signed=raw-(1<<32) if raw&(1<<31) else raw
    return (len(reads)==2 and reads[0x6041]==reference[0x6041] and
            abs(reads[0x6064]-signed)<=tolerance)

def observation_timing(producer):
    """Diagnostic-only monitor budget from the observed producer OD."""
    if not 1<=producer<=65535:
        return None
    return 3*producer,3000,max(10,(12*producer+999)//1000)

def batch1_entry_state(lines,node):
    """Separate successful register transport from acceptable disabled entry."""
    values={}
    for line in lines:
        m=re.fullmatch(r"DISCOVERY,(\d+),0x(6040|6041|260E|60FF),0,(\d+),0x([0-9A-Fa-f]{8})",line)
        if not m:
            continue
        idx=int(m[2],16)
        if int(m[1])!=node or idx in values or int(m[3])!=(4 if idx==0x60FF else 2):
            return False,"Invalid or duplicate entry snapshot"
        values[idx]=int(m[4],16)
    if len(values)!=4:
        return False,"Missing entry control/status/alarm/velocity-demand evidence"
    cw,sw,alarm,target=(values[i] for i in (0x6040,0x6041,0x260E,0x60FF))
    detail=f"CW={cw:04X},SW={sw:04X},alarm={alarm:04X},velocity_target={target:08X}"
    if cw not in (0,2) or sw not in (0x0414,0x0434) or alarm not in (0,0x20) or target!=0:
        return False,"Register acquisition passed; disabled entry not established: "+detail
    return True,detail

def d03_selector(case,args):
    if (case["batch"]==1 and getattr(args,"power_state","unknown")=="warm" and case["selector"]!="cold"):
        return "warm-"+case["selector"]
    return case["selector"]

def assess(case, lines):
    """Scope-specific outcome. Never translate acquisition into calibration,
    mapping compliance, or motor release."""
    log = "\n".join(lines)
    def has(s):
        return s in log
    if re.search(r"(?m)^(?:Guru Meditation|assert failed:|abort\(\)|rst:)", log):
        return "FAIL", "Unexpected controller fault/reset"
    for key in ("TEC", "REC", "Bus errors", "RX drops"):
        matches = re.findall(r"(?m)^"+key+r":\s*(\d+)\s*$", log)
        if not matches or any(int(v) != 0 for v in matches):
            return "FAIL", "Nonzero or missing CAN counter: "+key
    if not has("TX blocked: NO") or has("TX blocked: YES"):
        return "FAIL", "TX status not clean"
    diag = re.findall(r"(?m)^TWAI_DIAG,attempts=(\d+),successes=(\d+),failure=([^,]+),callback_drops=(\d+),error_events=(\d+),error_trace_drops=(\d+),", log)
    if not diag or any(int(a)!=int(b) or failure!='NONE' or any(int(v)!=0 for v in (d,e,f)) for a,b,failure,d,e,f in diag):
        return "FAIL", "Missing/unclean transport diagnostics"
    image = case["image"]
    if case["id"]=="2C-entry":
        if case.get("live_power")=="warm" and retained_mode1(lines):
            return "PASS","Exact retained PRE-OP mode1 baseline; the existing inhibited D05 guard remains active"
        if entry_2b_expected(lines):
            return "PASS","J2 default mode1 entry baseline"
        if "D05_DISCOVERY,COMPLETE_READ_ONLY,node=2,state=04,valid=23,total=23,reason=NONE" in lines and all(
                row in lines for row in ("DISCOVERY,2,0x260E,0,2,0x00000020","DISCOVERY,2,0x6060,0,1,0x00000007")):
            return "BLOCKED","D04N left the mode7 watchdog alarm as expected. Cold-restart the motor into disabled mode1; do not restore heartbeat to this entry."
        return "BLOCKED",entry_rejection(lines)
    if case["id"] in CONFIRM_2C or case["id"] in CHAIN_2T:
        if "D05_STARTUP,PASS" not in lines or has("D05_REG_CANCELLED"):
            return "FAIL","Original D05 startup/confirmation incomplete"
        # Keep the active-test snapshot and reporting-window snapshot.
        # RX draining must not mask drops, send frames or lose trace records.
        if (lines.count("CAN_STATUS_BEFORE_TRACE_DUMP")!=1
            or lines.count("CAN_STATUS_AFTER_TRACE_DUMP")!=1
            or len(diag)!=2 or diag[0]!=diag[1]
            or not re.search(r"(?m)^BUFFERED_TRACE,count=[1-9]\d*,overflow=0$",log)):
            return "FAIL","D05 reporting snapshots or retained trace incomplete"
        before=lines.index("CAN_STATUS_BEFORE_TRACE_DUMP")
        after=lines.index("CAN_STATUS_AFTER_TRACE_DUMP")
        if before>=after:
            return "FAIL","D05 reporting snapshots out of order"
        reporting=lines[before+1:after]
        term=[l for l in reporting if l.startswith("D05_TERMINAL_RX,")]
        if len(term)!=1 or not re.fullmatch(r"D05_TERMINAL_RX,result=PASS,heartbeats=[1-9]\d*",term[0]):
            return "FAIL","D05 receive-only terminal reporting not verified"
        seen=re.findall(r"(?m)^FRAME,\d+,TERMINAL_HEARTBEAT,0x702,1,04$", "\n".join(reporting))
        if len(seen)!=int(term[0].rsplit("=",1)[1]) or has("TERMINAL_UNEXPECTED_RX"):
            return "FAIL","D05 terminal heartbeat evidence mismatch"
        for snapshot in (reporting,lines[after+1:]):
            if any(snapshot.count(key)!=1 for key in ("TEC: 0","REC: 0","Bus errors: 0","RX drops: 0","TX blocked: NO")) or sum(l.startswith("TWAI_DIAG,") for l in snapshot)!=1:
                return "FAIL","Missing or duplicated D05 snapshot counters"
        rows=re.findall(r"(?m)^PROFILE,([A-Z_]+),\d+,(\d+),(\d+),(\d+),([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),[0-9A-Fa-f]{8}$",log)
        if case["id"]=="D05-t":
            marker=re.findall(r"(?m)^D05_CONTROL_END,COMPLETE_REGISTER_ONLY,steps=6,cache_ack=1,cache_raw=([0-9A-Fa-f]{8}),alarm_return=1,reason=NONE$",log)
            controls=re.findall(r"(?m)^CONTROL,([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),([0-9A-Fa-f]{8}),([0-9A-Fa-f]{8}),([0-9A-Fa-f]{4}),([0-9A-Fa-f]{4}),([01])$",log)
            if len(marker)!=1 or len(controls)!=6 or [int(x[0],16) for x in controls]!=[0,6,7,15,2,0]:
                return "FAIL","Original six-step D05 control/cache evidence incomplete"
            cache=int(marker[0],16)
            def signed32(n): return n-(1<<32) if n&(1<<31) else n
            for i,(command,cw,sw,alarm,pos,target,vel,current,complete) in enumerate(controls):
                word=int(command,16)
                if (int(cw,16)!=word or int(alarm,16)!=0 or complete!="1"
                    or int(sw,16) not in ((0x0437,) if word in (7,15) else (0x0414,0x0434))
                    or (i and (int(target,16)!=cache or abs(signed32(int(pos,16))-signed32(cache))>64))):
                    return "FAIL","Original controlword/cache guard not met"
            if (len(rows)!=1 or rows[0][0]!="ALARM_RETURN" or rows[0][1:5]!=("0","100","0","0000")
                or int(rows[0][5],16)!=int(controls[-1][2],16) or int(rows[0][6],16)!=0x20
                or not has("D05_PROFILE_END,alarm_write=0,recovery=0,healthy_write=0,alarm_return=1,samples=1,reason=COMPLETE")):
                return "FAIL","Final original watchdog return baseline not verified"
            return "PASS","Original six-step register-only vendor response and watchdog return; no physical enable or stop qualification"
        if any((int(accel),int(vel),cw.upper(),sw.upper())!=(100,0,"0002","0414") for phase,speed,accel,vel,cw,sw,alarm in rows):
            return "FAIL","D05 sampled baseline mismatch"
        if case["id"]=="D05-p":
            expected=["COLD_HEALTHY_BASELINE"]+["COLD_HEALTHY_PROFILE"]*5+["ALARM_RETURN","ALARM_BASELINE"]+["ALARM_PROFILE"]*5+["RECOVERED_BEFORE_WRITE"]+["HEALTHY_PROFILE"]*5+["ALARM_RETURN"]
            if (not has("D05_PROFILE_END,alarm_write=1,recovery=1,healthy_write=1,alarm_return=1,samples=20,reason=COMPLETE")
                or [r[0] for r in rows]!=expected):
                return "FAIL","Original 20-sample cold profile retention incomplete"
            for phase,speed,accel,vel,cw,sw,alarm in rows:
                expected_alarm=0x20 if phase.startswith("ALARM") else 0
                expected_speed=10 if phase in ("COLD_HEALTHY_PROFILE","ALARM_PROFILE","HEALTHY_PROFILE") else 0
                if int(alarm,16)!=expected_alarm or (phase!="COLD_HEALTHY_BASELINE" and int(speed)!=expected_speed):
                    return "FAIL","Profile retention/recovery differs from reviewed J2 behavior"
            return "PASS","20 original profile samples; observed retention and watchdog-associated speed reset reproduced"
        if (not re.search(r"(?m)^D05_RECOVERY_READINESS,PASS_REGISTER_ONLY,alarm_return=1,target_raw=[0-9A-Fa-f]{8},actual_raw=[0-9A-Fa-f]{8},velocity_raw=(?:0000|0001|FFFF),reason=NONE$",log)
            or not has("D05_PROFILE_END,alarm_write=0,recovery=0,healthy_write=0,alarm_return=1,samples=1,reason=COMPLETE")
            or len(rows)!=1 or rows[0][0]!="ALARM_RETURN" or int(rows[0][1])!=0 or int(rows[0][6],16)!=0x20):
            return "FAIL","Original D05 register readiness or final alarm return incomplete"
        return "PASS","Register readiness and final watchdog alarm; no target neutrality or enable authorization"
    if case["id"] in ("D04L","D04M","D04N"):
        cid=case["id"]
        if re.search(r"(?m)^(?:D04[L-N] STOPPED|D04[L-N] CANCELLED|CANCELLED|HOST_SCHEDULE_OVERRUN|FRAME,[^\n]*ORPHAN_SDO)",log):
            return "FAIL","Original watchdog test stopped"
        if cid=="D04L":
            train=re.search(r"(?m)^HEARTBEAT_TRAIN,tx=30,drive_rx=(\d+)$",log)
            elapsed=re.search(r"(?m)^OBSERVED_04,elapsed_since_last_tx_us=(\d+)$",log)
            if (train and int(train[1])>=20 and elapsed and 1900000<=int(elapsed[1])<=3000000
                and has("D04L WATCHDOG_CANDIDATE:") and has("D04L CHARACTERIZATION COMPLETE;")
                and re.search(r"(?m)^SILENCE_OBSERVATION,drive_rx=\d+,observed_04=1$",log)):
                return "PASS","Bounded heartbeat train and watchdog-associated 04 observed; physical stop not qualified"
            return "FAIL","Expected watchdog observation incomplete"
        if cid=="D04M":
            if all(has(marker) for marker in ("ALARM_SNAPSHOT,alarm=0x0020,status=0x0414,control=0x0002,requested_mode=7","D04M POST_READ_STATE,04_OBSERVED","D04M CHARACTERIZATION COMPLETE.")):
                return "PASS","Original stable 04/0020 alarm readback"
            return "FAIL","Original 04/0020 alarm baseline not verified"
        train=re.search(r"(?m)^HEARTBEAT_TRAIN,tx=30,drive_rx=(\d+),mean_us=(\d+),min_us=(\d+),max_us=(\d+)$",log)
        if (train and int(train[1])>=20 and 75000<=int(train[3])<=int(train[2])<=int(train[4])<=125000
            and has("RECOVERY_SNAPSHOT,preop_seen=1,alarm=0x0000")
            and has("D05_PLANNING_SNAPSHOT,")
            and re.search(r"(?m)^AFTER_SILENCE,drive_rx=\d+,relatched=1,alarm=0x0020$",log)
            and has("D04N RECOVERY_OBSERVATION,ALARM_CLEARED_AND_PREOP_OBSERVED")
            and has("D04N WATCHDOG_RETURN,OBSERVED")):
            return "PASS","Inhibited heartbeat recovery and watchdog return; no restart authorization"
        return "FAIL","Original D04N recovery/return evidence incomplete"
    if case["id"]=="2B-entry":
        return ("PASS","Cold J2 entry register baseline; independent inhibition required") if entry_2b_expected(lines) else ("BLOCKED",entry_rejection(lines))
    if case["id"] in CHAIN_2B[1:]:
        cid=case["id"]
        if re.search(r"(?m)^(?:D04[I-K] (?:STOPPED|CANCELLED)|TIMEOUT,|ABORT,|PROFILE_MISMATCH,|FRAME,[^\n]*ORPHAN_SDO)",log):
            return "FAIL","Original "+cid+" state/transaction guard failed"
        if cid=="D04I":
            if not has("PREOP_BASELINE,PASS") or not has("D04I CHARACTERIZATION COMPLETE:"):
                return "FAIL","Original D04I characterization incomplete"
            probes=[l for l in lines if l.startswith("PROBE,")]
            if probes==["PROBE,0x6061,TIMEOUT_250MS","PROBE,0x2620,TIMEOUT_250MS"]:
                return "VENDOR_SPECIFIC","J2 PRE-OP OD timeouts reproduced; actual mode and max position unverified"
            return "REVIEW","Different OD behavior; review before configuration"
        if cid=="D04J":
            if not all(l in lines for l in ("MODE_WRITE_ACK,PASS","D04J REQUESTED_MODE_READBACK,PASS")):
                return "FAIL","Requested mode write/readback incomplete"
            if "D04J ACTUAL_MODE_READBACK,PASS" in lines and "PROBE,0x6061,READ,width=1,value=0x00000007" in lines:
                return "PASS","Requested and actual mode readback verified in this test"
            if "D04J ACTUAL_MODE_READBACK,UNVERIFIED" in lines and "PROBE,0x6061,TIMEOUT_250MS" in lines:
                return "VENDOR_SPECIFIC","Requested mode7 readback PASS; actual mode remains unverified"
            return "REVIEW","Actual mode evidence differs; review before configuration"
        if all(l in lines for l in ("HEARTBEAT_CONFIG_ACK_READBACK,PASS","RPDO4_CONFIG_ACK_READBACK,PASS","D04K CONFIGURATION_READBACK,PASS (11 fields)")):
            return "PASS","Original eleven-field configuration readback; no functional mode or motion claim"
        return "FAIL","Original D04K configuration incomplete"
    if case["id"]=="2A-entry":
        return ("PASS","Reviewed 2A entry register baseline; physical inhibition independent") if entry_2a_expected(lines) else ("FAIL","2A entry baseline not established; no configuration writes permitted")
    if case["id"] in CHAIN_2A and case["id"]!="D04-fast":
        cid=case["id"]
        markers={
            "D04B":("WRITE_ACK,PASS","AFTER,1","D04B CONFIGURATION ACK/READBACK: PASS;"),
            "D04C":("U32_ACK_READBACK,PASS_SAME_VALUE","U16_ACK_READBACK,PASS_100_MS","D04C CONFIGURATION ACK/READBACK: PASS;"),
            "D04D":("PREOP_HEARTBEAT,PASS","PREOP_SDO_READ,PASS","STOPPED_HEARTBEAT,PASS","D04D STATE TRANSITIONS: PASS"),
            "D04E":("SUMMARY,total=0,hb=0,pdo=0,other=0,invalid=0,errors=0","D04E: NO FRAMES OBSERVED."),
            "D04F":("D04F RESULT: NO_SDO_RESPONSE;",),
            "D04G":("SILENT_BASELINE,PASS","PREOP_HEARTBEAT,PASS","PREOP_SDO_AND_BASELINE,PASS","D04G RECOVERY: PASS"),
            "D04H":("CYCLE,1,PASS","CYCLE,2,PASS","CYCLE,3,PASS","D04H REPEATABILITY: PASS"),
        }[cid]
        if re.search(r"(?m)^(?:D04[A-H] (?:STOPPED|BLOCKED|CANCELLED)|FRAME,[^\n]*ORPHAN_SDO)",log):
            return "FAIL","Original state-dependent test stopped"
        if not all(any(line.startswith(marker) for line in lines) for marker in markers):
            return "FAIL","Missing original "+cid+" acceptance evidence"
        if cid=="D04E" and any(int(a)!=0 for a,b,*_ in diag):
            return "FAIL","Unexpected TX in passive STOP observation"
        if cid=="D04F" and (any(int(a)!=1 for a,b,*_ in diag) or re.search(r"(?m)^FRAME,[^\n]*,RX_OBSERVED,",log)):
            return "FAIL","Post-STOP read was not an isolated silent probe"
        if cid=="D04H" and (lines.count("STOP_SILENCE,PASS")!=3 or lines.count("STOP_SDO_NO_RESPONSE,PASS")!=3):
            return "FAIL","Original three STOP/recovery cycles incomplete"
        return "PASS","Original "+cid+" scope only; no physical stop or torque qualification"
    if image == "D01":
        return ("PASS","Backend initialized; no actuator qualification") if has("D01 BACKEND INIT: PASS") else ("FAIL","D01 not passed")
    if image == "D02":
        return ("PASS","Original D02 acquisition; same-drive cross-read consistency" if any(l.startswith("HOST_REFERENCE,PASS,") for l in lines) else "Original D02 acquisition and operator reference comparison") if re.search(r"(?m)^D02 COMMUNICATION: PASS\s*$",log) else ("FAIL","Original D02 acceptance not met")
    if image == "D03":
        if not re.search(r"(?m)^D03 ACQUISITION: PASS\s*$",log):
            return "FAIL","Original D03 acquisition failed or stopped"
        if case["id"]=="D03-recover":
            if ("D03_RECOVER_END,COMPLETE_READ_ONLY,valid=8,expected_timeout_errors=1" not in lines
                or not re.search(r"(?m)^SUMMARY,valid=8,optional_unsupported=0,errors=1,tpdo_seen=0,",log)
                or any(int(a)!=9 or int(b)!=9 for a,b,*_ in diag)):
                return "FAIL","Original timeout isolation/recovery count mismatch"
        if "D03 DEFAULT MAP CHECK: MISMATCH" in log:
            return "REVIEW","Acquisition passed; mapping discrepancy requires comparison"
        if any("optional_unsupported=" in l and not "optional_unsupported=0," in l for l in lines):
            return "REVIEW","Acquisition passed; explicit optional unsupported response(s)"
        watchdog=[l for l in lines if l.startswith("REG_D03_WATCHDOG,")]
        if watchdog:
            if case["batch"]!=1 or any(not re.fullmatch(r"REG_D03_WATCHDOG,READ_ONLY,sw=(0414|0434),alarm=0020",l) for l in watchdog):
                return "FAIL","Unexpected watchdog-policy evidence"
            if case["id"]=="D03-p":
                return "REVIEW","Read-only preflight captured with watchdog alarm 0x20; readiness not established"
            return "PASS","Read-only acquisition; watchdog alarm 0x20 retained; no drive readiness inferred"
        return "PASS","Acquisition only; compare raw OD/mapping to 2A"
    if image == "D05D":
        matches=re.findall(r"(?m)^D05_DISCOVERY,COMPLETE_READ_ONLY,node=(\d+),state=(05|7F|04),valid=23,total=23,reason=NONE\s*$",log)
        rows=re.findall(r"(?m)^DISCOVERY,(\d+),0x[0-9A-Fa-f]{4},\d+,\d+,0x[0-9A-Fa-f]{8}\s*$",log)
        if len(matches)==1 and len(rows)==23 and all(n==matches[0][0] for n in rows):
            return "PASS","Original 23-register discovery complete; raw configuration only"
        return "FAIL","Original D05 discovery incomplete"
    if image == "D06C":
        if re.search(r"(?m)^D06_REFERENCE,CAPTURE_COMPLETE_REVIEW_REQUIRED,samples=16,.*trace_overflow=0\s*$",log):
            return "REVIEW","16 samples acquired; independent angle and scaling not qualified"
        return "FAIL","Original D06 reference capture incomplete"
    if image == "D04":
        if not has("D04: REVIEW REQUIRED"):
            return "FAIL","D04 did not finish original observation"
        if not re.search(r"(?m)^SUMMARY,hb=\d+,intervals=\d+,fb=\d+,malformed=\d+,.*latch=0x[0-9A-Fa-f]+",log):
            return "FAIL","Missing freshness summary"
        return "REVIEW","Original D04 requires timing/counter and controlled loss/return review"
    return "BLOCKED","Unimplemented automated assessment"

def known_od_timeout(case, lines, joint, node):
    """Opt-in J2 characterization only. Never change the original FAIL.
    Require exact expected terminal read, original counts, clean diagnostics,
    and same-driver passive quarantine before another independent probe."""
    if (joint,node)!=(2,2):
        return False
    expected={"D03-s":("2620",0,30,29),"D03-mode":("6061",0,3,2),
              "D03-limit":("2620",0,3,2),"D03-abort":("1018",5,4,3),"D03-modes":("6502",0,4,3)}.get(case["id"])
    if expected is None or assess(case,lines)!=("FAIL","Original D03 acquisition failed or stopped"):
        return False
    idx,sub,seq,good=expected
    rows=[l.split(",") for l in lines if l.startswith("OBJECT,") and not l.startswith("OBJECT,seq,")]
    if len(rows)!=seq or any(len(row)<7 for row in rows):
        return False
    if any(row[1]!=str(i+1) or row[2]!="2" or row[6]!="OK" for i,row in enumerate(rows[:-1])):
        return False
    last=rows[-1]
    if last[1]!=str(seq) or last[2]!="2" or last[3].upper()!="0X"+idx or last[4]!=str(sub) or last[6]!="TIMEOUT":
        return False
    log="\n".join(lines)
    if case["id"] in ("D03-abort","D03-modes"):
        expected_rows=[("6041","0414"),("260E","0000"),("1018","0331") if case["id"]=="D03-abort" else ("6060","0007")]
        if any(len(row)<10 or row[3].upper()!="0X"+obj or row[4]!=("1" if obj=="1018" else "0")
               or row[9].upper()!="0X"+val.zfill(8) for row,(obj,val) in zip(rows,expected_rows)):
            return False
        if not re.search(r"(?m)^NMT_OBSERVED,hb_count=[1-9]\d*,last_state=0x7F$",log) or not re.search(r"(?m)^SUMMARY,valid=3,optional_unsupported=0,errors=1,tpdo_seen=0,",log):
            return False
    if not re.search(r"(?m)^SUMMARY,valid="+str(good)+r",optional_unsupported=0,errors=1,",log):
        return False
    marker=f"REG_OD_TIMEOUT_QUARANTINE,index={idx},seq={seq},good={good},result=PASS_RECEIVE_ONLY"
    if lines.count(marker)!=1 or re.search(r"ORPHAN_SDO|REG_UNEXPECTED_|BLOCKED:",log):
        return False
    diag=re.findall(r"(?m)^TWAI_DIAG,attempts=(\d+),successes=(\d+),",log)
    return bool(diag) and all(int(a)==seq and int(b)==seq for a,b in diag)

def independent_read_failure(case, lines, node):
    """Allow only a completed, correlated OD rejection in an independent
    read-only probe. Caller must already have verified the Batch 1 entry.
    No unknown timeouts, backend faults, alarm changes or stateful writes.
    The original FAIL remains a FAIL; no retry of the failed test.
    """
    if case.get("batch")!=1 or case.get("image")!="D03" or case.get("id") in ("D03-cold","D03-p"):
        return False
    if assess(case,lines)!=("FAIL","Original D03 acquisition failed or stopped"):
        return False
    if lines.count("State: 0")!=1 or lines.count("D03 ACQUISITION: FAIL/STOPPED")!=1:
        return False
    log="\n".join(lines)
    if re.search(r"ORPHAN_SDO|REG_UNEXPECTED_|BLOCKED:|REG_STATUS_CHANGED|REG_ALARM_CHANGED|DRIVE_ALARM|ALARM_CODE_NONZERO",log):
        return False
    rows=[l.split(",") for l in lines if l.startswith("OBJECT,") and not l.startswith("OBJECT,seq,")]
    if len(rows)<3 or any(len(r)!=14 or r[1]!=str(i+1) or r[2]!=str(node) for i,r in enumerate(rows)):
        return False
    if any(r[6]!="OK" for r in rows[:-1]) or rows[-1][6]!="ABORT":
        return False
    # Baseline must have been observed in this probe, not assumed from an
    # earlier test. Accept only the previously reviewed disabled patterns.
    def raw(index):
        matches=[r[9].upper() for r in rows[:-1] if r[3].upper()=="0X"+index and r[4]=="0"]
        return matches[0] if len(matches)==1 else ""
    if raw("6041") not in ("0X00000414","0X00000434") or raw("260E") not in ("0X00000000","0X00000020"):
        return False
    last=rows[-1]
    try:
        index,sub,abort=int(last[3],16),int(last[4]),int(last[13],16)
        payload=bytes.fromhex(last[8])
    except ValueError:
        return False
    if index in (0x6040,0x6041,0x260E,0x2615,0x60FF) or not 0<=index<=65535 or not 0<=sub<=255:
        return False
    if abort not in (0x06020000,0x06090011):
        return False
    if payload!=bytes((0x80,index&255,index>>8,sub))+abort.to_bytes(4,"little"):
        return False
    if len(re.findall(r"(?m)^SUMMARY,valid="+str(len(rows)-1)+r",optional_unsupported=0,errors=1,",log))!=1:
        return False
    diag=re.findall(r"(?m)^TWAI_DIAG,attempts=(\d+),successes=(\d+),",log)
    if diag!=[(str(len(rows)),str(len(rows)))]:
        return False
    # Require the matching observed response on this node, not merely a
    # parsed status string. The normal between-test ESP reset is unchanged.
    return len(re.findall(r"(?mi)^FRAME,"+str(len(rows))+r",\d+,RX_OBSERVED,0x"+format(0x580+node,"03x")+r",8,"+last[8]+r"$",log))==1

def stop_silence_candidate(lines, historical=False):
    """Original D04D FAIL remains in the log. Only the exact observed J2
    STOP outcome is eligible for the original post-STOP diagnostics."""
    case=next(c for c in CASES if c["id"]=="D04D")
    if assess(case,lines)!=("FAIL","Original state-dependent test stopped"):
        return False
    if lines.count("PREOP_HEARTBEAT,PASS")!=1 or lines.count("PREOP_SDO_READ,PASS")!=1:
        return False
    log="\n".join(lines)
    if re.search(r"(?m)ORPHAN_SDO|^TIMEOUT,|^ABORT,",log):
        return False
    nmt=re.findall(r"(?m)^FRAME,\d+,(NMT_TX_REQUEST|NMT_TX_DONE_OBSERVED),0x000,2,([0-9A-Fa-f]{4})\s*$",log)
    if nmt!=[("NMT_TX_REQUEST","8002"),("NMT_TX_DONE_OBSERVED","8002"),("NMT_TX_REQUEST","0202"),("NMT_TX_DONE_OBSERVED","0202")]:
        return False
    diag=re.findall(r"(?m)^TWAI_DIAG,attempts=(\d+),successes=(\d+),",log)
    if diag!=[("16","16")]:
        return False
    done=next(i for i,l in enumerate(lines) if re.fullmatch(r"FRAME,\d+,NMT_TX_DONE_OBSERVED,0x000,2,0202",l))
    tail=lines[done+1:]
    if tail.count("STATE_EXPECTED,0x04,consecutive=0,tpdo_seen=0")!=1 or any(l.startswith("FRAME,") for l in tail):
        return False
    if historical:
        # Older D04D did not count all RX frames. Require separate E/F
        # acceptance evidence before the recovery phase; not silence proof.
        return not any(l.startswith("STOP_OBSERVATION_COMPLETE,") and l!="STOP_OBSERVATION_COMPLETE,total=0" for l in tail)
    return tail.count("STOP_OBSERVATION_COMPLETE,total=0")==1

def reviewed_stop_evidence(command_folder, observation_folder):
    """Verify the actual local logs from the two explicitly selected runs."""
    root=(ROOT/"regression-results").resolve()
    first,second=command_folder.resolve(),observation_folder.resolve()
    for folder,phase in ((first,"2A"),(second,"2A-observe")):
        if folder.parent!=root or not re.fullmatch(r"J2_node2_\d{8}T\d{6}Z",folder.name):
            raise ValueError("Select original J2 regression-results directories")
        meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
        if (meta.get("joint"),meta.get("node"),str(meta.get("model","")).upper(),meta.get("batch"),meta.get("phase"))!=(2,2,"M8025B",2,phase) or meta.get("tracked_changes") or meta.get("power_state") not in ("warm","cold"):
            raise ValueError("Prior run identity or clean-state provenance mismatch")
        if phase=="2A-observe" and meta.get("power_state")!="warm":
            raise ValueError("Prior observation did not retain motor power")
    if first.name>=second.name:
        raise ValueError("STOP observation must follow its command run")
    if not stop_silence_candidate((first/"D04D.log").read_text(encoding="utf-8").splitlines(),historical=True):
        raise ValueError("Original STOP command log does not match reviewed J2 discrepancy")
    for cid in OBSERVE_2A:
        case=next(c for c in CASES if c["id"]==cid)
        if assess(case,(second/(cid+".log")).read_text(encoding="utf-8").splitlines())[0]!="PASS":
            raise ValueError(cid+" observation criteria not met")
    return {"command":str(first),"observation":str(second)}

def entry_2a_expected(lines, warm_mode7=False, alarm_mode1=False, retained=False):
    """Verify exact original 23-register discovery, not a guessed state."""
    state="04" if alarm_mode1 else "7F" if warm_mode7 or retained else "05"
    if lines.count(f"D05_DISCOVERY,COMPLETE_READ_ONLY,node=2,state={state},valid=23,total=23,reason=NONE")!=1:
        return False
    od=(
        (0x2615,0,2),(0x6040,0,2),(0x6041,0,2),(0x260E,0,2),
        (0x6060,0,1),(0x1017,0,2),(0x1016,0,1),(0x1016,1,4),
        (0x6064,0,4),(0x607A,0,4),(0x606C,0,2),(0x6078,0,2),
        (0x6079,0,2),(0x6081,0,4),(0x6083,0,4),(0x60FF,0,4),
        (0x260A,0,2),(0x260B,0,2),(0x261C,0,2),
        (0x1403,1,4),(0x1403,2,1),(0x1803,1,4),(0x1803,2,1))
    rows=re.findall(r"(?m)^DISCOVERY,2,0x([0-9A-Fa-f]{4}),(\d+),(\d+),0x([0-9A-Fa-f]{8})\s*$","\n".join(lines))
    if len(rows)!=len(od):
        return False
    if tuple((int(i,16),int(s),int(w)) for i,s,w,v in rows)!=od:
        return False
    values={(int(i,16),int(s)):int(v,16) for i,s,w,v in rows}
    expected={(0x2615,0):2,(0x6040,0):2,(0x6041,0):0x0414,
              (0x260E,0):0,(0x6060,0):1,(0x1017,0):1000,
              (0x1016,0):1,(0x1016,1):0x007F07D0,
              (0x60FF,0):0,(0x260A,0):32768,(0x260B,0):8192,
              (0x1403,1):0x502,(0x1803,1):0x482,(0x1803,2):255}
    if warm_mode7:
        expected.update({(0x6060,0):7,(0x1017,0):100,(0x1403,2):1,(0x607A,0):0,(0x261C,0):0})
    if alarm_mode1:
        expected.update({(0x260E,0):0x20,(0x1017,0):100,(0x6081,0):0,(0x6083,0):100,(0x1403,2):255,(0x261C,0):0})
    if retained:
        expected.update({(0x1017,0):100,(0x1403,2):1,(0x607A,0):0,(0x261C,0):0,
                         (0x6081,0):1500,(0x6083,0):100})
    return (all(values[k]==v for k,v in expected.items()) and
            values[(0x1403,2)] in (1,255) and
            values[(0x606C,0)] in (0,1,65535) and
            324*327<=values[(0x6079,0)]*10<=396*327)

def entry_2b_expected(lines):
    return (entry_2a_expected(lines) and
            "DISCOVERY,2,0x1403,2,1,0x000000FF" in lines and
            "DISCOVERY,2,0x607A,0,4,0x00000000" in lines and
            "DISCOVERY,2,0x261C,0,2,0x00000000" in lines)


def retained_mode1(lines):
    return entry_2a_expected(lines,retained=True)


def entry_rejection(lines):
    if retained_mode1(lines):
        return ("Live inhibited PRE-OP retained mode1: 1017=100 ms, 1403:02=1; "
                "cold 2B requires 05, 1000 ms and type 255. No state change sent")
    snapshot=[line for line in lines if line.startswith(("D05_DISCOVERY,","DISCOVERY,2,0x1017,",
                                                          "DISCOVERY,2,0x1403,2,","DISCOVERY,2,0x6060,"))]
    return "Entry prerequisite mismatch; no state change sent. " + "; ".join(snapshot)

def reviewed_2b_resume(folder):
    folder=folder.resolve()
    if folder.parent!=(ROOT/"regression-results").resolve() or not re.fullmatch(r"J2_node2_\d{8}T\d{6}Z",folder.name):
        raise ValueError("Select the original J2 2B-config evidence directory")
    meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    if (meta.get("joint"),meta.get("node"),meta.get("batch"),meta.get("power_state"))!=(2,2,2,"cold") or meta.get("phase") not in ("2B-config","2B-full"):
        raise ValueError("Prior 2B configuration provenance mismatch")
    validate_j2_checkpoint(folder,meta,CHAIN_2B)
    for cid in CHAIN_2B:
        case=next(c for c in CASES if c["id"]==cid)
        verdict=assess(case,(folder/(cid+".log")).read_text(encoding="utf-8").splitlines())[0]
        if verdict!="PASS" and not (cid in ("D04I","D04J") and verdict=="VENDOR_SPECIFIC"):
            raise ValueError("Prior configuration evidence rejected: "+cid)
    if meta.get("phase")=="2B-full":
        # Only resume this exact early interruption: completed configuration,
        # known read-only abort timeout, no subsequent state-changing probes.
        with (folder/"results.csv").open(newline="",encoding="utf-8") as stream:
            rows=list(csv.DictReader(stream))
        by_id={r["test_id"]:r for r in rows}
        if len(by_id)!=len(rows) or any((r["joint"],r["node"],r["batch"],r["revision"])!=("2","2","2",meta["revision"]) for r in rows):
            raise ValueError("Partial 2B result identity mismatch")
        abort_case=next(c for c in CASES if c["id"]=="D03-abort")
        verify_manifest(folder,meta,("D03-abort",))
        if not known_od_timeout(abort_case,(folder/"D03-abort.log").read_text(encoding="utf-8").splitlines(),2,2):
            raise ValueError("Partial 2B abort evidence rejected")
        if any(by_id.get(cid,{}).get("status")!="NOT RUN" or (folder/(cid+".log")).exists() for cid in TAIL_2B[1:]):
            raise ValueError("Later 2B probe already attempted; early resume not applicable")
    return {"folder":str(folder),"revision":meta["revision"]}

def reviewed_2c_resume(folder):
    folder=folder.resolve()
    if folder.parent!=(ROOT/"regression-results").resolve() or not re.fullmatch(r"J2_node2_\d{8}T\d{6}Z",folder.name):
        raise ValueError("Select the original J2 completed 2B tail evidence")
    meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    if ((meta.get("joint"),meta.get("node"),meta.get("batch"))!=(2,2,2) or
            (meta.get("phase"),meta.get("power_state")) not in (("2B-tail","warm"),("2B-full","cold"))):
        raise ValueError("Prior watchdog run provenance mismatch")
    validate_j2_checkpoint(folder,meta,TAIL_2B)
    for cid in TAIL_2B:
        case=next(c for c in CASES if c["id"]==cid)
        lines=(folder/(cid+".log")).read_text(encoding="utf-8").splitlines()
        if assess(case,lines)[0]!="PASS" and not (cid in ("D03-abort","D03-modes") and known_od_timeout(case,lines,2,2)):
            raise ValueError("Prior watchdog evidence rejected: "+cid)
    return {"folder":str(folder),"revision":meta["revision"]}

def reviewed_control_resume(folder):
    folder=folder.resolve()
    if folder.parent!=(ROOT/"regression-results").resolve() or not re.fullmatch(r"J2_node2_\d{8}T\d{6}Z",folder.name):
        raise ValueError("Select original J2 completed D05 profile/readiness run")
    meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    if (meta.get("joint"),meta.get("node"),meta.get("batch"),meta.get("phase"))!=(2,2,2,"2C-profile") or meta.get("power_state") not in ("cold","warm"):
        raise ValueError("Prior D05 profile/readiness provenance mismatch")
    validate_j2_checkpoint(folder,meta,CHAIN_2C)
    for cid in CHAIN_2C:
        case=next(c for c in CASES if c["id"]==cid)
        if assess({**case,"live_power":meta["power_state"]},(folder/(cid+".log")).read_text(encoding="utf-8").splitlines())[0]!="PASS":
            raise ValueError("Prior D05 evidence rejected: "+cid)
    return {"folder":str(folder),"revision":meta["revision"]}

def validate_j2_checkpoint(folder, metadata, ids):
    provenance=git_provenance(ROOT)
    if not PROFILES[2].is_j2_reference(2,str(metadata.get("model",""))) or any(
            metadata.get(key)!=provenance[key] for key in ("revision","source_sha256")):
        raise ValueError("Warm continuation requires evidence from the same source and reviewed J2 unit")
    verify_manifest(folder,metadata,ids)


def fast_heartbeat_expected(lines):
    """Only the known J2 idle TPDO4 absence is eligible for an explicit
    local review checkpoint. No automatic advancement from a REVIEW."""
    log="\n".join(lines)
    if "PRODUCER_MS,100" not in lines or "MONITOR_START,heartbeat_ms=300,feedback_ms=3000,duration_s=10" not in lines:
        return False
    m=re.search(r"(?m)^SUMMARY,hb=(\d+),intervals=(\d+),fb=0,malformed=0,hb_loss=0,hb_return=0,fb_loss=1,fb_return=0,latch=0x02\s*$",log)
    timing=re.search(r"(?m)^HB_INTERVAL_US,min=(\d+),mean=(\d+),max=(\d+)\s*$",log)
    if not m or not timing:
        return False
    n,gaps=map(int,m.groups())
    lo,mean,hi=map(int,timing.groups())
    hb=re.findall(r"(?m)^HEARTBEAT,(\d+),\d+,0x([0-9A-Fa-f]{2})\s*$",log)
    return (n>=11 and gaps==n-1 and len(hb)==n and
            all(i==str(k+1) and state=="05" for k,(i,state) in enumerate(hb)) and
            80000<=lo<=mean<=hi<=120000 and
            not re.search(r"HB_TRACE_TRUNCATED|HB_TIMEOUT|HB_RETURN",log))

def read_only_resume(folder, metadata, cases):
    folder=folder.resolve()
    if folder.parent!=(ROOT/"regression-results").resolve():
        raise ValueError("Resume must reference an existing regression-results directory")
    prior=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    fields=("joint","node","batch","power_state","model","revision","source_sha256")
    if not prior.get("source_sha256") or any(metadata[k]!=prior.get(k) for k in fields):
        raise ValueError("Read-only resume requires matching joint, node, startup and source provenance")
    report=json.loads((folder/"report.json").read_text(encoding="utf-8"))
    excluded={"D05-d","D02","D03-cold","D06-c","D04"}
    eligible={case["id"]:case for case in cases if case["mode"]=="AUTO" and case["id"] not in excluded}
    reuse={row["test_id"] for row in report["tests"] if row["verdict"]=="PASS" and row["test_id"] in eligible}
    verify_manifest(folder,prior,reuse,dict.fromkeys(reuse,"PASS"))
    verify_manifest(folder,prior,("PROD-identity",),{"PROD-identity":"PASS"},
                    {"PROD-identity":folder/"DPROD.log"})
    for cid in sorted(reuse):
        if assess(eligible[cid],(folder/(cid+".log")).read_text(encoding="utf-8").splitlines())[0]!="PASS":
            raise ValueError("Prior test no longer satisfies its acceptance criterion: "+cid)
    return folder,reuse


def production_identity_record(path):
    return tuple(line.split(",")[2:5] for line in path.read_text(encoding="utf-8").splitlines()
                 if line.startswith("PROD_SDO,1018,"))


class Bench(SerialSession):
    def __init__(self, port, log, joint, node, version="1", raw=None):
        super().__init__(port,log,raw)
        self.ready=f"REG_READY,version={version},joint={joint},node={node}"

    def wait_ready(self, require_sw_reset=False):
        end=time.monotonic()+20
        saw_sw_reset=False
        while True:
            l=self.line(end)
            if require_sw_reset:
                if l.startswith(("Guru Meditation","assert failed:","abort()")):
                    raise RuntimeError("Controller fault during 2A restart")
                if l.startswith("rst:"):
                    if saw_sw_reset or not re.match(r"^rst:0xc(?:\s|$|\()",l):
                        raise RuntimeError("Unexpected 2A reset reason: "+l)
                    saw_sw_reset=True
            if l==self.ready:
                if require_sw_reset and not saw_sw_reset:
                    raise RuntimeError("2A software reset evidence missing")
                self.strict_encoding=True
                return
            if l.startswith("REG_READY,"):
                raise RuntimeError("Wrong firmware version, joint or node: "+l)

    def restart(self):
        self.send("NEXT")
        deadline=time.monotonic()+10
        while True:
            l=self.line(deadline)
            if l=="REG_RESTART":
                break
            if l.startswith(("REG_READY,","rst:","Guru Meditation","assert failed:","REG_REJECTED")):
                raise RuntimeError("Uncommanded reset before requested restart")
        self.wait_ready(require_sw_reset=True)

    def run(self, case, args):
        image=case["image"]
        self.send(image)
        end=time.monotonic()+10
        while True:
            l=self.line(end)
            if l=="REG_BEGIN,"+image:
                break
            if l.startswith("REG_REJECTED"):
                raise RuntimeError("Firmware rejected test selection")
            if l.startswith(("rst:","Guru Meditation","assert failed:","abort()")):
                raise RuntimeError("Unexpected reset/fault before test dispatch")
        lines=[]
        sent=set()
        end=time.monotonic()+max(180, (args.observe_seconds or 0)+60)
        def once(name,value):
            if name in sent:
                raise RuntimeError("Repeated unexpected console prompt: "+name)
            self.send(str(value))
            sent.add(name)
        while True:
            l=self.line(end)
            if l=="REG_RETURNED,"+image:
                return lines
            if l.startswith(("REG_READY,","rst:","Guru Meditation","assert failed:","abort()")):
                raise RuntimeError("Unexpected firmware reset/fault during "+case["id"])
            lines.append(l)
            if image=="D02":
                if l.startswith("Enter r to run once"):
                    once("run","r")
                if l.startswith("Compare initial values with current 2A reference"):
                    # This is the original human comparison gate, not replaced
                    # with a guessed position or a canned confirmation.
                    reference=getattr(args,"d02_reference",None)
                    if reference and case["id"]=="D02":
                        match=reference_matches(lines,reference)
                        evidence="HOST_REFERENCE,"+("PASS" if match else "FAIL")+",source=D05-d,tolerance_raw=8,not_physical_calibration"
                        lines.append(evidence)
                        self.log.write(evidence+"\n")
                        print(evidence)
                        once("compare","c" if match else "x")
                    else:
                        reply=input("Compare the displayed position/status to your 2A reference. Enter c only if they agree: ").strip()
                        once("compare","c" if reply=="c" else "x")
                    end=time.monotonic()+180
            elif image=="D03":
                if l.startswith("Enter confirmed node ID"):
                    once("node",args.node)
                if l.startswith(f"Node {args.node}. Enter r for production PDO4"):
                    once("selector",d03_selector(case,args))
            elif case["id"]=="D05-t" and "Type T then Enter only to authorize this test." in l:
                answer=input("Verify continuous physical torque inhibition effective even with drive power applied and logical enable. A cutoff alone is insufficient. Enter T only if independently verified: ").strip()
                once("control","T" if answer=="T" else "x")
                end=time.monotonic()+180
            elif case["id"] in (CONFIRM_2A | CONFIRM_2B | CONFIRM_2C) and ("Type r then Enter to confirm." in l or "Type r then Enter only" in l):
                answer="r"
                if not getattr(args,"authorized_phase",False) or case["id"]=="D04G":
                    answer=input(f"{case['id']}: verify independent inhibition and unchanged motor power. Enter r to authorize: ").strip()
                once("run","r" if answer=="r" else "x")
                end=time.monotonic()+180
            elif image=="D04":
                if l.startswith("Confirmed node ID"):
                    once("node",args.node)
                elif l.startswith("Approved heartbeat timeout in ms:"):
                    once("hb",args.hb_timeout)
                elif l.startswith("Approved feedback timeout in ms:"):
                    once("fb",args.feedback_timeout)
                elif l.startswith("Observation duration seconds"):
                    once("duration",args.observe_seconds)
                elif l.startswith("Enter r to confirm prerequisites"):
                    once("run","r")

def main(argv=None, *, authorized_phase=False):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--batch",type=int,choices=range(1,5))
    p.add_argument("--plan",action="store_true",help="List complete inventory, no build or serial access")
    p.add_argument("--check",action="store_true",help="Run offline runner tests only; no build or serial access")
    p.add_argument("--review-log",type=Path,help="Offline Batch 4 motion log assessment only; no hardware access")
    p.add_argument("--qualify-j2",action="store_true",help="Consolidate J2 captures offline")
    p.add_argument("--since",help="UTC evidence cutoff for --qualify-j2 (YYYYMMDDTHHMMSSZ)")
    p.add_argument("--observation",type=Path,help="Independent normal-stop measurement record for --qualify-j2")
    p.add_argument("--fault-observation",type=Path,help="Attended physical fault-stop evidence")
    p.add_argument("--restart-observation",type=Path,help="Attended inhibited restart evidence")
    p.add_argument("--motion-observation",type=Path,action="append",default=[],help="Independent position, velocity or streaming measurement record")
    p.add_argument("--motion-step",choices=("position","velocity","stream"),help="One reviewed attended J2 Batch 4 phase")
    p.add_argument("--motion-profile",type=Path,help="Reviewed fixture and transport record for --motion-step")
    p.add_argument("--motion-template",choices=("position","velocity","stream"),help="Print an unapproved motion profile template offline")
    p.add_argument("--export-zip",type=Path,help="Create a new offline J2 evidence ZIP")
    p.add_argument("--phase-result",type=Path,help=argparse.SUPPRESS)
    p.add_argument("--remaining-j2",action="store_true",help="Batch 2 cold mapping audit and 2B/2C chain, skipping completed 2A")
    p.add_argument("--resume-from",type=Path,help="Continue Batch 2 from a reviewed configuration or watchdog run; follow the required power checkpoint")
    p.add_argument("--phase",choices=("2A","2A-observe","2A-recover","2B-config","2B-full","2B-tail","2C-profile","2C-control","2C-remaining"),help="J2 reviewed state-dependent regression phase")
    p.add_argument("--stop-command-evidence",type=Path,help="Original 2A run directory containing D04D.log")
    p.add_argument("--stop-observation-evidence",type=Path,help="Subsequent 2A-observe run directory containing D04E/F logs")
    p.add_argument("--joint",type=int,choices=range(1,7))
    p.add_argument("--node",type=int,choices=range(1,127))
    p.add_argument("--model",help="Actual nameplate or reviewed model designation")
    p.add_argument("--supply-v",type=float,help="Measured motor supply voltage in volts")
    p.add_argument("--run",action="store_true",help="Select the entire batch directly; physical checkpoints still apply")
    p.add_argument("--offline",choices=("host","esp32","isolated"),help="Batch 3 host, disconnected ESP32, or isolated transceiver tests")
    p.add_argument("--port",default="COM3")
    p.add_argument("--build-dir",type=Path,help="Short absolute build directory; defaults to a checkout-specific folder in the OS temp directory")
    select=p.add_mutually_exclusive_group()
    select.add_argument("--start",help="Start at an explicit inventory ID after reviewing prior stop; no previous PASS inferred")
    select.add_argument("--only",help="Execute exactly one automated test; no other case is run")
    p.add_argument("--power-state",type=str.lower,choices=("cold","warm","unknown"),default="unknown",help="Operator-observed motor power history; cold only after actual motor power cycle with no intervening configuration changes")
    p.add_argument("--continue-known-od-timeouts",action="store_true",help="J2/node2 only: retain FAIL after exact known terminal OD timeout and clean receive-only quarantine; continue independent read-only probes")
    p.add_argument("--hb-timeout",type=int)
    p.add_argument("--feedback-timeout",type=int)
    p.add_argument("--observe-seconds",type=int)
    args=p.parse_args(argv)
    args.authorized_phase=authorized_phase
    if args.motion_template:
        from motion_profile import template
        try:
            print(json.dumps(template(ROOT,args.motion_template),indent=2))
        except (OSError,ValueError) as exc:
            p.error(str(exc))
        return 0
    if bool(args.motion_step)!=bool(args.motion_profile) or (args.motion_step and args.batch!=4):
        p.error("Use --batch 4 with both --motion-step and --motion-profile")
    if args.remaining_j2 and (args.batch!=2 or args.power_state!="cold" or args.phase or
                              args.only or args.resume_from or args.start or args.offline):
        p.error("--remaining-j2 requires --batch 2 --power-state cold and a fresh, grouped campaign")
    if args.qualify_j2:
        if args.batch or args.phase or args.review_log or args.check or args.plan or args.resume_from or args.only or args.start or args.run or args.offline:
            p.error("--qualify-j2 is an exclusive offline operation")
        from j2_qualification import BASELINE, consolidate
        since=args.since or BASELINE
        try:
            datetime.datetime.strptime(since,"%Y%m%dT%H%M%SZ")
            return consolidate(ROOT,CASES,assess,since=since,observation=args.observation,export=args.export_zip,
                               fault_observation=args.fault_observation,restart_observation=args.restart_observation,
                               motion_observations=args.motion_observation)
        except (OSError,ValueError,KeyError) as exc:
            p.error(str(exc))
    if args.observation or args.fault_observation or args.restart_observation or args.motion_observation or args.export_zip or args.since:
        p.error("Evidence grouping and export options require --qualify-j2")
    if args.offline:
        if args.batch not in (None,3) or args.only or args.start or args.resume_from or args.phase:
            p.error("--offline selects a separate Batch 3 scope")
        args.batch=3
        args.joint=args.joint or 2
        args.node=args.node or 2
    choosing=not (args.plan or args.check or args.review_log or args.run or args.phase or args.only or args.start or args.offline)
    if args.batch is None:
        if args.plan or args.check or args.start or args.only:
            args.batch=1
        elif args.review_log:
            args.batch=4
        elif args.phase or args.resume_from:
            args.batch=2
        else:
            try:
                args.batch=int(input("Select batch (1–4): ").strip())
            except (EOFError,ValueError):
                p.error("Invalid batch")
            if args.batch not in range(1,5):
                p.error("Invalid batch")
    cases=[c for c in CASES if c["batch"]==args.batch]
    if args.review_log is not None:
        if args.batch!=4 or args.check or args.plan or args.phase or args.start or args.only or args.resume_from or args.phase_result:
            p.error("--review-log is an exclusive offline Batch 4 operation")
        from batch4_evidence import review_file
        try:
            return review_file(args.review_log)
        except OSError as exc:
            p.error(str(exc))
    if args.check:
        return subprocess.run([sys.executable,str(Path(__file__).with_name("test_regression_runner.py"))],cwd=ROOT).returncode
    if args.plan:
        if args.remaining_j2:
            ordered=("D08-a",)+CHAIN_2B_FULL+CHAIN_2C+CHAIN_2T
            by_id={case["id"]:case for case in cases}
            cases=[by_id[cid] for cid in ordered]
        for c in cases:
            print(f'{c["id"]:24} {c["mode"]:8} {c["scope"]} | {c["reason"]}')
            if c.get("stage"):
                print(f'  Stage: {c["stage"]} | Entry: {c["entry"]} | Exit: {c["exit"]} | Power: {c["power"]}')
        return 0
    # Common profile selection. Joint and CAN address are different concepts.
    # J2/node2 is the only confirmed default. Other joints require real node ID.
    if args.joint is None and args.phase in (None,"2C-remaining"):
        try: args.joint=int(input("Select physical joint J1-J6 (1..6): "))
        except ValueError: p.error("Invalid joint")
    if args.joint is not None and not 1<=args.joint<=6:
        p.error("Invalid joint")
    if args.node is None and args.joint is not None:
        try: args.node=int(input("Confirmed actual CAN node (1..126): "))
        except ValueError: p.error("Invalid CAN node")
    if args.node is not None and not 1<=args.node<=126:
        p.error("Invalid CAN node")
    if args.power_state=="unknown" and args.phase is None and not args.only and not args.start and not args.offline and not args.motion_step:
        answer=input("Actual startup history: cold or warm? ").strip().lower()
        if answer not in ("cold","warm"): p.error("Enter cold or warm")
        args.power_state=answer
    if choosing and input(f"J{args.joint}, CAN node {args.node}, Batch {args.batch}, {args.power_state.upper()}. Enter r to run the batch: ").strip().lower()!="r":
        return 2
    if args.batch==4:
        if (args.phase or args.start or args.only or args.resume_from or args.stop_command_evidence
            or args.stop_observation_evidence or args.phase_result or args.continue_known_od_timeouts
            or any(x is not None for x in (args.hb_timeout,args.feedback_timeout,args.observe_seconds))):
            p.error("Batch 4 uses its reviewed campaign; no isolated phase flags")
        from batch4_campaign import run_batch4,run_reviewed_motion
        if args.motion_step:
            if (args.joint,args.node)!=(2,2):
                p.error("Reviewed motion currently supports J2/node 2 only")
            return run_reviewed_motion(args,ROOT,cases)
        return run_batch4(args,ROOT,cases)
    if args.batch==3:
        if (args.phase or args.start or args.only not in (None,"DREG3R","D08-AR") or args.resume_from or args.stop_command_evidence
            or args.stop_observation_evidence or args.phase_result or args.continue_known_od_timeouts
            or any(x is not None for x in (args.hb_timeout,args.feedback_timeout,args.observe_seconds))):
            p.error("Batch 3 uses its reviewed campaign; no legacy phase or isolated test flags")
        if args.joint is None or args.node is None:
            p.error("Batch 3 requires explicit --joint and --node")
        if args.only=="D08-AR" and (args.joint,args.node,args.power_state)!=(2,2,"cold"):
            p.error("D08-AR requires a separately verified cold J2/node 2 checkpoint")
        from batch3_campaign import run_batch3
        return run_batch3(args,ROOT,cases)
    if args.batch==2 and args.phase in (None,"2C-remaining"):
        if args.phase=="2C-remaining" and (args.power_state not in ("cold","warm") or args.resume_from):
            p.error("2C-remaining requires explicit power history and fresh mode1 verification")
        if args.only=="D08-a":
            if args.power_state!="cold" or args.resume_from or args.phase_result:
                p.error("D08-a requires a verified cold entry and no continuation arguments")
            from batch_orchestrator import run_position_audit
            return run_position_audit(args,ROOT,cases)
        if (args.start or args.only or args.continue_known_od_timeouts or args.stop_command_evidence or args.stop_observation_evidence or args.phase_result
            or any(x is not None for x in (args.hb_timeout,args.feedback_timeout,args.observe_seconds))):
            p.error("Full Batch 2 manages checkpoints and timing internally. Phase-specific flags require --phase.")
        if args.joint is None:
            p.error("--joint is required")
        if args.node is None:
            try: args.node=int(input("Confirmed actual actuator CAN node (1..126): "))
            except ValueError: p.error("Invalid node")
        from batch_orchestrator import run_batch2
        return run_batch2(args,ROOT,cases,{"2A":CHAIN_2A,"2B-full":CHAIN_2B_FULL,"2B-tail":TAIL_2B,"2C-profile":CHAIN_2C,"2C-control":CHAIN_2T},main)
    if args.phase_result is not None:
        args.phase_result=args.phase_result.resolve()
        evidence_root=(ROOT/"regression-results").resolve()
        if (args.batch!=2 or args.phase not in ("2A","2B-full","2B-tail","2C-profile","2C-control") or args.phase_result.exists()
            or args.phase_result.parent.parent!=evidence_root or not args.phase_result.parent.name.startswith("campaign_J2_batch2_")
            or args.phase_result.name!=args.phase+".json"):
            p.error("Invalid internal phase result path")
    chain2a=args.batch==2 and args.phase=="2A"
    observe2a=args.batch==2 and args.phase=="2A-observe"
    recover2a=args.batch==2 and args.phase=="2A-recover"
    chain2b=args.batch==2 and args.phase in ("2B-config","2B-full","2B-tail")
    tail2b=chain2b and args.phase=="2B-tail"
    full2b=chain2b and args.phase in ("2B-full","2B-tail")
    chain2c=args.batch==2 and args.phase=="2C-profile"
    control2c=args.batch==2 and args.phase=="2C-control"
    resume_evidence=None
    if control2c:
        if args.resume_from is None or args.power_state!="warm":
            p.error("Controlword test requires previous successful p/r evidence and unchanged warm motor power")
        try:
            resume_evidence=reviewed_control_resume(args.resume_from)
        except (OSError,ValueError,KeyError) as exc:
            p.error("Prior profile evidence rejected: "+str(exc))
    elif chain2c and args.resume_from is not None:
        try:
            resume_evidence=reviewed_2c_resume(args.resume_from)
        except (OSError,ValueError,KeyError) as exc:
            p.error("Prior watchdog evidence rejected: "+str(exc))
    elif tail2b:
        if args.resume_from is None or args.power_state!="warm":
            p.error("2B-tail requires original configuration evidence and unchanged warm motor power")
        try:
            resume_evidence=reviewed_2b_resume(args.resume_from)
        except (OSError,ValueError,KeyError) as exc:
            p.error("Resume evidence rejected: "+str(exc))
    elif args.resume_from is not None and (args.batch!=1 or args.only or args.start):
        p.error("Batch 1 resume applies to the complete read-only campaign")
    phase2a=chain2a or observe2a or recover2a
    stateful=phase2a or chain2b or chain2c or control2c
    stop_evidence=None
    if recover2a:
        if args.stop_command_evidence is None or args.stop_observation_evidence is None:
            p.error("2A-recover requires both prior STOP evidence directories")
        try:
            stop_evidence=reviewed_stop_evidence(args.stop_command_evidence,args.stop_observation_evidence)
        except (OSError,ValueError) as exc:
            p.error("Prior STOP evidence rejected: "+str(exc))
    elif args.stop_command_evidence or args.stop_observation_evidence:
        p.error("Prior STOP evidence arguments are for 2A-recover only")
    if args.batch!=1 and not stateful:
        print("This batch/phase is not automated or authorized. Use --plan; original tests remain available.")
        return 2
    if args.batch==1 and args.phase:
        p.error("--phase 2A belongs to Batch 2")
    if stateful and (args.start or args.only or args.continue_known_od_timeouts):
        p.error("2A phases have fixed ordered cases; no arbitrary resume or known OD timeout exception")
    if args.joint is None:
        p.error("--joint is required")
    if args.node is None:
        try: args.node=int(input("Confirmed actual actuator CAN node (1..126): "))
        except ValueError: p.error("Invalid node")
        if not 1<=args.node<=126: p.error("Invalid node")
    if stateful and (args.joint,args.node)!=(2,2):
        p.error("2A candidate currently reviewed only for J2/node2")
    if (observe2a or recover2a) and args.power_state!="warm":
        p.error("Post-STOP observation requires unchanged motor power since reviewed D04D STOP; no repower or recovery")
    if chain2a and args.power_state not in ("warm","cold"):
        p.error("2A requires known actual power history and verified healthy operational mode1 configuration")
    if chain2b and not tail2b and args.power_state!="cold":
        p.error("2B requires actual operator-confirmed motor cold start")
    if chain2c and args.power_state not in ("cold","warm"):
        p.error("2C profile tests require explicit cold or warm power history and an exact mode1 entry")
    selected=args.only or args.start
    if selected is not None and selected not in [c["id"] for c in cases if c["mode"]=="AUTO"]:
        p.error("--start/--only must identify an automated Batch 1 case")
    if args.batch==1 and not args.only and not args.start and (args.joint,args.node)==(2,2):
        # Preserve the raw FAIL and require the existing exact receive-only
        # quarantine classifier. This does not waive errors on another node.
        args.continue_known_od_timeouts=True
    if args.continue_known_od_timeouts and (args.joint,args.node)!=(2,2):
        p.error("Known timeout continuation is restricted to reviewed J2/node2")
    if args.only=="D03-cold" and args.power_state!="cold":
        p.error("Cold snapshot requires --power-state cold based on an actual verified power cycle")
    if args.only=="D04" and not all(v is not None for v in (args.hb_timeout,args.feedback_timeout,args.observe_seconds)):
        p.error("D04 requires all three approved timing arguments")
    times=[args.hb_timeout,args.feedback_timeout,args.observe_seconds]
    if chain2a and times!=[300,3000,10]:
        p.error("2A uses the original approved J2 fast observation: --hb-timeout 300 --feedback-timeout 3000 --observe-seconds 10")
    if any(v is not None for v in times):
        if not all(v is not None and v>0 for v in times):
            p.error("Supply all three approved D04 timing values or none")
        if args.hb_timeout>600000 or args.feedback_timeout>600000 or args.observe_seconds>3600:
            p.error("D04 timing outside original accepted range")
    try:
        details=bench_details(args)
    except (ValueError,EOFError) as exc:
        p.error(str(exc))
    model=args.model
    if stateful and not PROFILES[args.joint].is_j2_reference(args.node,model):
        p.error("State-changing legacy sequences require the reviewed J2 actuator")
    if chain2a:
        print("Batch 2A: original configuration writes and NMT PRE-OP/STOP only. No enable, target, SYNC, NMT Start, reset or save.")
        print("Entry: known healthy disabled operational mode1, original 1000ms producer; preserve motor power throughout D04B-H. Verify current baseline and independent inhibition locally.")
    elif control2c:
        print("Original D05-t includes logical enable. Continuous independent physical torque inhibition across every transition is mandatory; emergency cutoff alone is not sufficient. No motion authorization.")
    elif chain2c:
        print("2C: read-only entry verification, then original inhibited D05 profile retention and readiness.")
    elif chain2b:
        print("2B: "+("warm verified configuration continuation, OD diagnostics and inhibited watchdog recovery/withdrawal" if tail2b else "cold entry, original mode/configuration tests"+(", OD diagnostics and inhibited watchdog recovery/withdrawal" if full2b else ""))+". No enable, target, SYNC or NMT Start.")
    elif recover2a:
        print("Reviewed STOP logs accepted. D04G guarded PRE-OP recovery, then D04H original three cycles; no NMT START, enable, target or SYNC.")
    elif observe2a:
        print("Post-STOP diagnostic only: D04E ten seconds passive RX, then D04F one read if silence confirmed. No NMT, configuration, heartbeat or target commands.")
    else:
        print("Batch 1: read-only SDO and observation only; D01 no application TX.")
    print("Motor power history:",args.power_state,"(no automatic motor power cycle)")
    if args.continue_known_od_timeouts:
        print("Original J2 optional OD criteria remain FAIL in raw logs; exact clean quarantined results receive VENDOR_SPECIFIC classification. No other joint inherits this behavior.")
    print("Verify sole CAN controller, actual node, 1 Mbit/s, correct supply, secured unloaded stationary fixture, continuous independent torque inhibition and independent stop. Keep these throughout. Do not run if unverified.")
    if args.power_state=="cold" and not authorized_phase:
        print("Perform the approved inhibited motor power cycle now. Leave configuration untouched.")
    confirmation="cold" if args.power_state=="cold" else "inhibited"
    if not authorized_phase and input(f"Type {confirmation} to authorize this bench session: ").strip().lower()!=confirmation:
        print("Cancelled; no build or CAN test executed.")
        return 2
    if chain2a and not authorized_phase and input("Confirm verified entry and no motor repower between cases. Type CHAIN2A: ").strip()!="CHAIN2A":
        print("Cancelled; no build or CAN test executed.")
        return 2
    if observe2a and input("Confirm previous D04D STOP TX completed, motor power/state unchanged, no intervening commands, and continuous independent inhibition. Type OBSERVESTOP: ").strip()!="OBSERVESTOP":
        print("Cancelled; no hardware access.")
        return 2
    if recover2a and input("Confirm same inhibited actuator, motor power unchanged and no commands since the referenced D04F. Type RECOVERSTOP: ").strip()!="RECOVERSTOP":
        print("Cancelled; no hardware access.")
        return 2
    if chain2b and not authorized_phase and input(("Confirm same motor, unchanged power/state since D04K, no intervening commands and continuous independent torque inhibition. " if tail2b else "Confirm reviewed cold configuration chain and continuous independent torque inhibition. Keep motor power unchanged after cold entry. ")+"Type CHAIN2B: ").strip()!="CHAIN2B":
        print("Cancelled; no hardware access.")
        return 2
    if chain2c and not authorized_phase and input("Confirm actual mode1 startup history and continuous independent physical inhibition. Retain motor power through p/r. Type CHAIN2C: ").strip()!="CHAIN2C":
        print("Cancelled; no hardware access.")
        return 2
    if control2c and not authorized_phase and input("Confirm the same motor, retained power/state, no intervening commands and independently verified continuous physical torque inhibition. Type INHIBITCONTROL: ").strip()!="INHIBITCONTROL":
        print("Cancelled; no hardware access.")
        return 2
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=ROOT/"regression-results"/f"J{args.joint}_node{args.node}_{stamp}"
    folder.mkdir(parents=True,exist_ok=False)
    metadata={"joint":args.joint,"node":args.node,**details,**git_provenance(ROOT),
              "batch":args.batch,"phase":args.phase,"port":args.port,"d04_timing":times,
              "power_state":args.power_state,"only":args.only,"start":args.start,
              "stop_evidence":stop_evidence,"resume_evidence":resume_evidence}
    sha=metadata["revision"]
    (folder/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
    results={c["id"]:("BLOCKED","External/manual evidence required; no automated dispatch") if args.batch==1 and c["mode"]=="MANUAL" else ("NOT RUN","Not reached") for c in cases}
    start_index=next((i for i,c in enumerate(cases) if c["id"]==args.start),0)
    if args.start:
        for c in cases[:start_index]:
            results[c["id"]]=("NOT RUN","Explicit resume; no inherited evidence")
    active=([next(c for c in cases if c["id"]==i) for i in (CHAIN_2T if control2c else CHAIN_2C if chain2c else (TAIL_2B if tail2b else CHAIN_2B_FULL if full2b else CHAIN_2B) if chain2b else CHAIN_2A if chain2a else RECOVER_2A if recover2a else OBSERVE_2A)] if stateful else [c for c in cases[start_index:] if not args.only or c["id"]==args.only])
    if args.only:
        for c in cases:
            if c["id"]!=args.only:
                results[c["id"]]=("NOT RUN","Outside isolated test selection")
    reused=set()
    previous=None
    if args.batch==1 and args.resume_from:
        try:
            previous,reused=read_only_resume(args.resume_from,metadata,cases)
            metadata["resume_evidence"]=str(previous)
            (folder/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
        except (OSError,ValueError,KeyError) as exc:
            p.error("Resume evidence rejected: "+str(exc))
    def save():
        with (folder/"results.csv").open("w",newline="",encoding="utf-8") as f:
            w=csv.writer(f)
            w.writerow(["joint","node","model","revision","batch","test_id","status","scope","reason","log"])
            for c in cases:
                status,reason=results[c["id"]]
                w.writerow([args.joint,args.node,model,sha,args.batch,c["id"],status,c["scope"],reason,c["id"]+".log"])
    save()
    def report():
        return write_reports(folder,cases,results,metadata,
                             {cid:folder/"DPROD.log" for cid in PRODUCTION_IDS})

    production=(stateful and not (observe2a or recover2a)) or (
        any(c["id"] in PRODUCTION_IDS for c in active) and not args.only and not args.start)
    if production:
        try:
            results.update(run_production(args,ROOT,folder))
        except (OSError,RuntimeError,subprocess.CalledProcessError) as exc:
            results.update(dict.fromkeys(PRODUCTION_IDS,("FAIL",str(exc))))
        except KeyboardInterrupt:
            results.update(dict.fromkeys(PRODUCTION_IDS,("FAIL","Operator interrupted serial capture")))
            save()
            report()
            return 2
        args.continue_known_od_timeouts &= (results["PROD-identity"][0]=="PASS" and
                                           PROFILES[args.joint].is_j2_reference(args.node,model))
        save()
        if stateful and results["PROD-identity"][0]!="PASS":
            print("Fresh production identity evidence was rejected. Configuration and control blocked.")
            report()
            return 2
        if previous:
            if (results["PROD-identity"][0]!="PASS" or
                    production_identity_record(previous/"DPROD.log")!=production_identity_record(folder/"DPROD.log")):
                print("Fresh identity differs from the resume checkpoint. Prior results were not reused.")
                report()
                return 2
            for cid in sorted(reused):
                shutil.copyfile(previous/(cid+".log"),folder/(cid+".log"))
                results[cid]=("PASS","Revalidated read-only evidence from "+previous.name)
    image="DREG2C" if chain2c or control2c else "DREG2B" if chain2b else "DREG2A" if phase2a else "DREG"
    print("Building and flashing",image)
    try:
        build_and_flash(args,ROOT,folder,image)
    except (OSError,RuntimeError,subprocess.CalledProcessError,KeyboardInterrupt) as exc:
        print("BUILD/FLASH FAILED:",exc)
        save()
        report()
        return 2
    bench=None
    current=None
    loop_complete=False
    try:
        with (folder/"session.log").open("w",encoding="utf-8",buffering=1) as session, \
                (folder/"session.serial").open("wb",buffering=0) as raw:
            bench=Bench(args.port,session,args.joint,args.node,version="2c" if chain2c or control2c else "2b" if chain2b else "2a" if phase2a else "1",raw=raw)
            bench.wait_ready()
            need_restart=False
            batch1_entry_verified=False
            if tail2b:
                print("Fresh read-only warm mode7 PRE-OP checkpoint before remaining tests.")
                preflight=bench.run({"id":"2B-warm-check","image":"D05D"},args)
                (folder/"2B-warm-check.log").write_text("\n".join(preflight)+"\n",encoding="utf-8")
                if assess({"id":"2B-warm-check","image":"D05D"},preflight)[0]!="PASS" or not entry_2a_expected(preflight,warm_mode7=True):
                    raise RuntimeError("Warm configuration does not match original J2 mode7 baseline; no OD/watchdog continuation")
                need_restart=True
            if control2c:
                print("Fresh read-only mode1 watchdog-alarm checkpoint before separate controlword authorization.")
                preflight=bench.run({"id":"2C-control-check","image":"D05D"},args)
                (folder/"2C-control-check.log").write_text("\n".join(preflight)+"\n",encoding="utf-8")
                if assess({"id":"2C-control-check","image":"D05D"},preflight)[0]!="PASS" or not entry_2a_expected(preflight,alarm_mode1=True):
                    raise RuntimeError("Warm mode1 alarm baseline mismatch; no controlword commands")
                need_restart=True
            for c in active:
                if c["id"] in PRODUCTION_IDS or c["id"] in reused:
                    continue
                if c["mode"]!="AUTO" and not (phase2a and c["id"] in CHAIN_2A) and not (chain2b and c["id"] in CHAIN_2B_FULL) and not (chain2c and c["id"] in CHAIN_2C) and not (control2c and c["id"] in CHAIN_2T):
                    results[c["id"]]=("BLOCKED",c["reason"] or "Manual evidence required; not automated")
                    save()
                    continue
                if c["id"]=="D03-cold" and args.power_state!="cold":
                    results[c["id"]]=("NOT APPLICABLE" if args.power_state=="warm" else "BLOCKED","Cold-only startup evidence requires an actual cold run")
                    save()
                    continue
                if c["id"]=="D04" and not all(v is not None for v in times):
                    derived=observation_timing(getattr(args,"d02_reference",{}).get(0x1017,0))
                    if not derived:
                        results[c["id"]]=("BLOCKED","No observed nonzero heartbeat producer; no guessed monitor configuration")
                        save()
                        continue
                    args.hb_timeout,args.feedback_timeout,args.observe_seconds=derived
                    metadata["d04_timing"]=list(derived)
                    metadata["d04_timing_source"]="D05-d producer; 3x producer freshness, 3s diagnostic feedback window, >=12 periods"
                    (folder/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
                    print("Derived read-only diagnostic observation:",derived,"not production safety limits")
                current=c["id"]
                if need_restart:
                    bench.restart()
                lines=bench.run(c,args)
                bench.check_terminal("REG_RETURNED,")
                (folder/(current+".log")).write_text("\n".join(lines)+"\n",encoding="utf-8")
                status,reason=assess({**c,"live_power":args.power_state},lines)
                if full2b and current in ("D03-abort","D03-modes") and known_od_timeout(c,lines,args.joint,args.node):
                    status,reason="VENDOR_SPECIFIC","Original OD criterion FAIL; exact PRE-OP J2 timeout reproduced after clean receive-only quarantine"
                results[current]=(status,reason)
                if args.batch==1 and current=="D05-d" and status=="PASS":
                    args.d02_reference=discovery_reference(lines,args.node)
                    if not args.only:
                        entry_ok,entry_reason=batch1_entry_state(lines,args.node)
                        if not entry_ok:
                            results[current]=("BLOCKED",entry_reason)
                            save()
                            print("REG_ENTRY,BLOCKED,"+entry_reason,flush=True)
                            print("No subsequent tests or recovery commands. Independently establish a stopped disabled motor state.")
                            break
                        batch1_entry_verified=True
                        print("REG_ENTRY,PASS,"+entry_reason,flush=True)
                save()
                print(f"REG_RESULT,{current},{status},{reason}",flush=True)
                if current in ("2B-entry","2C-entry") and status!="PASS":
                    break
                if status=="FAIL":
                    if chain2a and current=="D04D" and stop_silence_candidate(lines):
                        results[current]=("REVIEW","Original 04 heartbeat criterion FAIL; exact J2 silent STOP candidate, D04E/F required")
                        save()
                        print("REG_VENDOR_CANDIDATE,D04D; original criterion retained, post-STOP diagnostics only")
                    elif not args.only and args.continue_known_od_timeouts and known_od_timeout(c,lines,args.joint,args.node):
                        results[current]=("VENDOR_SPECIFIC",reason+"; original acquisition criterion failed, known J2 timeout reproduced with clean receive-only quarantine")
                        save()
                        print("REG_VENDOR_SPECIFIC,"+current+"; original criterion retained; independent read-only continuation authorized")
                    elif batch1_entry_verified and not args.only and independent_read_failure(c,lines,args.node):
                        print("REG_CONTINUE,"+current+",FAIL_RETAINED,correlated_OD_rejection; independent read-only probes continue",flush=True)
                    else:
                        print("Stopped: failure not isolated or state/transport prerequisites unverified. No automatic retry or recovery.")
                        break
                if chain2b and status!="PASS":
                    if status!="VENDOR_SPECIFIC":
                        print("2B result requires review; no subsequent test authorized.")
                        break
                    if not authorized_phase and input("Original J2 OD result reproduced. Confirm unchanged inhibition and state by entering CONTINUE2B: ").strip()!="CONTINUE2B":
                        print("Stopped at 2B vendor-specific review checkpoint.")
                        break
                    session.write("HOST_REVIEW,"+current+",EXACT_J2_EVIDENCE\n")
                    session.flush()
                if chain2a and current=="D04F" and results["D04D"][0]=="REVIEW":
                    if results["D04E"][0]!="PASS" or status!="PASS":
                        print("Vendor-specific STOP evidence incomplete; no recovery sent.")
                        break
                    results["D04D"]=("VENDOR_SPECIFIC","Original 04 heartbeat criterion FAIL; J2 post-STOP silence and single-read timeout reproduced by D04E/F; actual state unconfirmed")
                    save()
                    print("REG_VENDOR_SPECIFIC,D04D; post-STOP observations reproduced; guarded recovery still requires local confirmation")
                if chain2a and current=="D04-fast":
                    if status!="REVIEW" or not fast_heartbeat_expected(lines):
                        results[current]=("FAIL","Fast heartbeat did not reproduce exact healthy idle-feedback-only baseline")
                        save()
                        print("Stop; no NMT transition authorized.")
                        break
                    if not authorized_phase and input("Confirm unchanged inhibition after D04-fast by entering CONTINUE2A: ").strip()!="CONTINUE2A":
                        print("Stopped at explicit D04 review checkpoint.")
                        break
                    session.write("HOST_REVIEW,D04-fast,EXACT_J2_EVIDENCE\n")
                    session.flush()
                if current=="D04":
                    # End of Batch 1 hardware work. A latch cannot erase
                    # acquired results or hide the external/manual row.
                    # Never start another automated test after this monitor
                    # if the inventory is reordered.
                    if not any(re.search(r"^SUMMARY,.*latch=0x00\s*$",x) for x in lines):
                        print("D04 latch retained; no further hardware dispatch.")
                        if any(x["mode"]=="AUTO" for x in active[active.index(c)+1:]):
                            break
                current=None
                need_restart=True
            else:
                loop_complete=True
    except (Exception,KeyboardInterrupt) as exc:
        if current is not None:
            results[current]=("FAIL",str(exc) or "Operator interrupted")
        print("Session stopped:",exc)
        print("No automatic retry. Maintain independent inhibition and verify safe state.")
    finally:
        if bench is not None: bench.close()
        if args.batch==1 and args.power_state=="cold" and (args.joint,args.node)==(2,2):
            from j2_evidence import cold_diagnostics
            candidates={"PROD-identity":"DPROD","D03-cold":"D03-cold","D03-r":"D03-r",
                        "D03-a":"D03-a","D03-9":"D03-9","D04":"D04"}
            logs={cid:(folder/(name+".log")).read_text(encoding="utf-8").splitlines()
                  for cid,name in candidates.items() if (folder/(name+".log")).is_file()}
            cold_diagnostics(results,logs)
        save()
        report()
    if args.phase_result is not None:
        with args.phase_result.open("x",encoding="utf-8") as f:
            json.dump({"folder":str(folder),"complete":loop_complete},f)
    print("Evidence directory:",folder)
    for c in cases:
        print(f'{c["id"]:24} {results[c["id"]][0]}')
    if observe2a:
        print("Post-STOP observation ended. No recovery sent; state 04 remains unconfirmed. Maintain independent inhibition.")
    return 1 if any(results[c["id"]][0] not in ("PASS","NOT APPLICABLE") for c in active) else 0

if __name__=="__main__":
    raise SystemExit(main())
