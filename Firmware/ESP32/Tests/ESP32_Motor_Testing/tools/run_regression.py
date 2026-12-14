#!/usr/bin/env python3
"""Run the original discovery tests from one flashed DREG image.
No automatic write-capable tests, recovery, motion, or retry. A returned
test is NOT a pass. Other batches are inventoried, not yet automated.
Run from the ESP-IDF Python environment on the bench PC.
"""
import argparse
import csv
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import tempfile

ROOT = Path(__file__).resolve().parents[1]
INVENTORY = Path(__file__).with_name("regression_inventory.json")
CASES = json.loads(INVENTORY.read_text(encoding="utf-8"))["cases"]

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
    if image == "D01":
        return ("PASS","Backend initialized; no actuator qualification") if has("D01 BACKEND INIT: PASS") else ("FAIL","D01 not passed")
    if image == "D02":
        return ("PASS","Original D02 acquisition and operator reference comparison") if re.search(r"(?m)^D02 COMMUNICATION: PASS\s*$",log) else ("FAIL","Original D02 acceptance not met")
    if image == "D03":
        if not re.search(r"(?m)^D03 ACQUISITION: PASS\s*$",log):
            return "FAIL","Original D03 acquisition failed or stopped"
        if "D03 DEFAULT MAP CHECK: MISMATCH" in log:
            return "REVIEW","Acquisition passed; mapping discrepancy requires comparison"
        if any("optional_unsupported=" in l and not "optional_unsupported=0," in l for l in lines):
            return "REVIEW","Acquisition passed; explicit optional unsupported response(s)"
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
    expected={"D03-s":("2620",30,29),"D03-mode":("6061",3,2),
              "D03-limit":("2620",3,2)}.get(case["id"])
    if expected is None or assess(case,lines)!=("FAIL","Original D03 acquisition failed or stopped"):
        return False
    idx,seq,good=expected
    rows=[l.split(",") for l in lines if l.startswith("OBJECT,") and not l.startswith("OBJECT,seq,")]
    if len(rows)!=seq or any(len(row)<7 for row in rows):
        return False
    if any(row[1]!=str(i+1) or row[2]!="2" or row[6]!="OK" for i,row in enumerate(rows[:-1])):
        return False
    last=rows[-1]
    if last[1]!=str(seq) or last[2]!="2" or last[3].upper()!="0X"+idx or last[4]!="0" or last[6]!="TIMEOUT":
        return False
    log="\n".join(lines)
    if not re.search(r"(?m)^SUMMARY,valid="+str(good)+r",optional_unsupported=0,errors=1,",log):
        return False
    marker=f"REG_OD_TIMEOUT_QUARANTINE,index={idx},seq={seq},good={good},result=PASS_RECEIVE_ONLY"
    if lines.count(marker)!=1 or re.search(r"ORPHAN_SDO|REG_UNEXPECTED_|BLOCKED:",log):
        return False
    diag=re.findall(r"(?m)^TWAI_DIAG,attempts=(\d+),successes=(\d+),",log)
    return bool(diag) and all(int(a)==seq and int(b)==seq for a,b in diag)

class Bench:
    def __init__(self, port, log, joint, node):
        import serial
        self.log = log
        self.buf = b""
        self.ready = f"REG_READY,version=1,joint={joint},node={node}"
        self.ser = serial.Serial(port=None, baudrate=115200, timeout=0.2,
                                 write_timeout=1, rtscts=False, dsrdtr=False)
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.port = port
        self.ser.open()

    def close(self):
        self.ser.close()

    def send(self, s):
        self.log.write("HOST_INPUT,"+s+"\n")
        self.log.flush()
        self.ser.write((s+"\n").encode("ascii"))
        self.ser.flush()

    def line(self, deadline):
        while time.monotonic() < deadline:
            if b"\n" in self.buf:
                row,self.buf=self.buf.split(b"\n",1)
                s=row.decode("utf-8",errors="replace").rstrip("\r")
                print(s,flush=True)
                self.log.write(s+"\n")
                self.log.flush()
                return s
            self.buf += self.ser.read(512)
            if len(self.buf)>65536:
                raise RuntimeError("Serial line overflow")
        raise TimeoutError("Expected firmware evidence did not arrive")

    def wait_ready(self):
        end=time.monotonic()+20
        while True:
            l=self.line(end)
            if l==self.ready:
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
        self.wait_ready()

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
                    reply=input("Compare the displayed position/status to your 2A reference. Enter c only if they agree: ").strip()
                    once("compare","c" if reply=="c" else "x")
                    end=time.monotonic()+180
            elif image=="D03":
                if l.startswith("Enter confirmed node ID"):
                    once("node",args.node)
                if l.startswith(f"Node {args.node}. Enter r for production PDO4"):
                    once("selector",case["selector"])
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

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--batch",type=int,choices=range(1,5),default=1)
    p.add_argument("--plan",action="store_true",help="List complete inventory, no build or serial access")
    p.add_argument("--joint",type=int,choices=range(1,7))
    p.add_argument("--node",type=int,choices=range(1,127))
    p.add_argument("--port",default="COM3")
    p.add_argument("--build-dir",type=Path,help="Short absolute build directory; defaults to a checkout-specific folder in the OS temp directory")
    select=p.add_mutually_exclusive_group()
    select.add_argument("--start",help="Start at an explicit inventory ID after reviewing prior stop; no previous PASS inferred")
    select.add_argument("--only",help="Execute exactly one automated test; no other case is run")
    p.add_argument("--power-state",choices=("cold","warm","unknown"),default="unknown",help="Operator-observed motor power history; cold only after actual motor power cycle with no intervening configuration changes")
    p.add_argument("--continue-known-od-timeouts",action="store_true",help="J2/node2 only: retain FAIL after exact known terminal OD timeout and clean receive-only quarantine; continue independent read-only probes")
    p.add_argument("--hb-timeout",type=int)
    p.add_argument("--feedback-timeout",type=int)
    p.add_argument("--observe-seconds",type=int)
    args=p.parse_args()
    cases=[c for c in CASES if c["batch"]==args.batch]
    if args.plan:
        for c in cases:
            print(f'{c["id"]:24} {c["mode"]:8} {c["scope"]} | {c["reason"]}')
            if c.get("stage"):
                print(f'  Stage: {c["stage"]} | Entry: {c["entry"]} | Exit: {c["exit"]} | Power: {c["power"]}')
        return 0
    if args.batch!=1:
        print("This batch is inventoried but NOT automated or authorized. Use --plan; original tests remain available.")
        return 2
    if args.joint is None:
        p.error("--joint is required")
    if args.node is None:
        try: args.node=int(input("Confirmed actual actuator CAN node (1..126): "))
        except ValueError: p.error("Invalid node")
        if not 1<=args.node<=126: p.error("Invalid node")
    selected=args.only or args.start
    if selected is not None and selected not in [c["id"] for c in cases if c["mode"]=="AUTO"]:
        p.error("--start/--only must identify an automated Batch 1 case")
    if args.continue_known_od_timeouts and (args.joint,args.node)!=(2,2):
        p.error("Known timeout continuation is restricted to reviewed J2/node2")
    if args.only=="D03-cold" and args.power_state!="cold":
        p.error("Cold snapshot requires --power-state cold based on an actual verified power cycle")
    if args.only=="D04" and not all(v is not None for v in (args.hb_timeout,args.feedback_timeout,args.observe_seconds)):
        p.error("D04 requires all three approved timing arguments")
    times=[args.hb_timeout,args.feedback_timeout,args.observe_seconds]
    if any(v is not None for v in times):
        if not all(v is not None and v>0 for v in times):
            p.error("Supply all three approved D04 timing values or none")
        if args.hb_timeout>600000 or args.feedback_timeout>600000 or args.observe_seconds>3600:
            p.error("D04 timing outside original accepted range")
    try:
        subprocess.run([sys.executable,str(Path(__file__).with_name("test_regression_runner.py"))],cwd=ROOT,check=True)
    except (OSError,subprocess.CalledProcessError):
        print("Offline runner regression failed; no hardware access.")
        return 2
    model=input("Actual actuator nameplate/model: ").strip()
    supply=input("Verified model-rated measured supply (record value and units): ").strip()
    if not model or not supply:
        p.error("Model and supply evidence required")
    print("Batch 1: read-only SDO and observation only; D01 no application TX.")
    print("Motor power history:",args.power_state,"(no automatic motor power cycle)")
    if args.power_state=="cold":
        if input("Confirm actual cold power-up, no intervening configuration writes and verified stationary inhibited entry. Type COLD: ").strip()!="COLD":
            print("Cold entry not confirmed; no hardware access.")
            return 2
    if args.continue_known_od_timeouts:
        print("Known J2 optional OD timeout failures remain FAIL. Only exact clean quarantined results may continue to the next independent read-only test.")
    print("Verify sole CAN controller, actual node, 1 Mbit/s, correct supply, secured unloaded stationary fixture, continuous independent torque inhibition and independent stop. Keep these throughout. Do not run if unverified.")
    if input("Type INHIBITED to authorize this discovery session: ").strip()!="INHIBITED":
        print("Cancelled; no build or CAN test executed.")
        return 2
    checkout_key=hashlib.sha256(str(ROOT.resolve()).encode("utf-8")).hexdigest()[:10]
    build_dir=(args.build_dir or (Path(tempfile.gettempdir())/("gp-dreg-"+checkout_key))).resolve()
    if build_dir==ROOT or build_dir in ROOT.parents:
        p.error("Build directory must not be the project or one of its ancestors")
    if os.name=="nt" and len(str(build_dir))>90:
        p.error("Build directory too long for Windows toolchain; use --build-dir D:\\gp-dreg")
    stamp=datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    folder=ROOT/"regression-results"/f"J{args.joint}_node{args.node}_{stamp}"
    folder.mkdir(parents=True,exist_ok=False)
    sha=subprocess.check_output(["git","rev-parse","HEAD"],cwd=ROOT,text=True).strip()
    dirty=subprocess.check_output(["git","status","--porcelain","--untracked-files=no"],cwd=ROOT,text=True).strip()
    metadata={"joint":args.joint,"node":args.node,"model":model,"supply":supply,"revision":sha,"tracked_changes":dirty,"batch":1,"port":args.port,"d04_timing":times,"build_dir":str(build_dir),"power_state":args.power_state,"only":args.only,"start":args.start,"continue_known_od_timeouts":args.continue_known_od_timeouts,"scope":"operator-confirmed read-only bench"}
    (folder/"metadata.json").write_text(json.dumps(metadata,indent=2)+"\n",encoding="utf-8")
    results={c["id"]:("NOT RUN","Not reached") for c in cases}
    start_index=next((i for i,c in enumerate(cases) if c["id"]==args.start),0)
    if args.start:
        for c in cases[:start_index]:
            results[c["id"]]=("NOT RUN","Explicit resume; no inherited evidence")
    active=[c for c in cases[start_index:] if not args.only or c["id"]==args.only]
    if args.only:
        for c in cases:
            if c["id"]!=args.only:
                results[c["id"]]=("NOT RUN","Outside isolated test selection")
    def save():
        with (folder/"results.csv").open("w",newline="",encoding="utf-8") as f:
            w=csv.writer(f)
            w.writerow(["joint","node","model","revision","batch","test_id","status","scope","reason","log"])
            for c in cases:
                status,reason=results[c["id"]]
                w.writerow([args.joint,args.node,model,sha,1,c["id"],status,c["scope"],reason,c["id"]+".log"])
    save()
    if dirty:
        print("Tracked working tree changes detected. Commit/review them before regression; no build executed.")
        return 2
    idf=os.environ.get("IDF_PATH")
    if not idf:
        print("Run in an ESP-IDF PowerShell environment (IDF_PATH missing).")
        return 2
    try:
        import serial
    except ImportError:
        print("PySerial unavailable; activate the ESP-IDF Python environment.")
        return 2
    cmd=[sys.executable,str(Path(idf)/"tools"/"idf.py"),"-B",str(build_dir),"-DTEST=DREG",f"-DTEST_JOINT={args.joint}",f"-DTEST_NODE={args.node}","-DD2D_TX_IDLE_FENCE=OFF","-p",args.port,"build","flash"]
    print("Building/flashing once:",subprocess.list2cmdline(cmd))
    try:
        subprocess.run(cmd,cwd=ROOT,check=True)
    except (OSError,subprocess.CalledProcessError) as exc:
        print("BUILD/FLASH FAILED:",exc)
        save()
        return 2
    bench=None
    current=None
    try:
        with (folder/"session.log").open("w",encoding="utf-8",buffering=1) as session:
            bench=Bench(args.port,session,args.joint,args.node)
            bench.wait_ready()
            need_restart=False
            for c in active:
                if c["mode"]!="AUTO":
                    results[c["id"]]=("BLOCKED",c["reason"] or "Manual evidence required; not automated")
                    save()
                    continue
                if c["id"]=="D03-cold" and args.power_state!="cold":
                    results[c["id"]]=("BLOCKED","No operator-confirmed cold power-up; no automatic power cycle")
                    save()
                    continue
                if c["id"]=="D04" and not all(v is not None for v in times):
                    results[c["id"]]=("BLOCKED","Approved heartbeat/feedback timeouts and observation duration not supplied")
                    save()
                    continue
                current=c["id"]
                if need_restart:
                    bench.restart()
                lines=bench.run(c,args)
                (folder/(current+".log")).write_text("\n".join(lines)+"\n",encoding="utf-8")
                status,reason=assess(c,lines)
                results[current]=(status,reason)
                save()
                print(f"REG_RESULT,{current},{status},{reason}",flush=True)
                if status=="FAIL":
                    if not args.only and args.continue_known_od_timeouts and known_od_timeout(c,lines,args.joint,args.node):
                        results[current]=(status,reason+"; known J2 timeout reproduced, receive-only quarantine clean")
                        save()
                        print("REG_EXPECTED_FAILURE_RETAINED,"+current+"; independent read-only continuation authorized")
                    else:
                        print("Stopped on failed criterion. No automatic retry, reset or continuation. Review the complete log.")
                        break
                if current=="D04":
                    # D04 may deliberately detect lost periodic feedback;
                    # preserve original review requirement and do not blindly
                    # start another test after a latched fault.
                    if not any(re.search(r"^SUMMARY,.*latch=0x00\s*$",x) for x in lines):
                        print("D04 latch requires review; no automatic next test.")
                        break
                current=None
                need_restart=True
    except (Exception,KeyboardInterrupt) as exc:
        if current is not None:
            results[current]=("FAIL",str(exc) or "Operator interrupted")
        print("Session stopped:",exc)
        print("No automatic retry. Maintain independent inhibition and verify safe state.")
    finally:
        if bench is not None: bench.close()
        save()
    print("Evidence directory:",folder)
    for c in cases:
        print(f'{c["id"]:24} {results[c["id"]][0]}')
    return 1 if any(results[c["id"]][0] != "PASS" for c in active) else 0

if __name__=="__main__":
    raise SystemExit(main())
