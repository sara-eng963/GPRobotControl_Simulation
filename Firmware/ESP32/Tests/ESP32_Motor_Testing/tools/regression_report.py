"""Evidence-based reporting only. Never changes verdicts or accesses hardware."""
import csv
import json
from collections import Counter
from pathlib import Path

def describe(case, status, reason, lines, node, producer_ms=None):
    cid=case["id"]
    details=[]
    def add(label, value):
        details.append(f"  {label}: {value}")
    def records(prefix):
        return [s for s in lines if s.startswith(prefix)]
    add("Scope",case["scope"])
    add("Verdict reason",reason or "No reason recorded")
    if status in ("REVIEW","VENDOR_SPECIFIC","FAIL"):
        if not lines:
            add("Evidence","Case log unavailable; exact observation cannot be verified.")
            return details
        counters=[s for s in lines if s.startswith(("TEC:","REC:","Bus errors:","RX drops:","TX blocked:"))]
        if counters:
            add("Transport","; ".join(dict.fromkeys(counters)))
        if case["image"]=="D03":
            for line in records("SUMMARY,"):
                add("Acquisition",line.removeprefix("SUMMARY,"))
            for line in records("OBJECT,"):
                r=line.split(",")
                if len(r)<7 or r[1]=="seq" or r[6]=="OK":
                    continue
                add("Observed OD",f"{r[3]}:{r[4]} ({r[5]}), {r[6]}"+
                    (f", abort={r[13]}" if len(r)>13 and r[6]=="ABORT" else ""))
                if r[6]=="TIMEOUT":
                    add("Expected","Correlated SDO upload or explicit SDO abort; no response received within the test deadline.")
                    add("Impact","Object value/support not established. Do not infer mode or limit functionality.")
            for line in records("REG_OD_TIMEOUT_QUARANTINE,"):
                add("Isolation",line.removeprefix("REG_OD_TIMEOUT_QUARANTINE,"))
            for line in records("NMT_OBSERVED,"):
                add("NMT evidence",line.removeprefix("NMT_OBSERVED,"))
            if status=="VENDOR_SPECIFIC":
                add("Classification","Known J2 observation reproduced; original acquisition criterion failed. Not proof of intentional vendor design or a PASS.")
            for line in records("DEFAULT_CHECK,"):
                r=line.split(",")
                if len(r)!=3 or r[2]!="RECONCILE_WITH_2A":
                    continue
                group=r[1]
                if group not in ("RPDO4","TPDO4"):
                    add("Mapping check",line)
                    continue
                tp=group=="TPDO4"
                expected=[("0x6064",0,32),("0x6041",0,16)] if tp else [("0x607A",0,32)]
                add("Expected project profile",f"{group}: COB-ID=0x{(0x480 if tp else 0x500)+node:03X}, type={255 if tp else 1}, map="+
                    ", ".join(f"{i}:{s:02X}/{b}bit" for i,s,b in expected))
                for p in records("PDO,"+group+","):
                    fields=p.split(",")
                    if len(fields)==5:
                        add("Observed PDO",f"{group}: COB-ID={fields[2]}, type={fields[3]}, mapped bits={fields[4]}")
                        try:
                            if int(fields[3])!=(255 if tp else 1):
                                add("Difference",f"Transmission type {fields[3]} vs project expectation {255 if tp else 1}. Configuration mismatch, not inherently a CAN fault.")
                        except ValueError:
                            pass
                for m in records("MAP,"+group+","):
                    add("Observed mapping",m)
                add("Impact","Compare configuration with the intended operating mode; functional PDO/SYNC behavior not tested here.")
            for line in records("MAP,"):
                if line.endswith(",UNSUPPORTED"):
                    add("Optional mapping",line)
            for line in records("REG_D03_WATCHDOG,"):
                add("Watchdog evidence",line)
            if status=="REVIEW" and not records("DEFAULT_CHECK,") and not records("OBJECT,"):
                add("Evidence gap","No object-level evidence available for a more specific explanation.")
        elif cid=="D06-c":
            for line in records("D06_REFERENCE_CONFIG,")+records("D06_REFERENCE,"):
                add("Observed",line)
            add("Outstanding","Independent physical angle/reference and counts-to-angle scaling; stationary samples alone do not establish calibration.")
        elif case["image"]=="D04":
            for line in records("MONITOR_START,")+records("SUMMARY,")+records("HB_INTERVAL_US,"):
                add("Observed",line)
            if producer_ms is not None:
                add("Configured heartbeat producer",f"{producer_ms} ms (D05-d readback)")
            for line in records("SUMMARY,"):
                values=dict(p.split("=",1) for p in line.split(",")[1:] if "=" in p)
                if values.get("fb")=="0" and values.get("latch")=="0x02":
                    add("Difference","No TPDO4 received; feedback timeout latched. Whether periodic TPDO4 was expected depends on its configured trigger/timer.")
                if values.get("hb_loss")=="0" and values.get("malformed")=="0":
                    add("Heartbeat","No heartbeat loss or malformed frames reported in this window.")
            add("Outstanding","Compare heartbeat timing with configuration; verify expected TPDO4 trigger and controlled loss/return in the applicable functional tests. No motion authorization.")
        else:
            for line in lines:
                if any(k in line for k in ("FAIL","BLOCKED","STOPPED","reason=")) and not line.startswith("FRAME,"):
                    add("Evidence",line)
    if status in ("BLOCKED","NOT RUN","NOT APPLICABLE"):
        add("Disposition","No qualifying execution recorded; not counted as PASS.")
    return details

def render(cases, results, folder, node, producer_ms=None):
    folder=Path(folder)
    counts=Counter(status for status,_ in results.values())
    out=["", "=== REGRESSION RESULT SUMMARY ==="]
    out.append("Counts: "+", ".join(f"{k}={v}" for k,v in sorted(counts.items())))
    out.append("Qualification: "+("PASS" if results and all(s=="PASS" for s,_ in results.values()) else "NOT FULLY QUALIFIED"))
    for case in cases:
        cid=case["id"]
        status,reason=results.get(cid,("NOT RUN","No result row"))
        out.append(f'{cid:24} {status}')
        if status=="PASS":
            out.append("  "+reason)
            continue
        path=folder/(cid+".log")
        lines=path.read_text(encoding="utf-8",errors="replace").splitlines() if path.is_file() else []
        out.extend(describe(case,status,reason,lines,node,producer_ms))
        if path.is_file():
            out.append("  Evidence file: "+path.name)
    return "\n".join(out)+"\n"

def report_existing(folder,cases):
    folder=Path(folder)
    meta=json.loads((folder/"metadata.json").read_text(encoding="utf-8"))
    if meta.get("batch")!=1:
        raise ValueError("Offline detailed report currently supports Batch 1 session directories.")
    with (folder/"results.csv").open(newline="",encoding="utf-8-sig") as f:
        rows=list(csv.DictReader(f))
    ids={c["id"] for c in cases}
    if len(rows)!=len({r["test_id"] for r in rows}) or any(r["test_id"] not in ids for r in rows):
        raise ValueError("Duplicate or unexpected result rows.")
    for r in rows:
        if (r["joint"],r["node"],r["batch"],r["revision"])!=(str(meta["joint"]),str(meta["node"]),"1",meta["revision"]):
            raise ValueError("Result identity mismatch.")
    results={r["test_id"]:(r["status"],r["reason"]) for r in rows}
    producer=None
    p=folder/"D05-d.log"
    if p.is_file():
        prefix=f'DISCOVERY,{meta["node"]},0x1017,0,2,'
        entries=[l for l in p.read_text(encoding="utf-8",errors="replace").splitlines() if l.startswith(prefix)]
        if len(entries)==1:
            producer=int(entries[0].split(",")[-1],16)
    print(f'Existing evidence: J{meta["joint"]}, node {meta["node"]}, revision {meta["revision"]}')
    print(render(cases,results,folder,meta["node"],producer),end="")
    return 0
