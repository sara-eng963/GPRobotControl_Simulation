"""Offline monitor evidence only; does not open USB, serial or CAN."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

def parse(text, timeout_us=250000):
    if timeout_us <= 0:
        raise ValueError("timeout must be positive")
    rows, transactions, pending = [], [], {}
    begin = end = None
    last = -1
    for line in text.splitlines():
        a = line.strip().split(",")
        tag = a[0]
        if tag == "CAPTURE_BEGIN":
            if begin is not None or len(a) != 4:
                raise ValueError("expected one capture")
            begin = (a[1], int(a[2]), int(a[3]))
            if begin[0] not in ("BENCH_ACK", "LISTEN_ONLY") or begin[1] >= begin[2]:
                raise ValueError("invalid capture header")
        elif tag in ("MON_RX", "MON_ERROR", "CAPTURE_END"):
            if begin is None or end is not None:
                raise ValueError("record outside capture")
            if tag == "CAPTURE_END":
                end = list(map(int, a[1:]))
                if len(end) != 8 or min(end[:4]) < 0:
                    raise ValueError("invalid capture summary")
                continue
            ts = int(a[1])
            if ts < last or not begin[1] <= ts <= begin[2]:
                raise ValueError("invalid timestamp ordering")
            last = ts
            for k, tx in list(pending.items()):
                if ts - tx["request_us"] > timeout_us:
                    if tx["result"] == "PENDING":
                        tx["result"] = "NO_MATCH_IN_WINDOW"
                    del pending[k]
            if tag == "MON_ERROR":
                if len(a) != 3:
                    raise ValueError("invalid error row")
                rows.append(dict(us=ts, kind="ERROR", can_id="", dlc="", flags="", data=a[2], category="BUS_ERROR"))
                continue
            if len(a) != 7:
                raise ValueError("invalid frame row")
            ident, dlc, flags, data = int(a[2],16), int(a[3]), int(a[4]), bytes.fromhex(a[5])
            if not 0 <= ident <= 0x1FFFFFFF or not 0 <= dlc <= 15 or not 0 <= flags <= 7:
                raise ValueError("invalid CAN fields")
            if len(data) != (0 if flags & 2 else min(dlc,8)):
                raise ValueError("bad DLC")
            cat = a[6]
            rows.append(dict(us=ts,kind="RX",can_id=f"{ident:08X}",dlc=dlc,flags=flags,data=data.hex().upper(),category=cat))
            if flags or dlc != 8:
                continue
            key = (ident-0x600, data[1:4].hex())
            if cat == "SDO_UPLOAD":
                if not 0x601 <= ident <= 0x67F or data[0] != 0x40 or any(data[4:]):
                    raise ValueError("inconsistent upload classification")
                tx = dict(node=key[0],object=key[1],request_us=ts,result="PENDING",latency_us=None)
                transactions.append(tx)
                if key in pending:
                    pending[key]["result"]="AMBIGUOUS_DUPLICATE"
                    tx["result"]="AMBIGUOUS_DUPLICATE"
                # Keep ambiguity marker until response or timeout; never credit it.
                pending[key]=tx
            elif cat in ("SDO_UPLOAD_REPLY","SDO_ABORT"):
                valid_cs = (0x80,) if cat == "SDO_ABORT" else (0x43, 0x4B, 0x4F)
                if not 0x581 <= ident <= 0x5FF or data[0] not in valid_cs:
                    raise ValueError("inconsistent response classification")
                key=(ident-0x580,data[1:4].hex())
                tx=pending.pop(key,None)
                if tx is not None and tx["result"]=="PENDING":
                    tx["result"]="MATCHED_ABORT" if cat=="SDO_ABORT" else "MATCHED_REPLY"
                    tx["latency_us"]=ts-tx["request_us"]
                elif tx is None:
                    rows[-1]["category"]="ORPHAN_"+cat
    if begin is None or end is None or end[0] != len(rows):
        raise ValueError("missing/truncated capture or record count mismatch")
    for tx in pending.values():
        if tx["result"]=="PENDING":
            tx["result"]="NO_MATCH_IN_WINDOW" if begin[2]-tx["request_us"]>=timeout_us else "CAPTURE_ENDED"
    counts=Counter(row["category"] for row in rows)
    if counts["BUS_ERROR"]>end[3] or (end[1]==0 and counts["BUS_ERROR"]!=end[3]):
        raise ValueError("error count mismatch")
    results=Counter(tx["result"] for tx in transactions)
    lat=[tx["latency_us"] for tx in transactions if tx["result"]=="MATCHED_REPLY"]
    return dict(mode=begin[0],window_us=begin[2]-begin[1],records=len(rows),
        overflow=end[1],rx_fail=end[2],error_events=end[3],info_rc=end[4],bus_errors=end[5],
        tec=end[6],rec=end[7],categories=dict(counts),transactions=dict(results),
        latency_us=dict(min=min(lat),mean=sum(lat)/len(lat),max=max(lat)) if lat else None,
        capture_quality="NO_REPORTED_ERRORS_OR_LOSS" if not any(end[1:]) else "REVIEW_REQUIRED",
        live_authorization="BLOCKED",first_attempt_success="UNOBSERVABLE",adapter_can_errors="UNOBSERVABLE",
        note="Motor-free captures cannot establish response-dependent GUI behavior; monitor errors are not adapter errors.",
        frames=rows,matched_transactions=transactions)

def main():
    p=argparse.ArgumentParser()
    p.add_argument("log",type=Path)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--timeout-us",type=int,default=250000)
    a=p.parse_args()
    result=parse(a.log.read_text(encoding="utf-8",errors="replace"),a.timeout_us)
    a.out.mkdir(parents=True,exist_ok=True)
    for name,key,fields in (("frames","frames",["us","kind","can_id","dlc","flags","data","category"]),
                            ("transactions","matched_transactions",["node","object","request_us","result","latency_us"])):
        with (a.out/(name+".csv")).open("w",newline="",encoding="utf-8") as f:
            w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(result[key])
    (a.out/"report.json").write_text(json.dumps(result,indent=2),encoding="utf-8")
    print(json.dumps({k:v for k,v in result.items() if k not in ("frames","matched_transactions")},indent=2))
if __name__=="__main__":
    main()
