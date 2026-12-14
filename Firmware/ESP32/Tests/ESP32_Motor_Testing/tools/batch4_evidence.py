"""Offline evidence assessment for the bounded J2 motion candidate.

Never transmits CAN, opens serial, flashes, or authorizes motion. A captured
log cannot establish physical stopping or prove its own hardware provenance.
"""
import hashlib
import json
import re
from pathlib import Path

def assess_motion_log(lines):
    def one(prefix):
        rows=[s for s in lines if s.startswith(prefix)]
        return rows[0] if len(rows)==1 else ""
    def fields(row):
        return dict(part.split("=",1) for part in row.split(",") if "=" in part)
    end=one("D08_W_END,")
    final=fields(end)
    detail=fields(one("D08_W_DETAIL,"))
    tx=fields(one("D08_W_LAST_TX_BEFORE_CLEANUP,"))
    profile=fields(one("D08_W_MANUAL_PROFILE,"))
    fence=fields(one("D2D_TX_FENCE,"))
    bus_errors=[fields(s) for s in lines if s.startswith("D2D_BUS_ERROR,")]
    fault=any(s.startswith(("rst:","Guru Meditation","assert failed:","abort()")) for s in lines)
    ack=any(e.get("ack_err")=="1" for e in bus_errors)
    complete=end.startswith("D08_W_END,COMPLETE,")
    clean=all(detail.get(k)=="0" for k in ("tec","rec","errors","drops")) and detail.get("quiet")=="1"
    fenced=(fence.get("enabled")=="1" and fence.get("fail")=="0" and
            bool(re.fullmatch(r"[1-9]\d*",fence.get("before",""))) and fence.get("before")==fence.get("after"))
    # A final status report does not replace measured stop/physical acceptance.
    # The legacy abort marker is unconditional even on a completed test.
    if not end:
        result,reason="FAIL","Missing or duplicate terminal result"
    elif fault or not complete or not clean or not fenced or final.get("stage")!="7" or final.get("reason")!="NONE" or profile.get("reached")!="1" or bus_errors:
        result,reason="FAIL",final.get("reason","Incomplete transport or motion evidence")
        if ack:
            reason="ACK error on "+tx.get("id","unknown COB-ID")+"; "+reason
    else:
        result,reason="REVIEW","Firmware reports completed bounded trial; independent physical stop and evidence provenance still required"
    samples=[]
    for line in lines:
        if not line.startswith("W_SAMPLE,") or line.startswith("W_SAMPLE,t_us,"):
            continue
        columns=line.split(",")
        if len(columns)!=15:
            continue
        try:
            t,stage,target,speed,pos=map(int,columns[1:6])
        except ValueError:
            continue
        if stage==2 and target!=0:
            samples.append((t,target,speed,pos))
    return {"DREG4W":result,"reason":reason,"ack_error_observed":ack,
            "last_tx_id":tx.get("id"),"tec":detail.get("tec"),
            "nonzero_demand_feedback_samples":len(samples),
            "position_change_observed":len({s[3] for s in samples})>1,
            "peak_abs_motor_rpm":max((abs(s[2])/10 for s in samples),default=None),
            "physical_normal_stop":"UNVERIFIED",
            "dependent_motion":"BLOCKED","full_batch4":"NOT QUALIFIED"}

def review_file(path):
    raw=Path(path).read_bytes()
    # Windows PowerShell redirection can produce UTF-16 with a BOM.
    encoding="utf-16" if raw.startswith((b"\xff\xfe",b"\xfe\xff")) else "utf-8-sig"
    data=assess_motion_log(raw.decode(encoding,errors="replace").splitlines())
    data["log_sha256"]=hashlib.sha256(raw).hexdigest()
    data["source"]=str(Path(path).resolve())
    print(json.dumps(data,indent=2))
    return 1
