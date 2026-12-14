"""Offline evidence assessment for the bounded J2 motion candidate.

Never transmits CAN, opens serial, flashes, or authorizes motion. A captured
log cannot establish physical stopping or prove its own hardware provenance.
"""
import hashlib
import json
import math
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


def normal_stop_trace(lines):
    """Validate complete bounded-W zero-demand and disabled feedback."""
    if assess_motion_log(lines)["DREG4W"]!="REVIEW":
        return None
    commands=[re.fullmatch(r"W_COMMAND,(\d+),(\d+)",line)
              for line in lines if line.startswith("W_COMMAND,")]
    if not all(commands) or [int(match[1]) for match in commands]!=[1,2,3,7]:
        return None
    times=[int(match[2]) for match in commands]
    if times!=sorted(set(times)) or times[3]-times[2]>1_950_000:
        return None
    end=[line for line in lines if line.startswith("D08_W_END,COMPLETE,")]
    count=re.search(r",samples=(\d+),",end[0]) if len(end)==1 else None
    samples=[]
    for line in lines:
        if not line.startswith("W_SAMPLE,") or line.startswith("W_SAMPLE,t_us,"):
            continue
        row=line.split(",")
        if len(row)!=15:
            return None
        try:
            samples.append((*(int(value) for value in row[1:5]),
                            int(row[6],16),int(row[7],16),int(row[13],16),int(row[14],16)))
        except ValueError:
            return None
    if not count or len(samples)!=int(count[1]) or sorted({sample[0] for sample in samples})!=[s[0] for s in samples]:
        return None
    zero=[s for s in samples if s[1]==3]
    disabled=[s for s in samples if s[1]==7]
    for group,cw,min_time in ((zero[-3:],15,times[2]), (disabled,2,times[3])):
        if len(group)<3 or any(t<min_time or target or abs(speed)>10 or control!=cw or target_read or alarm or
                               (cw==2 and status not in (0x0414,0x0434))
                               for t,_,target,speed,control,status,target_read,alarm in group):
            return None
    if not any(s[1]==2 and s[2]==100 and 900<=s[3]<=1100 for s in samples):
        return None
    details=[line for line in lines if line.startswith("D08_W_DETAIL,")]
    if len(details)!=1 or ",phase=6," not in details[0]:
        return None
    return {"zero_command_us":times[2],"zero_feedback_us":zero[-3][0]-times[2],
            "disabled_dwell_us":disabled[-1][0]-disabled[0][0]}


def verify_observation(log, record):
    """Associate independent measured stop evidence with one immutable serial log."""
    log=Path(log).resolve()
    record=Path(record).resolve()
    if record.parent!=log.parent:
        raise ValueError("Keep the observation and its measurements beside the original motion log")
    data=json.loads(record.read_text(encoding="utf-8"))
    digest=hashlib.sha256(log.read_bytes()).hexdigest()
    if data.get("log_sha256")!=digest or (data.get("joint"),data.get("node"))!=(2,2):
        raise ValueError("Motion log digest or J2 identity mismatch")
    for field in ("observer","instrument","time_reference"):
        if not isinstance(data.get(field),str) or not data[field].strip():
            raise ValueError("Missing independent observation field "+field)
    capture=data.get("capture")
    if not isinstance(capture,str) or Path(capture).name!=capture:
        raise ValueError("Capture must name the independent measurement file in the run directory")
    measurement=(record.parent/capture).resolve()
    if (measurement.parent!=log.parent or measurement in (log,record) or
            measurement.name.endswith(".serial") or not measurement.is_file() or not measurement.stat().st_size):
        raise ValueError("Missing independent measurement capture")
    motion=normal_stop_trace(log.read_text(encoding="utf-8-sig").splitlines())
    if motion is None:
        raise ValueError("Missing complete clean bounded motion, zero-demand or disabled feedback")
    stop,dwell=data.get("stop_ms"),data.get("stationary_ms")
    if (type(stop) not in (int,float) or not math.isfinite(stop) or not 0<stop<=1800 or
            type(dwell) not in (int,float) or not math.isfinite(dwell) or dwell<500 or
            data.get("movement_seen") is not True or data.get("cutoff_used_to_stop") is not False or
            data.get("unexpected_motion") is not False or data.get("cutoff_after_test") is not True):
        raise ValueError("Measured normal-stop criteria not met")
    return {**data,**motion,"measurement_sha256":hashlib.sha256(measurement.read_bytes()).hexdigest()}
