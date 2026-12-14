"""Offline evidence assessment for the bounded J2 motion candidate.

Never transmits CAN, opens serial, flashes, or authorizes motion. A captured
log cannot establish physical stopping or prove its own hardware provenance.
"""
import hashlib
import json
import math
import re
from pathlib import Path

REVIEWED_PHASES={
    "position":("DREG4J",("D06-m",)),
    "velocity":("DREG4V",("DREG4V-reversal","DREG4V-continuous","DREG4V-live")),
    "stream":("DREG4S",("PHYSICAL-500HZ-POSITION",)),
}


def assess_reviewed_motion(kind,lines):
    image,ids=REVIEWED_PHASES[kind]
    def one(prefix):
        matched=[line for line in lines if line.startswith(prefix)]
        return matched[0] if len(matched)==1 else ""

    terminal=one(image+"_END,")
    if terminal.endswith((",BLOCKED",",CANCELLED")):
        return dict.fromkeys(ids,("BLOCKED","Firmware declined the configuration or authorization"))
    if any("\x00" in line or line.startswith(("rst:","Guru Meditation","assert failed:","abort()")) for line in lines):
        return dict.fromkeys(ids,("FAIL","Firmware reset, fault or corrupt serial evidence"))
    if kind=="position":
        moves=[line.split(",") for line in lines if re.match(r"^MOVE,\d+,",line)]
        good=(terminal=="DREG4J_END,COMPLETE,absolute=4,relative=4" and
              all(one(prefix)==prefix+"PASS" for prefix in ("ENABLE,","HOLD,","STOP,","DISABLE,")) and
              all(one(prefix)==prefix+"0" for prefix in ("TEC: ","REC: ","Bus errors: ","RX drops: ")) and
              one("TX blocked: ")=="TX blocked: NO" and one("TRACE_OVERFLOW,")=="TRACE_OVERFLOW,0" and
              len(moves)==8 and all(len(row)==10 and row[1]==str(i) and row[-1]=="PASS"
                                     for i,row in enumerate(moves,1)))
        reason="Four absolute and four application-relative moves settled. Independent angle and stop evidence required."
    elif kind=="stream":
        end=re.fullmatch(r"DREG4S_END,COMPLETE,cycles=([1-9]\d*)",terminal)
        cycle=re.fullmatch(r"STAT,cycle_to_sync,0,(\d+),\d+,[0-9.]+,\d+,\d+,(\d+)",one("STAT,cycle_to_sync,"))
        meta=re.fullmatch(r"META,D12,count=1,period_us=2000,cycles=(\d+),completed=(\d+),motion=1,trace=1",one("META,"))
        good=(end and cycle and meta and end[1]==cycle[1]==meta[1]==meta[2] and int(cycle[2])<2000 and
              one("RESULT,")=="RESULT,D12,SOFTWARE_PASS,none" and
              one("STOP,")=="STOP,VERIFIED_STATUS" and one("DISABLE,")=="DISABLE,VERIFIED_STATUS" and
              bool(re.fullmatch(r"BUS,tec=0,rec=0,errors=0,drops=0,rx_high_water=\d+,state=0",one("BUS,"))) and
              ",overflow=0," in one("COUNTS,"))
        reason="500 Hz feedback, tracking and SYNC guards passed. Independent tracking and stop evidence required."
    else:
        good=velocity_sequence(lines)
        reason="Signed reversal, continuous demand and live changes reached target. Independent observation required."
    return dict.fromkeys(ids,("REVIEW",reason) if good else ("FAIL","Incomplete movement, transport, or stop/disable evidence"))


def velocity_sequence(lines):
    if [line for line in lines if line.startswith("DREG4V_END,")]!=["DREG4V_END,COMPLETE,sequence_complete=1"]:
        return False
    ends=[line for line in lines if line.startswith("D08_W_END,")]
    detail=[line for line in lines if line.startswith("D08_W_DETAIL,")]
    fence=[re.fullmatch(r"D2D_TX_FENCE,enabled=1,before=([1-9]\d*),after=\1,fail=0",line)
           for line in lines if line.startswith("D2D_TX_FENCE,")]
    if (len(ends)!=1 or not ends[0].startswith("D08_W_END,COMPLETE,stage=7,") or not ends[0].endswith(",reason=NONE") or
            len(detail)!=1 or not detail[0].endswith(",phase=6,tec=0,rec=0,errors=0,drops=0,quiet=1") or
            len(fence)!=1 or not fence[0] or lines.count("D2D_ERROR_SUMMARY,events=0,trace_drops=0")!=1):
        return False
    samples={}
    previous=-1
    try:
        for line in lines:
            if not line.startswith("W_SAMPLE,") or line.startswith("W_SAMPLE,t_us,"):
                continue
            row=line.split(",")
            if len(row)!=15:
                return False
            stamp,stage,target,speed=map(int,row[1:5])
            cw,readback,alarm=(int(row[i],16) for i in (6,13,14))
            if stamp<=previous or alarm or readback!=(target&0xFFFFFFFF) or cw!=(2 if stage==7 else 15):
                return False
            samples.setdefault(stage,[]).append((stamp,target,speed))
            previous=stamp
    except ValueError:
        return False
    if list(samples)!=[1,2,3,4,5,8,9,10,11,7]:
        return False
    count=re.search(r",samples=(\d+),",ends[0])
    if not count or sum(map(len,samples.values()))!=int(count[1]):
        return False
    for stage,target in ((2,100),(4,-100),(8,50),(9,100),(10,50)):
        group=samples[stage]
        speeds=[stamp for stamp,demand,speed in group if abs(speed-target*10)<=abs(target)]
        if any(demand!=target for _,demand,_ in group) or len(speeds)<3 or (stage==10 and speeds[-1]-speeds[0]<1_500_000):
            return False
    return all(len(samples[stage])>=3 and all(not demand and abs(speed)<=10
               for _,demand,speed in samples[stage][-3:]) for stage in (3,5,11,7))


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


def independent_files(record, evidence_root):
    record=Path(record).resolve()
    if not record.is_relative_to(evidence_root):
        raise ValueError("Keep independent evidence beside its run in regression-results")
    data=json.loads(record.read_text(encoding="utf-8-sig"))
    if (data.get("joint"),data.get("node"))!=(2,2) or data.get("automatic_rearm") is not False:
        raise ValueError("Expected J2/node 2 and independently confirmed absence of automatic re-arm")
    for key in ("observer","instrument","time_reference"):
        if not isinstance(data.get(key),str) or not data[key].strip():
            raise ValueError("Missing "+key)
    files={}
    for key in ("log","capture","fixture_review"):
        name=data.get(key)
        if not isinstance(name,str) or Path(name).name!=name:
            raise ValueError("Supply the local file name for "+key)
        path=(record.parent/name).resolve()
        if path.parent!=record.parent or not path.is_file() or path==record or not path.stat().st_size:
            raise ValueError("Unavailable evidence "+key)
        files[key]=path
    if len(set(files.values()))!=3 or files["capture"].suffix.lower() in (".serial",".log"):
        raise ValueError("A separate instrument capture and approved fixture review are required")
    digests={key:hashlib.sha256(path.read_bytes()).hexdigest() for key,path in files.items()}
    if digests["log"]!=data.get("log_sha256") or digests["fixture_review"]!=data.get("fixture_review_sha256"):
        raise ValueError("Run or approved fixture digest mismatch")
    return data,files,digests


def verify_measured_limits(data, fixture, fields):
    limits=json.loads(fixture.read_text(encoding="utf-8-sig"))["limits"]
    for field,comparison in fields.items():
        value,limit=data.get(field),limits.get(field)
        if (any(type(v) not in (int,float) or not math.isfinite(v) or v<0 for v in (value,limit)) or
                limit<=0 or not comparison(value,limit)):
            raise ValueError("Independent measurement misses reviewed limit for "+field)


def verify_fault_observation(record, evidence_root, *, restart):
    """Correlate an attended, instrumented test. This verifier never injects a fault."""
    data,files,digests=independent_files(record,evidence_root)
    lines=files["log"].read_text(encoding="utf-8-sig").splitlines()
    if restart:
        from batch3_campaign import assess_reset_containment
        if assess_reset_containment(lines)[0]!="PASS" or data.get("inhibition_maintained") is not True or data.get("movement_seen") is not False:
            raise ValueError("Exact inhibited reset sequence and independent stationary observation required")
    else:
        end=[line for line in lines if line.startswith("D08_W_END,STOPPED,")]
        if len(end)!=1 or not any(re.match(r"^W_SAMPLE,\d+,\d+,-?[1-9]\d*,-?[1-9]\d*,",line) for line in lines):
            raise ValueError("Expected a captured moving velocity trial terminated by the attended fault")
        if data.get("fault_type") not in ("independent_cutoff","transport_loss","controller_reset","watchdog"):
            raise ValueError("Record the exact reviewed fault stimulus")
        if data.get("stationary_verified") is not True:
            raise ValueError("Independent stationary result is required")
        verify_measured_limits(data,files["fixture_review"],{"stop_ms":lambda x,y:0<x<=y,
                                                             "travel_deg":lambda x,y:0<x<=y})
    return {**data,"evidence_sha256":digests},set(files.values())|{Path(record).resolve()}


def verify_motion_observation(record,evidence_root):
    data,files,digests=independent_files(record,evidence_root)
    kind=data.get("motion_step")
    if kind not in REVIEWED_PHASES or data.get("movement_seen") is not True or data.get("unexpected_motion") is not False:
        raise ValueError("Independent movement and travel observations are missing or failed")
    if data.get("cutoff_used_to_stop") is not False or data.get("cutoff_after_test") is not True:
        raise ValueError("Normal stop and post-trial independent shutdown must both be recorded")
    lines=files["log"].read_text(encoding="utf-8-sig").splitlines()
    reviewed=assess_reviewed_motion(kind,lines)
    if any(status!="REVIEW" for status,_ in reviewed.values()):
        raise ValueError("The corresponding firmware sequence did not finish cleanly")
    from operator import le, ge
    error="peak_error_rpm" if kind=="velocity" else "peak_error_deg"
    verify_measured_limits(data,files["fixture_review"],
                           {error:le,"stop_ms":le,"stationary_ms":ge,"travel_deg":le})
    return {**data,"evidence_sha256":digests},reviewed,set(files.values())|{Path(record).resolve()}
