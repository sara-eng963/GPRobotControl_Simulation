"""Translate a reviewed J2 fixture record to a narrow C initializer."""
import hashlib
import json
import math
import os
from pathlib import Path

from regression_report import evidence_digest

STEPS = {"word": 0, "mask": 0, "expected": 0, "settle_ms": 0}
POSITION_STEPS = {**STEPS, "status_mask": 0, "status_expected": 0}
POSITION_STEPS.pop("mask")
POSITION_STEPS.pop("expected")
POSITION = dict.fromkeys(("initial_control","initial_mask","initial_status","neutral_raw",
    "reference_raw","lower_raw","upper_raw","max_displacement_raw","hold_ms","command_gain",
    "feedback_gain","move_deg","tolerance_deg","move_ms","heartbeat_ms","heartbeat_timeout_ms",
    "command_lower_raw","command_upper_raw","profile_velocity","profile_accel"),0)
STREAM = dict.fromkeys(("initial_cw","initial_mask","initial_status","run_mask","run_status",
    "heartbeat_ms","heartbeat_timeout_us","sync_setting","neutral_cmd","reference_feedback",
    "lower_feedback","upper_feedback","lower_cmd","upper_cmd","neutral_tolerance_raw",
    "tracking_tolerance_raw","command_counts_per_rad","feedback_counts_per_rad","amplitude_rad",
    "max_speed_rad_s","max_accel_rad_s2"),0)
STREAM_TIMING = dict.fromkeys(("cycles","hold_cycles","move_cycles","release_jitter_us",
                              "feedback_timeout_us","stop_budget_us"),0)
VELOCITY = dict.fromkeys(("lower_raw","upper_raw","stopping_reserve_raw"),0)
STEP_NAMES=("enable","stop","disable")


def transport_digest(root):
    idf=os.environ.get("IDF_PATH")
    if not idf:
        raise ValueError("Activate the ESP-IDF environment to identify the transport build")
    sources=(root/"main/d2d_timed.c",root/"components/can_protocol/can_backend_twai.c",
             Path(idf)/"components/esp_driver_twai/esp_twai_onchip.c",root/"sdkconfig")
    return hashlib.sha256("".join(evidence_digest(path) for path in sources).encode()).hexdigest()


def template(root, kind):
    profile = dict({"position":POSITION,"stream":STREAM,"velocity":VELOCITY}[kind])
    if kind!="velocity":
        fields=POSITION_STEPS if kind=="position" else STEPS
        for name in STEP_NAMES+(("trigger",) if kind=="position" else ()):
            profile[name]=[dict(fields)]
    data={"kind":kind,"joint":2,"node":2,"reviewer":"","transport_sha256":transport_digest(root),
          "transport_evidence":"","calibration_evidence":"","motion_evidence":"",
          "reviewed":False,"profile":profile}
    if kind=="position":
        data["controller_heartbeat_verified"]=False
    if kind=="stream":
        data["timing"]=dict(STREAM_TIMING)
        data["stream_prerequisites"]=dict.fromkeys(("pre_sync_feedback_verified","static_hold_verified",
            "stop_without_sync_verified","cache_recovery_verified","no_controller_heartbeat_required",
            "controller_heartbeat_verified"),False)
    return data


def numbers(data, fields, *, signed=(), floating=(), maximum=0xFFFFFFFF):
    if not isinstance(data,dict) or set(data)!=set(fields):
        raise ValueError("Profile fields must match the generated template")
    for name,value in data.items():
        if name in floating:
            if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>0x7FFFFFFF:
                raise ValueError("Invalid finite value for "+name)
        elif type(value) is not int or not ((-0x80000000<=value<=0x7FFFFFFF) if name in signed else
                                             (0<=value<=maximum)):
            raise ValueError("Invalid integer for "+name)
    return data


def initializer(data):
    if isinstance(data,dict):
        return "{"+", ".join(f".{key}={initializer(value)}" for key,value in data.items())+"}"
    if isinstance(data,list):
        return "{"+", ".join(map(initializer,data))+"}"
    if type(data) is bool:
        return "true" if data else "false"
    return repr(data)


def load_profile(root, path, kind):
    path=path.resolve()
    record=json.loads(path.read_text(encoding="utf-8-sig"))
    if (record.get("kind"),record.get("joint"),record.get("node"))!=(kind,2,2) or record.get("reviewed") is not True:
        raise ValueError("The selected phase needs a reviewed J2/node 2 motion profile")
    reviewer=record.get("reviewer")
    if not isinstance(reviewer,str) or not reviewer.strip() or record.get("transport_sha256")!=transport_digest(root):
        raise ValueError("The transport disposition must cover this exact TWAI build")
    attachments={}
    for name in ("transport_evidence","calibration_evidence","motion_evidence"):
        artifact=record.get(name)
        if not isinstance(artifact,str) or not artifact.strip():
            raise ValueError("Missing reviewed "+name)
        evidence=(path.parent/artifact).resolve()
        if evidence==path or not evidence.is_file() or not evidence.stat().st_size:
            raise ValueError("Unavailable reviewed "+name)
        attachments[name]={"path":str(evidence),"sha256":evidence_digest(evidence)}
    if len({value["sha256"] for value in attachments.values()})!=3:
        raise ValueError("Transport, calibration and motion review evidence must each be supplied")

    data=dict(record["profile"])
    signed=("reference_raw","lower_raw","upper_raw","command_lower_raw","command_upper_raw","neutral_cmd",
            "reference_feedback","lower_feedback","upper_feedback","lower_cmd","upper_cmd")
    floating=("command_gain","feedback_gain","move_deg","tolerance_deg","command_counts_per_rad",
              "feedback_counts_per_rad","amplitude_rad","max_speed_rad_s","max_accel_rad_s2")
    if kind=="velocity":
        numbers(data,VELOCITY,signed=signed)
        if not 0<data["stopping_reserve_raw"]*2<data["upper_raw"]-data["lower_raw"]:
            raise ValueError("Velocity travel and independent stopping reserve are inconsistent")
        packed=data
    else:
        steps={}
        for name in STEP_NAMES+(("trigger",) if kind=="position" else ()):
            items=data.pop(name,None)
            if not isinstance(items,list) or not 1<=len(items)<=4:
                raise ValueError("A reviewed one-to-four-step sequence is required for "+name)
            steps[name]=[numbers(item,POSITION_STEPS if kind=="position" else STEPS,maximum=65535) for item in items]
            steps[name+"_n"]=len(items)
        if steps["disable"][-1]["word"] not in (0,2):
            raise ValueError("The final disable word must be a reviewed zero or disable-voltage command")
        fields=POSITION if kind=="position" else STREAM
        numbers(data,fields,signed=signed,floating=floating)
        narrow={"initial_control","initial_mask","initial_status","run_mask","run_status","initial_cw","heartbeat_ms","sync_setting"}
        if any(data[name]>65535 for name in narrow & data.keys()):
            raise ValueError("A 16-bit profile value is out of range")
        if kind=="position":
            reviewed_heartbeat=record.get("controller_heartbeat_verified")
            if type(reviewed_heartbeat) is not bool:
                raise ValueError("Select the independently reviewed controller heartbeat behavior")
            packed={**data,**steps,"approved":True,"node":2,"mode":1,"neutral_index":0x607A,
                    "controller_heartbeat_verified":reviewed_heartbeat}
        else:
            timing=numbers(record["timing"],STREAM_TIMING)
            if any(timing[key]>10000 for key in ("cycles","hold_cycles","move_cycles")):
                raise ValueError("Streaming cycle count exceeds the firmware envelope")
            prereqs=record.get("stream_prerequisites")
            heartbeat={"no_controller_heartbeat_required","controller_heartbeat_verified"}
            required=set(template(root,"stream")["stream_prerequisites"])
            if (not isinstance(prereqs,dict) or set(prereqs)!=required or
                    any(type(v) is not bool for v in prereqs.values()) or
                    not all(prereqs[k] for k in required-heartbeat) or sum(prereqs[k] for k in heartbeat)!=1):
                raise ValueError("All existing streaming prerequisites need independently reviewed evidence")
            packed={**timing,**prereqs,"approved":True,"count":1,"period_us":2000,"motion":True,"full_trace":True,
                    "motor":[{**data,**steps,"id":2,"serial":567,"rpdo_type":1,"tpdo_type":255}]}
    macro={"position":"J2_POSITION_PROFILE","stream":"J2_STREAM_PROFILE","velocity":"J2_VELOCITY_PROFILE"}[kind]
    return f"#define {macro} {initializer(packed)}\n", {
        "profile_sha256":evidence_digest(path),"kind":kind,"reviewer":reviewer,
        "transport_sha256":record["transport_sha256"],"review_evidence":attachments,
    }
