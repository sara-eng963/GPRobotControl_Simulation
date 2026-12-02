"""Strict decoding of benchmark-only ARM cycle/overlap/fault evidence."""
from .common import BenchmarkError
from .phases import NAMES

FAULTS={"can-heartbeat-loss":1,"can-feedback-loss":2,"ft-timeout":3,"storage-write-failure":4,"ipc-interruption":5}
PROFILES=("baseline","long-line","arc","ik","capacity","overlap",*FAULTS)
HEADER=20
CYCLES=32
WORDS=HEADER+CYCLES*48+10*16+6+1
GUARD=0xC01DF00D
# Driver geometry, not a claim about the absent production board provider.
DRIVER_CAPACITY=(67108864//2-4096)//24

def configuration(profile="baseline",repetitions=2,storage_samples=None):
    if profile not in PROFILES: raise BenchmarkError("Unknown ARM stress profile")
    if type(repetitions) is not int or not 2<=repetitions<=CYCLES:
        raise BenchmarkError("--repetitions must be 2..32")
    if storage_samples is None: storage_samples=20000 if profile=="capacity" else 10000
    if type(storage_samples) is not int or not 2048<=storage_samples<=DRIVER_CAPACITY:
        raise BenchmarkError("--storage-samples must be 2048.."+str(DRIVER_CAPACITY))
    if profile=="long-line" and storage_samples<10000:
        raise BenchmarkError("Legacy long-line requires storage capacity >=10000")
    return dict(profile=profile,repetitions=repetitions,storage_samples=storage_samples)

def decode(words,tasks,arena,expected,fault_mode=0,require_complete=True):
    if len(words)!=WORDS or words[:2]!=[0x5354524D,1] or words[15]!=GUARD or words[-1]!=GUARD:
        raise BenchmarkError("Missing/corrupt ARM stress evidence")
    if words[2]!=expected["repetitions"] or words[4]!=expected["storage_samples"] or words[8]!=fault_mode:
        raise BenchmarkError("Stress image/CLI identity mismatch")
    count=words[3]
    if not 0<=count<=words[2]<=CYCLES or words[5]!=DRIVER_CAPACITY or words[6]!=24:
        raise BenchmarkError("Invalid cycle/storage capacity counters")
    slot=((4096+words[4]*words[6]+4095)//4096)*4096
    if words[7]!=slot or 2*slot>67108864: raise BenchmarkError("Invalid two-slot storage footprint")
    if len(tasks)>32: raise BenchmarkError("Stress trace task overflow")
    if require_complete and not fault_mode and count!=words[2]: raise BenchmarkError("Incomplete operating cycles")
    if (words[18] and fault_mode!=1) or (words[19] and fault_mode!=2):
        raise BenchmarkError("Unexpected dropped-frame source")
    if not fault_mode and require_complete and (any(words[9:14]) or any(words[18:20])): raise BenchmarkError("Unexpected fault evidence in positive image")
    cycles=[]; previous_hwm={}; baseline=None; total_generated=0
    previous_end=0; previous_minimum=arena
    keys=("start_tick","end_tick","free_before_bytes","free_after_bytes","minimum_ever_free_bytes",
          "validations","stored_samples","commits","playbacks","consumed_samples","skipped_samples",
          "generated_samples","c_heap_before_bytes","c_heap_after_bytes","allocation_failures","creation_failures")
    for i in range(count):
        raw=words[HEADER+i*48:HEADER+(i+1)*48]; r=dict(zip(keys,raw[:16]))
        if not r["start_tick"]<=r["end_tick"] or not 0<=r["minimum_ever_free_bytes"]<=r["free_after_bytes"]<=arena:
            raise BenchmarkError("Invalid cycle memory/time counters")
        if r["start_tick"]<previous_end or r["minimum_ever_free_bytes"]>previous_minimum:
            raise BenchmarkError("Nonmonotonic cycle time/heap minimum")
        previous_end=r["end_tick"]; previous_minimum=r["minimum_ever_free_bytes"]
        if baseline is None: baseline=(r["free_before_bytes"],r["c_heap_before_bytes"])
        if (r["free_before_bytes"],r["c_heap_before_bytes"])!=baseline or (r["free_after_bytes"],r["c_heap_after_bytes"])!=baseline:
            raise BenchmarkError("Persistent heap growth across repeated cycles")
        if r["allocation_failures"] or r["creation_failures"] or r["validations"]!=1 or r["commits"]!=1 or r["playbacks"]!=(2 if i==0 else 1):
            raise BenchmarkError("Incomplete cycle or allocation failure")
        n=r["generated_samples"]
        if not 512<=n<=words[4] or r["stored_samples"]!=n or r["consumed_samples"]+r["skipped_samples"]!=n*r["playbacks"]:
            raise BenchmarkError("Generated/stored/consumed cycle accounting mismatch")
        if expected["profile"]=="capacity" and n<words[4]-512:
            raise BenchmarkError("Capacity trajectory did not approach configured limit")
        stack=[]
        for j,t in enumerate(tasks):
            h=raw[16+j]
            if h==0 or h==0xFFFFFFFF or 4*h>t["allocated_stack_bytes"] or h>previous_hwm.get(t["name"],h):
                raise BenchmarkError("Missing/nonmonotonic/exhausted cycle stack evidence")
            previous_hwm[t["name"]]=h
            stack.append(dict(name=t["name"],high_water_words=h,reservation_bytes=t["allocated_stack_bytes"],
                remaining_bytes=h*4,cumulative_used_bytes=t["allocated_stack_bytes"]-h*4))
        if any(h!=0xFFFFFFFF for h in raw[16+len(tasks):]): raise BenchmarkError("Unexpected cycle stack record")
        r.update(cycle=i+1,tasks=stack); cycles.append(r); total_generated+=n
    if not fault_mode and require_complete and total_generated!=words[16]: raise BenchmarkError("Global generated counter mismatch")
    overlap=[]
    limits=(64,512,512,32,256,256)
    names=("validation_queue","trajectory_ring","ft_receive_bytes","supervisor_queue","storage_page_bytes","storage_read_batch_samples")
    for i,phase in enumerate(NAMES):
        raw=words[HEADER+CYCLES*48+i*16:HEADER+CYCLES*48+(i+1)*16]
        if not raw[0]:
            if any(raw): raise BenchmarkError("Partial occupancy record")
            continue
        if raw[2]!=i or any(n>limit for n,limit in zip(raw[3:9],limits)):
            raise BenchmarkError("Buffer occupancy exceeds supported capacity")
        if not 1<=raw[9]<=len(tasks) or not 0<=raw[11]<=raw[10]<=arena or raw[12] or raw[13]:
            raise BenchmarkError("Invalid occupancy memory/task counters")
        score=sum(n*1024//limit for n,limit in zip(raw[3:8],limits[:5]))
        if raw[15]!=score: raise BenchmarkError("Invalid simultaneous occupancy score")
        overlap.append(dict(phase=phase,observations=raw[0],tick=raw[1],occupancy=dict(zip(names,raw[3:9])),
            task_count=raw[9],free_heap_bytes=raw[10],minimum_free_heap_bytes=raw[11],c_heap_peak_bytes=raw[14],score=score))
    if require_complete and (not overlap or sum(r["observations"] for r in overlap)!=words[14]):
        raise BenchmarkError("Missing/incomplete simultaneous occupancy observations")
    if require_complete and not fault_mode and expected["profile"]=="overlap" and not any(
            o["phase"] in {"Validation","Playback"} and o["occupancy"]["ft_receive_bytes"]>=102 and
            (o["occupancy"]["validation_queue"] or o["occupancy"]["trajectory_ring"]) for o in overlap):
        raise BenchmarkError("No overlapping F/T reception and trajectory service activity observed")
    operating=[o for o in overlap if o["phase"] not in {"Buffer saturation","Fault/E-stop"}]
    maxima=words[-7:-1]
    if any(n>limit for n,limit in zip(maxima,limits)) or any(
            o["occupancy"][name]>maxima[i] for o in overlap for i,name in enumerate(names)):
        raise BenchmarkError("Corrupt independent occupancy maxima")
    return dict(communication_diagnostics=dict(ft_link_timeouts=words[17],heartbeat_frames_dropped=words[18],feedback_frames_dropped=words[19]),
        independent_occupancy_maxima=dict(zip(names,maxima)),
        status="MEASURED" if require_complete else "PARTIAL",cycles_requested=words[2],cycles_completed=count,
        cycles=cycles,storage_capacity_samples=words[4],driver_geometry_limit_samples=words[5],sample_bytes=words[6],
        two_slot_external_bytes=2*slot,production_capacity_samples=None,
        tested_samples_per_cycle=[r["generated_samples"] for r in cycles],generated_samples=words[16],
        heaviest_operating_overlap=max(operating,key=lambda r:r["score"]) if operating else None,
        overlaps=overlap,heaviest_observed_overlap=max(overlap,key=lambda r:r["score"]) if overlap else None,
        fault=dict(mode=words[8],injected_tick=words[9],observed_tick=words[10],state=words[11],code=words[12],asserted=words[13]),
        guard_status="INTACT",allocation_failures=0,creation_failures=0,
        interpretation="Overlap tuples are co-observed, not sums of independent peaks. Score sums occupied fractions (1024/full resource), not bytes. Task high-water marks remain lifetime cumulative. Capacity-phase tuples include deliberate existing saturation stimuli, not ordinary operation. Validation and playback are separate Supervisor states and NOR rejects playback while writing, so concurrent maxima are not promised. Successful read-batch sizes are observed at the provider boundary; private staging-array occupancy between callbacks remains unmeasured. Production board capacity remains unspecified.")

def validate_agreement(stress,application,final):
    pairs=(("generated_samples","validated_samples"),("stored_samples","storage_writes"),
           ("validations","validations"),("commits","storage_commits"),("playbacks","playbacks"),
           ("consumed_samples","playback_samples"),("skipped_samples","skipped_playback_samples"))
    for source,target in pairs:
        if sum(r[source] for r in stress["cycles"])!=application[target]:
            raise BenchmarkError("Cycle/application counters disagree: "+target)
    if not stress["cycles"] or stress["cycles"][-1]["free_after_bytes"]!=final["current_free_heap_bytes"]:
        raise BenchmarkError("Post-cycle heap changed")


def validate_fault(result,expected,mode):
    from .application import decode as application_decode, EXPECTED_TASKS
    if not result.get("scheduler_and_ticks_verified"): raise BenchmarkError("Fault scheduler/ticks unverified")
    final=result["samples"][-1]; data=application_decode(final["application_words"])
    if not final["heap_initialized"] or data["status"]!=1 or data["failure_line"] or final["dynamic_allocation_failures"] or final["task_creation_failures"]:
        raise BenchmarkError("Fault image incomplete or unrelated allocation/assertion failure")
    tasks=final["tasks"]
    if len(tasks)!=len(EXPECTED_TASKS) or {t["name"] for t in tasks}!=set(EXPECTED_TASKS):
        raise BenchmarkError("Fault image task set incomplete")
    for t in tasks:
        if t["allocated_stack_bytes"]!=EXPECTED_TASKS[t["name"]] or not t["active"] or not t["switches"] or not t["high_water_words"]:
            raise BenchmarkError("Fault task stack/execution evidence invalid")
    s=decode(result.get("stress_words",[]),tasks,final["heap_arena_bytes"],expected,mode)
    f=s["fault"]
    if f["asserted"]!=1 or not 0<f["injected_tick"]<f["observed_tick"] or s["cycles_completed"]!=0:
        raise BenchmarkError("Fault injection/observation not established")
    stage={1:(2,6),2:(5,30),3:(3,14),4:(4,14),5:(2,6)}.get(mode)
    if stage is None or (data["phase"],data["completed_mask"])!=stage or data["task_count"]!=len(EXPECTED_TASKS):
        raise BenchmarkError("Fault workload stage incomplete")
    if data["last_state"]!=f["state"]: raise BenchmarkError("Fault state snapshots disagree")
    if mode==2 and (data["validations"]!=1 or data["storage_commits"]!=1 or data["validated_samples"]<512 or data["validated_samples"]!=data["storage_writes"]):
        raise BenchmarkError("No real validation/commit before feedback fault")
    if mode==2 and s["generated_samples"]!=data["validated_samples"]:
        raise BenchmarkError("Feedback fault generated counter mismatch")
    if mode==4 and s["generated_samples"]<64: raise BenchmarkError("No real generation before write failure")
    comm=s["communication_diagnostics"]
    if mode==1 and not comm["heartbeat_frames_dropped"]: raise BenchmarkError("No heartbeat actually dropped")
    if mode==2 and not comm["feedback_frames_dropped"]: raise BenchmarkError("No feedback actually dropped")
    if mode==3 and (not comm["ft_link_timeouts"] or not data["ft_frames"]): raise BenchmarkError("No production F/T link timeout observed")
    code=f["code"]&0xFFFF
    if mode in (1,2,5):
        allowed={1:{0xE111,0xE0B1},2:{18},5:{0xE018}}[mode]
        if f["state"]!=11 or code not in allowed or data["last_fault"]!=f["code"] or not data["restart_denied"] or not data["safe_output_calls"]:
            raise BenchmarkError("Wrong production fault containment outcome")
        if mode==2 and data["last_execution_error"]!=18: raise BenchmarkError("No cyclic feedback watchdog evidence")
    elif mode==3:
        if f["state"]!=3 or f["code"] or data["last_fault"]: raise BenchmarkError("F/T timeout policy mismatch")
    elif mode==4:
        if f["state"]!=2 or f["code"]!=28 or data["last_validation_error"]!=28 or data["last_validation_result"]!=3 or data["storage_writes"]!=64 or data["storage_commits"]:
            raise BenchmarkError("Storage write rejection not established")
    else: raise BenchmarkError("Unknown fault mode")
    if not any(r["phase"]=="Fault/E-stop" for r in s["overlaps"]): raise BenchmarkError("No fault-phase occupancy evidence")
    result.update(stress=s,application=data,validation="PASS",classification="ARM_ASSERTED_FAULT_POLICY_MEASURED")
    return s


def summarize_runs(application):
    """Per-execution maxima; independent maxima must never imply simultaneity."""
    runs=[("application",application)]
    if application.get("negative_test"): runs.append(("reader-negative",application["negative_test"]))
    if application.get("fault_test"): runs.append(("fault",application["fault_test"]))
    rows=[]; rejected=[]
    for name,r in runs:
        if r.get("validation")!="PASS" or not r.get("samples"):
            final=(r.get("samples") or [{}])[-1]
            rejected.append(dict(execution=name,validation=r.get("validation","UNVERIFIED"),
                classification=r.get("classification"),log=r.get("log"),
                configured_storage_samples=r.get("storage_samples",r.get("variant",{}).get("storage_samples")),
                unaccepted_application_counters={key:r.get("application",{}).get(key) for key in
                    ("status","failure_line","phase","validations","validated_samples","storage_writes","storage_commits","playbacks","playback_samples","skipped_playback_samples")},
                allocation_failures=final.get("dynamic_allocation_failures"),creation_failures=final.get("task_creation_failures"),
                exhausted_task_watermarks=[t["name"] for t in final.get("tasks",[]) if t.get("high_water_words")==0]))
            continue
        final=r["samples"][-1]
        rows.append(dict(execution=name,profile=r.get("stress_profile",r.get("variant",{}).get("stress_profile",application.get("stress_profile"))),
            elf_sha256=r.get("elf_sha256"),heap_peak_bytes=final.get("observed_peak_heap_bytes"),
            minimum_free_heap_bytes=final.get("minimum_ever_free_heap_bytes"),
            c_heap_peak_bytes=r.get("application",{}).get("c_heap_peak_break_growth_bytes"),
            allocation_failures=final.get("dynamic_allocation_failures"),creation_failures=final.get("task_creation_failures"),
            tasks=final["tasks"],stress=r.get("stress"),phase_memory=r.get("phase_memory")))
    task_max={}
    for row in rows:
        for t in row["tasks"]:
            used=t.get("observed_used_stack_bytes")
            if used is None: continue
            old=task_max.get(t["name"])
            if old is None or used>old["used_bytes"]:
                task_max[t["name"]]=dict(used_bytes=used,reservation_bytes=t["allocated_stack_bytes"],remaining_bytes=t["minimum_remaining_stack_bytes"],execution=row["execution"])
    heaps=[r for r in rows if r["heap_peak_bytes"] is not None]
    maximum=max(heaps,key=lambda r:r["heap_peak_bytes"]) if heaps else None
    return dict(executions=rows,rejected_executions=rejected,maximum_observed_heap_bytes=maximum["heap_peak_bytes"] if maximum else None,
        heap_peak_execution=maximum["execution"] if maximum else None,task_maxima=task_max,
        interpretation="Independent maxima across separately executed images, not a simultaneous SRAM total or a production memory minimum. Cumulative stacks and heap arena are already included in their respective ELF sections.")


def markdown(summary):
    lines=["", "## Runtime stress evidence", "", summary["interpretation"], "",
        "Largest observed heap: "+str(summary["maximum_observed_heap_bytes"])+" B; execution: "+str(summary["heap_peak_execution"])+".",
        "", "| Task | Maximum written-use B | Reservation B | Remaining B | Execution |", "|---|---:|---:|---:|---|"]
    for name,t in summary["task_maxima"].items():
        lines.append(f"| {name} | {t['used_bytes']} | {t['reservation_bytes']} | {t['remaining_bytes']} | {t['execution']} |")
    for rejected in summary.get("rejected_executions",[]):
        lines += ["", "Rejected/unverified execution (excluded from accepted maxima): "+str(rejected)]
    for r in summary["executions"]:
        lines += ["", f"### {r['execution']} / {r['profile']}", "", f"Heap peak {r['heap_peak_bytes']} B; C-library break peak {r['c_heap_peak_bytes']} B; allocation/creation failures {r['allocation_failures']}/{r['creation_failures']}."]
        s=r.get("stress")
        if not s: continue
        lines += [f"Cycles {s['cycles_completed']}/{s['cycles_requested']}; tested samples {s['tested_samples_per_cycle']}; configured external limit {s['storage_capacity_samples']}; two slots {s['two_slot_external_bytes']} external bytes; driver geometry limit {s['driver_geometry_limit_samples']}; production board limit UNVERIFIED.",
            "", "| Cycle | Heap before/after B | C break before/after B | Generated/stored | Playback count | Consumed/skipped |", "|---|---|---|---|---:|---|"]
        for c in s["cycles"]:
            lines.append(f"| {c['cycle']} | {c['free_before_bytes']}/{c['free_after_bytes']} | {c['c_heap_before_bytes']}/{c['c_heap_after_bytes']} | {c['generated_samples']}/{c['stored_samples']} | {c['playbacks']} | {c['consumed_samples']}/{c['skipped_samples']} |")
        lines += ["", "Co-observed high-occupancy tuples (one highest fraction score per phase):", "", "| Phase | Tick | Validation /64 | Playback /512 | F/T bytes /512 | Supervisor /32 | NOR page B /256 | Read batch samples /256 |", "|---|---:|---:|---:|---:|---:|---:|---:|"]
        for o in s["overlaps"]:
            d=o["occupancy"]
            lines.append(f"| {o['phase']} | {o['tick']} | {d['validation_queue']} | {d['trajectory_ring']} | {d['ft_receive_bytes']} | {d['supervisor_queue']} | {d['storage_page_bytes']} | {d['storage_read_batch_samples']} |")
        lines += ["", "Independent occupancy maxima (not simultaneous): "+str(s["independent_occupancy_maxima"]),
            "Highest operating overlap (excludes deliberate saturation and fault phases): "+str(s["heaviest_operating_overlap"])]
        lines += ["", "Workspace/evidence guards: "+s["guard_status"]+"; fault policy: "+str(s["fault"])+"; communication diagnostics: "+str(s["communication_diagnostics"])+".",s["interpretation"]]
    return "\n".join(lines)+"\n"
