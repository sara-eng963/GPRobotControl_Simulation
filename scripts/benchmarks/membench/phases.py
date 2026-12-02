"""Decode cumulative target checkpoints. Never infer independent phase stacks."""
from .common import BenchmarkError
NAMES = ("Startup/commissioning", "Homing/IDLE", "Teaching/F-T", "Generation/IK",
         "Validation", "External storage", "Playback", "Pause/resume", "Buffer saturation", "Fault/E-stop")

def summarize(words, tasks, arena):
    if len(tasks)>32: raise BenchmarkError("Too many traced tasks")
    if len(words)!=404 or words[:4]!=[0x50484D42,1,10,32]:
        raise BenchmarkError("Invalid phase checkpoint buffer")
    rows=[]
    for i,name in enumerate(NAMES):
        r=words[4+i*40:4+(i+1)*40]
        row=dict(phase=name,checkpoints=r[0],status="OBSERVED" if r[0] else "UNMEASURED")
        if r[0]:
            if not 0<=r[3]<=r[4]<=r[2]<=arena or not 1<=r[5]<=len(tasks):
                raise BenchmarkError("Impossible phase heap/task counters")
            stack=[]
            for j,t in enumerate(tasks):
                hwm=r[8+j]
                if hwm==0xFFFFFFFF: continue
                if hwm==0 or hwm*4>t["allocated_stack_bytes"]:
                    raise BenchmarkError("Phase HWM exceeds reservation")
                stack.append(dict(name=t["name"],high_water_words=hwm,
                    cumulative_used_bytes=t["allocated_stack_bytes"]-4*hwm,
                    independent_phase_peak_bytes=None, inside_heap=t.get("allocation","static")!="static"))
            row.update(last_tick=r[1],current_free_heap_bytes=r[2],
                lifetime_minimum_free_heap_bytes=r[3],sampled_minimum_free_heap_bytes=r[4],
                sampled_heap_peak_bytes=arena-r[4],lifetime_heap_peak_bytes=arena-r[3],
                task_count=r[5],allocation_failures=r[6],creation_failures=r[7],tasks=stack)
            row["cumulative_used_envelope_bytes"]=arena-r[4]+sum(t["cumulative_used_bytes"] for t in stack if not t["inside_heap"])
        rows.append(row)
    observed=[r for r in rows if r["checkpoints"]]
    maximum=max((r["cumulative_used_envelope_bytes"] for r in observed),default=None)
    return dict(rows=rows,largest_observed_cumulative_envelope_bytes=maximum,
        checkpoint_phases_with_largest_envelope=[r["phase"] for r in observed if r["cumulative_used_envelope_bytes"]==maximum],
        interpretation="Envelope combines sampled heap usage and static-stack lifetime watermarks (dynamic stacks are already in heap), not simultaneous occupancy or independent phase demand. The producing phase of an earlier stack peak is unknown; reservations remain allocated in every phase.")

def attribution(image, final, variant=None):
    tasks=final["tasks"]
    static_stacks=sum(t["allocated_stack_bytes"] for t in tasks if t["allocation"]=="static")
    dynamic_stacks=sum(t["allocated_stack_bytes"] for t in tasks if t["allocation"]!="static")
    heap=final["heap_arena_bytes"]
    shared=sum(a["end"]-a["start"] for a in image["allocations"] if a["bank"]=="SRAM4")
    remaining=image["sram_section_bytes"]-static_stacks-heap-shared
    if remaining<0: raise BenchmarkError("SRAM attribution exceeds linked sections")
    # Object contributions use live linker addresses, never discarded/debug rows.
    import re
    from pathlib import Path
    from .static import union, length
    categories={"virtual_device_nonstack_bytes":[],"test_harness_nonstack_bytes":[]}
    if variant:
        objects={s["object"]:s["source"] for s in variant["compiled_sources"]}
        text=Path(image["elf"]).with_suffix(".map").read_text().split("Linker script and memory map",1)[-1]
        excluded=[(t["stack_address"],t["stack_address"]+t["allocated_stack_bytes"]) for t in tasks]
        heap_symbol=image["symbols"]["ucHeap"]
        excluded += [(heap_symbol["address"],heap_symbol["address"]+heap)]
        excluded += [(a["start"],a["end"]) for a in image["allocations"] if a["bank"]=="SRAM4"]
        for match in re.finditer(r"\.\S+\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+(\S+\.o)",text):
            start,size=int(match[1],16),int(match[2],16)
            source=objects.get(match[3],"")
            category=("virtual_device_nonstack_bytes" if ("/Sim/" in source or source.endswith("w25q_nor_model.c")) else
                      "test_harness_nonstack_bytes" if "/MemoryBenchmark/" in source else None)
            if not category or not size: continue
            if not any(a["start"]<=start and start+size<=a["end"] for a in image["allocations"]): continue
            spans=[(start,start+size)]
            for lo,hi in union(excluded):
                spans=[piece for a,b in spans for piece in ((a,min(b,lo)),(max(a,hi),b)) if piece[0]<piece[1]]
            categories[category].extend(spans)
    assigned={key:length(value) for key,value in categories.items()}
    if sum(assigned.values())>remaining: raise BenchmarkError("Object attribution overlaps other SRAM categories")
    return dict(**assigned, other_unattributed_sections_bytes=remaining-sum(assigned.values()),
        required_production_entry_static_stack_bytes=sum(t["allocated_stack_bytes"] for t in tasks if t["allocation"]=="static" and t["name"] not in {"BenchScenario","M4IPC"}),
        application_static_stack_reservations_bytes=static_stacks,
        dynamic_stack_reservations_inside_heap_bytes=dynamic_stacks,freertos_heap_arena_bytes=heap,
        shared_allocated_sections_bytes=shared,other_sections_including_providers_bytes=remaining,
        test_task_static_stack_bytes=sum(t["allocated_stack_bytes"] for t in tasks if t["name"] in {"BenchScenario","M4IPC"}),
        virtual_provider_bytes="Live object contributions above exclude stacks, arena and shared sections; unmatched rows stay unattributed, never guessed",
        measurement_note="Static stacks + arena + shared + other reconcile exactly to application sections. Dynamic stacks are a subset of the arena. Test task stacks are a subset of static stacks. Original production allocations are a different image, not additive. MSP peak, hardware IRQ stacks and unexercised paths are unmeasured.")

def markdown(summary):
    lines=["", "## Runtime checkpoints by phase", "", "Stack columns are cumulative written-use maxima at checkpoints; independent phase peaks are unknown. Heap peak is sampled within that phase; lifetime minimum is separately retained in JSON.", "",
        "| Phase | Checkpoints | Free heap B | Lifetime min free B | Sampled heap peak B | Tasks / allocation failures | Cumulative used B (HWM words) by task |", "|---|---:|---:|---:|---:|---|---|"]
    for r in summary["rows"]:
        detail=", ".join(t["name"]+"="+str(t["cumulative_used_bytes"])+" ("+str(t["high_water_words"])+")" for t in r.get("tasks",[]))
        lines.append(f"| {r['phase']} | {r['checkpoints']} | {r.get('current_free_heap_bytes','unmeasured')} | {r.get('lifetime_minimum_free_heap_bytes','unmeasured')} | {r.get('sampled_heap_peak_bytes','unmeasured')} | {r.get('task_count','?')} / {r.get('allocation_failures','?')} | {detail} |")
    lines += ["", "Largest cumulative used envelope: "+str(summary["largest_observed_cumulative_envelope_bytes"])+" B; observed at: "+", ".join(summary["checkpoint_phases_with_largest_envelope"])+".", summary["interpretation"], ""]
    return "\n".join(lines)
