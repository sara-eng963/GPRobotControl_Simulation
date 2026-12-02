"""Traceable fixed-layout constraints, not a replacement-MCU minimum claim."""
from __future__ import annotations
from .common import BenchmarkError
from .static import BANKS, physical

ALLOWANCES=("bootloader_bytes","update_bytes","storage_bytes")

def integer(value):
    if isinstance(value,bool): raise BenchmarkError("Boolean memory size")
    try: result=int(value,0) if isinstance(value,str) else int(value)
    except (ValueError,TypeError,OverflowError) as exc: raise BenchmarkError("Invalid memory size") from exc
    if result<0 or (not isinstance(value,(str,int))): raise BenchmarkError("Memory sizes must be nonnegative integers")
    return result

def policy(config):
    config={} if config is None else config
    if not isinstance(config,dict): raise BenchmarkError("Qualification policy must be an object")
    if set(config)-{"ram_margin_bytes","flash_margin_bytes",*ALLOWANCES}:
        raise BenchmarkError("Unknown qualification policy key")
    margins=config.get("ram_margin_bytes",{})
    if not isinstance(margins,dict) or set(margins)-{n for n,_,_ in BANKS if not n.startswith("FLASH")}:
        raise BenchmarkError("Unknown SRAM margin bank")
    return dict(ram_margin_bytes={n:integer(v) for n,v in margins.items()},
        flash_margin_bytes=integer(config.get("flash_margin_bytes",0)),
        **{n:None if config.get(n) is None else integer(config[n]) for n in ALLOWANCES})

def completeness(production):
    # Sized defined ELF symbols establish linkage, never execution or commissioning.
    contracts=(
        ("commissioned board configuration","board_supply_commissioned_config","CM7","CANopen and Supervisor configuration"),
        ("physical F/T decoder/transport configuration","board_supply_ft_serial_config","CM7","FT_RX"),
        ("durable storage backend","board_m4_supply_validation_backend","CM4","NorValidate writes/commit"),
        ("committed artifact reader","board_m4_supply_trajectory_reader","CM4","playback readback"),
    )
    rows=[]
    for name,symbol,core,service in contracts:
        image=next((c for c in production if c["core"]==core),{})
        s=image.get("symbols",{}).get(symbol)
        linked=bool(s and s.get("kind") in "TtWw" and s.get("size",0)>0)
        rows.append(dict(component=name,core=core,symbol=symbol,service=service,
            status="LINKER-DERIVED" if linked else "UNVERIFIED",
            production_linked=linked,physical_behavior_verified=False,
            missing_memory_bytes=None if not linked else "included in production sections",
            test_substitute="explicit virtual provider in relocated ARM application image",
            evidence=dict(elf=image.get("elf"),elf_sha256=image.get("elf_sha256"),symbol=s)))
    return rows

def linked_functionality(production,app):
    """A selected, non-exhaustive ELF inventory. GC absence is not absent source."""
    entries=(
        ("Line geometry","generate_line_waypoints"),
        ("Arc geometry","generate_arc_waypoints"),
        ("Trajectory validation/state machine","state_path_validation_step"),
        ("F/T parser","ft_serial_poll"),
        ("Playback ring consumption","trajectory_m7_take"),
        ("CM4 durable backend binding","board_m4_supply_validation_backend"),
    )
    images=[(c["core"],c) for c in production]+[("TEST_M7",app.get("image",{}))]
    rows=[]
    for component,symbol in entries:
        evidence=[]
        for owner,image in images:
            found=image.get("symbols",{}).get(symbol)
            if found and found.get("kind") in "TtWw" and found.get("size",0)>0:
                evidence.append(dict(image=owner,elf_sha256=image.get("elf_sha256"),symbol=found))
        rows.append(dict(component=component,symbol=symbol,status="LINKER-DERIVED" if evidence else "UNVERIFIED",
            evidence=evidence,note="Linkage only; not path execution. Absent symbols may be garbage-collected or wrapped."))
    return rows

def workloads(app):
    """Only accepted ARM assertions authorize MEASURED; no source-only PASS."""
    accepted=app.get("validation")=="PASS"
    profile=app.get("stress_profile","baseline")
    def row(name, available, scope):
        return dict(scenario=name,status="MEASURED" if accepted and available else "UNVERIFIED",scope=scope)
    return [
        row("Repeated teaching/validation/playback",True,"Requested cycles: "+str(app.get("repetitions",2))+"; reboot recovery is not covered"),
        row("Trajectory/storage near capacity",profile in {"long-line","capacity"},"Actual tested sample counts and configured backend/driver limits: runtime stress evidence; production board limit remains unknown"),
        row("Arc geometry",profile=="arc","Real circular generation; existing 512-point raw geometry assertion"),
        row("Challenging IK",profile=="ik","Near wrist singularity profile, not exhaustive IK failure coverage"),
        row("Observed permitted buffer overlap",bool(app.get("stress",{}).get("heaviest_operating_overlap")),"Co-observed ordinary-operation tuple only; individual maxima are not simultaneous"),
        row("Buffer saturation",True,"Existing individual queue/ring capacity assertions; simultaneous maximum occupancy is UNVERIFIED"),
        row("F/T overflow and E-stop",True,"Existing actual receive-ring overflow, fault containment and E-stop precedence assertions"),
        row("Storage read failure",app.get("negative_test",{}).get("validation")=="PASS","Separate reader-failure ARM image; durable recovery/write failure/power loss remain UNVERIFIED"),
        row("CAN heartbeat/feedback loss",app.get("fault_test",{}).get("validation")=="PASS" and profile in {"can-heartbeat-loss","can-feedback-loss"},"Selected provider-drop test only; physical loss and recovery remain unverified"),
        row("F/T communication timeout",app.get("fault_test",{}).get("validation")=="PASS" and profile=="ft-timeout","Invalid sample and rejected observation-only guidance; no global fault is promised"),
        row("Storage write failure",app.get("fault_test",{}).get("validation")=="PASS" and profile=="storage-write-failure","Artifact rejection, not a fabricated global fault or power-loss recovery"),
        row("IPC service interruption",app.get("fault_test",{}).get("validation")=="PASS" and profile=="ipc-interruption","Only M4IPC wrapper task suspended on the M7 kernel; other services remain live"),
        row("IPC peer loss/restart",False,"Relocated services share one kernel; not a live independent peer"),
        row("Full artifact capacity and simultaneous saturation",False,"Existing near-capacity/individual maxima cannot prove every buffer reaches capacity concurrently"),
    ]

def build(data, config=None, candidate=None):
    p=policy(config)
    production=data.get("production",[])
    static=data.get("static")
    if not static: return dict(status="UNVERIFIED",reason="No complete production static audit")
    banks=[]
    for row in static["banks"]:
        name=row["bank"]; start=row["base"]; end=start+row["capacity_bytes"]
        allocations=[a for c in production for a in c["allocations"] if a["bank"]==name]
        reservations=[dict(r,declared_by=c["core"]) for c in production for r in c["reservations"]
                      if r["start"]<end and r["end"]>start]
        owners=sorted({a["core"] for a in allocations}|{r["owner"] for r in reservations})
        shared=any(r.get("kind")=="shared partition" for r in reservations)
        if shared: owners=sorted(set(owners)|{"CM7","CM4"})
        symbols=[]
        for c in production:
            for n,s in c.get("symbols",{}).items():
                address=physical(s["address"],c["core"])
                if s["kind"] in "bBdD" and s["size"]>=128 and start<=address<end:
                    symbols.append(dict(name=n,bytes=s["size"],core=c["core"],physical_address=address))
        margin=p["ram_margin_bytes"].get(name,0)
        banks.append(dict(**row,status="LINKER-DERIVED",allocations=allocations,reservations=reservations,
            important_symbols=sorted(symbols,key=lambda s:s["bytes"],reverse=True),owners=owners,
            shared_required=shared,dma_required=any(a["section"]==".dma_rx_d2" for a in allocations),
            uncommitted_capacity_bytes=row["capacity_bytes"]-row["committed_bytes"],
            trailing_capacity_bytes=row["capacity_bytes"]-row["address_span_bytes"],
            margin_bytes=margin,margin_status="ASSUMED",candidate_span_bytes=row["address_span_bytes"]+margin,
            constraint="Exact bank/base/access contract; gaps are not demonstrated reclaimable"))
    ranges=[r for c in production for r in c["flash_ranges"]]
    first=0x08000000; last=max(b for a,b in ranges)
    unknown=[n for n in ALLOWANCES if p[n] is None]
    flash=dict(status="LINKER-DERIVED",per_core=[dict(core=c["core"],payload_bytes=c["flash_payload_bytes"],
        span_bytes=c["flash_span_bytes"],ranges=c["flash_ranges"]) for c in production],
        combined_payload_bytes=static["flash_payload_bytes"],combined_image_spans_bytes=static["flash_image_spans_bytes"],
        fixed_base=first,fixed_end_exclusive=last,fixed_layout_bytes=last-first,
        configured_append_allowance_bytes=sum(p[n] or 0 for n in ALLOWANCES),unspecified_allowances=unknown,
        assumed_margin_bytes=p["flash_margin_bytes"],
        candidate_end_exclusive=last+sum(p[n] or 0 for n in ALLOWANCES)+p["flash_margin_bytes"],
        allowance_placement="ASSUMED appended after existing images; a real bootloader/update partition layout is not verified")
    app=data.get("application_runtime",{})
    native=[r for r in data.get("diagnostics",[]) if r.get("core")=="CM4"]
    result=dict(status="UNVERIFIED",definitive_minimum_ram_bytes=None,definitive_minimum_flash_bytes=None,
        banks=banks,flash=flash,policy=p,completeness=completeness(production),
        build_identity=data.get("identity",{}),emulator=data.get("renode",{}),invocation=data.get("invocation",[]),
        production_images=[dict(core=c["core"],elf=c["elf"],elf_sha256=c["elf_sha256"]) for c in production],
        runtime=dict(status="MEASURED" if app.get("validation")=="PASS" else "UNVERIFIED",
            scope="Instrumented single M7 kernel; not original dual-core demand",samples=app.get("samples",[]),
            phases=app.get("phase_memory"),msp=app.get("msp",dict(status="UNVERIFIED"))),
        linked_functionality=linked_functionality(production,app),
        workload_matrix=workloads(app),
        runtime_stress_summary=app.get("runtime_stress_summary"),
        msp=dict(status="UNVERIFIED",observed_peak_bytes=None,
            linker_reservations=[dict(core=c["core"],bytes=c["msp_minimum_bytes"],status="LINKER-DERIVED") for c in production],
            reason="Existing task fill-pattern tracing does not observe MSP. CMSIS SysTick and the FreeRTOS port use MSP, but handler-entry samples cannot bound nested ISR frames; no measured peak is inferred."),
        cm4_native=dict(status="MEASURED" if any(r.get("validation")=="PASS" for r in native) else "UNVERIFIED",scope="Startup diagnostic only; tasks actually observed below",
            samples=[r.get("samples",[]) for r in native],
            missing="Native NorValidate/full application and live dual-kernel operation; existing snapshot boot cannot prove these"),
        unverified=["Physical providers and their additional code/data memory", "Original CM4 services under native concurrent kernels",
            "Hardware ISR nesting and full MSP peak", "Candidate peripherals, DMA reachability, cache/MPU policy and commissioning",
            "Full storage capacity, loss/restart/recovery scenarios not explicitly asserted by the selected ARM profile",
            "Welding-specific controller is missing; virtual relay/retraction callbacks do not establish welding functionality"],
        formulas=dict(ram="per bank: current fixed address span + configured byte margin (not committed sum)",
            flash="current fixed end address + configured append allowances + margin; unknown allowances remain unresolved",
            no_double_count="Production sections already contain static task stacks/shared buffers/ucHeap; runtime usage is a subset. Test image totals are never added to production."))
    if candidate is not None: result["candidate"]=check_candidate(result,candidate)
    return result

def check_candidate(requirements,candidate):
    if not isinstance(candidate,dict) or set(candidate)-{"name","banks","flash"}:
        raise BenchmarkError("Invalid candidate schema")
    rows=candidate.get("banks",[]); flashes=candidate.get("flash",[])
    if not isinstance(rows,list) or not isinstance(flashes,list): raise BenchmarkError("Candidate regions must be lists")
    if any(not isinstance(r,dict) or not {"base","size_bytes"}<=set(r) for r in rows+flashes):
        raise BenchmarkError("Candidate region requires base and size_bytes")
    if any(not isinstance(r.get("name"),str) or not isinstance(r.get("cores",[]),list) for r in rows):
        raise BenchmarkError("Candidate bank requires name and a cores list")
    names=[r.get("name") for r in rows]
    if len(names)!=len(set(names)): raise BenchmarkError("Duplicate candidate bank")
    normalized=[]
    for r in rows+flashes:
        base=integer(r["base"]); size=integer(r["size_bytes"])
        if not size: raise BenchmarkError("Empty candidate region")
        if any(base<b+s and b<base+size for b,s in normalized): raise BenchmarkError("Overlapping candidate physical regions")
        normalized.append((base,size))
    failures=[]
    for required in requirements["banks"]:
        if not required["candidate_span_bytes"]: continue
        found=next((r for r in rows if r.get("name")==required["bank"]),None)
        if not found: failures.append(required["bank"]+": absent"); continue
        if integer(found["base"])!=required["base"] or integer(found["size_bytes"])<required["candidate_span_bytes"]:
            failures.append(required["bank"]+": fixed layout/margin does not fit")
        if not set(required["owners"])<=set(found.get("cores",[])): failures.append(required["bank"]+": core access missing")
        if required["dma_required"] and found.get("dma") is not True: failures.append(required["bank"]+": DMA access missing")
        if required["shared_required"] and found.get("shared") is not True: failures.append(required["bank"]+": shared contract missing")
    # Cover every current image interval; no assumption that a payload can move.
    from .static import union
    flash_ranges=union([(integer(r["base"]),integer(r["base"])+integer(r["size_bytes"])) for r in flashes])
    f=requirements["flash"]
    if not any(a<=f["fixed_base"] and b>=f["candidate_end_exclusive"] for a,b in flash_ranges):
        failures.append("Flash fixed address span/assumed append allowances do not fit")
    return dict(status="INCOMPATIBLE_CURRENT_LAYOUT" if failures else "CURRENT_LAYOUT_FITS_NOT_QUALIFIED",
        name=candidate.get("name"),failures=failures,unknown_allowances=f["unspecified_allowances"],
        caveat="Declared access properties are user assertions, not verified hardware capabilities; alternative layouts have not been demonstrated")

def markdown(q, include_runtime_stress=True):
    if "banks" not in q: return "# Engineering qualification\n\nUNVERIFIED: no production audit.\n"
    lines=["# Engineering memory qualification", "", "Status: **UNVERIFIED — no definitive minimum MCU specification**.", "",
        "## LINKER-DERIVED physical SRAM budget", "", "| Bank | Capacity | Sections | Reservations/padding extra | Fixed span | Uncommitted | Trailing | ASSUMED margin |", "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in q["banks"]:
        lines.append(f"| {r['bank']} | {r['capacity_bytes']} | {r['section_bytes']} | {r['reserved_extra_bytes']} | {r['address_span_bytes']} | {r['uncommitted_capacity_bytes']} | {r['trailing_capacity_bytes']} | {r['margin_bytes']} |")
    identity=q["build_identity"]
    lines += ["", "Revision: "+str(identity.get("commit","unknown"))+"; branch: "+str(identity.get("branch","unknown"))+"; compiler: "+str(identity.get("compiler","unknown")), "Production images: "+str(q["production_images"]),
        "Invocation: "+str(q["invocation"]), "Exact compiler/linker settings: commands.json and production commands.txt. Emulator identity/configuration: results.json and application/run/platform.repl.", "", "Gaps remain placement constraints. Section and reservation intervals are retained in results.json.", ""]
    for r in q["banks"]:
        lines.append("Owners/access for "+r["bank"]+": "+", ".join(r["owners"])+f"; shared={r['shared_required']}; DMA={r['dma_required']}.")
        lines.append("Allocated sections: "+", ".join(a["core"]+":"+a["section"]+f" [0x{a['start']:08X},0x{a['end']:08X})" for a in r["allocations"]))
        lines.append("Reservations (overlapping declarations unioned, not summed): "+", ".join(a["declared_by"]+":"+a["kind"]+f" [0x{a['start']:08X},0x{a['end']:08X})" for a in r["reservations"]))
        lines.append("Important symbols: "+", ".join(s["core"]+":"+s["name"]+"="+str(s["bytes"]) for s in r["important_symbols"][:12]))
        lines.append("")
    lines += ["", "Unused gaps are not a demonstrated alternate layout. No bank substitution or packing is assumed.", "", "## LINKER-DERIVED Flash", ""]
    for c in q["flash"]["per_core"]: lines.append(f"- {c['core']}: payload {c['payload_bytes']} B; span {c['span_bytes']} B.")
    f=q["flash"]
    lines += [f"Combined payload {f['combined_payload_bytes']} B; image spans {f['combined_image_spans_bytes']} B; fixed layout {f['fixed_layout_bytes']} B.",
        "ASSUMED policy: "+str(q["policy"]), "Unspecified allowances: "+", ".join(f["unspecified_allowances"]), "", "## Production completeness", ""]
    for c in q["completeness"]: lines.append(f"- {c['status']}: {c['core']} {c['component']}; symbol {c['symbol']}; linked={c['production_linked']}; missing memory={c['missing_memory_bytes']}.")
    for r in q["linked_functionality"]:
        lines.append(f"- {r['status']}: {r['component']} ({r['symbol']}), linked images: "+", ".join(e["image"] for e in r["evidence"]))
    lines += ["Selected symbol inventory is not an exhaustive driver audit; missing/garbage-collected symbols do not prove source absence. Test providers replace CAN, board I/O, synthetic safety/approval, collision/retraction and F/T hardware boundaries; no physical implementation memory is inferred.", "", "## Runtime evidence", "", q["runtime"]["status"]+": "+q["runtime"]["scope"],
        "Task/heap/phase values: report.md and results.json; do not add them to linked SRAM.",
        "MSP: "+str(q["msp"]), "CM4-native: "+q["cm4_native"]["scope"], ""]
    if q["runtime"]["status"]=="MEASURED" and q["runtime"]["samples"]:
        final=q["runtime"]["samples"][-1]
        lines += ["", "MEASURED relocated application: heap peak "+str(final.get("observed_peak_heap_bytes","unknown"))+" B; minimum free "+str(final.get("minimum_ever_free_heap_bytes","unknown"))+" B. Task written-use watermarks (not reservations or worst-case peaks):"]
        lines += ["- "+t["name"]+": "+str(t["observed_used_stack_bytes"])+" B of "+str(t["allocated_stack_bytes"])+" B" for t in final.get("tasks",[])]
        phases=q["runtime"].get("phases") or {}
        lines += ["Observed cumulative envelope: "+str(phases.get("largest_observed_cumulative_envelope_bytes","unknown"))+" B; checkpoints: "+str(phases.get("checkpoint_phases_with_largest_envelope",[]))+". Earlier stack peaks may contribute; this is not simultaneous occupancy or causal worst-case attribution.", ""]
    lines += ["", "## UNVERIFIED", ""]
    lines += ["- "+s for s in q["unverified"]]
    lines += ["", "## ARM stress evidence matrix", "", "| Scenario | Evidence | Scope / blocker |", "|---|---|---|"]
    lines += [f"| {r['scenario']} | {r['status']} | {r['scope']} |" for r in q["workload_matrix"]]
    if include_runtime_stress and q.get("runtime_stress_summary"):
        from .stress import markdown as stress_markdown
        lines.append(stress_markdown(q["runtime_stress_summary"]))
    lines += ["", "Formulas: "+str(q["formulas"]), "Candidate: "+str(q.get("candidate","not supplied")), ""]
    return "\n".join(lines)
