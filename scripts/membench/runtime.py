"""Bounded Renode execution and strict evidence decoding, no GDB dependency."""
from __future__ import annotations

import re
import struct
from pathlib import Path
from .common import BenchmarkError, sha256
from .static import symbols

COUNTERS = ("xSchedulerRunning", "xTickCount", "xFreeBytesRemaining", "xMinimumEverFreeBytesRemaining", "pxEnd")
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


# These are logger records, not arbitrary bracketed text. Only the exact benign
# pause record can be removed from an interrupted protocol token.
PAUSE_INFO = re.compile(
    r"^(.*?)\[\d{2}:\d{2}:\d{2}\.\d+\] "
    r"\[INFO\] memory-benchmark: Machine paused\.[ \t]*$")
RENODE_LOG_LINE = re.compile(
    r"^[ \t]*\[\d{2}:\d{2}:\d{2}\.\d+\] "
    r"\[(?:INFO|WARNING|DEBUG|NOISY)\] .*$")
RENODE_ERROR = re.compile(
    r"\[(?:ERROR|FATAL)\]|Error while|There was an error|Could not execute|CPU abort|Aborted", re.I)


def _monitor_lines(log):
    """Rejoin only tokens split by a recognized pause record and its newline.

    Defer a fragment until the next line: a marker may already be complete (the
    pause was appended to it), or the writer may still be emitting its key.
    Never join across a new marker/value/footer or an unrelated logger record.
    No key, value, or completion marker is synthesized here.
    """
    fragment = ""
    for line in ANSI.sub("", log).splitlines():
        pause = PAUSE_INFO.fullmatch(line)
        if pause:
            prefix = pause.group(1)
            if not prefix.strip():
                continue  # standalone recognized logger record; keep any fragment
            # A second interrupted token may follow a complete interrupted
            # marker (or value); preserve that original protocol boundary.
            token = prefix.lstrip()
            new_marker_after_value = (fragment.lstrip().startswith("0x") and
                ("MB_WORD_".startswith(token) or token.startswith("MB_WORD_")))
            if fragment and (new_marker_after_value or
                    token.startswith(("MB_WORD", "MB_COMPLETE", "0x")) or
                    (token == "0" and fragment.lstrip().startswith("MB_WORD_"))):
                yield fragment
                fragment = ""
            candidate = fragment + prefix
            token = candidate.lstrip()
            if ("MB_WORD_".startswith(token) or token.startswith("MB_WORD_") or
                    "0x".startswith(token) or token.startswith("0x")):
                fragment = candidate
                continue
        if fragment:
            token = line.lstrip()
            if token.startswith("["):
                raise BenchmarkError("Unrecognized log interruption in monitor token")
            if (not token or token.startswith(("MB_WORD", "MB_COMPLETE", "0x"))):
                yield fragment
            else:
                line = fragment + line
            fragment = ""
        yield line
    if fragment:
        yield fragment  # incomplete fragments must still reach strict validation


def parse_words(log, expected):
    # Inspect the ORIGINAL log before any reconstruction; even benign-looking
    # interruptions must never conceal an emulator/monitor error.
    if RENODE_ERROR.search(log):
        raise BenchmarkError("Renode reported an execution/monitor error")
    values, pending, complete = {}, None, False
    for line in _monitor_lines(log):
        marker = re.fullmatch(r"\s*MB_WORD_(\w+)\s*", line)
        token = line.strip()
        interrupted_head = token.split("[", 1)[0]
        if marker:
            key = marker.group(1)
            if complete or pending or key not in expected or key in values:
                raise BenchmarkError(f"Unexpected/duplicate/incomplete monitor marker {key}")
            pending = key
        elif (token.startswith(("MB_WORD", "B_WORD_")) or
              (token and "MB_WORD_".startswith(token)) or
              ("[" in token and interrupted_head and "MB_WORD_".startswith(interrupted_head))):
            raise BenchmarkError(f"Malformed monitor marker: {token}")
        elif token.startswith("MB_COMPLETE"):
            if token != "MB_COMPLETE" or complete or pending:
                raise BenchmarkError("Malformed/duplicate/premature Renode completion marker")
            complete = True
        elif token.startswith("0x"):
            value = re.fullmatch(r"0x([\da-fA-F]{1,8})", token)
            if not value or pending is None or complete:
                raise BenchmarkError(f"Malformed/unexpected monitor value: {token}")
            values[pending] = int(value.group(1), 16)
            pending = None
        elif pending and token and not RENODE_LOG_LINE.fullmatch(line):
            raise BenchmarkError(f"Malformed monitor response for {pending}: {token}")
    if pending or set(values) != set(expected):
        raise BenchmarkError(f"Incomplete monitor samples: missing {sorted(set(expected)-set(values))}")
    if not complete:
        raise BenchmarkError("Missing Renode completion marker")
    return values


def stack_watermark(data):
    """FreeRTOS downward-stack 0xA5 scan, in StackType_t units (4 bytes)."""
    n = 0
    for byte in data:
        if byte != 0xA5:
            break
        n += 1
    return n // 4


def decode_trace(data, ram, base):
    if len(data) != 1312:
        raise BenchmarkError("Truncated instrumentation buffer")
    magic, version, count, overflow, failures, creates, mallocs, frees = struct.unpack_from("<8I", data)
    if magic != 0x4D424E43 or version != 1 or not 1 <= count <= 32 or overflow:
        raise BenchmarkError("Invalid/incomplete task trace")
    tasks = []
    for i in range(count):
        handle, stack, size, allocation, switches, active, name = struct.unpack_from("<6I16s", data, 32+i*40)
        name = name.split(b"\0", 1)[0].decode("ascii", "strict")
        if not name or allocation not in (0, 1, 2) or active not in (0, 1) or size < 32 or size % 4:
            raise BenchmarkError("Invalid task record")
        offset = stack - base
        if offset < 0 or offset + size > len(ram):
            raise BenchmarkError(f"Task stack outside captured RAM: {name}")
        watermark = stack_watermark(ram[offset:offset+size]) if active else None
        tasks.append(dict(name=name, handle=handle, stack_address=stack, allocated_stack_bytes=size,
                          allocation={0:"dynamic", 1:"static stack/dynamic TCB", 2:"static"}[allocation],
                          switches=switches, active=bool(active), high_water_words=watermark,
                          minimum_remaining_stack_bytes=None if watermark is None else watermark*4,
                          observed_used_stack_bytes=None if watermark is None else size-watermark*4))
    return dict(tasks=tasks, dynamic_allocation_failures=failures, task_creation_failures=creates,
                allocation_calls=mallocs, free_calls=frees, trace_overflow=overflow)


def make_platform(renode, core, out):
    # This remains a single-core platform; never presented as an H745 model.
    text = 'using "platforms/cpus/stm32h7.repl"\n'
    if core == "CM4":
        text += 'cpu:\n    cpuType: "cortex-m4"\n'
        for index, address in enumerate((0x10000000, 0x10020000, 0x10040000), 1):
            text += f'sram{index}: @ {{ sysbus 0x{address:08X}; sysbus 0x{address+0x20000000:08X} }}\n'
    # QSPI implementation reused from the repository platform.
    text += (Path(__file__).resolve().parents[2] / "Simulation/Renode/stm32h7_qspi_flash.repl").read_text().split("\n", 1)[1]
    path = out / "platform.repl"
    path.write_text(text)
    return path


def probe(runner, elf, core, renode, out, seconds=0.3, timeout=120, instrumented=False, seed=None):
    out.mkdir(parents=True, exist_ok=True)
    syms = symbols(runner.run(["arm-none-eabi-nm", "-S", "-a", elf], out / "symbols.log")[1])
    missing = set(COUNTERS) - syms.keys()
    if missing:
        raise BenchmarkError(f"Missing FreeRTOS counters: {missing}")
    if instrumented and "membench_trace" not in syms:
        raise BenchmarkError("Missing instrumentation symbol")
    platform = make_platform(renode, core, out)
    script = ['mach create "memory-benchmark"', 'emulation SetSeed 745',
              f'machine LoadPlatformDescription @{platform}', f'sysbus LoadELF @{elf}',
              f'sysbus.cpu VectorTableOffset {"0x08000000" if core == "CM7" else "0x08100000"}']
    if seed:
        if seed.stat().st_size != 32768:
            raise BenchmarkError("Bad shared SRAM4 seed snapshot")
        script += [f'sysbus LoadBinary @{seed} 0x38000000']
    application = "membench_application" in syms
    if application:
        helper=out/"run_until.py"
        helper.write_text('''# Renode/IronPython monitor extension; no target instrumentation.
import sys
def mc_membench_run_until(address, budget, marker):
    bus = self.Machine["sysbus"]
    address = int(str(address), 0)
    remaining = float(budget)
    if bus.ReadDoubleWord(address + 8) != 0:
        remaining = 0.05
    while remaining > 0.0000001:
        step = min(1.0, remaining)
        monitor.Parse('emulation RunFor "%.9f"' % step)
        monitor.Parse('pause')
        mc_membench_run_until.elapsed += step
        remaining -= step
        if bus.ReadDoubleWord(address + 8) != 0:
            break
    # One stream write reduces logger insertion points; it is not assumed atomic.
    sys.stdout.write('MB_WORD_%s\\n0x%08X\\n' % (
        str(marker), int(round(mc_membench_run_until.elapsed * 1000000))))
    sys.stdout.flush()
mc_membench_run_until.elapsed = 0.0
''')
        script += [f'include @{helper}']
    expected = set()
    base, size = (0x24000000, 0x80000) if core == "CM7" else (0x10000000, 0x48000)
    for i in range(3):
        if application:
            key=f"s{i}_elapsed_us"
            expected.add(key)
            script += [f'membench_run_until 0x{syms["membench_application"]["address"]:08X} {seconds/3:.9f} "{key}"', 'pause']
        else:
            script += [f'emulation RunFor "{seconds/3:.9f}"', 'pause']
        for name in (*COUNTERS, "pc"):
            key = f"s{i}_{name}"
            expected.add(key)
            command = 'sysbus.cpu PC' if name == "pc" else f'sysbus ReadDoubleWord 0x{syms[name]["address"]:08X}'
            script += [f'echo "MB_WORD_{key}"', command]
        if instrumented:
            script += [f'dump_file 0x{syms["membench_trace"]["address"]:08X} 1312 "{out / f"trace-{i}.bin"}"',
                       f'dump_file 0x{base:08X} {size} "{out / f"ram-{i}.bin"}"']
            if "membench_application" in syms:
                script += [f'dump_file 0x{syms["membench_application"]["address"]:08X} {syms["membench_application"]["size"]} "{out / f"application-{i}.bin"}"']
    if instrumented and "membench_phases" in syms:
        script += [f'dump_file 0x{syms["membench_phases"]["address"]:08X} {syms["membench_phases"]["size"]} "{out / "phases.bin"}"']
    if instrumented and "membench_stress" in syms:
        from .stress import WORDS
        if syms["membench_stress"]["size"]!=WORDS*4:
            raise BenchmarkError("Unexpected stress evidence symbol size")
        script += [f'dump_file 0x{syms["membench_stress"]["address"]:08X} {WORDS*4} "{out / "stress.bin"}"']
    script += [f'dump_file 0x38000000 32768 "{out / "shared.bin"}"', 'echo "MB_COMPLETE"']
    resc = out / "run.resc"
    resc.write_text("\n".join(script) + "\n")
    _, log = runner.run([renode, "-p", "--disable-gui", "--console", "-e", f"include @{resc}", "-e", "quit"],
                        out / "execution.log", timeout=timeout)
    values = parse_words(log, expected)
    samples = []
    heap_capacity = syms["ucHeap"]["size"]
    for i in range(3):
        words = {name:values[f"s{i}_{name}"] for name in (*COUNTERS, "pc")}
        elapsed=values[f"s{i}_elapsed_us"]/1_000_000 if application else (i+1)*seconds/3
        sample = dict(simulated_seconds=elapsed, **words)
        minimum, free = words["xMinimumEverFreeBytesRemaining"], words["xFreeBytesRemaining"]
        if minimum > free or free > heap_capacity:
            raise BenchmarkError("Impossible heap counters")
        initialized = words["pxEnd"] != 0
        sample.update(heap_arena_bytes=heap_capacity, heap_initialized=initialized,
                      minimum_ever_free_heap_bytes=minimum if initialized else None,
                      observed_peak_heap_bytes=heap_capacity-minimum if initialized else None,
                      current_free_heap_bytes=free if initialized else None)
        if instrumented:
            sample.update(decode_trace((out/f"trace-{i}.bin").read_bytes(), (out/f"ram-{i}.bin").read_bytes(), base))
            if "membench_application" in syms:
                sample["application_words"]=list(struct.unpack("<48I",(out/f"application-{i}.bin").read_bytes()))
        samples.append(sample)
    running = all(s["xSchedulerRunning"] == 1 for s in samples)
    advancing = all(b["xTickCount"] > a["xTickCount"] for a, b in zip(samples, samples[1:]))
    if any(b["xMinimumEverFreeBytesRemaining"] > a["xMinimumEverFreeBytesRemaining"]
           for a, b in zip(samples, samples[1:]) if a["heap_initialized"]):
        raise BenchmarkError("Heap low-water counter increased (reset or invalid snapshot)")
    result = dict(core=core, instrumented=instrumented, samples=samples,
                  scheduler_and_ticks_verified=running and advancing,
                  classification="SCHEDULER_OBSERVED_ONLY" if running and advancing else "STARTUP_BLOCKED",
                  elf_sha256=sha256(Path(elf)), log=str(out/"execution.log"), shared_snapshot=str(out/"shared.bin"),
                  warnings=sorted(set(re.findall(r"^.*\[WARNING\].*$", log, re.M))))
    if not result["scheduler_and_ticks_verified"]:
        result["final_location"] = runner.run(["arm-none-eabi-addr2line", "-f", "-e", elf, hex(samples[-1]["pc"])],
                                               out/"final-location.log")[1].splitlines()[1:]
    if instrumented and "membench_phases" in syms:
        result["phase_words"]=list(struct.unpack("<404I",(out/"phases.bin").read_bytes()))
    if instrumented and "membench_stress" in syms:
        from .stress import WORDS
        raw=(out/"stress.bin").read_bytes()
        if len(raw)!=WORDS*4: raise BenchmarkError("Truncated stress evidence dump")
        result["stress_words"]=list(struct.unpack(f"<{WORDS}I",raw))
    return result


def validate_diagnostic(result, negative=False):
    if not result["scheduler_and_ticks_verified"]:
        raise BenchmarkError(f"{result['core']} diagnostic scheduler/ticks not verified")
    samples = result["samples"]
    for sample in samples:
        if not sample["heap_initialized"]:
            raise BenchmarkError("Diagnostic heap not initialized")
        names = {t["name"] for t in sample["tasks"] if t["active"] and t["switches"] > 0}
        wanted = {"defaultTask", "IDLE", "Tmr Svc"} | ({"M4Progress"} if result["core"] == "CM4" else set())
        if names != wanted or len(sample["tasks"]) != len(wanted):
            raise BenchmarkError(f"Missing/unexpected executed task evidence: {names}; expected {wanted}")
        if any(t["active"] and t["high_water_words"] == 0 for t in sample["tasks"]):
            raise BenchmarkError("Observed task stack exhausted")
        if sample["dynamic_allocation_failures"] != (2 if negative else 0):
            raise BenchmarkError("Unexpected allocation failure count")
        if sample["task_creation_failures"] != (1 if negative else 0):
            raise BenchmarkError("Unexpected task creation failure count")
    before = {t["handle"]:t for t in samples[0]["tasks"]}
    for t in samples[-1]["tasks"]:
        old = before.get(t["handle"])
        if old and old["active"] and t["active"]:
            if t["high_water_words"] > old["high_water_words"] or t["switches"] < old["switches"]:
                raise BenchmarkError("Nonmonotonic task evidence")
            if t["name"] in {"defaultTask", "IDLE", "M4Progress"} and t["switches"] == old["switches"]:
                raise BenchmarkError(f"Task stopped being scheduled across snapshots: {t['name']}")
    result["validation"] = "PASS"
