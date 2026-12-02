# STM32 memory benchmark

Run in WSL/Linux from this checkout (Python standard library, ARM GCC/newlib,
native C compiler, CMake/CTest, make, and the installed portable Renode):

```sh
python3 scripts/benchmarks/memory_benchmark.py
```

Every run creates a new `build/memory-benchmark/<UTC timestamp>/` directory.
`report.md` and `results.json` summarize the evidence. `commands.json` records
the runner's exact argv/cwd/timeout/exit code and log for each subprocess.
Production `commands.txt` and diagnostic `variant_commands.txt` retain compiler
commands. `inputs.json` hashes the working-tree code/header/build inputs;
`artifacts.json` hashes generated binaries, maps, dumps and logs. Dirty-tree
builds are intentional and identified; the tool never resets or cleans Git.

```sh
# A CI purchase-qualification gate must remain nonzero without full coverage.
python3 scripts/benchmarks/memory_benchmark.py --require-full-runtime
# Build and linker audit only; no runtime claim.
python3 scripts/benchmarks/memory_benchmark.py --static-only
# Independent parser/accounting/evidence regressions.
python3 -m unittest discover -s scripts/tests -p test_memory_benchmark.py -v
```

Exit codes: 0 means the requested ARM application evidence contract passed (or explicitly
requested static-only processing completed); 1 means an execution, build, test,
parser or accounting failure; 2 means the full-runtime gate remains unmet.
The default outcome is `PASS_ARM_APPLICATION_WORKLOADS` only after real ARM
application assertions pass. The JSON retains `full_runtime_status: UNVERIFIED`
for the original dual-core physical composition. Unknown requirements are never zeros.
An error after output creation still generates a failure report and retained logs.

## What the default command does

1. Records identity and executes tool regression/negative tests.
2. Builds both real Release source graphs with `Firmware/Tests/build_stm32.py`
   into the run directory, then audits each ELF and its linker map. Existing
   `build/stm32` products are neither reused nor overwritten.
3. Attempts bounded execution of both unmodified production ELFs, separately,
   retaining exact final PCs/source locations and raw counters. Expected missing
   platform startup functionality is classified `STARTUP_BLOCKED`; monitor or
   process failures fail the benchmark rather than becoming startup evidence.
4. Replays the production compile commands into separate diagnostic directories.
   CM7 omits only its second D2 ready poll in a generated `main.c`. CM4 omits
   STOP entry in its generated `main.c`; it loads a 32 KiB SRAM4 snapshot made
   by the paused CM7 diagnostic. CM4 still executes the real shared-memory ABI
   validation before scheduling. Its D2 0x10000000 aliases map the same emulated
   SRAM objects as 0x30000000, and its core is Cortex-M4.
5. Runs both diagnostic ELFs, collecting three paused snapshots, task creation
   records, actual task switch-ins, heap counters and stack fill patterns.
6. Builds a separate CM7 negative image: one arena-sized allocation and one
   oversized task allocation must fail. Exactly two allocator failures and one
   task-creation failure are expected while task scheduling continues.
7. Builds and executes the asserted ARM application composition described below,
   followed by a separate reader-failure negative image. Executes existing
   production-state, Supervisor, CANopen, CM4 storage/playback,
   fault, F/T and guidance fixtures, real POSIX FreeRTOS IPC, and five standalone
   Renode QSPI/storage/streaming tests. Each is labeled with its actual execution
   domain. Native test memory is never presented as STM32 memory.
   The established connected P05 runner also executes its virtual six-axis
   teaching/validation/durable-playback/fault chain. Its outside-checkout build
   policy is honored using a temporary directory; all outputs/logs are copied
   into the benchmark's `workloads/connected-evidence` before that directory is
   removed. Its own existing evidence gate checks sample comparisons and faults.
8. Checks source immutability, validates evidence, and writes reports/artifact hashes.

## Static accounting

The audit uses ARM `objdump -h`, `nm -S -a`, and the exact generated linker maps.
Only nonempty ALLOC sections count toward RAM. LOAD section LMAs in Flash count
toward Flash, including `.data` initializers; NOLOAD runtime RAM does not become
Flash consumption. Flash payload is an interval union, image span includes gaps,
and the combined fixed-address span includes the gap before CM4 at 0x08100000.
The two 1 MiB Flash linker partitions are retained in JSON.

CM4's D2 aliases normalize to physical addresses. SRAM1, SRAM2 and SRAM3 are
reported independently, even when a section crosses their contiguous boundaries.
ITCM, DTCM, AXI and SRAM4 are also distinct. Every section must fit exactly one
linker region and valid physical banks. Cross-core storage overlaps fail.
CM7 owns the SRAM4 objects; nonempty CM4 allocations in those shared partitions
fail. Partition lengths come from the maps and count once in the reservation
union, independent of their currently occupied bytes. Occupied linker-region
spans also retain inter-section placement padding (including CM4's four-byte
gap); unused space after the last section remains free unless reserved.

The FreeRTOS `ucHeap` arena already resides in `.bss`; runtime heap consumption
is a subset of the static section allocation. Static task stacks are also already
included. Neither is added again to SRAM totals. `.bss` also contains storage for
inactive services; linker allocation is not proof that their tasks ran.

The linker reserves `.\_user_heap_stack` at the low end of each core's main RAM,
but startup MSP actually points to `_estack`. The audit separately reserves
`_Min_Stack_Size` below `_estack` and rejects collision with section storage.
Committed bytes therefore conservatively include both linker obligations. The
bank span exposes the current high-address layout. It is not a prediction of
minimum capacity after redesigning the linker layout. Neither `_Min_Stack_Size`
nor `_Min_Heap_Size` is a measured runtime maximum. C-library malloc and interrupt
MSP peaks remain unmeasured.

## Test-only instrumentation

`Simulation/Renode/MemoryBenchmark/trace.c` and `trace.h` enter only the derived
images. Production firmware, configuration and startup source files are unchanged.
The generated FreeRTOS configuration enables bounded trace hooks. A generated
copy of `tasks.c` adds one observer at the end of `prvInitialiseNewTask` to retain
the exact requested stack depth. This avoids inferring capacity from an aligned
`pxEndOfStack`, which can lose a word. The TCB layout is unchanged.

The observer uses a fixed 32-record buffer, no heap, transport, logger, or extra
task. It captures task name, TCB, stack base, requested bytes, static/dynamic
ownership, switch-ins, and deletions. External `xTaskCreate`/`xTaskCreateStatic`
calls are linked through failure-counting wrappers. This scope matches both
current core graphs; restricted task APIs and future internal creation APIs would
need additional wrappers. Trace overflow or unexpected failure counts fail.

Heap values come from the real target `heap_4.c` counters. `pxEnd` must confirm
heap initialization before reporting a peak. Arena size minus minimum-ever-free
includes heap headers, alignment and initial sentinel loss. A failed request does
not count as successfully allocated memory. The negative test verifies this
instrumentation independently of the normal zero-failure acceptance criterion.

Stack scans use exactly the downward-stack FreeRTOS 0xA5-fill convention, rounded
down to 32-bit `StackType_t` units, over the entire requested stack allocation.
Renode pauses the CPU before dumping RAM, so reading consumes no target stack or
heap. Deleted tasks remain in the creation history but have no claimed final
watermark. Fill scanning cannot bound unwritten stack frames or unexecuted paths.
Instrumentation itself adds storage/code and execution costs; the report identifies
each diagnostic ELF and its memory difference from production.

## Dual-core feasibility and coverage boundary

The installed Renode 1.17 STM32H7 platform describes one Cortex-M7 and one NVIC.
It includes QSPI, MCAN, SRAM banks and a hardware semaphore peripheral, but its
presence is not sufficient evidence of STM32H745 dual-core fidelity. The observed
unmodified CM7 boot fails the CPU2 wake-up handshake; unmodified CM4 does not
establish initialized shared-memory startup or a running scheduler by itself.
The installed model/platform hash and the actual boot logs are retained per run.

The upstream RCC implementation declares D1CKRDY/D2CKRDY as tagged fields, rather
than modeling H745 D2 STOP/wake transitions. The upstream semaphore model has a
single IRQ and current-CPU identification; that needs verification/extension for
the H745 per-core interrupt masks and EXTI wake routing. A trustworthy coupled
model also needs per-core NVIC/System Control Space registration, shared physical
SRAM/aliases, consistent RCC/HAL timebases, peripheral interrupt ownership and
repeatable IPC round trips. Merely adding another CPU or changing a ready bit
would not validate this chain. This implementation therefore makes no claim of
complete H745 emulation, and does not introduce an unvalidated dual-core model.

References inspected for feasibility (upstream may differ from installed binary):

- [Renode platform registration and core-specific bus registrations](https://renode.readthedocs.io/en/latest/advanced/platform_description_format.html)
- [STM32H7 RCC implementation](https://github.com/renode/renode-infrastructure/blob/master/src/Emulator/Peripherals/Peripherals/Miscellaneous/STM32H7_RCC.cs)
- [STM32H7 hardware semaphore implementation](https://github.com/renode/renode-infrastructure/blob/master/src/Emulator/Peripherals/Peripherals/Miscellaneous/STM32H7_HardwareSemaphore.cs)

There is a second independent limit in the original firmware composition: no
`board_supply_commissioned_config` implementation is linked, so the production
Supervisor/CANopen startup remains inactive. F/T transport also lacks its physical
provider, and CM4 validation/playback lacks its two durable storage providers.
Those closed gates are intentional production behavior and are not overridden.
The isolated application composition below supplies explicit deterministic
providers without changing those production definitions or gates.

Startup-only ARM task memory evidence remains separate from application results.
Renode cannot establish hardware timing or guarantee worst-case memory. MCU
purchasing still needs remaining workload coverage, interrupt-stack
characterization and an engineering margin policy.

## Asserted ARM application composition

```sh
# Fresh production builds, tool tests, ARM application and ARM negative test:
python3 scripts/benchmarks/memory_benchmark.py --application-only
# Bound simulated execution and wall execution independently:
python3 scripts/benchmarks/memory_benchmark.py --application-only --application-seconds 60 --application-timeout 600
```

The same application runs in the default command. `report.md` is a concise
application report; `diagnostics.md` retains detailed static/startup evidence.
`application/application-results.json` retains partial functional evidence even
if a workload fails. Only `ARM_APPLICATION_WORKLOADS_MEASURED` can satisfy the
application gate; scheduler flags alone cannot do so. The unchanged original
dual-core topology still has a separate unmet `--require-full-runtime` gate.

The original optional providers excluded the following production tasks:

| Task/module | Original exclusion | Isolated application action |
|---|---|---|
| Supervisor / CANopen / control states | No commissioned board configuration | Start real `supervisor_task_init/start` with explicit virtual-device configuration |
| StorageValidate / geometry / IK | Supervisor inactive; no backend | Enable real lower-priority worker, fixed geometry workspace and async storage proxy |
| FT_RX / serial / guidance | No vendor decoder or UART provider | Real service task, actual F/T parser/pipeline and test-only wire decoder; wrap only DMA transport functions |
| NorValidate / durable storage / playback | Missing CM4 backend and reader | Recompile real CM4 service for M7; existing NOR model plus real W25 driver and validated-storage implementation |
| CM4 IPC and M4Progress | Separate-core startup unavailable | Real service loop, real message buffers, real HELLO/challenge/HMI checks, existing progress task |

`application_providers.c` and `application_scenarios.c` are test-only. They enter
only a derived image; production source, projects and configuration stay intact.
No private Supervisor state is injected. No host Supervisor fixture, `longjmp`,
fake FreeRTOS queues, replacement state machines, or simplified numerical engine
is linked. `compiled_sources` records exact source paths/hashes in results.json.

The actual CM7 tasks execute with their original stack reservations and `-Os` ARM
flags. The CM4 services are recompiled as Cortex-M7 and run on the same kernel;
their measurements are explicitly **relocated service measurements**, not CM4
machine-code or dual-kernel stack guarantees. The task trace includes all ten
created tasks. The generated defaultTask, BenchScenario and M4IPC entry wrapper
are identified as test composition overhead; the original CM7 defaultTask
progress-observer loop is preserved and runs with the active Supervisor.
The five production application
entries and kernel idle/timer entries run unchanged.

Hardware providers use the existing AVATAR CANopen node simulator, real six-axis
production CANopen coordinator, and deterministic perfect-following feedback
after SYNC. They do not simulate mechanics or create physical authorization.
The finite virtual CAN FIFO drops arriving frames once FAULT has stopped normal
CAN polling, as a bounded device would. Overflow during normal work still fails.
The safety/session/approval callbacks supply explicit synthetic evidence; all
production freshness, ownership, challenge and release/press checks remain active.
The harness waits for actual CM7 HMI acknowledgements, retrying requests dropped
by rotating challenge generations. Queue acceptance alone is never execution.

The application executes full CANopen commissioning from BOOT, HOMING and IDLE,
two teaching/validation cycles, preview playback twice, production playback once,
pause/resume, RESET and repeated state transitions. The real observation-only
hand-guiding adapter runs inside Supervisor using samples published by FT_RX.
It never dispatches candidates, as production explicitly prohibits that path.
Taught endpoints come from deterministic virtual manual movement.

Geometry/IK produces actual trajectory samples. StorageValidate fills the real
64-entry async queue; NorValidate writes and commits those bytes using the real
W25Q and validated-storage code. Playback CRC-verifies the committed artifact
before prefilling the real 512-sample ring. Observation wrappers count successful
sample takes and skips independently of metadata. Completion asserts the actual
count matches the expected artifact samples. Both repeated cycles must restore
the same free-heap baseline.
The scenario caches sample zero from that same committed artifact between
operations for the Approach board callback; bulk validation/playback storage
remains owned by the real NorValidate task.

Capacity scenarios fill the 512-point raw geometry workspace, the actual FT_RX
512-byte ring (with overflow rejection and service shutdown), the 32-segment
Teaching draft (attempt 33 must be rejected), and the actual 32-entry Supervisor
queue. Queue overload must execute the real safe-output/fault logic; RESUME must
not restart motion. E-stop must take precedence. A separate ARM image injects a
reader failure only at the storage-provider boundary; the real playback must
fault after successful numerical validation/commit. That image is expected to
fail functional completion and cannot be reported as a successful workload.

NOR device bytes use the existing Renode external memory at 0x90000000 (480 KiB
for two test slots); they are not MCU SRAM or `.bss`. A generated-image-only MPU
region grants access to that backing store while preserving production regions.
The model's own metadata/unused inline buffer is still in benchmark `.bss` and
is honestly included as test overhead. The virtual NOR capacity is 10000 samples;
full artifact capacity and power-loss recovery remain unexercised by this ARM run.

Three paused snapshots read the real heap counters and all task stack fill
patterns. A bounded Renode-side helper advances in one-second quanta until
terminal status, then samples again; it records the **actual** simulated elapsed
time, not the maximum requested budget. It cannot create a target pass status.
Allocator failures, wrong task sets/reservations, zero stack margins, incomplete
phase bits, missing actual counters or reader failures reject application success.
The separate `_sbrk` observer records C-library peak break growth.

Unverified ARM paths include geometry outside the selected profile, other IK cases, heartbeat and
feedback loss, stale/forged safety samples, peer reboot/loss, hardware deadlines,
full artifact capacity, storage power loss and exhaustive fault interleavings.
The report lists these explicitly. Native tests remain supporting evidence only.
No measured value is converted into a minimum MCU requirement or a worst-case
bound. See `scripts/benchmarks/membench/application.py` for the executable acceptance contract.

## Phase memory extension (source-only change; not verified by execution)

The fixed 1616-byte target checkpoint buffer has ten categories: startup,
homing/IDLE, teaching/F-T, generation/IK, validation, storage, playback,
pause/resume, saturation and faults/E-stop. It is benchmark SRAM overhead.
The original trace wire format and production files are unchanged. Scenario
progress checkpoints are rate-limited to 25 ticks; numerical work is observed
every 64 validator calls and on completion, storage every 64 writes and commit.
These categories may overlap: generation/IK occurs inside numerical validation
while F/T, CANopen and storage tasks continue under the existing scheduler.

Stack fill patterns are never reset. Per-category minimum remaining words and
maximum written-use values are **cumulative through those checkpoints**. They
cannot establish independent phase stack peaks or identify when an earlier
stack peak occurred. Phase-local independent peaks are explicitly null. Heap
current free, phase-sampled minimum, lifetime minimum, task count and failure
counters come from ARM checkpoint calls; transient allocations between
checkpoints can be missed by the phase-sampled heap peak. Global heap tracing
still captures the allocator's lifetime minimum. Checkpoint scanning holds a
critical section and perturbs scheduling/stack usage; hardware timing is not
validated by this instrumentation.

The largest reported used envelope combines sampled heap and cumulative stack
watermarks. It identifies where that envelope was observed, **not** a unique
causal scenario or simultaneous maximum occupancy. Reserved SRAM does not
disappear when a stack is unused. Static stacks and the arena remain subsets
of ELF sections; dynamic stacks are already within the arena. The attribution
JSON reconciles these with shared sections and other storage. Provider/model
storage remains in other sections where duplicate local symbols prevent safe
independent separation; it must not be subtracted to invent a production minimum.

Optional stress profiles retain the baseline task graph and assertions. Long-line
uses real FK distance to set an approximately 9000-sample trajectory, with an
8500..10000 sample acceptance range. Arc records three distinct virtual manual
poses and runs the actual arc teaching/validation pipeline. IK uses a near-wrist-
singular configuration with the actual solver. Each profile needs its own accepted execution record;
a numerical rejection or timeout is a failure, not coverage. Existing two
consecutive operating cycles, saturated production buffers, pause/resume and
latched-fault/denied-restart assertions remain. New boot recovery, exhaustive
geometry, CM4-native stacks and hardware ISR/MSP/DMA effects remain unmeasured.
The production-mode playback enum does not establish a welding controller: real
welding-specific control is missing; relay/retraction/collision hooks are virtual.

Run manually (nothing was run while implementing this extension):

```sh
python3 -m unittest discover -s scripts/tests -p 'test_memory*.py' -v
python3 scripts/benchmarks/memory_benchmark.py
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile long-line --application-seconds 600 --application-timeout 3600
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile arc --application-seconds 180 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile ik --application-seconds 180 --application-timeout 1800
```

Each run writes report.md, results.json and raw phases.bin beside the existing
logs/dumps. A successful application requires all ten checkpoint categories as
well as the existing functional gates. Missing/invalid categories, malformed
counters, stack exhaustion or assertions fail the run. No new numerical results
are supplied until these commands execute successfully.

Attribution additionally groups live linker-map object contributions into virtual-device
and harness non-stack SRAM, excluding traced stacks, ucHeap and shared sections.
Unmatched contributions remain explicitly unattributed. This grouping does not
turn test-provider allocations into production requirements.

The used envelope includes only static-task stack use alongside heap use; dynamic
task stacks are already within heap use and are not added a second time.

## Engineering qualification extension (not execution-verified)

Every invocation now emits **engineering.md**, appends that summary to report.md,
and stores the same evidence under results.json → qualification. Existing build,
ARM assertions, phase buffers, failure tests and production source are unchanged.
The audit enriches existing physical allocation unions rather than adding task
use or heap use to linked SRAM. Bank capacities refer to the current H745 map,
not a hypothetical replacement. Allocated section intervals, duplicate linker
reservation declarations, important data symbols, core ownership, shared SRAM4
and the explicit .dma_rx_d2 requirement are retained. Symbol names are selected
from the existing nm inventory; duplicate local names can hide attribution, so
this is not an exhaustive object-level inventory. Allocated bytes, committed
unions, uncommitted capacity and trailing space after the fixed address span are
separate. Neither unused gaps nor another bank's free space demonstrate a valid
alternate layout.

Flash is reported as payload and image span per core, combined payload, combined
image spans, and fixed placement from 0x08000000 through the final load address.
The difference before the CM4 image is a placement constraint. Optional allowances
are **unspecified**, not assumed zero memory requirements. If configured, they
are modeled as appended space after current images, explicitly an assumption:
this does not establish a valid bootloader, update slot, vector relocation or
storage partition layout.

Evidence labels have narrow meanings:

- **LINKER-DERIVED**: ELF/map allocations, placement, reservations, defined symbols.
- **MEASURED**: accepted ARM application assertions/counters within the named
  test topology, or explicitly separate native CM4 startup diagnostics.
- **ASSUMED**: user margins/allowances and declared candidate access capabilities.
- **UNVERIFIED**: missing runtime, provider, platform or commissioning evidence.

The completeness audit checks four concrete weak board-provider contracts in the
production ELF: commissioned controller configuration, F/T serial configuration,
CM4 validation storage backend and committed trajectory reader. Undefined weak
references do not establish implementations. Their absent memory costs remain
null/unknown. A defined function establishes linkage, not physical commissioning
or behavior. A selected algorithm symbol inventory also distinguishes production
images from the TEST_M7 image; garbage collection/wrapping can remove symbols
without proving absent source. This is an auditable inventory, not a claim that
all board drivers have been qualified. Test providers supply perfect-following
CAN nodes, board I/O, F/T transport, NOR, synthetic safety/session/approval,
collision and retraction callbacks. Actual physical replacements can require
additional memory that this benchmark cannot assign a number to. Welding-specific
functionality is not established by the playback mode name.

The stress matrix uses existing accepted assertions, not source presence, to
label coverage. Near-capacity long-line, arc and IK entries depend on the selected
profile. Existing repeated cycles and individual saturation remain supported;
exact full storage capacity, simultaneous maximum occupancy, CAN heartbeat/feedback
loss, F/T timeout, write/power-loss recovery and independent peer reboot remain
UNVERIFIED. No fake successful scenarios have been added. Separate native CM4
snapshot-assisted startup remains available through the default command; it does
not execute the complete native NorValidate application with a live M7 peer.
Recompiled CM4 IPC/validation services still execute in the application M7 kernel.
No speculative dual-core model is introduced.

MSP is explicitly unknown: the report lists per-core linker stack reservations
as LINKER-DERIVED and leaves observed peak null. Existing task fill patterns do
not measure MSP. CMSIS SysTick and the FreeRTOS port use MSP, but handler-entry
samples alone omit nested handler call depth and interrupts. A trustworthy peak
requires validated stack painting/exception-bound instrumentation and hardware
nesting coverage; no nominal reservation is relabeled a measurement here.

### Optional policy and candidate checks

Pass --memory-policy path/to/policy.json, for example:

```json
{
  "ram_margin_bytes": {"AXI": 4096, "SRAM1": 2048},
  "flash_margin_bytes": 8192,
  "bootloader_bytes": null,
  "update_bytes": null,
  "storage_bytes": null
}
```

These example margins are user assumptions, not recommendations or measurements.
Omitted byte margins default to zero ASSUMED margin; omitted/null allowances stay
unspecified. Sizes accept nonnegative integers or numeric strings such as
"0x80000". Booleans, floats, negatives and unknown policy keys fail validation.
RAM constraint per bank = existing fixed address span + configured byte margin.
Flash constraint = existing fixed end + configured append allowances + margin.
Missing code, unmeasured paths and unspecified allowances remain outside these
formulas and prevent a definitive minimum.

Pass --candidate-map path/to/candidate.json. The schema is:

```json
{
  "name": "example current-map declaration, not qualified silicon",
  "banks": [
    {"name":"AXI", "base":"0x24000000", "size_bytes":"0x80000", "cores":["CM7"], "dma":true, "shared":false},
    {"name":"SRAM1", "base":"0x30000000", "size_bytes":"0x20000", "cores":["CM4"], "dma":true, "shared":false},
    {"name":"SRAM3", "base":"0x30040000", "size_bytes":"0x8000", "cores":["CM7","CM4"], "dma":true, "shared":false},
    {"name":"SRAM4", "base":"0x38000000", "size_bytes":"0x10000", "cores":["CM7","CM4"], "dma":false, "shared":true}
  ],
  "flash": [{"base":"0x08000000", "size_bytes":"0x200000"}]
}
```

This illustrative declaration is not a verified candidate map. Use actual part
addresses and reference-manual access properties. Every occupied bank must have
its current name/base, sufficient span, declared owner-core access, required DMA
and shared access. Physical regions must not overlap. Flash must cover the fixed
span (and any configured append space); adjacent regions can form that coverage.
Different bank names/addresses do not pass because their capacities sum to enough
RAM. Other layout mappings require a separately implemented and demonstrated
linker alternative. Current checking does not prove MPU/cache/clock/peripheral,
Flash programming/update, bus-master access or electrical compatibility.

An incompatible declaration makes the run FAILED/exit 1. A fitting map reports
CURRENT_LAYOUT_FITS_NOT_QUALIFIED; unresolved allowances and full-runtime gates
remain. Exit 0 therefore never means a definitive minimum or purchase approval.
Malformed configuration likewise fails; no missing measurements are invented.
The JSON records policy/candidate content, paths and SHA-256 identities.

### Manual verification order

No commands, builds, tests or emulation were executed for this extension.
Run from the repository with its existing toolchain and Renode installation:

```sh
cd ~/freertos-pc-test
python3 -m unittest discover -s scripts/tests -p 'test_memory*.py' -v
python3 scripts/benchmarks/memory_benchmark.py
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile long-line --application-seconds 600 --application-timeout 3600
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile arc --application-seconds 180 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile ik --application-seconds 180 --application-timeout 1800
# Optional: after creating actual policy/candidate JSON files:
python3 scripts/benchmarks/memory_benchmark.py --static-only --memory-policy path/to/policy.json --candidate-map path/to/candidate.json
# Deliberately nonzero until full original runtime is established:
python3 scripts/benchmarks/memory_benchmark.py --require-full-runtime
```

Each command writes a new timestamped output directory. Review report.md,
engineering.md, results.json, commands.json and raw logs per run; profiles are
not silently merged into one observed maximum. Existing assertions/negative
checks still apply. A failure is evidence to investigate, not a smaller memory
requirement. Existing observations supplied by the operator are historical
results; this source-only extension does not create a new measured result.

## Runtime stress coverage extension (source-only; execute manually)

This section extends the earlier qualification inventory. Previously recorded
baseline/long-line/arc/IK results and the operator's 45 passing regressions are
historical evidence. These source changes have not been built, run or tested.
Production algorithms, linker placement, task reservations, real service entry
points, safety policy and the 48-word application/404-word phase protocols are
preserved. New evidence has a separate versioned stress.bin protocol.

### Profiles and CLI controls

--repetitions N selects 2..32 complete teaching → numerical validation → durable
commit → preview playback → RESET cycles. Cycle zero additionally runs the
existing production-mode playback and pause/resume; all existing saturation,
latched-fault, denied-restart and E-stop assertions still follow the cycles.
Default N=2 preserves the original positive workload contract. Every cycle records
before/after free FreeRTOS heap, lifetime minimum, C-library break growth,
independent successful stream-generation and storage counts, commit/playback
counts, actual consumed/skipped samples, and all task cumulative watermarks.
Returning free heap and current C break to baseline is mandatory; unexpected
persistent growth is a failure, not a margin adjustment. No trajectory-sized
production arrays or additional production buffers are allocated.

--storage-samples N configures the test-only external backend capacity (2048..
1397930). Default is 10000 except capacity, whose default is 20000. Legacy
long-line requires at least 10000 and keeps its existing 8500..10000 assertion.
All numerical/geometry/safety limits remain active. The new capacity profile
selects a slower virtual teaching speed from the same FK endpoints; it does not
change or replace the real S-curve, IK, quantization, validation, storage or
playback algorithms. Successful artifacts must have N-512..N samples. This is
**near configured capacity**, not a claim that the exact boundary was reached.
Counts outside that window fail. Exact generated/stored/consumed/skipped values
are recorded per cycle and reconciled independently against application totals.

There is no universal 10000-sample production limit in PathValidationStorage.
The production validator enforces its supplied capacity_samples; a commissioned
production backend is still missing. qspi_nor_validated_storage_init requires
TWO sector-aligned slots: slot_bytes=ceil((4096+N*sizeof(PvExecutionSample))/4096)
*4096. With the existing W25Q512JV 67108864-byte driver and 24-byte six-axis
samples, base-zero two-slot geometry permits floor((67108864/2-4096)/24)=1397930
samples. That is a driver geometry bound, not a commissioned robot capacity.
The benchmark now sizes its external model to two actual slots, rather than
silently treating 10000 as production capacity. Existing Renode backing memory
already maps 64 MiB; only the test application's external-memory MPU region is
extended to that existing map. Device backing bytes are external Flash model
storage, not MCU SRAM. Extremely long capacity/repetition combinations can exceed
the existing 900-second simulated budget or wall timeout; incomplete execution
fails and does not establish full-capacity coverage. Select a practical size and
report its exact tested counts. Full driver capacity remains unverified until a
complete accepted run, and production provider capacity remains unspecified.

The overlap profile supplies three valid mock-wire F/T packets per service
(102 bytes within the unchanged 128-byte parser budget) while real validation,
storage, playback, CANopen and Supervisor tasks run. It must observe F/T reception
coinciding with a nonempty validation queue or playback ring during ordinary
validation/playback. No queue cursors, private state or occupancy values are
injected. It keeps all positive assertions, including the existing separate
final saturation stimuli. Other profiles also collect occupancy observations.

### Timestamped simultaneous observations

A fixed benchmark-only record retains the highest sum of occupied fractions
per phase, together with its tick, validation queue depth, playback ring depth,
F/T receive byte depth, Supervisor message depth, NOR page bytes, successful storage
read-batch sample count, free heap, lifetime minimum, task count and C break peak. An independent
maxima vector records each resource's largest sampled occupancy separately.
The score ranks the first five resources (validation, playback, F/T, Supervisor,
and NOR page), using 1024 per full resource; it is an ordering metric, **not bytes**.
Read batches are also observed and have an independent maximum; their counts do
not alter this ranking.
The report shows actual tuples, not a tuple assembled from separate maxima.
Ordinary-operation overlap excludes the deliberate saturation and fault phases.
The provider CAN FIFO remains test-only and retains its overrun checks. The production F/T ring has per-byte timestamp
metadata; an occupancy of 512 wire bytes is not a 512-byte SRAM allocation.

New tuple samples are taken at provider and scenario task checkpoints while the
single kernel is in a critical section. The existing scheduler hook retains only
its plain ring-counter observations; task-context queue APIs are never called
from PendSV. They perturb execution and can miss transient
peaks. StorageValidate and playback are different Supervisor states; NOR refuses
playback while a write is active. Therefore simultaneous maximum validation and
playback occupancy is not promised. Read-only observations never force that
combination. Successful read batches are counted after the real storage read returns; the
provider snapshot observes those filled production buffers. Private storage-service
verify/staging arrays remain linked static allocations; their live occupancy
between callbacks is UNVERIFIED. Stack scanning remains
cumulative written-use tracing, not instantaneous live depth or independent phase
peaks. Per-cycle stack records are in results.json.

The 6892-byte stress record, workspace boundary guards and observer code belong
to the benchmark image and its existing harness attribution. They are never
added to original production SRAM. Evidence guards, geometry/arc/length workspace
guards, range checks, task watermarks and existing configCHECK_FOR_STACK_OVERFLOW=2
provide corruption/exhaustion indicators; they are not a proof against every RAM
corruption. A hook halt, assertion, Renode error, missing dump or timeout fails
acceptance. The existing _sbrk observer measures current/peak break growth; it
does not inspect allocator-internal fragmentation or unexercised C allocation.

### Separate fault-policy images

Selecting one of the following profiles first completes the unchanged positive
acceptance path (with configured cycles), and the existing separate reader-failure
negative test, then builds/runs one additional isolated fault image. The fault
image uses real startup and appropriate prerequisite work; it does not claim all
positive phases or repeated cycles completed. The host requires an actual injected
loss, the correct workload stage, scheduling, all ten tasks/reservations, zero
unexpected allocation failures, intact evidence and the specific production
policy outcome. Its task/heap/phase measurements remain a separate execution.

- can-heartbeat-loss: suppress virtual node heartbeat frames after commissioning
  in IDLE. Actual dropped-frame counts and the production containment fault
  (E111 or restart-inhibited E0B1) must be observed, with safe outputs and denied
  RESUME. No synthetic global-fault message is posted.
- can-feedback-loss: first numerically validate and commit, enter real playback,
  then suppress TPDO4 feedback while heartbeats continue. Require the production
  cyclic-feedback watchdog error, safe outputs and denied restart. Count actual
  dropped frames; do not invalidate private coordinator state.
- ft-timeout: stop providing new wire bytes during TEACHING while the real FT_RX
  task continues polling. Require a real parser link-timeout counter, invalid
  published sample and increased observation-only guidance rejection. Production
  intentionally does not promise a global robot FAULT for this observation-only
  path, so TEACHING with no global fault is the asserted outcome.
- storage-write-failure: return failure from the provider write boundary at index
  64 after 64 successful real writes. Require PV_ERR_STORAGE/PV_RESULT_INVALID,
  no commit or validated artifact, and return to IDLE according to the existing
  async validation-rejection policy. No fabricated FAULT state is expected.
- ipc-interruption: suspend only the public M4IPC wrapper TaskHandle using the
  enabled FreeRTOS vTaskSuspend API. The unchanged runtime peer-freshness policy
  must produce E018, safe outputs and denied restart. M4Progress and NorValidate
  remain live on the same M7 kernel. This is service interruption, never an
  independent core crash/restart or dual-core qualification.

Read failure remains the original deliberately unsuccessful playback image,
identified as an expected negative test. It is separate from the new successful
fault-policy assertion runs. Write/read power-loss recovery, reauthorization
following real peer restart, physical bus failures and exhaustive combinations
remain UNVERIFIED. No MSP/ISR or native CM4 profiling is implemented in this stage.

### Outputs and interpretation

report.md, engineering.md and results.json include per-execution heap and C break
peaks, per-task maximum written-use/reservation/remaining margin, per-cycle counts
and memory, independent occupancy maxima and timestamped co-observed tuples.
Each maximum names its execution/profile; independently observed task/heap peaks
are not summed into a simultaneous peak or added to linked SRAM. Results from
separate CLI invocations are not silently combined. Existing raw phase/trace/RAM
artifacts remain, with stress.bin added under application/run and fault-run.
Fault images also retain their own ELF/map audit, build commands, source hashes,
phase buffer and logs. Failed measurements remain raw evidence; accepted maxima
exclude rejected executions. No new numerical results are provided by editing
this source, and no definitive minimum RAM/Flash follows without measurements.

### Manual verification commands, in order

Run these yourself from the existing repository/toolchain environment:

```sh
cd ~/freertos-pc-test
python3 -m unittest discover -s scripts/tests -p 'test_memory*.py' -v
python3 scripts/benchmarks/memory_benchmark.py
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile capacity --storage-samples 20000 --application-seconds 600 --application-timeout 7200
python3 scripts/benchmarks/memory_benchmark.py --application-only --repetitions 8 --application-seconds 300 --application-timeout 3600
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile overlap --repetitions 4 --application-seconds 180 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile can-heartbeat-loss --application-seconds 120 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile can-feedback-loss --application-seconds 120 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile ft-timeout --application-seconds 120 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile storage-write-failure --application-seconds 120 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile ipc-interruption --application-seconds 120 --application-timeout 1800
# Existing profile compatibility:
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile long-line --application-seconds 600 --application-timeout 3600
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile arc --application-seconds 180 --application-timeout 1800
python3 scripts/benchmarks/memory_benchmark.py --application-only --stress-profile ik --application-seconds 180 --application-timeout 1800
```

A successful command still means only its explicitly asserted workload evidence
passed. Every selected fault must additionally show ARM_ASSERTED_FAULT_POLICY_MEASURED
with validation PASS in fault_test. Missing/incomplete cycles, mismatched counts,
capacity rejection, leakage, no real overlap, wrong fault, corruption indicators,
allocation failure, missing tasks or timeouts require investigation and exit 1;
none may be converted into a smaller MCU requirement. --require-full-runtime
remains unsatisfied. Engineering policy/candidate checking is unchanged.
