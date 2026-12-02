# Source ownership audit — C03

The initial inventory used cleanup baseline `2ac8bd1`; the implementation
batches use development checkpoint `fb43408` and its descendants. The audit
counts and Application inventory below are historical baseline counts.
Current ownership and targeted verification are summarized here and in the
individual batch records.

## Current ownership

| Responsibility | Source to inspect or edit |
| --- | --- |
| Portable kinematics, configuration and trajectories | `ControlCore/`; CM7 links selected root C files |
| AVATAR M / CiA-402 and joint-drive adapters | `ServoDrive/`; CM7 links selected root C files |
| Admittance, F/T processing and guidance | `HandGuiding/`; CM7 links selected root C files |
| Shared CAN transport and protocol helpers | Root `CANComm/`; target paths forward to these definitions |
| Shared StateMachine logic and declarations | Root `StateMachine/`; target paths forward to these definitions |
| Production master, Boot, PathExecution and Supervisor | `Firmware/STM32H745/CM7/Application/CANComm/` and `StateMachine/` under that Application directory |
| Legacy host master, Boot, PathExecution and Supervisor | Retired; historical source at `aea2a80`, root headers forward to production |
| Shared IPC, HMI lifecycle, validation and playback storage | Root `Intercore/`; target Common and Application entry paths forward to these definitions |
| PathExecution-dependent stream adapter | `Firmware/STM32H745/CM7/Application/Intercore/trajectory_stream_path_port.c/.h`; root header forwards |
| Target-specific IPC startup and safety contracts | `Firmware/STM32H745/Common/` |
| Physical target integration | CM4/CM7 `Core/`, CM7 `Board/`, target Common and CubeIDE metadata |
| Unified host integration | `Simulation/Robot/` |
| Legacy full-runtime integration (retired) | Git history at `ca0af1a`; no active executable |
| NOR flash protocol and simulation storage | `Simulation/Renode/Storage/` and `Simulation/Storage/`; ownership cleanup deferred |
| SIL Kit transport and virtual hardware | `CANComm/SILKit/`, `Simulation/AvatarM_CAN/`, `Simulation/Guidance/` |

## Build consumers

- The [production source inventory](../cmake/production_sources.cmake) is
  shared by the root host controller, scheduler test and P05 build. Each
  target retains its own compilation and link policy.
- Root [CMake](../CMakeLists.txt) builds portable libraries, root host
  CANopen/StateMachine/Intercore tests (production master and controller) and additional simulation targets.
- [Shared SIL Kit build](../supervisor_silkit_sim.cmake) builds the virtual
  motor bank, GUI and independent protocol tests; the legacy runtime target
  and its integration registrations have been retired.
- [Unified runtime build](../Simulation/Robot/robot_simulation.cmake) compiles
  the target CM7 Supervisor, states, CANopen implementation, target Common IPC
  and trajectory stream, and target validation/playback services; it links
  portable libraries and host adapters.
- [CM7 CubeIDE resources](../Firmware/STM32H745/CM7/.project) link 34 root
  application C files: 18 ControlCore, 6 ServoDrive and 10 HandGuiding.
  The [CM7 build configuration](../Firmware/STM32H745/CM7/.cproject) also
  compiles the local Application, Common, Core and board source graph.
- [CM4 CubeIDE resources](../Firmware/STM32H745/CM4/.project) link the CM7
  validation storage bridge and trajectory storage service. CM4 owns physical
  storage callbacks; this link is not a second editable implementation.
- [ARM build tool](../Firmware/Tests/build_stm32.py) resolves the CubeIDE
  resource and include graphs. Do not change one build graph in isolation.

## Initial audit counts (before consolidation)

Same relative path under root and CM4/CM7 Application:

| Domain | Identical blobs | Different blobs (excluding forwarding) | Forwarding headers |
| --- | ---: | ---: | ---: |
| CANComm | 7 | 5 | 0 |
| ControlCore | 0 | 0 | 20 |
| HandGuiding | 0 | 0 | 1 |
| ServoDrive | 0 | 0 | 10 |
| Intercore | 8 | 0 | 0 |
| StateMachine | 22 | 6 | 3 |
| Total | 37 | 11 | 34 |

All 34 forwarding headers were read and confirmed to include an existing
canonical declaration (CM4 state headers forward through CM7 where appropriate).
They are not redundant implementations. The 34 linked C files are a separate
count, not included among the 37 physical duplicate blobs.

Of the 11 different non-forwarding files, three CAN headers differ only in
surrounding whitespace: `canopen_ids.h`, `can_backend.h`, `can_types.h`.
The remaining eight require semantic comparison before consolidation.
In particular, the target coordinator and Supervisor include drive permission,
restart authorization and motion-containment behavior not present in the
legacy host versions.

A separate Common-to-root comparison finds five additional identical
Intercore files: `ipc_mailbox.h`, `trajectory_stream.h`,
`validation_storage_wire.h`, `ipc_mailbox_freertos.c` and
`trajectory_stream.c`. These are outside the Application counts above.
The [portable protocol check](../Firmware/Tests/check_portable_protocol.py)
currently checks exact token parity and executes target protocol fixtures;
retain this contract.

## Consolidation rules

1. Preserve the 34 existing portable source links and forwarding headers.
2. Start with leaf headers and portable protocol units only after reviewing
   their transitive includes, compiling both host and target consumers and
   updating any verification checks that directly read the old files.
3. Keep target-local safety policy authoritative. Do not replace target
   Supervisor, Boot, PathExecution or CANopen master with root host variants.
4. Identical C text does not guarantee identical compilation: e.g.,
   target `canopen_sdo.c` includes the neighboring `canopen_ids.h`; target
   storage sources use target protocol headers through their include graph.
   A linked C file can change quoted-include resolution.
5. Preserve the binary IPC, storage and CAN contracts, generated firmware
   metadata, timing and authorization behavior. Run the affected host and
   both ARM builds after any consolidation.
6. Do not delete legacy paths merely because the unified runtime is now
   preferred; first migrate their regression coverage.

**Disposition:** the development checkpoint `fb43408` is now on the cleanup
branch. The inventory below remains the pre-consolidation baseline; its
classification was rechecked against that checkpoint. The first consolidation
changes only seven transport-neutral CAN headers to forwarding wrappers.

## C03.1 — shared CAN declarations

The following paths under `CM7/Application/` now forward to the same relative
path at repository root:

- `CANComm/can_types.h`
- `CANComm/can_backend.h`
- `CANComm/CANopen/canopen_ids.h`
- `CANComm/CANopen/canopen_objects.h`
- `CANComm/CANopen/canopen_nmt.h`
- `CANComm/CANopen/canopen_heartbeat.h`
- `CANComm/CANopen/canopen_sdo.h`

Four header pairs were byte-identical; the other three differed only by
surrounding whitespace. The original include paths remain valid and the
canonical declarations have not been changed. The CANopen master headers
and implementation remain separate because the production API and permission
policy are intentionally different. NMT, SDO, heartbeat and all other C
implementation files remain unchanged in this batch.

Remaining Application inventory after this batch: 33 identical full files,
8 divergent non-forwarding files and 41 forwarding headers. The five
Common-to-root Intercore copies remain unchanged.

Static Git tree and include-path checks do not establish successful compilation.
Before accepting this batch, execute the existing production CANopen ABI
and master regressions, host build/CTest and both ARM builds on the local
toolchain. Further implementation consolidation is deferred until that gate
passes.

## C03.1 verification (local WSL)

At commit `9194244`, the reported local console results were:

- A02.1: PASS, matching host/firmware CanopenMaster size (432 bytes),
  alignment (8) and member offsets; real adapters and permission vetoes passed.
- C2B: production authorization and fault containment PASS, all 9/9
  executable mutations rejected.
- CM7 Debug: PASS, 103 translation units, text/data/bss = 230768/112/114632 B.
- CM4 Debug: PASS, 48 translation units, text/data/bss = 34800/100/38656 B.

Both ARM builds were repeated with identical size reports. These are local
reported results, not new remote test executions. Full host CTest and hardware
commissioning remain unverified.

## C03.2 — shared CAN protocol implementation

Three byte-identical target C files now compile the corresponding canonical
root implementation:

- `CANComm/CANopen/canopen_heartbeat.c`
- `CANComm/CANopen/canopen_nmt.c`
- `CANComm/CANopen/canopen_sdo.c`

Each file uses only the shared local CAN headers established in C03.1 and
standard library headers. The original target C paths are retained as explicit
compatibility translation units, each including exactly one canonical root
source. This deliberately preserves CubeIDE resource paths, CMake target
composition and native/mutation runners that compile the original paths.
Do not add the root implementation a second time to an image already
compiling its compatibility unit. No build files, tests or function bodies
were edited. A later build-system pass may replace the compatibility units
with direct links only when every affected build consumer is migrated.

Current Application counts: 30 identical full copies, 8 divergent files,
41 forwarding headers and 3 compatibility translation units. The production
CANopen master and all safety policy remain separate and untouched.

Gate for this batch: rerun A02.1, C2B, both ARM builds and host CTest.
No C03.2 compilation or runtime result is claimed yet.

## C03.2 verification (local WSL)

At commit `39a7e6a`, local A02.1 and C2B passed, including all 9/9
production-master mutations. CM7 and CM4 Debug builds passed with identical
translation-unit counts and text/data/bss sizes to C03.1. Full host CTest
remains outstanding.

## C03.3 — shared Intercore protocol foundation

The five byte-identical Common-to-root protocol files now forward to the
canonical root implementations and declarations:

- `Common/Inc/ipc_mailbox.h` → `Intercore/ipc_mailbox.h`
- `Common/Inc/trajectory_stream.h` → `Intercore/trajectory_stream.h`
- `Common/Inc/validation_storage_wire.h` → `Intercore/validation_storage_wire.h`
- `Common/Src/ipc_mailbox_freertos.c` → `Intercore/ipc_mailbox_freertos.c`
- `Common/Src/trajectory_stream.c` → `Intercore/trajectory_stream.c`

Existing Common paths and build graph are preserved; the C compatibility
units must not be compiled alongside their root source in the same image.
The IPC ABI selection, FreeRTOS include selection, trajectory protocol and
nonblocking send/receive operations are unchanged. The original portable
protocol check now requires the exact canonical include for each shared
unit and continues token parity checks on the six unswitched storage files
and compiles/runs the existing target protocol fixtures. The CM4 IPC
source-policy check likewise verifies the wrapper and inspects the canonical
nonblocking transport, retaining its existing assertions.

The eight Application Intercore copies remain separate in this batch:
their headers depend directly or transitively on state-machine declarations,
including the divergent path execution interface. Review those dependencies
before consolidation. No Supervisor, storage service, IPC policy, shared
memory mapping, vendor source or build metadata was changed.

Gate: portable protocol fixtures, CM4 application IPC check, shared layout,
both ARM builds and firmware integration check. Full host CTest remains
required before final acceptance. These tests have not yet run for C03.3.

## C03.3 verification (local WSL)

At commit `a569134`, all requested targeted gates passed: canonical protocol
checks and four target protocol fixtures (including concurrency, CRC,
cancellation and fail-closed behavior), CM4 nonblocking IPC and ARM compile
check, shared ABI equality, both Debug ARM builds and firmware integration.
The shared IPC (2208 B), trajectory (12352 B) and validation (12288 B)
allocations and all reported ELF sizes remained unchanged. These are
reported local results; physical commissioning and full host CTest remain open.

## C03.4 — shared Intercore storage and HMI services

Six byte-identical Application files now forward to their canonical
root `Intercore/` counterparts:

- `CM4/Application/Intercore/hmi_lifecycle.c`
- `CM4/Application/Intercore/hmi_lifecycle.h`
- `CM7/Application/Intercore/validation_storage_bridge.c`
- `CM7/Application/Intercore/validation_storage_bridge.h`
- `CM7/Application/Intercore/trajectory_storage_service.c`
- `CM7/Application/Intercore/trajectory_storage_service.h`

The common transport foundation is already shared. HMI lifecycle uses the
shared state IDs and HMI commands; validation storage and playback use the
identical state-machine types, Teaching and PathValidation declarations
and the already shared portable ControlCore/ServoDrive headers. The source
parity gate now checks these state dependencies and requires exact forwarding
for the consolidated units, retaining existing native protocol fixtures.
The alignment runner also checks both HMI lifecycle wrappers and still
compiles and executes its original HMI fixture.

The two `trajectory_stream_path_port` files remain separate because their
header directly includes the divergent host/target PathExecution interface.
Do not accidentally select the host PathExecutionConfig in production.
No state behavior, storage callbacks, protocol layouts or build metadata
have been changed.

After this batch, 24 identical full Application copies, 8 divergent files,
44 forwarding headers and 6 compatibility translation units remain. The
five Common protocol wrappers are counted separately.

Gate: portable protocol fixtures, state-machine alignment tests, CM4
validation service tests, both ARM builds, and firmware integration check.
No compilation or runtime result is claimed for this new commit yet.

## C03.4 verification (local WSL)

At commit `792e01a`, the user-reported portable protocol fixtures, production
and desktop state-machine alignment tests, P04 integrated injected-time
scenarios, all 19 alignment mutations, CM4 storage worker policy checks,
both ARM builds and firmware integration checks passed. The CM7 and CM4
translation-unit counts and text/data/bss sizes remained unchanged.
Hardware timing and the full host CTest suite remain unverified.

## C03.5 — shared StateMachine implementations and declarations

All 22 byte-identical StateMachine Application copies are now forwarding
headers or compatibility translation units referencing the canonical root
`StateMachine/` files:

- `States/state_approach.c`
- `States/state_approach.h`
- `States/state_emergency_stop.c`
- `States/state_emergency_stop.h`
- `States/state_fault.c`
- `States/state_fault.h`
- `States/state_homing.c`
- `States/state_homing.h`
- `States/state_idle.c`
- `States/state_idle.h`
- `States/state_path_validation.c`
- `States/state_path_validation.h`
- `States/state_paused.c`
- `States/state_paused.h`
- `States/state_teaching.c`
- `States/state_teaching.h`
- `state_machine.c`
- `state_machine.h`
- `state_machine_types.h`
- `supervisor_guidance_dry_run_port.h`
- `supervisor_io.c`
- `supervisor_io.h`

Their includes use the shared portable ControlCore, ServoDrive and common
state declarations; none of these units depends on a divergent Boot,
PathExecution or Supervisor interface. The original target paths, build
graph and canonical source contents remain unchanged. Compile only the
existing target entry or canonical root source per image, never both.

The production alignment runner verifies all 22 exact forwarding paths.
For existing mutations of shared Approach, Homing, Teaching and the state
machine, it mutates the canonical implementation and substitutes the
mutated object for the original production entry. Target-only mutations
continue to read their actual target sources. The protocol checker verifies
the new canonical state dependency wrappers. No test fixtures, mutation
cases or runtime assertions were removed.

After this batch, two identical full Application copies remain
(`trajectory_stream_path_port.c/.h`), eight genuinely divergent files,
56 forwarding headers and 16 compatibility translation units. The five
Common protocol wrappers remain a separate count.

The eight divergent files comprise the CANopen master pair and the Boot,
PathExecution and Supervisor pairs. Preserve these until intentional
policy and API refactoring, rather than deduplication by text, is justified.
The two remaining identical Intercore adapter files depend on the differing
PathExecution interfaces and are intentionally not shared yet.

Gate: portable protocol, full state-machine alignment including mutations,
production CANopen ABI, both ARM builds and firmware integration.
Full host CTest is still required; no C03.5 runtime results are claimed.

## C03.5 verification and final ownership review

At commit `55eaed8`, all requested local targeted tests passed:
portable protocol fixtures, production and desktop state-machine alignment,
11 injected-time P04 scenarios, 19 behavioral mutations, CANopen ABI and
adapter tests, both ARM Debug builds and firmware integration. CM7 and CM4
sizes stayed at 230768/112/114632 and 34800/100/38656 bytes (text/data/bss),
respectively. The shared SRAM4 allocations and translation-unit counts
(103 CM7, 48 CM4) also remained unchanged.

Compared with checkpoint `fb43408`, the implementation batches changed
43 duplicate files into forwarding entries (25 headers and 18 C units),
eliminating 339313 bytes of redundant source text. The canonical sources,
all eight divergent production/host files, both PathExecution-dependent
adapter copies, and build metadata are byte-identical to that checkpoint.
Three test scripts were adapted; no original test cases were removed.
No tracked files were deleted in these consolidation batches.

| Application classification | Initial | Current |
| --- | ---: | ---: |
| Identical full copies | 37 | 2 |
| Divergent non-forwarding files | 11 | 8 |
| Forwarding headers | 34 | 56 |
| Compatibility C units | 0 | 16 |

The five Common protocol wrappers are additional (three headers and two C units).
The two identical adapter copies remain separate because selecting the wrong
PathExecution declaration could change the production interface. The eight
genuinely divergent files are not duplication targets without a deliberate
behavior/API migration. Further consolidation is not needed for C03.

**Status:** source ownership consolidation and targeted local regressions
complete; broad host integration gate pending. Run the existing unified
verification launcher with a new external evidence directory, with all
dependencies present and other simulation instances stopped:

~~~bash
./scripts/run_robot_simulation.sh --verify \\
  --output "$HOME/c03-verification-$(date +%Y%m%d-%H%M%S)"
~~~

This uses the existing gate (all registered CTests, required registration
checks, P05 acceptance, ARM builds and mutation checks). A failed or NOT RUN
gate is not a pass. Review failures before C04; compare with the development
checkpoint when necessary to distinguish pre-existing failures from cleanup
regressions. Hardware timing and commissioning remain unverified.

## C03 full-gate repair

The first full verification at `ce7d59b` configured successfully but
failed to compile the legacy SIL Kit runtime and did not run P05 because
its branch-name guard rejected the cleanup branch. The failing shared
operator transport, both runtime entry sources, legacy build definition
and P05 runner were verified unchanged from checkpoint `fb43408`.
The failure was therefore not introduced by the C03 source consolidation.

The repair guards only unified-runtime release, peer and first-failure
diagnostics with the existing `ROBOT_PRODUCTION_SIMULATION` compile
definition. The legacy runtime retains its general fault and virtual F/T
diagnostics; the unified runtime retains all its original diagnostics.
P05 explicitly accepts the original and cleanup branch names, with its
existing baseline ancestry check and all acceptance stages unchanged.
No firmware, controller policy, test assertions or build targets were
removed. Full verification must be rerun; no new PASS is claimed.

## C03.8 — migration audit

The full verification after C03.7 compiled successfully, passed 100/101
CTest registrations and passed every P05 acceptance stage. The remaining
legacy recovery failure reproduced in isolation. See the
[regression migration audit](REGRESSION_MIGRATION.md) for the exact
coverage map, failure analysis, intentional restart-policy distinction and
migration order. The overall full gate is not a pass; no test was removed.

## Application inventory (historical baseline)

Paths below are relative to the named Application tree and also identify the
corresponding root path. Forwarding entries are physical wrappers, not copies.

### CM4/Intercore — identical

- `Intercore/hmi_lifecycle.c`
- `Intercore/hmi_lifecycle.h`

### CM4/StateMachine — forwarding

- `StateMachine/state_machine_types.h`
- `StateMachine/supervisor_hmi.h`

### CM7/CANComm — identical

- `CANComm/CANopen/canopen_heartbeat.c`
- `CANComm/CANopen/canopen_heartbeat.h`
- `CANComm/CANopen/canopen_nmt.c`
- `CANComm/CANopen/canopen_nmt.h`
- `CANComm/CANopen/canopen_objects.h`
- `CANComm/CANopen/canopen_sdo.c`
- `CANComm/CANopen/canopen_sdo.h`

### CM7/CANComm — divergent

- `CANComm/CANopen/canopen_ids.h`
- `CANComm/CANopen/canopen_master.c`
- `CANComm/CANopen/canopen_master.h`
- `CANComm/can_backend.h`
- `CANComm/can_types.h`

### CM7/ControlCore — forwarding

- `ControlCore/Analysis/singularity.h`
- `ControlCore/Config/robot_config.h`
- `ControlCore/Kinematics/adls_ik.h`
- `ControlCore/Kinematics/control_fk.h`
- `ControlCore/Kinematics/control_jacobian.h`
- `ControlCore/Kinematics/dh_transform.h`
- `ControlCore/Math/control_types.h`
- `ControlCore/Math/math3d.h`
- `ControlCore/Math/matrix6.h`
- `ControlCore/Pipeline/single_segment_circular.h`
- `ControlCore/Pipeline/single_segment_circular_stream.h`
- `ControlCore/Pipeline/single_segment_line.h`
- `ControlCore/Pipeline/single_segment_line_stream.h`
- `ControlCore/Trajectory/arc_length_parameterize.h`
- `ControlCore/Trajectory/circular_path.h`
- `ControlCore/Trajectory/generate_line_waypoints.h`
- `ControlCore/Trajectory/joint_trajectory.h`
- `ControlCore/Trajectory/quintic_time_scaling.h`
- `ControlCore/Trajectory/s_curve_profile.h`
- `ControlCore/Trajectory/s_curve_time_scaling.h`

### CM7/HandGuiding — forwarding

- `HandGuiding/guidance_command_gate.h`

### CM7/Intercore — identical

- `Intercore/trajectory_storage_service.c`
- `Intercore/trajectory_storage_service.h`
- `Intercore/trajectory_stream_path_port.c`
- `Intercore/trajectory_stream_path_port.h`
- `Intercore/validation_storage_bridge.c`
- `Intercore/validation_storage_bridge.h`

### CM7/ServoDrive — forwarding

- `ServoDrive/AvatarM/avatar_m_drive.h`
- `ServoDrive/AvatarM/avatar_m_pdo.h`
- `ServoDrive/AvatarM/avatar_m_position.h`
- `ServoDrive/AvatarM/avatar_m_registers.h`
- `ServoDrive/CiA402/cia402.h`
- `ServoDrive/CiA402/cia402_objects.h`
- `ServoDrive/JointDrive/canopen_drive_commissioning_port.h`
- `ServoDrive/JointDrive/canopen_joint_drive_port.h`
- `ServoDrive/JointDrive/drive_commissioning_port.h`
- `ServoDrive/JointDrive/joint_drive_port.h`

### CM7/StateMachine — identical

- `StateMachine/States/state_approach.c`
- `StateMachine/States/state_approach.h`
- `StateMachine/States/state_emergency_stop.c`
- `StateMachine/States/state_emergency_stop.h`
- `StateMachine/States/state_fault.c`
- `StateMachine/States/state_fault.h`
- `StateMachine/States/state_homing.c`
- `StateMachine/States/state_homing.h`
- `StateMachine/States/state_idle.c`
- `StateMachine/States/state_idle.h`
- `StateMachine/States/state_path_validation.c`
- `StateMachine/States/state_path_validation.h`
- `StateMachine/States/state_paused.c`
- `StateMachine/States/state_paused.h`
- `StateMachine/States/state_teaching.c`
- `StateMachine/States/state_teaching.h`
- `StateMachine/state_machine.c`
- `StateMachine/state_machine.h`
- `StateMachine/state_machine_types.h`
- `StateMachine/supervisor_guidance_dry_run_port.h`
- `StateMachine/supervisor_io.c`
- `StateMachine/supervisor_io.h`

### CM7/StateMachine — divergent

- `StateMachine/States/state_boot.c`
- `StateMachine/States/state_boot.h`
- `StateMachine/States/state_path_execution.c`
- `StateMachine/States/state_path_execution.h`
- `StateMachine/supervisor_task.c`
- `StateMachine/supervisor_task.h`

### CM7/StateMachine — forwarding

- `StateMachine/supervisor_hmi.h`
