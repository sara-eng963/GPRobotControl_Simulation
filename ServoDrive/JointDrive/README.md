# Joint-drive boundary (application → actuator network)

## Responsibilities

```text
Supervisor / robot states
       ├─ JointDrivePort (IDLE / HOMING / APPROACH / TEACHING / EXECUTION)
       └─ DriveCommissioningPort (BOOT: identity, network, SDO)
             ↓ CANopen adapters
          CanopenMaster (CiA-402 + AVATAR PDO/NMT/SDO)
             ↓ CanBackend (host simulation or replacement MCU adapter)
          Six AVATAR M nodes
```

The **state machine** decides *when* and *why* to move. The **joint-drive
port** exposes six-axis commands and measurements without exposing CAN IDs,
PDOs, statusword bits, or the CANopen master's mutable internals. The **CANopen
master** still owns protocol transactions and the command ordering of six
RPDO4 frames followed by SYNC.

- `state_idle`: hold current raw measured units, watch all six fresh feedback
  counters, and check drive readiness.
- `state_homing`: create and verify joint-space trajectory using current raw
  measurements, conversions, per-axis operation-enabled status, and feedback.
- `state_approach`: move from measured pose to validated trajectory sample 0,
  retaining the original target units and following-error checks.
- `state_path_execution`: stream validated samples and require fresh feedback
  on all axes before advancing.
- `state_teaching`: **read-only** capture of joint feedback and FK-based TCP
  measurements; manual-guidance motion remains a separate capability.
- `state_boot`: uses the separate commissioning port for NMT/SDO setup,
  heartbeat state and CiA-402 enable sequencing, then uses the joint-drive
  port for cyclic six-axis hold commands and freshness verification.

## Deliberate boundaries

- The port is a **C function-pointer interface**, not a shared-memory
  cross-core ABI. A future M7/M4 implementation needs IPC, cache maintenance,
  and explicit mailbox ownership.
- Currently the supervisor is the only intended *task* owner of the CANopen
  coordinator. Calls from states and supervisor heartbeat service occur in its
  serialized execution context. Simulator helpers must not concurrently
  mutate the master from other tasks.
- `joint_drive_port_feedback_sequence()` returns validity separately from
  its output counter; a zero sequence value is legitimate.
- `joint_drive_port_all_enabled()` is a BOOT diagnostic checking decoded
  enable status only, whereas `canopen_master_all_drives_operation_enabled()`
  also requires feedback_valid. BOOT explicitly tests feedback separately;
  `joint_drive_port_ready()` remains canonical for motion permission.
- `JointDrivePort.send_targets` is one coordinated six-axis *transaction*.
  Queue-only simulation reports backend acceptance. Confirmed-cycle mode
  requires confirmed RPDO4/SYNC transmission and correlated TPDO4 feedback;
  neither path proves physical motion completion. States separately apply
  following-error and feedback timeouts.
- A position snapshot is not automatically coherent across axes unless the
  backend/owner enforces that. TPDO counters remain per-axis.
- `state_boot` performs drive commissioning via `DriveCommissioningPort`
  rather than calling `CanopenMaster` directly. The port is local and
  nonblocking; it does not replace the concrete CANopen protocol coordinator.
- The supervisor is still the composition root owning `CanopenMaster` and
  service-heartbeat production; simulator-specific input and HMI helpers still
  access it directly. Protocol ownership remains one supervisor task in the
  intended firmware architecture.
- Hard real-time 500 Hz timing and safety-rated stopping remain **unverified**
  on STM32 hardware. Passing PC SIL Kit tests is not hardware qualification.

## Startup configuration contract

The AVATAR M commissioning profile (`../AvatarM/avatar_m_commissioning_profile.h`)
contains the required producer heartbeat, SYNC identifier and PDO4 communication
and mapping values. BOOT uses a bounded nonblocking write/readback sequence through
`DriveCommissioningPort`; it has no register addresses of its own. After heartbeat
and mode setup, configure synchronous RPDO4 and verify all profile entries for all
six axes before requesting NMT Start. Never rewrite mappings or persist parameters
implicitly; reject missing responses, wrong widths and mismatched values. This
implements the configuration contract, not the physical proof of mode 7 or SYNC
latching. Existing operator authorization remains mandatory before drive enable.

### AVATAR mode evidence (F11)

BOOT separately verifies the one-byte requested-mode readback (6060) and
active-mode display (6061). D04J demonstrated the former on J2 but no reply
for the latter. A missing response is not proof that an object is unsupported.
D08-AS/AT verify inhibited cache staging and SYNC behavior, not powered mode
execution. No alternative active-mode acceptance mechanism is yet qualified;
6061 timeout or any other failed active-mode verification remains a motion
release blocker. Requested-mode failure has its own BOOT error and cannot be
converted into a successful mode check. No automatic fallback or motion
permission is introduced.

### AVATAR statusword discrepancy (F04)

Inhibited J2 tests observed 0000/0414, 0006/0434, 0007/0437,
000F/0437, 0002/0434 and 0000/0434. The generic CiA-402 decoder is
unchanged: 0414 and 0434 are unknown and 0437 decodes as operation
enabled. BOOT rejects ambiguous pre-enable states and rejects an enabled
indication unless the last acknowledged command was explicitly enable
operation. A 0007/0437 observation is a fault, not successful commissioning.
Do not use generic switch-on as a validated AVATAR disable command.
Register observations do not qualify torque inhibition, braking, physical
stop, or an alternative AVATAR enable sequence. No powered motion approval
or vendor-specific state remapping is introduced.

### Confirmed physical cycle (P06 candidate)

The physical FDCAN backend is marked as requiring a timestamped confirmed-cycle
contract. Until it implements that contract, motion permission is denied.
The master verifies six individual RPDO4 TX completions and six matching
TPDO4 responses, with actual RX timestamps after their corresponding TX.
Only after all six pass does it send confirmed SYNC. One 2 ms budget begins
at the owner poll; the Supervisor release deadline remains a separate gate.
Queue-only legacy simulation is explicitly not evidence of physical completion.
Partial failures latch the software veto, suppress further SYNC and retain
the latch across runtime reset. No pending remote cache clearance is inferred.
Feedback has no transaction sequence on the wire: single-controller operation,
no unsolicited TPDO4, timestamp quality, and late-response containment
remain deployment prerequisites. A failed SYNC completion can be ambiguous
on real hardware and must not be reported as proof that no drive moved.
Six-axis timing and the actual STM32 completion implementation remain open.

### FDCAN completion candidate (P07)

The board adapter now supports marker-matched HAL TX-event confirmation,
bounded deadline polling, best-effort cancellation/stop on uncertain TX,
sticky local transport fault and hardware RX SOF timestamp correlation
with a qualified external monotonic clock. HAL TX event timestamps are
SOF, so successful event observation supplies a conservative completion
upper bound; the RX timestamp is a conservative lower bound. A reply
that is too fast to establish this ordering is rejected. The 10 ms FIFO
empty-observation window prevents ambiguous 16-bit wrap under the stated
clock qualification. No hardware timing guarantee is inferred.

The current generated CM7 configuration has TxEventsNbr=0 and the
production board provider is absent. The adapter remains unbound in the
actual production composition. CubeMX must allocate TX events and the
real board must establish 1 Mbit/s and bound clock-correlation error
before attaching the candidate. No generated configuration or board
authorization is silently changed. HAL mocks are not physical evidence.

### Portable fault containment (P08 candidate)

The confirmed-cycle master now rejects fault/boot-up/malformed heartbeats
in arrival order, before subsequent healthy traffic can mask them.
Expired heartbeat evidence and late hazardous SDO acknowledgements
latch the motion veto. A failed confirmed cycle invalidates previously
published feedback; runtime reset and permission requests do not clear
the fault latch. A final bounded receive check rejects queued duplicate
TPDO4 and alarm traffic before SYNC. This does not establish a physical
stop, a remote cache purge, or atomicity against a frame arriving after
the final check. Legacy queue-only host fixtures retain their semantics.
The replacement MCU must supply the timestamped transport contract and
independent physical interlocks; no further STM32 board changes are
required for this portable logic revision.

### Position conversion (P09 candidate)

Raw RPDO4/TPDO4 use signed two's-complement 32-bit little-endian counts.
The nominal 32768 counts/motor revolution times reducer ratio is a model,
not an installed calibration. D06 c on J2 observed 260A=32768 and
260B=8192, but the electronic ratio 4 is not the mechanical reduction.
The stationary 6064 readings do not establish physical gain or zero.
The calibrated-scale constructor accepts an independently measured
effective joint gain, direction and raw mechanical-zero offset; it does
not infer those values from electronic gearing. Invalid/overflowing
scales and unrepresentable targets are rejected without changing outputs.
Command and feedback gain may differ: characterize 607A and 6064 separately.
Existing application states assume a common scale and neutral-cache
equality; verify that equivalence for every installed axis before using
them for powered motion. No per-axis calibration or physical limit is
invented, and no motion authorization is granted by this constructor.

## Portable module integration

The canonical master is `../../CANComm/CANopen/canopen_master.c` and its
header. The old STM32 entry points forward to it. Compile either the
canonical unit or its forwarding unit, never both. A replacement MCU
needs a backend, monotonic clock and serialized owner for the CAN master;
the separate application state/safety integration still needs porting.
For protocol-only verification, run `bash CANComm/Tests/run_portable_can_tests.sh`.
See [release scope and evidence](../../docs/CAN_PORTABLE_RELEASE.md).

## Regression checks

The root CMake project registers standalone fake-drive tests for BOOT,
IDLE, HOMING, APPROACH, and TEACHING; `canopen_master_test` verifies the CANopen
adapter's RPDO4 + SYNC sequence; `supervisor_silkit_sequence` runs the
full simulated six-motor supervisory workflow.

Re-run all after changing the port contract or a robot state.
