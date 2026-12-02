# E061 first-failure audit on 15aa22e

This is a host diagnostic correction. It preserves the existing rejection gates,
150 ms watchdog, first-cycle arming behavior, fault publication, authorization
and dispatch order. No STM32 source, MATLAB source, or launch policy is changed.
Changes remain uncommitted.

The latest reported incident cannot be attributed to an F/T timeout from its
post-fault `last_guidance_failure=none` snapshot. E061 is posted by the unified
host wrapper for readiness, observer, candidate, command-gate and CAN failures.
The E062 audit does not inspect this path. The baseline's existing integrated
force/release test passed; the reported healthy-input incident was not reproduced
in the positive integrated runs below. A control-behavior change is therefore
not justified by this investigation.

## Corrections

The receiver stores the low 32 bits of CLOCK_MONOTONIC microseconds. The old HMI
diagnostic subtracted that value from FreeRTOS tick-derived microseconds. These
clocks have different epochs. The diagnostic now samples CLOCK_MONOTONIC with
the receiver state under the same critical section and uses unsigned 32-bit
subtraction, matching the receiver's modular timestamp representation. It changes
only the displayed age, not the receiver's freshness decision.

The actual callback is shared through `robot_guidance_tick.inc` by the runtime
and the rejection fixture. It captures one fixed-size first-failure record
(872 bytes on this x86-64 build):

| Stage | Evidence retained |
| --- | --- |
| readiness | Exact cycle flags, six motor feedback records, runtime/safety timestamps |
| observer | Whether it was called and its actual returned failure classification |
| candidate_absent | Candidate extraction result and whether the gate was previously armed |
| command_gate | Rejected candidate, exact prior gate state/timestamp/commands and configured limits |
| can_dispatch | Owner check, initialization, permission before/after, backend validity, node count, drive snapshots, target units, backend attempts/results |

The snapshot also records monotonic callback start/failure times, the prior
callback gap, control-cycle timestamp, prior successful dispatch count and an
F/T snapshot with its own monotonic sample time. The first record survives later
gate resets, receiver packets and subsequent rejections. A failed nonblocking
fault-event publication is recorded explicitly; its existing behavior is retained.

Only bounded copies/counters, monotonic clock reads and the existing validators,
send and nonblocking queue publication execute in the callback. There is no new
console, CSV, filesystem or socket operation on this path. The HMI task formats
the snapshot once FAULT is observed. Command-gate explanation replays the real
validator against copies of the exact captured prior state, then reports the
blocking predicate and axis/value/limit. It never invokes the live gate or sends
a target. The configuration pointers refer to the runtime's immutable robot and
scale configuration; feedback, commands, gate state and limits are copied.

A transparent host backend decorator forwards the same frames and return values
without retries. Its counters apply only during the existing guidance dispatch.
They distinguish permission/owner denial, RPDO construction failure, RPDO backend
failure and SYNC backend failure. Backend OK means local transport acceptance;
it does not claim a drive acknowledgement or physical delivery.

## Evidence and tests

Raw logs and commands for this session are retained in
`/tmp/e061-audit-evidence/`.

* Baseline: existing real SIL Kit virtual-F/T integration passed on 15aa22e.
* New rejection fixture compiles the exact host callback, actual command gate and
  production CAN coordinator. All 43 negative cases passed and cover every wrapper stage, including
  readiness flags, observer failure, absent/invalid candidate, replayed/future/
  stale/mismatched timestamps, feedback, joint constraints, conversions, CAN
  ownership/permission/configuration and RPDO/SYNC transport errors. Tests assert
  unchanged E061 publication, no dispatch for earlier rejection stages, no SYNC
  after an RPDO failure, permission revocation by the production CAN coordinator,
  preserved first-failure data and unchanged warm-up behavior.
* New real-runtime test uses production CM7 Supervisor, CM4 storage composition,
  six SIL Kit CANopen motors and continuous 50 Hz zero packets. Three LINE
  selections stayed in TEACHING for 2,637 accepted/valid zero-wrench trace rows
  in the final integration run (2,723 in the earlier run). UDP telemetry was
  received on port 5005, without launching MATLAB.
* Deliberately stopping that sender produced `stage=observer`,
  `reason=virtual_ft_input_unavailable`, `dispatch_called=0`, after 2,704 successful
  dispatches in the final run. The corrected diagnostic age was 157.1 ms (155.8 ms
  in the earlier run). The pre-call input was
  connected/enabled/unlatched. A resumed packet and LINE did not clear FAULT.
* The initial focused CTest run passed 12 of 13 tests. The existing P06 GUI fixture
  failed because its fake status was not initialized and its single held key
  could not satisfy the test's requirement for two distinct force runs. The fake
  backend now initializes all status flags, supplies explicit release/repress
  events and includes both zero and nonzero render stalls. Production GUI/sender
  behavior and Python test assertions are unchanged. The corrected GUI fixture
  and exact-callback test then passed.
* Final exact-callback/integrated-runtime CTest recheck passed 2/2. The final two
  combined-failure cases also passed: a real earlier RPDO transport failure is
  reported ahead of a later, unexecuted invalid-drive build; an actual first-axis
  build failure is reported ahead of a hypothetical invalid-backend send.
* P04 integrated production scenarios passed; all 12 compiled P04 mutation tests
  rejected their mutants. P05 production-Supervisor checks passed, and all three
  compiled P05 mutation tests rejected their mutants. CM7 and CM4 ARM builds
  passed in both Debug and Release. Launcher/manual-MATLAB contracts, protocol,
  sensor frame, controls, loopback client, command gate, Supervisor interfaces,
  existing production force/release integration and corrected GUI timing test
  passed. This is a focused regression set, not a claim that every project CTest
  or hardware acceptance gate was run.

These are host/software measurements. No WSLg graphical session or STM32 physical
deadline/safety verification is claimed. The controlled negative tests establish
what the diagnostic reports for each failure, not which condition caused the
user's unreproduced healthy-input incident. The next such incident will carry the
actual first failing stage and raw evidence.

## Build, test and inspect on the existing WSL checkout

Stop another simulation instance before socket tests. In the current working
tree the change is already applied. For an untouched 15aa22e working tree, apply
only the supplied incremental patch with `git apply --check` followed by
`git apply`; do not reset, clean or replace the checkout.

Only when these changes are absent from your existing checkout:

```bash
cd /home/sara/freertos-pc-test
PATCH="$HOME/Downloads/e061-first-failure-15aa22e.patch"
git apply --check "$PATCH" && git apply "$PATCH"
```

Then build and verify (also valid in the already modified working tree):

```bash
cd /home/sara/freertos-pc-test
cmake -S . -B build/robot-simulation
cmake --build build/robot-simulation --parallel 4 --target \
  robot_simulation avatar_m_silkit_motor_bank test_robot_guidance_audit
ctest --test-dir build/robot-simulation \
  -R '^robot_guidance_(first_failure|zero_runtime)$' --output-on-failure
./scripts/run_robot_simulation.sh
```

After a fault, inspect these new records in the normal runtime log:

```bash
rg 'E061 (FIRST|BEFORE|INPUT|CAN|AXIS)' \
  build/robot-simulation/logs/virtual-ft/supervisor.log
```

`[E061 FIRST]` identifies the rejecting stage and reason. `[E061 BEFORE]` shows
the authoritative cycle, candidate and prior gate. `[E061 INPUT BEFORE]` is a
separately timestamped monotonic receiver snapshot. `[E061 CAN BEFORE]` shows
permission and actual send attempts. `[E061 AXIS]` retains all six feedback
timestamps even when rejection occurred before the command gate. The existing
post-fault `last_guidance_failure` line is supplementary, not the first cause.
