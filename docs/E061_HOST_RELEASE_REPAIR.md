# E061: repair of host catch-up releases on 15aa22e

Implemented on top of the existing uncommitted first-failure diagnostics on
`sara/can-replacement`. No commit, push, reset, checkout replacement, or change
to unrelated local work was performed. This report supersedes the earlier
audit report's statement that the healthy-input incident was unreproduced.

## Confirmed timing root cause

The real WSL first-failure record shows a successful observer, healthy input
(22.5 ms old), valid readiness, zero velocities, and a command-gate rejection:

```text
candidate_time_not_increasing
candidate=36641000 us, previous=36641000 us
wall-clock callback gap=118 us, prior successful dispatches=12087
```

The Supervisor's host fallback used `vTaskDelayUntil(&last_wake, 2 ticks)`.
FreeRTOS's `xTaskDelayUntil()` advances the saved absolute deadline by exactly
one increment. If that deadline is already due it does not block. Repeating this
after an overrun repays the old release debt as catch-up iterations. At 1000 Hz
the RTOS-derived control timestamp has 1 ms resolution; two 118 us-apart
iterations can consequently use the identical tick count. The observer correctly
marks each candidate with its cycle's timestamp, and the unchanged gate correctly
rejects a timestamp equal to the prior dispatched candidate.

The POSIX port's timer thread sends SIGALRM and sleeps for one tick. WSL pthread
scheduling, signal service/coalescing and task execution are not hard real-time,
and RTOS ticks need not track host monotonic elapsed time exactly. Neither
replacing a genuine duplicate timestamp with a fabricated increment nor relaxing
the command gate would fix the erroneous release policy.

The failure was reproduced before the repair using the real local FreeRTOS
POSIX kernel, the exact old delay policy and the real command gate. A controlled
ten-tick task delay produced:

```text
iterations=6 accepted=5 duplicate_rejections=1
candidate_us=18000 previous_us=18000
exit status=1
```

The original executable and log are retained in the evidence directory. The
legacy policy remains an executable negative regression: it must still trigger
the gate rejection, rather than silently being accepted.

## Release-policy correction

`host_supervisor_release.c` is linked only into the unified POSIX simulation.
The production task selects it only under `ROBOT_PRODUCTION_SIMULATION` and only
when the hardware timer port is absent. The physical TIM2/TIM3 path and physical
fallback compile unchanged. FreeRTOS kernel sources are untouched.

1. Establish the next opportunity from the last **observed** monotonic release,
   using the configured 2 ms period.
2. If work has already consumed that opportunity, discard the debt and schedule
   a full future period from the actual completion time.
3. Use positive relative `vTaskDelay()` calls. A preemption between the clock
   sample and the API call cannot turn one into an overdue, zero-delay absolute
   wait. Recheck after every wake.
4. Require BOTH the monotonic release deadline and a genuinely advancing RTOS
   tick relative to the just-completed cycle. If ticks are delivered in a burst
   before real time advances, continue blocking; if wall time advances before
   the RTOS tick, also continue blocking. Reversed tick ordering is not progress.
5. Anchor the next opportunity to the real observed wake. There is no backlog of
   pending control iterations and no compensating RPDO/SYNC cycle.

The existing `supervisor_now_us()` and candidate timestamps are untouched. Since
the prior guidance timestamp was sampled before completion, and the next cycle
cannot begin before a tick beyond completion, the next candidate's timestamp
must advance. The gate still requires the exact current cycle's candidate and
rejects duplicate, reordered, stale, future and invalid candidates. Zero force
receives no special exemption and remains a normal healthy operating condition.

On this x86-64 POSIX port `TickType_t` is an unsigned long (64 bits), despite
`configUSE_16_BIT_TICKS=0`. The adapter retains the native tick width and uses
wrap-aware ordering; deterministic tests cover wrap and reversed ordering.
It does not assume that this port uses 32-bit ticks.

All callback work remains bounded; no new console, CSV, filesystem or socket
operation was added to guidance. Release waiting occurs in the task's scheduling
path. Statistics go through fixed-size nonblocking timing rings; the lower-priority
HMI prints `[HOST RELEASE]` once per second.

## Host telemetry and overload interpretation

The statistics record actual releases, gap/max gap, overdue rephases, late
releases, tick waits and equivalent unserviced nominal host periods. Missed
periods are accumulated from actual monotonic elapsed time minus serviced periods,
carrying fractional lateness; they are not simulated ISR counts or motor cycles.

Normal host jitter is reported without becoming an artificial duplicate-cycle
fault. Two consecutive measured windows of at least one second below half the
requested service rate are classified as `sustained_low_service`. This is a
diagnostic label, not safety authorization or a new physical timing tolerance.
Existing input freshness, motor feedback, communication, readiness, command-gate
and fault-latching protections continue independently. No fault is automatically
cleared. A failure of the host release clock itself faults through the existing
E003 path in the host build.

The CSV adds `host_release_gap_us`, `host_missed_periods` and
`host_sustained_low_service`. The 150 ms F/T watchdog, input protocol and sensor
logic were not changed. Manual Windows MATLAB startup and telemetry to port 5005
were not changed.

## Actual verification results

Environment: real WSL2, kernel `6.6.87.2-microsoft-standard-WSL2`.

| Check | Result |
| --- | --- |
| Pre-fix real POSIX kernel/gate reproducer | Failed as expected: duplicate 18000 us |
| Retained legacy catch-up negative regression | PASS: still rejects the duplicate |
| Corrected real-kernel release test | 1000/1000 accepted, zero duplicate timestamps; three deliberate delays |
| Deterministic policy tests | PASS: same/reversed ticks, early wake, delayed wake, overdue work, API preemption scenario, tick wrap, no catch-up, missed-period accounting and sustained low-service/recovery |
| Stationary production unified runtime | PASS: 180 seconds, three LINE selections, 80,802 captured valid zero-wrench cycles, no duplicate/reordered control timestamps |
| Controlled real WSL descheduling | PASS: controller SIGSTOP/SIGCONT for 20 ms after each LINE; independent 50 Hz sender continues |
| Real input loss after extended TEACHING | PASS: observer/input fault, no dispatch from failing callback, FAULT remains latched after a fresh packet and LINE |
| Active force/release and motor feedback | PASS: existing `robot_production_virtual_ft` |
| Unified production/CM4 trajectory sequence | PASS: existing `robot_production_silkit_sequence` |
| Focused core CTests | 16/16 PASS, including the 43-case rejection audit, unchanged command gate, admittance, sensor, P05 in-process chain and release tests |
| Integration/GUI/UDP/MATLAB/launcher/timing-analyzer CTests | 7/7 PASS |
| Final runtime restart-denial recheck | PASS: retry receipt and three subsequent FAULT statuses observed; buffered pre-retry statuses cannot satisfy the assertion |
| P04/P05 production source checks | PASS |
| Compiled mutation regressions | All 12 P04, 3 P05 and 2 live-chain P05 mutants rejected |
| ARM builds | CM7 and CM4 Debug and Release PASS; UART-link and firmware integration checks PASS in both configurations; host release symbols absent from all four images |

Measured host release intervals over 84,670 samples (including startup and final
fault handling): minimum 2000 us, median 2207 us, p99 2725 us, maximum 23081 us.
Mean observed release rate was approximately **448 Hz**, not a guaranteed 500 Hz.
The complete recorded run counted 9821 equivalent unserviced nominal periods;
the sample before intentional input loss counted 9799. No sustained-low-service
window or timing-logger ring drop was observed. These numbers report host
execution, not STM32 WCET, deadline compliance or physical safety.

The independent F/T sender's largest measured gap was 74.8 ms during concurrent
regression compilation. It stayed below 150 ms. Once intentionally stopped, input
age was 161.1 ms at the reported fault; the failing callback's first record was
`stage=observer reason=virtual_ft_input_unavailable dispatch_called=0`, after
81,465 successful guidance dispatches. The difference from captured CSV row count
includes cycles executed while the test reads and validates the trace.

## Artifacts, application and repeatable commands

Raw session evidence is in `/tmp/e061-scheduling-evidence/`, with a packaged
archive and machine-readable results in `artifacts/`. The incremental scheduling
patch applies **on top of the previous uncommitted E061 diagnostic implementation**.
A separate complete incremental patch against commit 15aa22e includes both the
diagnostics and scheduling repair. Use only the patch matching the existing tree.
Patch application and byte-for-byte results are checked against their respective
baselines without making another repository or changing the index.

The current working tree already contains the repair. On a tree that has only
the earlier diagnostics, apply the downloaded scheduling patch once:

```bash
cd /home/sara/freertos-pc-test
PATCH="$HOME/Downloads/e061-host-release-incremental.patch"
git apply --check "$PATCH" && git apply "$PATCH"
```

Build and run the targeted regressions in the existing checkout:

```bash
cmake -S . -B build/robot-simulation
cmake --build build/robot-simulation --parallel 4 --target \
  robot_simulation avatar_m_silkit_motor_bank test_host_supervisor_release \
  test_robot_guidance_audit
ctest --test-dir build/robot-simulation \
  -R '^(host_supervisor_(release|legacy_catchup)|robot_guidance_first_failure|robot_guidance_zero_runtime|robot_production_virtual_ft)$' \
  --output-on-failure
```

To repeat the extended run, first stop any other simulation instance:

```bash
E061_EVIDENCE_DIR="$(mktemp -d /tmp/e061-wsl-repeat.XXXXXXXX)" \
E061_STATIONARY_SECONDS=180 \
python3 Simulation/Tests/test_robot_guidance_diagnostics.py \
  /home/sara/silkit_test/SilKit-5.0.7-ubuntu-24.04-x86_64-gcc/SilKit/bin/sil-kit-registry \
  build/robot-simulation/avatar_m_silkit_motor_bank \
  build/robot-simulation/robot_simulation
```

The normal operator command remains:

```bash
./scripts/run_robot_simulation.sh
```

No WSLg graphical/manual-button session was executed for this repair. The WSL
integrations used real HMI UDP commands, real production task/CAN/CM4 composition
and simulated motors; GUI render/focus tests used the deterministic backend.
Leave the actual window stationary in TEACHING and apply/release forces as the
final manual check. These tests do not establish indefinite availability under
arbitrary host suspension, nor hard real-time 500 Hz behavior; genuine input,
feedback, authorization and communication faults must still stop motion.
