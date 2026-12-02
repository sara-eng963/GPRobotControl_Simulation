# Regression migration and verification record

This is a summary of recorded local software verification, not a fresh
execution or physical commissioning certificate. For current operation use
the [unified simulation guide](UNIFIED_ROBOT_SIMULATION.md); for implementation
ownership use [source ownership](SOURCE_OWNERSHIP.md).

The [complete pre-C09.3 record](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/f925de2065142b35b6209786ef507dc53b89a82f/docs/REGRESSION_MIGRATION.md)
preserves the original 22-registration migration map, individual checkpoints,
commands, acceptance evidence and intermediate failures without modification.

## Current verification contract

- Root CMake/CTest owns the host behavioral regression suite.
- Full verification: `./scripts/run_robot_simulation.sh --verify`.
  The verifier checks required registrations, runs all configured tests
  and executes P05 acceptance. Do not retry until pass, suppress failures
  or remove assertions to obtain a clean result.
- Production Supervisor, CANopen master, Boot, PathExecution and trajectory
  adapter are authoritative target implementations. Shared portable code
  retains its deliberate forwarding paths and per-consumer compile policies.
- Production sequences exercise teaching, validation, preview, execution,
  pause/resume, abort/replay, fault containment and restart inhibition.
  Native regressions retain authorization and feedback assertions.
- The ten virtual F/T scenarios, observer fault injections, sustained
  dispatch, flash cancellation/program failure, IPC, timing, Renode and
  independent motor/CAN fixtures remain in the verification workflow.
- Seven formerly unregistered protocol/SDK fixtures were integrated in C08;
  the independent SIL Kit CAN tests manage temporary registries. The
  established motor-bank runtime source composition remains unchanged
  after the C08.2a rollback.

## Recorded verification milestones

| Stage | Revision | Reported evidence |
| --- | --- | --- |
| C03.8 | 956674d | Build PASS; 100/101 CTests; legacy sequence failed; P05 PASS |
| C04 | See full historical record | Legacy runtime retired; production coverage migrated; ARM Debug, ABI and portable protocol gates passed at recorded revisions |
| C05 | See full historical record | Shared source inventory; independent compiler/scheduler policies preserved |
| C06 | 9ef9fe129a27ad85f9b429284424e683deded84d | Fresh configure, full build, required registrations, all CTests, P05 acceptance and diff check PASS |
| C07.1 | a70d69c | Build and 3/3 contract tests PASS, 11.47 s |
| C07.2 | 2b2f993 | Build and 6/6 selected regressions PASS, 92.45 s |
| C08.1 | f143c33 | Build and 6/6 selected tests PASS, 0.22 s |
| C08.2 | e09668c | Build PASS; 6/7 selected tests passed; production sequence intermittent failure |
| C08.2a | 313bb8b | Restored runtime composition; 7 tests × 3 consecutive executions PASS, 122.88 s |
| C08.3 | 153695b | Four standalone CMake entrypoints retired; build and 8/8 selected tests PASS, 1.15 s; clean status |
| C09.1 | 67ea00b | Current documentation simplified; local synchronization and clean status |
| C09.2 | f925de2 | 26 historical documents retired; local synchronization, diff check and clean status; 37 tracked Markdown files |

The complete C06 verification evidence was reported in WSL at
`~/c06-verification-20261202-163504` using `build/robot-clean-final`.
C06 was verified on its exact recorded revision, not on subsequent commits.
C07–C09 results are targeted checks, not substitutes for final C11 acceptance.

## Known faults and limitations

### Legacy same-session recovery

At C03.8, the retired full-runtime test failed after external fault and
emergency-stop recovery attempts with 65547 (0x0001000B,
HOMING_ERROR_CYCLIC_FEEDBACK). The old model's feedback/command dependency
is a plausible mechanism, not a confirmed axis-specific diagnosis.
The production host provider requires a fresh process after a latched fault;
same-session authorized recovery is not demonstrated. The retired test
expectation must not be treated as a successful production recovery result.

### Intermittent production cyclic-feedback fault

The current path-execution fault code is 393234 (0x00060012,
PATH_EXEC_ERR_CYCLIC_FEEDBACK). The production 20 ms feedback watchdog was
not relaxed.

| Observation | Sample at failure | Maximum observed host release gap |
| --- | ---: | ---: |
| C04.1a (ff05769) | 300/598 | 35.779 ms |
| C08.2 initial | 197/598 | 40.716 ms |
| C08.2 repeat 3 | 403/598 | 23.150 ms |

C04.1a subsequently passed three isolated runs. C08.2 passed two of four
production sequences. The original C06 build passed three baseline runs;
the C06 motor bank paired with the current Supervisor also passed three,
with maximum reported gaps of 78.506, 30.217 and 10.175 ms.
C08.2a restored the original motor-bank build composition and all seven
selected tests passed three consecutive executions (21/21), including the
production sequence (39.49, 39.59 and 40.59 s).

These are small nonrandomized samples. A maximum release gap alone does
not identify the triggering axis, age, rejection condition or fault-time
scheduling event. The rollback was conservative, not proof of root cause
or permanent resolution. Preserve failed runs; no watchdog changes,
automatic retry-to-pass or restart-policy bypass.

### Remaining engineering work

Physical actuators, safety hardware, commissioned board/storage/F/T
providers, inter-core behavior and real timing remain unverified.
Host verification does not demonstrate deterministic 500 Hz operation.
Native Windows MATLAB operation, updated CI execution and the separate
production timing benchmark were not established by C06. An existing
enum-range compiler warning remains recorded. Hardware tests require
the actual board and independent safety controls; see the
[firmware README](../Firmware/README.md) and
[hardware arrival plan](../Firmware/HARDWARE_ARRIVAL_VERIFICATION_PLAN.md).

## C09.3 — documentation closure

Keep the historical detail in the pinned original record; retain this
current verification summary and the subsystem/hardware documents.
No source, test or build change. Local documentation verification pending.

Local C09.3 evidence at 5b17bae: fast-forward, whitespace check and clean
status; 109 lines reported by wc. C09 is complete.

## C10.1 — CI trigger repair

Remove historical push branch filters from seven workflows, retain focused
path triggers and manual dispatch where present, and include relevant
production paths in focused workflows. Full host and SIL Kit regression
workflows run on non-Markdown-only pushes across branches. Firmware CI
also observes shared IPC/HMI changes. Both SIL Kit workflows select v5.0.7
rather than latest; the focused SIL Kit gate builds and executes the four
new transport/node/SDK cases as well as its existing production cases.
No runtime, watchdog or test assertion changes. CI execution pending;
FreeRTOS version alignment and P05 branch admission are separate steps.

Local C10.1 inspection at fe90ea2: fast-forward succeeded, but committed
diff check reported a blank line at EOF in the SIL Kit regression workflow.
Inspection also found a truncated CTest filter (missing end anchor and quote).
Both are repaired in C10.2; the original commit is not accepted as clean.

## C10.2 — host dependency pin

Local dependency inspection: clean upstream FreeRTOS commit
8be86d4a24fd4091f8f4192018423ab590f408db (describe: V10.4.3-802-g8be86d4a2),
SIL Kit 5.0.7, CMake 3.28.3, GCC 13.3.0, ARM GCC 13.2.1, Renode 1.17.0.
Use that verified host kernel commit in the three CI host-kernel installs
and setup documentation, not the inconsistent V11.1.0/V11.2.0 tags.
No local dependency replacement, target kernel or runtime code change.
CI execution and final acceptance remain pending.

Local C10.2 evidence at 203942f: fast-forward, committed whitespace check,
working-tree diff check and clean status; all three CI host-kernel install
references match the local pin. Old release tags appear only in history.
The push workflow-run query returned no runs for that revision; execution
of updated CI is not established.

## C10.3 — P05 revision admission

Replace milestone-specific branch-name admission with the existing
mandatory P05 baseline ancestry check. Named branches and detached HEAD
are eligible only if descended from the original baseline; record the
actual branch (or detached marker) and exact HEAD in evidence. Preserve
the full gate, incomplete-evidence rejection, mutations and target
checks. Extend the existing negative acceptance test with real temporary
Git history cases for a renamed descendant, detached descendant and
unrelated history. No runtime or hardware policy change.
Local verification pending.

Local C10.3 evidence at 95bc68d: both acceptance tests passed, including
rejection of incomplete integrated evidence and unrelated Git history;
committed whitespace check, working-tree diff check and clean status.

## C11 — final software cleanup acceptance (PASS)

Date: 2026-12-02. Exact verified revision:
`95bc68da839b3afeece7fec276cab2ad57afcb60`, branch
`sara/can-replacement-cleanup`.

Operator-reported local WSL results, fresh build at
`build/robot-c11-final`, SIL Kit 5.0.7, Renode enabled, four build jobs.
The verifier returned VERIFICATION PASS with no failed or NOT RUN gates.

| Gate | Result | Wall seconds |
| --- | --- | ---: |
| Fresh configure | PASS | 32.213 |
| Complete build | PASS | 17.434 |
| Mandatory test registration | PASS (99 registered) | — |
| All registered CTests | PASS | 407.132 |
| Independent P05 acceptance | PASS | 264.033 |
| Git diff check | PASS | 0.028 |

Recorded gate durations total 720.840 s. The P05 results.json records the
same verified revision and all 19 gates PASS: configure/build, connected
host runner, full CTest, P04/P05 compiled and in-chain mutations,
production Supervisor source gate, negative acceptance, complete evidence,
CM7 and CM4 Debug/Release builds, UART ARM link and firmware integration
checks for both configurations, and diff check.

Local evidence retained at `~/GP-Evidence/C11-20261202-183107` (370 MB),
including summary.json, registered-tests.json, complete logs and P05
results. Evidence is local, not uploaded to this repository.

### Final workspace inventory

- 776 tracked entries, 37 Markdown files, clean Git status, no untracked files.
- Expected ignored paths only: .vscode/, Firmware/Tests/__pycache__/,
  scripts/__pycache__/ and build/.
- Raylib submodule at recorded commit
  c1ab645ca298a2801097931d1079b10ff7eb9df8 (5.5).
- Workspace approximately 1.4 GB, including 1003 MB of build outputs,
  250 MB Git history and 115 MB external dependencies.
- Retained builds: robot-clean-final (158 MB), robot-c11-final (177 MB),
  stm32 (277 MB), robot-simulation (393 MB). No deletion necessary to
  establish cleanliness; retain the earlier baseline and final evidence
  rather than discard them for cosmetic size reduction.

### Closure and limitations

C01–C11 software cleanup campaign complete. This closure changes only
this Markdown record; the tested source, build and test composition are
identical to the verified revision. Stop cosmetic refactoring and proceed
to controlled hardware integration.

GitHub push workflow-run queries returned no runs for the final tested
revision; remote CI execution is not verified. The intermittent host
cyclic-feedback fault is not proven eliminated. Native Windows MATLAB
rendering, the separate production host timing benchmark, same-session
authorized fault recovery, physical board/drive/storage/F/T commissioning,
inter-core hardware operation, physical safety and deterministic timing
remain unverified. A successful software gate grants no physical motion
authorization. Preserve independent safety controls and fail-closed
provider requirements during integration.

## Post-C11 — scripts organization (PASS)

At revision `e814c1b09a1c7c8f1639be832ea815dd9b3a1b77`, 24 script files were relocated into
simulation, verification, benchmarks and analysis directories; 25 existing
consumers were updated. The root run_robot_simulation.sh entry point and
scripts/tests remain in place. All 776 tracked entries and executable
modes were preserved. No production control implementation or test
assertion was changed.

Operator-reported targeted verification: 71/71 memory benchmark Python
unit tests and 11/11 selected CTests passed (including the six Renode
runner/cases, two analysis fixtures and three launcher/helper contracts).
The main launcher help, CMake reconfiguration and complete build passed.

On 2026-12-02 the operator reran comprehensive verification using the
existing build/robot-c11-final directory. The reported summary contains
99 registered CTests, all six outer acceptance gates PASS and no failed
or NOT RUN gates. Independent P05 acceptance also returned PASS. The
configure, build, full CTest, P05 and diff-check durations were 12.352,
0.868, 411.672, 262.977 and 0.030 seconds respectively (687.899 seconds
in total). Git status was clean.

Local evidence: `~/GP-Evidence/C11-scripts-20261202-190157`.
This is an incremental re-verification after path-only reorganization,
not another fresh-build claim. The earlier C11 clean-build evidence is
retained. Full memory and timing benchmark experiments were not repeated;
their unit/contract tests are not a substitute. Earlier remote CI,
host timing, MATLAB and physical hardware limitations still apply.

The scripts reorganization is closed. This final documentation-only
record does not alter the tested implementation or build/test paths.
