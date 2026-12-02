# C03.8 — Legacy regression migration audit

Audited revision: `956674d`, cleanup branch. This is an inventory and
migration decision, not a new runtime result.

## Existing evidence and open defect

The full SIL Kit/Renode host build passed. The reported full CTest run
passed 100 of 101 tests; P05 acceptance independently passed every stage,
including its own CTest configuration, integrated storage/Supervisor
evidence, mutations and both cores in Debug and Release. The one failing
full-suite test is `supervisor_silkit_sequence`.

The original failure occurred during external-fault recovery; the isolated
rerun failed during emergency-stop recovery. Both reported 65547
(0x0001000B: Homing / HOMING_ERROR_CYCLIC_FEEDBACK).
The relevant legacy sources and fixtures are unchanged from checkpoint
`fb43408` except for C03.7's diagnostic compile guards. The source explains
a likely pre-existing defect: the legacy Supervisor stops cyclic commands
during faults, the virtual node emits TPDO4 in response to RPDO4, and
Homing rejects feedback aged >=100 ms. This mechanism is consistent with
the logs; the exact failing axis and age were not captured.

The production runtime does NOT promise the same post-fault recovery:
the restart gate latches inhibition; its current host provider explicitly
requires a fresh process after faults. Its existing sequence test asserts
inhibition after E-stop. In-session authorized recovery on the physical
robot remains unverified and is a separate functional requirement, not a
test-cleanup task. Do not turn the old expectation into a passing production
recovery claim, and do not loosen the freshness or authorization checks.

## Full-runtime CTest map

Source registration: [legacy CMake](../supervisor_silkit_sim.cmake) and
[production CMake](../Simulation/Robot/robot_simulation.cmake).
All 22 CTest registrations that invoke the legacy Supervisor executable
are accounted for below. Counts are registrations, not distinct scripts.

| Legacy registration(s) | Count | Current production coverage | Disposition |
| --- | ---: | --- | --- |
| supervisor_silkit_sequence | 1 | robot_production_silkit_sequence: teaching, Record, validation, preview, execution, pause/resume, HOME abort/replay, E-stop latch; no successful same-session recovery | Partial; retain old failure evidence, add explicit external-fault containment and restart contract |
| supervisor_silkit_flash_sequence | 1 | robot_production_silkit_sequence and robot_slow_checkpoint_sequence use durable NOR and real production storage services; partial/full releases and MATLAB UDP checked | Partial; preserve storage/validation progress checks; compare all sequence assertions and recovery policy |
| supervisor_silkit_guidance_dry_run_{none,stale_ft,bad_feedback} | 3 | Native production observer and gate checks, but not equivalent synthetic-force trace fixtures | Migrate observer and injected-input assertions without enabling physical dispatch |
| supervisor_silkit_guidance_sim_motor_{none,stale_ft,bad_feedback} | 3 | robot_production_virtual_ft and robot_guidance_first_failure partially exercise motion/faults | Migrate nominal motion and distinct stale-input/bad-feedback rejection coverage |
| supervisor_silkit_guidance_4f1_sustained | 1 | robot_guidance_zero_runtime checks sustained zero-force, clocks and dropout; nonzero sustained motion is distinct | Migrate trace duration, movement, fault-free and dispatch metrics |
| supervisor_silkit_virtual_ft_input | 1 | robot_production_virtual_ft uses the same Python fixture with robot_simulation | Already registered against production; retain production result |
| supervisor_silkit_virtual_ft_3b_{matrix,mixed,sustained,duplicate,out_of_order,nonfinite,truncated,disabled,range,dropout} | 10 | Single virtual-F/T sequence and receiver/clock tests provide partial coverage; no production registrations for this matrix | Run existing ten scenarios against production; retain force direction, decay, feedback freshness, step/tracking limits and fault rejection assertions |
| supervisor_silkit_flash_{cancel,program_fail} | 2 | robot_flash_{cancel,program_fail} use the same Python fixture against robot_simulation | Already registered against production; retain production results |
| Total | 22 | 3 directly reused; 2 partial sequence replacements; 17 remaining migration/comparison | No registrations removed yet |

The independent guidance analyzer fixture, virtual F/T protocol/sensor/client/
controls, P06 GUI timing, SIL Kit backend/motor tests and Renode QSPI tests
do not require the legacy Supervisor executable. Preserve them.

## Important migration constraint

The existing synthetic guidance fixtures enable HAND_GUIDING_DRY_RUN and
HAND_GUIDING_INJECT; motion fixtures also enable HAND_GUIDING_SIM_MOTION,
but do not select HAND_GUIDING_VIRTUAL_FT. In robot_guidance_tick.inc the
observer/candidate/gate path runs under virtual_ft_mode; the other branch
handles Cartesian target/hold commands. Merely changing the executable
argument cannot establish equivalent synthetic observer coverage.
Prefer existing virtual-F/T fixtures and native observer/gate tests.
Keep a distinct bad-feedback negative case; invalid F/T input is not
equivalent to invalid drive feedback. Do not add a second guidance controller
or a bypass of production gates to make a historical fixture pass.

## Additional consumers of divergent root sources

Retiring the legacy executable alone will not remove all duplicate logic.
The root CMake canopen_stack glob and canopen_master_test/bounded_rx_test,
joint_drive_boot_test, supervisor_task_compile_check and
supervisor_interface_test still use root variants. The Intercore path-port
test uses the root PathExecution interface. The alignment runner compiles
and executes both actual Supervisor variants and target mutations.
These consumers require a deliberate migration, not wholesale deletion.
Common motor bank, operator panel and virtual F/T GUI targets currently
share the legacy CMake file and must remain available.

## Implementation order

1. C04.1a: add an explicit production external-fault/restart-inhibition
   regression and strengthen existing E-stop observation to verify accepted
   operator events and continued inhibition. Keep the original failure
   documented; do not claim successful in-session recovery.
2. C04.1b: register the existing ten virtual-F/T matrix cases against
   robot_simulation; run them individually and investigate failures without
   weakening assertions. Compare storage-sequence-specific assertions.
3. C04.1c: map synthetic guidance observer, bad-feedback, nominal motion
   and sustained tests to production-source native or virtual-F/T fixtures;
   only add small missing tests. Verify equivalent behaviors before removal.
4. C04.2: migrate root master/Boot/PathExecution/Supervisor consumers and
   path-port interface; retire legacy runtime and obsolete test registrations
   only after their distinct coverage is preserved or a superseded behavior
   is explicitly justified and documented.
5. C05/C06: simplify build composition and execute the full strict verifier
   with all required production and independent test registrations.

No C code, fixtures, build targets or checks changed in C03.8. The strict
full suite remains failing pending migration. Hardware restart, timing,
MPU behavior and motion commissioning remain unverified.

## C04.1a — production restart-inhibition regression

The existing production sequence fixture now continuously checks received
status during E-stop assertion, release, RESET, HOME and replay attempts.
A separate registration, robot_production_external_fault, runs the same
nominal sequence in a fresh process, injects and clears an external fault,
and checks the same restart inhibition. Each stage requires live advancing
status and command receipt; the UDP receipt sequence is not an acceptance
acknowledgement. The existing trace additionally checks stopped state,
nonzero fault code, wire feed off and no reset acknowledgement. Native
production regressions still directly test revoked CAN permission; these
host observations alone are not proof of every CAN frame or physical stop.
The strict verifier now requires the new test registration. No controller
or legacy test was modified or removed.

Local evidence at `ff05769`: full incremental build passed; verification
contracts, external fault and slow-checkpoint sequence passed. The first
nominal sequence run failed during preview at sample 300/598 with code
393234 (0x00060012, PATH_EXEC_ERR_CYCLIC_FEEDBACK). Maximum host release
gap was 35.779 ms, above the 20-ms watchdog; exact failing axis/age was
not captured, so host scheduling is plausible, not proven. Three isolated
nominal sequence reruns passed (39.06, 38.74, 38.93 s). Every targeted test
now has passing evidence, but the intermittent failure remains recorded.
No watchdog change, automatic retry in the strict gate or reliability
claim is justified by these reruns.

## C04.1b — production virtual F/T matrix registration

Corrected an arithmetic error in the initial inventory: Stage 3B contains
ten cases (three nominal scenarios and seven fault scenarios), making 22
legacy runtime registrations, not 21. All ten are now additionally
registered against robot_simulation and required by the full verifier.
The Python fixture, scenario inputs, assertion thresholds and 190-second
CTest timeout are unchanged. All registrations run serially to avoid
shared CAN/UDP port contention. Legacy registrations remain until migration
passes. Production execution of the ten cases is pending.

Storage comparison: the legacy flash sequence's additional requirements
are live validation telemetry (at least two validation packets, no
observed inter-packet gap over 500 ms) and a durable commit/reload marker.
The existing production robot_flash_cancel and robot_flash_program_fail
fixtures apply the same validation telemetry check during successful
revalidation and require exactly one successful recovered commit.
They also test cancellation while erase is in flight (RESET within 500 ms),
page-program failure, and successful re-teaching. The production sequence
checks durable NOR reload, CRC-verified playback, full and partial stream
release and MATLAB UDP. The legacy expectation of same-session recovery
is deliberately not claimed by these tests. Preserve all of these tests
and the unresolved recovery limitation when retiring the legacy runtime.

## C04.1c — remaining hand-guiding coverage

Local C04.1b evidence at 345e596: incremental build PASS; all ten production
Stage 3B scenarios and verification contracts PASS (11/11, 138.46 s).

The seven older synthetic guidance registrations are mapped as follows:

| Legacy behavior | Production replacement |
| --- | --- |
| Dry-run nominal candidate evolution without drive writes | test_supervisor_dry_run_adapter and test_hand_guiding_pipeline: real observer/pipeline with explicit mathematical fixture and zero drive writes |
| Dry-run stale F/T and bad feedback: zero invalid output | robot_production_observer_stale_ft and robot_production_observer_bad_feedback: existing observer injection after 20 cycles while real virtual F/T UDP remains healthy; valid preceding reference evolution, cleared invalid output and actual no-dispatch diagnostic |
| Simulated motor nominal motion | Passing robot_production_virtual_ft and ten Stage 3B scenarios (including signed force response and actual feedback movement) |
| Simulated motor stale F/T and bad feedback | The two new observer scenarios plus exact callback/gate/CAN negative test robot_guidance_first_failure; no rejected-cycle dispatch, fault latch and retry denial |
| Sustained nonzero motion and dispatch metric | Existing stronger Stage 3B sustained assertions (15 s, 2500 accepted cycles, real movement, no fault during nominal interval, ordered time and bounded references); production-only sustained_dispatch extension then deliberately drops UDP to obtain actual successful CAN dispatch count >100 from first-failure diagnostic |

The old synthetic observer uses perturbed geometry and a constant synthetic
load; production virtual F/T uses the unmodified simulation model and the
same existing observer fault injection. No second controller, timing
fabrication, production source changes or altered thresholds. The original
Stage 3B cases are unchanged; the production sustained registration now
adds a final evidence check. All seven legacy registrations are retained
until the targeted verification passes. The strict verifier now requires
the relevant native, observer and sustained regressions. Runtime validation
of the additions remains pending.

## C04.2a — retire the redundant full-runtime executable

Local C04.1c evidence at ca0af1a: build PASS; all ten targeted tests
PASS in 62.31 s, including both observer fault injections, sustained
dispatch evidence, exact callback/gate audit, zero-runtime and native
observer/pipeline tests. Together with C04.1a/b, production regressions
now cover the retained behaviors of all 22 legacy full-runtime
registrations. Successful same-session recovery is explicitly superseded
by the current production restart-inhibition contract; it remains an
unverified functional capability, not a passing recovery result.

Remove the legacy executable, its 22 integration registrations and its
entry source. Preserve shared motor, panel, GUI, analyzer, F/T and
protocol fixtures; all original legacy test scripts remain in the tree
until the remaining consumer audit. The old failing result is retained
in this document and the pre-retirement commit ca0af1a. Root master,
Boot, PathExecution and Supervisor still have independent test consumers;
none are removed here. Both launch entrypoints now select production
and keep MATLAB manual. Timing runner uses production-only measurements
in a distinct output directory; old RAM/flash comparisons remain
historical. No firmware or numerical/safety behavior changed. Full build,
launcher contracts and production regression verification are pending.

## C04.2b.1 — CANopen standalone test migration

Local C04.2a evidence at 05383c2: both launcher shell syntax checks and
incremental build passed; launcher contracts, verifier contracts,
production sequence and production virtual F/T passed (4/4, 66.39 s).
Timing benchmark runtime was not exercised by these checks.

The general canopen_stack library now compiles the authoritative target
CANopen master with the existing portable NMT, SDO and heartbeat helpers.
Both standalone master and bounded-RX tests include its real header.
The master fixture retains its original protocol, adapter and owner
assertions, and explicitly tests initial denial, denial before owner
binding, explicit authorization, foreign-owner denial and revocation.
The test uses only its existing fake CAN transport. No production source
or safety threshold changes. The two old desktop Supervisor build
consumers explicitly link legacy_canopen_stack until their migration;
the alignment runner still needs the root source. Do not delete it yet.
Targeted compilation and runtime tests remain pending.

## C04.2b.2 — Boot standalone test migration

Local evidence at 1e9403a: build PASS, CANopen master, bounded RX and
legacy Supervisor interface CTests PASS (3/3); production C2B master
regression PASS and all nine executable safety mutations rejected.

The joint_drive_boot_test now compiles the authoritative target Boot
source and includes its header. Its existing mocked commissioning port
starts each axis switch-on disabled and transitions only in response to
the ordered CiA-402 controlwords (shutdown, switch on, enable operation).
The nominal test traverses the actual pre-enable status checks and waits
3500 simulated milliseconds without authorization, then explicitly grants
fixture authorization and completes the existing 20-cycle exchange check.
Existing initialization, reset, identity and fault cases remain; production
pre-enable rejection reports DRIVE_STATE, while the added post-approval
fault case preserves DRIVE_FAULT coverage. An already-enabled axis is
also rejected before authorization. All mocked state/timestamps are
unit-test inputs, not real drive measurements. No production source changes.
The root Boot implementation remains only for remaining desktop Supervisor
consumers. Local compilation and execution are pending.

## C04.2b.3 — PathExecution and stream adapter regression migration

Local evidence at c2f7a29: incremental build PASS; joint_drive_boot_test
and supervisor_interface_test PASS (2/2).

The prefetch execution regression now compiles the authoritative target
PathExecution implementation and includes its header. The comparison
found only the host timing instrumentation macro and the legacy
configurable feedback-age override differ in the C implementation.
The production configuration has no override. Replace the obsolete
100-ms host-window test with an exact fixed-watchdog boundary check:
20 ms accepted, 21 ms rejected, wire off, one controlled-stop request,
no additional target. All other existing prefill, pacing, skip, final
feedback, pause/resume, replay, starvation, permission and fault checks
remain. The trajectory path adapter library and fixture now compile and
include the target adapter. Its bodies are byte-identical to the root
adapter, but the production PathExecution type is the authoritative one.
No firmware source, threshold or protocol change. The root execution
source remains for the two desktop Supervisor build consumers and
alignment runner; the old root adapter is retained until the final
consumer audit. Mock inputs are unit-test evidence only. Local build
and execution are pending.

## C04.2b.4a — production Supervisor scheduler fixture

Local evidence at e90452f: incremental build PASS; PathExecution prefetch,
trajectory path-port and Supervisor interface tests PASS (3/3).

The real POSIX scheduler interface fixture and compile-check target now
compile the production Supervisor and target state declarations. The same
static-allocation host kernel used by robot_simulation is available even
with SIL Kit disabled; the fixture links the actual FreeRTOS message-buffer
IPC instead of the old ring ABI. Existing queue, GPIO, state, HMI rejection
and duplicate-command assertions remain. The fixture additionally checks
that an unauthenticated HMI request is ignored, then performs an actual
HELLO/challenge/progress exchange using a test-only session issuer and
checks receipt and state-machine rejection of a session-bound START.
No authorization is granted and no motion is exercised. The temporary
legacy_canopen_stack build target is removed; all CMake full-controller
consumers now select production. The old root source files and desktop
alignment variant remain until the scheduler fixture passes and the final
source-consumer audit is complete. No production C implementation changed.
Runtime validation pending.

## C04.2b.4b — retire duplicate controller implementations

Local evidence at aea2a80: incremental build PASS; the production
Supervisor scheduler interface, CANopen master, Boot, PathExecution
prefetch and production SIL Kit sequence PASS (5/5, 39.74 s).

Remove the four legacy root controller C implementations and the duplicate
root trajectory path adapter C implementation. Retain five small root
include forwarding headers so existing includes continue to select the
production API. The desktop alignment variant is retired; its shared
assertions continue to run against production, with all production-only
assertions unconditional and all 19 executable mutations unchanged.
The alignment runner additionally checks that no duplicate implementation
has reappeared. The portable protocol runner checks the production path
adapter ownership and executes the same four protocol fixtures. The
path-port test uses the compatibility header, also allowing the existing
temporary-source fixture preparation to resolve its production header.
No production C source or thresholds changed. Historical desktop source
and comparisons remain recoverable at aea2a80.

Update the timer source-policy gate and four CI workflows to select the
production sources or executable. The historical six-run timing comparison
is superseded by three production-only host runs with raw traces and reports;
no equivalent baseline or path-command instrumentation is claimed. CI
workflow execution and timing benchmark runtime remain unverified. Full
build, alignment, ABI, portable-protocol and ARM verification remain pending.

## C04.3a — remove unreachable simulator configuration branches

Local C04.2b.4b evidence at 1e4e50e: incremental build PASS; all eight
selected CTests PASS (31.62 s), including alignment and portable protocol.
A02.1 ABI checks PASS (432-byte master, 8-byte alignment and identical
member offsets); TIM2/TIM3 static gate PASS. Both ARM Debug builds PASS,
with unchanged translation-unit counts and section sizes: CM7 103 units,
230768/112/114632 bytes text/data/bss; CM4 48 units, 34800/100/38656 bytes.
The host P05 build emitted a pedantic enum-range warning in
reset_diagnostics.h; build succeeded. It is not changed in this batch.

The sole full-runtime composition initializes host_flash_mode to true
before any use; no other assignment exists. Eliminate the flag and
unreachable alternate branches. NOR initialization, prefill, the M4
storage worker and asynchronous validation remain mandatory; their
original failure checks and callbacks are preserved. Remove three
production-only diagnostic preprocessor guards in operator_transport.inc,
which is now included only by the production host runtime. Every guarded
statement remains active; target Supervisor timing/authorization guards
remain untouched. No numerical algorithm, IPC contract, safety policy or
physical firmware implementation changed. Targeted runtime verification
is pending. Do not infer that independent RAM-storage and synthetic
observer test fixtures are dead code simply because the full legacy
runtime was removed.

## C04.3b — retire obsolete synthetic host guidance mode

Local evidence at f006e85: incremental build PASS; production sequence,
external fault, virtual F/T, slow checkpoint, flash cancel and page
program failure tests PASS (6/6, 156.16 s).

The only active observer callback is inside virtual_ft_mode. Remove the
old constant 0.5 N sample fallback, perturbed geometry and unused
receiver setter. Initialization requires an actual virtual F/T receiver;
missing input returns failure rather than generating a force sample.
Both supported modes remain: all three existing guidance flags disabled
(Cartesian mailbox), or all enabled (virtual F/T). The six partial flag
combinations now fail explicitly before network or storage initialization
instead of silently configuring an unused observer. The launcher flags
are retained for compatibility. New startup regression checks all six
invalid configurations; existing live tests cover the supported modes.
The stale-F/T and bad-feedback injections, numerical fixtures, observer
limits, diagnostic traces, CAN gates and physical firmware are unchanged.
Runtime verification pending.

## C05 — simplify the host build composition

Local C04.3b evidence at 696560d: incremental build and all nineteen
selected tests PASS (236.19 s), including six invalid mode combinations,
both supported modes, full virtual F/T matrix, injected observer faults,
and the launcher and verification contracts.

Share the explicit production state, CANopen and drive-adapter source
inventory between host CMake consumers. The CAN protocol leaves use their
existing target forwarding units. Each consumer retains its own compiler
policy, scheduling configuration, mocks, diagnostics and link settings.
The former Supervisor compile-check object target is a compatibility
build target depending on the complete stricter scheduler interface test,
which avoids compiling its subset again. Remove the historical forced
master header injection in robot_simulation: the root header now forwards
to the authoritative production declaration. No source implementations,
CTest cases or test assertions were removed. Require the consolidated
controller, stream, storage and P05 test registrations in strict verification
as well as the previously required production scenarios. Standalone
HandGuiding build remains independent. No CubeIDE or ARM build graph changes.

C03 compatibility translation units remain deliberate: eliminating their
paths would require changes to both CubeIDE graphs and independent native
mutation runners, without removing another editable implementation. Do not
merge the static POSIX production kernel with independent test kernels
whose allocation policies differ. Full clean build and strict regression
verification pending; CI and physical commissioning remain unverified.

## C06 — final software verification (PASS)

Date: 2026-12-02. Verified revision: `9ef9fe129a27ad85f9b429284424e683deded84d`.
Evidence reported by the local WSL verification run, using a fresh build
at `build/robot-clean-final` and evidence directory
`~/c06-verification-20261202-163504`.

| Gate | Result |
| --- | --- |
| configure | PASS |
| build_all | PASS |
| required test registration | PASS (required by verifier before all_ctest) |
| all_ctest | PASS |
| p05_acceptance | PASS |
| git_diff_check | PASS |
| Overall verifier result | VERIFICATION PASS |

C01 through C06 are complete for the planned software cleanup. Exact
CTest counts, elapsed times and detailed P05 artifacts are available in
the local evidence directory; they are not inferred from the console
summary. This documentation-only closure does not modify the verified
source or build configuration. The original branch remains independent.

Remaining engineering limitations: physical actuator and safety-system
commissioning, actual hardware timing, native Windows MATLAB operation,
updated CI execution and the separate production timing benchmark were
not established by this gate. The previously observed intermittent host
feedback-watchdog fault is retained as historical evidence; one clean
pass does not demonstrate hard real-time determinism. The superseded
same-session fault recovery behavior is not claimed as verified. The
existing enum-range warning was recorded earlier, not corrected here.

## C07 — retire obsolete delivery and staging tools

Local evidence at a70d69c: complete incremental build PASS and all three
remaining launcher/Windows MATLAB/verification contract tests PASS (11.47 s).
The obsolete installer and its sole dedicated test registration were removed.
The local tracked-file reference scan reported only documentation and usage
strings for the 29 historical files and five retired full-runtime fixtures.
Remove those 34 files; preserve their contents at a70d69c in Git history.
The retained flash worker fixture had a misleading usage string; correct it
without changing its assertions. Current hardware verification instructions
now use the unified gate. Historical reports retain their original context.
No active functional test registration, production implementation, or ARM
build graph is changed by C07.2. Regression verification pending.

Local C07.2 evidence at 2b2f993: incremental build PASS; all six targeted
regressions PASS (92.45 s): portable protocol, verification contracts,
production sequence, sustained virtual F/T, flash cancel/program failure.

## C08.1 — register existing native protocol fixtures

The CANopen management, AVATAR drive and virtual-node fixtures contain
behavioral assertions for wire encoding, response parsing, device behavior
and simulated heartbeat watchdogs. Register all three unchanged in root
CTest using the existing protocol and drive libraries. Require their
registrations in the strict verifier. Retain the standalone entrypoints
until a consumer scan and targeted execution establish safe retirement.
No test assertions or production implementations changed. Verification pending.

Local C08.1 evidence at f143c33: root build PASS and all six targeted tests
PASS (0.22 s), including the three newly registered native fixtures.

## C08.2 — register independent SIL Kit fixtures

Preserve the single-node, six-node and CAN backend transport assertions;
add the already built SDK smoke executable to CTest as well. Reuse one
virtual-node model and one SIL Kit node library in the root build. A bounded
runner starts a private loopback registry, passes SILKIT_REGISTRY_URI to
the fixture and always terminates the child registry. The original manual
URI default remains available. All four new registrations are required by
the full verifier. Standalone builds remain pending consumer checks.
No physical firmware or control policy changes. Runtime validation pending.

Local C08.2 evidence at e09668c: build PASS and six of seven selected
regressions PASS, including all four newly registered SIL Kit tests.
Production sequence failed with 0x60012 (cyclic feedback) at sample 197/598;
maximum observed host release gap 40.716 ms. Three isolated repetitions
produced two passes and one failure at sample 403/598 (23.150 ms maximum
gap). The previously built C06 executables passed all three baseline runs.
The C06 motor bank with the current Supervisor also passed three runs,
with reported maximum gaps 78.506, 30.217 and 10.175 ms. These are small,
nonrandomized samples; the fault predates C08 and the maximum gap does not
identify the triggering axis, timestamp or rejection condition.

## C08.2a — conservative runtime composition rollback

Restore the exact pre-C08.2 motor-bank target source list, include paths,
compile features and link dependencies. Retain all new CTest registrations,
fixture libraries and registry runner. This intentionally trades duplicate
compilation across separate executables for stability of the established
runtime build. No production C sources, fixture assertions, feedback timeout
or fault/restart policies changed. This is not a proven root-cause fix;
rebuild and repeated regression verification remain pending.

Local C08.2a evidence at 313bb8b: incremental build PASS; seven selected
tests each passed three consecutive executions (21/21, 122.88 s), including
three complete production sequences. This accepts the restored composition
for continued development, not a proven elimination of intermittent host
feedback faults or physical real-time validation.

## C08.3 — retire standalone protocol test builds

Local tracked reference scan across Markdown, shell, Python, YAML and CMake
files found only the four standalone definitions, root test definitions and
strict verification registrations for the five migrated fixtures. Remove the
four redundant standalone CMake entrypoints. All fixture sources, assertions,
root targets, strict registrations and runtime composition remain unchanged.
Use root CMake/CTest for native protocol and SIL Kit regression tests.
Targeted verification after removal is pending.

Local C08.3 evidence at 153695b: build PASS; all eight selected tests PASS
(1.15 s), git diff --check PASS and clean git status. C08 is complete.

## C09.1 — current documentation

Reduce the source-ownership and simulation guides to current responsibilities,
entrypoints and limitations. Preserve their full prior contents at 153695b.
Correct the unified guide's stale claim that the retired legacy runtime remains
available. No source code, build configuration or test behavior changed.

## C09.2 — historical firmware documentation retirement

C09.1 synchronized with clean status and no whitespace errors reported.
The first reference scan failed because Bash history expansion rewrote
an exclusion pathspec; the corrected scan using :(exclude) succeeded.
It found references to the 26 historical Markdown files only in documentation.
Retire the Stage 1–3 reports, original FDCAN/timer configuration notes and
two old migration/FIFO README files. All 26 remain byte-identical in the
pinned pre-removal revision 67ea00b. Update the retained firmware index,
firmware README, Intercore README and hardware arrival plan references.
The hardware plan retains its detailed checklist and labels its October
baseline historical. Keep P02–P05 reports, migration/alignment evidence,
current subsystem guides and hardware verification plan. No code or tests
changed. Local documentation verification pending.
