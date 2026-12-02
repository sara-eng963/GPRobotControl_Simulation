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
All 21 CTest registrations that invoke the legacy Supervisor executable
are accounted for below. Counts are registrations, not distinct scripts.

| Legacy registration(s) | Count | Current production coverage | Disposition |
| --- | ---: | --- | --- |
| supervisor_silkit_sequence | 1 | robot_production_silkit_sequence: teaching, Record, validation, preview, execution, pause/resume, HOME abort/replay, E-stop latch; no successful same-session recovery | Partial; retain old failure evidence, add explicit external-fault containment and restart contract |
| supervisor_silkit_flash_sequence | 1 | robot_production_silkit_sequence and robot_slow_checkpoint_sequence use durable NOR and real production storage services; partial/full releases and MATLAB UDP checked | Partial; preserve storage/validation progress checks; compare all sequence assertions and recovery policy |
| supervisor_silkit_guidance_dry_run_{none,stale_ft,bad_feedback} | 3 | Native production observer and gate checks, but not equivalent synthetic-force trace fixtures | Migrate observer and injected-input assertions without enabling physical dispatch |
| supervisor_silkit_guidance_sim_motor_{none,stale_ft,bad_feedback} | 3 | robot_production_virtual_ft and robot_guidance_first_failure partially exercise motion/faults | Migrate nominal motion and distinct stale-input/bad-feedback rejection coverage |
| supervisor_silkit_guidance_4f1_sustained | 1 | robot_guidance_zero_runtime checks sustained zero-force, clocks and dropout; nonzero sustained motion is distinct | Migrate trace duration, movement, fault-free and dispatch metrics |
| supervisor_silkit_virtual_ft_input | 1 | robot_production_virtual_ft uses the same Python fixture with robot_simulation | Already registered against production; retain production result |
| supervisor_silkit_virtual_ft_3b_{matrix,mixed,sustained,duplicate,out_of_order,nonfinite,truncated,disabled,range,dropout} | 9 | Single virtual-F/T sequence and receiver/clock tests provide partial coverage; no production registrations for this matrix | Run existing nine scenarios against production; retain force direction, decay, feedback freshness, step/tracking limits and fault rejection assertions |
| supervisor_silkit_flash_{cancel,program_fail} | 2 | robot_flash_{cancel,program_fail} use the same Python fixture against robot_simulation | Already registered against production; retain production results |
| Total | 21 | 3 directly reused; 2 partial sequence replacements; 16 remaining migration/comparison | No registrations removed yet |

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
2. C04.1b: register the existing nine virtual-F/T matrix cases against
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
or legacy test was modified or removed. Local execution is pending.
