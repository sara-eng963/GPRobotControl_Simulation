# Motor regression checkpoint

Branch `hardware/motor-regression`. Implementation and offline verification only. Historical hardware evidence remains in place. No serial port was opened during implementation.

Current qualification covers one ESP32-connected actuator. STM32 FDCAN, six-axis integration and robot-level coordination are out of scope. The current J2 continuation is `--phase 2C-remaining`. The older grouped `--remaining-j2` sequence is available for a fixture that still needs the cold map audit and 2B.

## After J2_Qualification_Next.zip

- Reuse the accepted D08-a and 2B through D04N captures. Run `--phase 2C-remaining` for 2C only. Type `cold` at the physical checkpoint after actual motor repower. The latest state `04` with mode 7 and alarm `0020` is the expected D04N exit and cannot authorize 2C by heartbeat restoration.
- Three separate reviewed Batch 4 motion entry points implement calibrated absolute and controller-relative targets, bounded reversal and live/continuous velocity, and 500 Hz single-axis streaming. They require calibrated fixture data, exact transport review evidence, live entry checks and individual attended arming. The operator supplies independent motion, normal stop, physical fault and restart observations for consolidation. Begin with the runbook's calibration procedure.
- The timed TWAI path now rejects ACK/error evidence even with nominal callback completion and latches before a follow-on command. SDK assertion root cause and the intermittent ACK source remain unresolved. No firmware was flashed during this work. Hardware motion remains pending approved calibration, transport disposition and attended testing.

## J2 follow-up

- Consolidation starts with `J2_node2_20261214T210558Z` and retains source verdicts. The matched cold defaults are 1,000 ms and RPDO4 type 255. A separate event-timer read accounts for the idle TPDO4 diagnostic. D06 reference still requires independent calibration.
- The latest 2B and 2C cold-labelled captures are retained PRE-OP mode1, 100 ms and type 1. 2B stays cold-gated. The existing inhibited D05 p/r sequence now accepts the exact warm 2C entry when selected explicitly, with no changes to its live firmware guards.
- Added dedicated cold position-interface audit, isolated ACK/self-reception, and inhibited intentional-reset paths. The bounded W image now enforces its cold prerequisites before recovery. The most recent bounded trace contains zero and disable evidence. Physical normal-stop requires the separate hashed observation record.
- The audit preserves WL-PANIC-01 and the heartbeat ACK fault as separate open issues. Expanded motion, calibrated travel and physical moving fault-stop remain locked. The runbook has the exact attended commands and offline ZIP export.
- Follow-up verification includes 58 runner tests, static Python and diff checks, read-only replay and builds for DREG2R, DREG2C, DREG3X, DREG3Y, DREG3A, DREG3R and DREG4W. New hardware paths are pending attended execution.

## Baseline at 9812663

- Canonical CANopen/PDO sources feed the ESP32 harness. DPROD uses the production master's bounded receive-only path. The six-axis Joint Drive ports are exercised by host fixtures.
- The CLI selects actual joint/node and startup, validates per-unit identity and J2 supply, runs the available chains, records UART and build artifacts, and validates evidence and source digests before resume.
- Batch 1 has a production read-only probe. Batch 2 uses the original inhibited J2 chains. Batch 3 defaults to per-unit timing and stress. Batch 4 has guarded transport preflight and one attended bounded J2 velocity candidate.
- Verified offline with 57 runner tests, all four standalone host fixtures through the common CLI, five native CAN fixtures, production state-machine alignment and P04 on Ubuntu/WSL, Python compilation, CRLF-aware diff checks, and all ten ESP-IDF 6.1 campaign builds.
- This baseline included broader system validation. Use the current scope and runbook for J2 completion.
