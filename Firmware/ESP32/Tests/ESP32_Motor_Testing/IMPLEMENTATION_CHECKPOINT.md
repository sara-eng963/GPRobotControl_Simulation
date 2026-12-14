# Motor regression checkpoint

Branch `hardware/motor-regression`. Implementation and offline verification only. Historical hardware evidence remains in place. No serial port was opened during implementation.

- Canonical CANopen/PDO sources feed the ESP32 harness. DPROD uses the production master's bounded receive-only path. The six-axis Joint Drive ports are exercised by host fixtures.
- The CLI selects actual joint/node and startup, validates per-unit identity and J2 supply, runs the available chains, records UART and build artifacts, and validates evidence and source digests before resume.
- Batch 1 has a production read-only probe. Batch 2 uses the original inhibited J2 chains. Batch 3 defaults to per-unit timing and stress. Batch 4 has guarded transport preflight and one attended bounded J2 velocity candidate.
- Verified offline with 57 runner tests, all four standalone host fixtures through the common CLI, five native CAN fixtures, production state-machine alignment and P04 on Ubuntu/WSL, Python compilation, CRLF-aware diff checks, and all ten ESP-IDF 6.1 campaign builds.
- Follow the current runbook for physical validation. Remaining engineering includes per-unit configuration, calibrated position/streaming, expanded velocity workflows, isolated physical fault-stop/restart and STM32/six-axis hardware qualification.
