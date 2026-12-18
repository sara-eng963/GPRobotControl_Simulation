# GP Robot Studio — Product specification

## Purpose and scope

Validate the graduation project's motor and control modules through a modular engineering workstation. Current scope: single AVATAR M-series actuator bench testing, not coordinated six-axis robot operation.

| Layer | Technology |
| --- | --- |
| Desktop | Python 3.13, PySide6, pySerial, uv |
| MCU | ESP32-WROOM-32, ESP-IDF 6.1, FreeRTOS |
| Motor communication | Classical CAN at 1 Mbit/s, CANopen, AVATAR register dictionary |
| Tests | pytest and portable C tests; physical motor qualification separately |

STM32 portability is a design goal via the motor-service platform boundary; an STM32 adapter is not implemented. Plotting, trajectory authoring and external-memory workflows are future features, not current dependencies.

## Implemented features

| Area | Features |
| --- | --- |
| Connection | COM selection, correlated handshake, one serial worker, disconnect and explicit CAN recovery |
| Motor Testing | Detect node/NMT, raw and decoded controlword/statusword/mode, separate Apply and Save node ID |
| Initialization | Observe existing configuration; qualify disabled/cold/watchdog entry; apply selected common settings; verify readback |
| Mode Testing | Prepare, Start, Stop, progress, position, signed velocity, statusword, terminal reason |
| Mode 1 | Fixed absolute/relative position regression, configurable settling |
| Mode 3 | Fixed bidirectional velocity regression, configurable final settling |
| Mode 7 | Internal timing preflight, fixed smoothstep interpolation at 500 Hz, real-time PDO stream, normal configuration restoration |
| Lifecycle | Qualified watchdog recovery, retained-SYNC normalization, clean timing-fault cleanup, explicit reinitialization |
| Activity log | Timestamped event table, raw traffic, filtering, copy, raw export, resizable pane |

## Operating settings

Common settings are independent of the selected mode. Current choices are implementation-qualified bench candidates, not manufacturer-wide limits.

| Common setting | Choices | Default |
| --- | --- | --- |
| Rated supply profile (V) | 24, 36 | 36 |
| Motor heartbeat (ms) | 100, 1000 | 1000 |
| Consumer timeout (ms) | 1000, 2000 | 2000 |
| Current limit (raw) | 3503, 7003 | 3503 |
| Profile velocity (raw) | 0, 100 | 100 |
| Profile acceleration (raw) | 100, 1000 | 1000 |

Current magnitude/duration increases are rejected. Voltage is measured. Existing settings need not equal requested settings before initialization. Node identity is discovered, not a joint-specific constant. Mode 1 requires nonzero profile velocity; the current Mode 7 candidate requires current limit 3503 and profile velocity 100.

| Mode | Regression profile | Settling |
| --- | --- | --- |
| 1 | ±131072-count absolute moves, two rounds; two relative moves; 10 total | Per-move, inter-move and final disabled-state settling |
| 3 | Signed 30/50 raw velocity commands; 16 steps, including zero commands | Configurable post-disable settling |
| 7 | ±16384 counts; 2 ms period; 2 s legs; 0.5 s initial/final holds; one 9 s round, 4500 cycles | Fixed qualified regression checks |

Modes 1/3 expose timeout 1200–2400 ms, 3–8 consecutive samples, minimum spacing 20–100 ms (defaults 1200, 3, 20). Stationary tolerance remains ±1 raw. Mode 7 trajectory is not editable.

## User workflow

Prepare is available after verified initialization with matching common settings. Start requires successful Prepare with the selected mode and exact settling settings. Polling alone cannot authorize Start. Fault/off invalidates authorization. The UI explains disabled Prepare; changes in settling do not require initialization. Completion and Stop are reported only after firmware terminal checks; a Start acknowledgement is not proof of motion.

See [Validation](VALIDATION.md) for hardware evidence and [Communication protocol](COMMUNICATION_PROTOCOL.md) for wire details.

### Supply profiles

Select the nominal voltage from the actuator nameplate, not node number or measured voltage. The shared firmware policy and desktop response validation use 21.6–26.4 V for the 24 V isolated-initialization candidate and the existing 32.4–39.6 V for 36 V. These are engineering screening windows (±10%), not manufacturer-certified operating limits. The 24 V profile was initially isolated-initialization-only; on 18 December 2026 it was enabled for supervised J6 bench motion validation so the existing regression profiles can be prepared on the 24 V bench supply. Model-specific current, speed, travel and stopping limits for other 24 V actuators remain unqualified, and the shared firmware motion-transport gate and lifecycle/safety checks remain in force. Fault-disable classification accepts either observed band without inferring model identity. The 36 V default retains the existing regression behavior.
