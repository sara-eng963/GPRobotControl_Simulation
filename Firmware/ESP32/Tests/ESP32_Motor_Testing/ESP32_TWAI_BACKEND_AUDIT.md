# ESP32 TWAI backend investigation

Started: 2026-12-14. Branch: hardware/motor-regression.

## Scope and objectives

Qualify the ESP32 diagnostic transport for all six actuator variants and extract design requirements for the eventual STM32 CAN transport. Separate physical CAN transmission, CANopen application acceptance, driver lifecycle, timing and safe recovery. This file is the transport-specific investigation record; CAN_HARDWARE_AUDIT.md remains the system and actuator qualification record. No automatic restart or motion authorization arises from these tests.

Primary source: components/can_protocol/can_backend_twai.c. Separate timed implementation: main/d2d_timed.c. Do not assume a change in one affects the other.

## Evidence ledger

| ID | Date | Joint / test | Result | Observed evidence |
|---|---|---|---|---|
| ACK-01A | Dec 12 | J4 D02 run03 | FAIL | 6/7 valid; 604 SDO request, ESP_OK submit, matching unsuccessful callback, ACK flag 0x10, TEC8 REC0 errors1 drops0. |
| ACK-01B | Dec 12 | J4 D01A-A / B | FAIL | Fixed position-only 26/27 (ACK); fixed status-only 7/8 (bit error 0x02). Alternating SDO not necessary. |
| ACK-01C | Dec 12 | J4 D02 run04 | FAIL | 37/38 valid after producer100/consumer2000/RPDO4 type1 confirmed; ACK 0x10. Replacement ESP32 and transceiver later still failed D03 at 7/8 with bit error 0x02. No isolated hardware cause. |
| ACK-01D | Dec 14 | J2 D05-t | FAIL | J2_node2_20261214T164258Z/D05-t.log. Entry 04/CW0002/SW0414/alarm0020/mode1, producer100ms, consumer127/2000ms; recovery to 7F, 20 HB TX successes then 21st 77F#05 failed. 38/39 total TX, ACK 0x10 only, TEC8 REC0 errors1 drops0, TX blocked. RECOVERY_HB_TX, steps0, cache_ack0. No controlword sequence reached. |
| TR01 | Dec 14 | J2 standalone D02 baseline | FAIL | Default sample request0, fence OFF, retry0; first 602#4064600000000000 failed (0/1 TX and SDO). ESP_OK submit 29360463us, return29360670us, ACK error29360876us, matching unsuccessful callback29360944us, task return29361164us. TEC8 REC0 errors1 RX drops0, callback/trace drops0, TX blocked YES, state0. Unrelated frames discarded0 including pre-run drain; no received motor frame reported. |

J4 evidence: [audit](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/testing/j4/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J4.md), [isolation proposal](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/testing/j4/Firmware/ESP32/Tests/ESP32_Motor_Testing/D01A_ACK_ISOLATION_PROPOSAL.md), [replacement hardware result](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/testing/j4/Firmware/ESP32/Tests/ESP32_Motor_Testing/evidence/j4/2026-12-12_D03_new_hardware.md).

TR01 user console excerpt, exact tested Git SHA, ELF, SDK version, supply measurement and current motor power/connection not supplied. Config line confirms experimental backend compiled/flashed with baseline options. Do not assume board, physical peer state or sample point actually measured. D02 drains incoming frames while awaiting r: zero unrelated frames raises a bus-silence hypothesis, not proof of motor power loss. First-frame failure cannot require reuse of a previous application TX frame. Do not infer a statistical failure rate from first-error-stopped runs.

## Open findings

- ACK-01: missing detected ACK occurs across different frames, joints and motor models. Immediate mechanism confirmed; physical/driver/vendor root cause OPEN.
- BIT-01: J4 also has bit errors; do not combine with ACK as identical physical mechanisms.
- LIFE-01: shared backend logs callback identity but baseline does not enforce it, and reuses static frame without explicit idle fence. Opt-in guard candidate; not proven ACK cause. Prior D08 WL-PANIC-01 and timed backend idle-fence trials documented in main hardware audit; nominal 16000-read timed fence result did not reproduce the original panic.
- TRACE-01: D05 prep_monitor and prep_forbidden_frame both trace the same accepted heartbeat during recovery; double log and count provenance must be corrected separately. No evidence of actual double bus traffic. 
- RX-01: D05-p/r reporting-window RX drops correction verified on J2 Dec14; not a transport ACK fix.
- TIMING-01: SDK automatic bit timing used historically. Actual timing registers / clock / waveform and transceiver propagation margin not verified. Requested sample point is not measured sample point.
- TIMEOUT-01: generic 100ms completion wait unsuitable as final 2ms control budget; eventual deadline-aware API, ownership, error policy and tests needed. Current diagnostic contract unchanged.

## Controlled changes

- eab9dd2a6badc7ddbd48db528d509bfe0fce4e28: sample-point request and optional TX idle fence plus diagnostics.
- dc31146bf08a66fda0209d8a4dcefe3bf53d1369: experimental settings restricted to standalone D02.
- Baseline retry remains zero; no production CAN changes, automatic recovery, or write/motion enable. Fence and alternate sample-point settings not yet hardware verified.

## Experiment matrix and order

| Test | Configuration | Acceptance / purpose | Status |
|---|---|---|---|
| TR00-RX | D04E existing no application TX, default timing, 10s | Report IDs, heartbeat states and counters; distinguish observable bus activity from silence. Controller normally acknowledges incoming frames (not true silent listen-only). | NEXT after TR01 |
| TR01 | D02 default timing, fence OFF | 222/222 valid, clean counters | FAIL preserved |
| TR01R | Matched baseline D02 only after live traffic and entry verified, deliberate separate run | Same acceptance as TR01, no blind retry | Pending |
| TR02 | Default timing, fence ON | Compare callback/idle behavior with matched baseline; no added retries | Pending |
| TR03 | Requested 750 permill, fence OFF | Compare same D02 test | Pending |
| TR04 | Requested 800 permill, fence OFF | Compare same D02 test | Pending |
| TR05 | Requested 875 permill, fence OFF | Compare same D02 test | Pending |
| TR06 | Validated timing and fence ON | Combined candidate comparison and repeat on other joints | Pending |
| TR07 | Independent analyzer / adapter or STM32, one change at a time | Compare ACK slot and TX/RX behavior at both ends; extra observer must be listen-only to avoid masking missing motor ACK | Pending |

Do not run TR02–TR06 on an unverified silent bus. Maintain independent continuous torque inhibition, sole controller, secured unloaded fixture and correct rated supply. Record exact firmware/SDK revisions, binary hash, model/node, board and transceiver, power history, termination, clock and wiring. Do not restore heartbeat or send writes for these diagnostics. If TR00-RX is silent or errors, inspect setup before sending any application frame. Retain original failures; no passing trial proves absence of intermittency. Alternate timing and fence are independent hypotheses, not a cure.

Next command from ESP32_Motor_Testing (PowerShell; exit prior serial monitor first):
```powershell
git pull --ff-only; idf.py -B D:\gp-twai -DTEST=D04E -DTEST_JOINT=2 -DTEST_NODE=2 -DTWAI_DIAG_SAMPLE_PERMILL=0 -DTWAI_DIAG_TX_FENCE=OFF -p COM3 build flash monitor
```
D04E starts automatically; interpret as observation of current state, not proof of NMT STOP. No motor power cycle is requested.

## Engineering references

- [ESP-IDF v6.1.1 TWAI ESP32 programming guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html): completion and timing APIs, normal ACK behavior, single-shot configuration.
- [Espressif #19068](https://github.com/espressif/esp-idf/issues/19068): reported TX pipeline/ISR race; relevance to lifecycle hypothesis, not proof of ACK cause.
- [ESP-IDF TWAI API header](https://github.com/espressif/esp-idf/blob/master/components/esp_driver_twai/include/esp_twai.h): transmit wait-all-done API; validate against exact installed SDK before relying on semantics.

## Release criteria

Matched repeatable cross-joint stationary evidence, verified bit timing, bounded TX ownership and callback validation, accurate raw error/RX loss accounting, fault tests against independent equipment, explicitly defined deadlines and recovery policy, no concealed errors, and separate production integration qualification. Physical motion and safety gates remain unchanged.
