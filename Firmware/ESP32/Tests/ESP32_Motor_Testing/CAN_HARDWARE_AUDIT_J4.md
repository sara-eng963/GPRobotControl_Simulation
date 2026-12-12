# J4 CAN hardware verification

Initialized 2026-12-12. Actuator: ATAR M6030G947, nameplate rating reported 24 V; exact catalogue, serial, node ID, bitrate, terminal voltage, bench safeguards pending confirmation; ESP32 COM3 confirmed. Do not reuse J2 or unassigned Unit A results.

Authoritative firmware: hardware/esp32-bringup. Initial inspected revision: 70a6a17c9b9dd9c6797c219684e6bc4b3427cc4d. D01 controller firmware flashed and run 2026-12-12; actuator communication not yet tested. Build only from authoritative revision; this branch records results only.

Tracker: https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit#gid=404

## Test register

| Test | Objective / scope | Status | Evidence |
|---|---|---|---|
| D01 | Controller bring-up, application TX disabled | PASS (controller only) | [2026-12-12 console excerpt](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/409d1f6951a73f984b44197c1638c6758e093e96/Firmware/ESP32/Tests/ESP32_Motor_Testing/evidence/j4/2026-12-12_D01.md) |
| D02 | Read-only SDO, 111 position and 111 status reads | NOT RUN | — |
| D03 | Runtime-selected OD and PDO snapshot | NOT RUN | — |
| D04 | Passive heartbeat / feedback | NOT RUN | — |
| D04B–D04N | Guarded supplementary diagnostics; inspect individual prerequisites | NOT RUN | — |
| D05 | Profile retention diagnostic restricted to M8025B node 2 | BLOCKED | Source restriction; Sara change request needed |
| D06 | Bounded position moves; profile unapproved | BLOCKED | Approval required |
| D07–D08 | Advanced single-node profiles unapproved | BLOCKED | Approval required |
| D09–D10 | Multi-actuator profiles unapproved; outside standalone J4 scope | BLOCKED | Team qualification |
| D11–D12 | Advanced profiles unapproved | BLOCKED | Approval required |

## Open findings
- CMake TEST_NODE defaults to 2; explicitly select confirmed node for D02 and D04B–N; verify individual test gates. D03/D04 runtime selection.
- D05 explicitly restricted to M8025B node 2. Request Sara provide reviewed J4-compatible diagnostic without changing acceptance criteria. D06–D12 approval remains locked; no local modification or bypass.
- Manual v1.6 p16 SDO response table says 600+n, examples p17 use 580+n; verify actual J4 frames. p18 speed example label and hex payload differ; verify units before motion. Brake variant p10 and startup modes p14 require confirmation.
- D01 controller evidence acquired; no actuator CAN evidence yet. All tracker command checks initialized NOT RUN, including system-level checks retained for traceability but not attributable to standalone J4.

## Evidence policy
Append dated runs with exact tested commit, hardware setup, expected/observed results, raw CAN frames and decoded values, disposition, discrepancies, and corrective actions. Preserve failed runs. No motion until approved supply, fixture, brake, independent stop, limits and all prerequisites are established.

## D01 — 2026-12-12
PASS controller only. Reported checkout 70a6a17c9b9dd9c6797c219684e6bc4b3427cc4d; ESP-IDF v6.1.1, ESP32-D0WD-V3 rev 3.1, COM3, ELF prefix a8a52212b. Expected and observed: backend ready, configured 1 Mbit/s, TX21 RX22, state 0, TEC/REC/bus errors/RX drops all 0, TX not blocked, application TX disabled. Flash hashes verified. BOYA generic driver and 4 MB physical/2 MB configured flash warnings did not prevent execution; no shared config changes made. No application CAN frames, motor communication, or full C01.01 acceptance established. [Evidence](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/409d1f6951a73f984b44197c1638c6758e093e96/Firmware/ESP32/Tests/ESP32_Motor_Testing/evidence/j4/2026-12-12_D01.md). Next: confirm actual J4 node/bitrate, initial snapshot and bench prerequisites before D02.

## Shared firmware standardization — 2026-12-12
Reviewed authoritative revision 6117695f6ae1823d0f2da63c34d4afccd5ebac39 and SHARED_TEST_RUNBOOK.md. This supersedes the earlier blanket D05 restriction: D05 d read-only discovery available for all nodes; p/r require matching guarded mode1/control/status/heartbeat baseline and independent physical torque inhibition; t remains reviewed J2/node2 only. D06 c stationary read-only reference capture available for assigned joints under independent inhibition; D06 m and D07–D12 motion/group profiles remain locked. TEST_JOINT=4 identifies physical assignment; TEST_NODE must be the confirmed present address. No updated-revision test evidence yet. Preserve original D01 PASS at 70a6a17c; D01 source unchanged, repeat on synchronized revision for runbook traceability. Record shared and local merge SHA; synchronize documentation branch according to runbook without independent firmware conflict resolution. No firmware edits authorized.

## D01 repeat and vendor UI preparation
2026-12-12 D01 repeat after reported local synchronization: shared SHA 6117695f6ae1823d0f2da63c34d4afccd5ebac39; local merge SHA 9097d5b8364562225b89d96313cdce3f01def863. Flash verified existing identical sectors; ELF prefix a8a52212b and compile time 14:30:44 unchanged. Build invocation/cache not supplied; therefore controller repeat PASS on identical binary, updated build provenance not independently demonstrated. Backend ready, 1000000 bit/s, TX21 RX22, state 0, TEC/REC/bus errors/RX drops 0, TX blocked NO, application TX disabled. Same flash warnings. sdkconfig diff reviewed: version header 6.1.0 to 6.1.1, disabled UHCI_RECV_FUNC_IN_IRAM and MBEDTLS_CONSTANT_TIME_PRIME_GEN, SD_READY_POLL_PERIOD_START_US=100; local generated differences only, no direct CAN setting changes identified. Vendor UI screenshots show disconnected/unread state; 1000K and Equipment 1 are selected/default fields, not confirmed actuator settings. No motor evidence or C-series PASS. Next confirm live vendor reads, baseline and node change under bench safeguards.

## Vendor UI commissioning — 2026-12-12
Operator supplied screenshots and reported observed physical rotation. Unit identified by operator as J4 M6030G947/24 V; nameplate photo and serial pending. Initial live UI CAN1/Equipment 1/1000K, Operating normally, 24.42 V indicated (not independent terminal measurement), 0 RPM, mode 1, enable 0, target speed 1500 and acceleration 20000. Subsequent parameter screenshot: position 2027900, electronic gear 32768/8192, speed KP/KI 3000/10, position KP 3000, current parameter raw 7003, controlword 0002/statusword 0414, mode1, target speed reduced to 10 and acceleration to 100 (UI readback). Mode3 and zero velocity target subsequently visible; operator reported movement, exact commanded nonzero value, actual moving speed, direction and measured stop not supplied. Later screenshots show 000F/0437 at zero speed then 0002/0434 at zero speed; UI EN=0 even with 0437, so do not infer physical torque state from EN. Address change attempted via UI 2615 write, save-related 2614 write displayed truncated. Final screenshot: CAN1, Equipment 4, New address 4, 1000K, Operating normally, voltage 24.42 V, current 0.01 A, actual speed 0, mode1, controlword 0002/statusword 0414, absolute position 2551943, target speed 10, acceleration 100, velocity target and position cache zero. Node4 UI communication observed; cold power cycle not explicitly confirmed. No raw complete RX frames, independent supply measurement, actual PDO mapping or identity/heartbeat readback yet. C01.02 PASS UI only; C08.01 PASS observed raw pairs only; C09.01 PASS UI mode readback only. C01.05 and C15.02 remain NOT RUN until mapping/persistence evidence; C15.01 partial snapshot only (settings changed before full baseline), C09.07 partial motion report. No formal physical stop, scaling or safety PASS. Operator confirmed secure unloaded mount, 24 V supply and independent stop/brake arrangements; independent physical inhibition and wiring/termination must be confirmed before D02. Next: confirm cold restart, read identity/heartbeat and D02 read-only at node4.
