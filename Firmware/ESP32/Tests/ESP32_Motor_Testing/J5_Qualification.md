# J5: CAN and Joint Drive qualification handoff

**Full qualification status: PARTIAL — read-only transport FAIL.**  
**Baseline reviewed: 15 Dec 2026 (Cairo).**

**Scope:** Single physical actuator, ESP32 TWAI at 1 Mbit/s. STM32 FDCAN and six-axis/robot integration are outside this campaign. UI-only and register-only evidence does not qualify physical motion, stopping, torque isolation or restart safety.

**Repository:** `sara-eng963/GPRobotControl_Simulation`, `hardware/motor-regression`. Reviewed regression head `b873fac246985aacda3c296e6ef876539a6782ee`; historic evidence may use other revisions.  
**Tracker:** [Motor Testing](https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit)  
**Procedure:** [REGRESSION_RUNBOOK.md](REGRESSION_RUNBOOK.md), [CAN_HARDWARE_AUDIT.md](CAN_HARDWARE_AUDIT.md), [ESP32_TWAI_BACKEND_AUDIT.md](ESP32_TWAI_BACKEND_AUDIT.md).

## Identity
- Planned model: M6030G9 family; exact variant/rating TBD.
- Do not assume physical identity, node assignment, rated voltage, firmware, calibration or configuration from the joint number or other actuators. Confirm against physical label and raw readback.

## Existing evidence and disposition
Vendor UI showed node 5, 1000K, producer 100 ms, consumer 127/2000 ms, RPDO4 type 1; D01 initialization passed without application TX. D03 cold stopped after 7/8 valid reads (ACK error at 1016:01, TEC8; actual producer1000). D02 initial run incomplete (2/2); repeat failed after 1/2 TX (statusword ACK, TEC8). No accepted complete D02 or commissioning/motion evidence. Investigate physical link and approved transport containment before repeating reliability.

Source: [J5 Verification](https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit?gid=505#gid=505). Legacy evidence links are retained as recorded in the tracker; the historical raw captures were not re-executed or independently revalidated in this update. The status table below preserves original tracker assessments, not new regression results.

| Case | Scope | Expected | Observed | Original status | Evidence | Date |
| --- | --- | --- | --- | --- | --- | --- |
| Vendor configuration | UI only | Node5; 1000K; producer100; consumer127/2000; RPDO4 type1 | All displayed; PDO IDs505/485; mapping counts1/2 | PASS (UI only) | https://github.com/sara-eng963/GPRobotControl_Simulation/blob/678b83da5e75b932081459a1a3964e11eb030bb0/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J5.md | 2026-12-13 |
| D01 | Controller init | Zero errors | TEC/REC/errors/drops=0; no application TX | PASS (init only) | https://github.com/sara-eng963/GPRobotControl_Simulation/blob/9cd583081607419d2b016bfaf67a062c31977a6e/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J5.md | 2026-12-13 |
| D03 cold | Readback and passive traffic | 17/17, matching configuration | 7/8 valid; ACK error at1016:01; TEC8; producer1000ms | FAIL | https://github.com/sara-eng963/GPRobotControl_Simulation/blob/9b7b226e3b475de6cf38f2c3740daa7475b18436/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J5.md | 2026-12-13 |
| D02 | Reliability | 222/222 and zero CAN errors | Initial 2/2; stopped at confirmation; zero CAN errors | INCOMPLETE | https://github.com/sara-eng963/GPRobotControl_Simulation/blob/090dfa1f0969ee4df35c0c379626db39180f6675/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J5.md | 2026-12-13 |
| D02 repeat | Read-only reliability | 222/222 valid reads; zero errors | 1/2 TX successful; statusword ACK error; TEC8 | FAIL | https://github.com/sara-eng963/GPRobotControl_Simulation/blob/cd53cfd256cbab920c08663dc0417cc551104060/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT_J5.md | 2026-12-13 |

## Closure checklist (living record)
- [ ] Verify physical nameplate, rated supply, mechanical ratio, unique node ID, approved fixture and independent stop/inhibition.
- [ ] Batch 1: identity, read-only SDO reliability, OD widths/access, PDO maps, heartbeat/configuration, cold/warm startup contract; document vendor-specific exceptions and evidence defects.
- [ ] Batch 2: inhibited commissioning and register transitions, watchdog/heartbeat recovery, neutral cache and state/config readback.
- [ ] Batch 3: timed stationary transport and relevant fault containment; classify failures and preserve original logs.
- [ ] Batch 4: independently reviewed bounded position/velocity and 500 Hz PDO/SYNC motion, physical scaling/limits and measured normal/fault stop/restart inhibition.
- [ ] Reconcile production CAN + Joint Drive code changes and applicable regression coverage at exact revision.
- [ ] Review every failed, blocked or deferred applicable criterion; document any formally excluded scope. Change **full qualification** to CLOSED only once all applicable release criteria are supported by reviewed evidence.

## Update protocol
After each new run, update this file in place: record date, exact physical joint/node/model, supply and cold/warm state, firmware/source revision, case ID, original automated verdict, reviewed disposition, evidence archive or log path, observed values, and the next action. Retain historical failures; never replace a FAIL with PASS without a correlated accepted retest or explicit criterion/scope reconciliation. Update the same joint's Google Sheet rows. Raw serial captures remain in the evidence archive, not duplicated here. Do not infer another joint's results from a shared model.

