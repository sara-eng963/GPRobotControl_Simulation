# J3: CAN and Joint Drive qualification handoff

**Full qualification status: NOT RUN.**  
**Baseline reviewed: 15 Dec 2026 (Cairo).**

**Scope:** Single physical actuator, ESP32 TWAI at 1 Mbit/s. STM32 FDCAN and six-axis/robot integration are outside this campaign. UI-only and register-only evidence does not qualify physical motion, stopping, torque isolation or restart safety.

**Repository:** `sara-eng963/GPRobotControl_Simulation`, `hardware/motor-regression`. Reviewed regression head `b873fac246985aacda3c296e6ef876539a6782ee`; historic evidence may use other revisions.  
**Tracker:** [Motor Testing](https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit)  
**Procedure:** [REGRESSION_RUNBOOK.md](REGRESSION_RUNBOOK.md), [CAN_HARDWARE_AUDIT.md](CAN_HARDWARE_AUDIT.md), [ESP32_TWAI_BACKEND_AUDIT.md](ESP32_TWAI_BACKEND_AUDIT.md).

## Identity
- Operator-confirmed model (15 Dec 2026): M8010BE17B100L. AVATAR catalogue p. 6: 101:1, 36 V ±10%, 3.5 A, 51 Nm rated reducer, 70 Nm peak, 0–15 output rpm. Independent label photo, node, identity and calibration not yet recorded.
- Do not assume physical identity, node assignment, rated voltage, firmware, calibration or configuration from the joint number or other actuators. Confirm against physical label and raw readback.

## Existing evidence
No J3-specific accepted bench evidence was identified in the current joint verification tracker. J1's M8010B observations and J2's regression results do not establish J3 behavior.

## Next action
Identify the physical unit and verify the actual CAN node using a passive capture under independent inhibition. Establish the per-unit profile before commencing Batch 1. Preserve the raw log and run metadata. Do not run state-changing or motion tests until the applicable entry prerequisites are established.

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

