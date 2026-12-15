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


### CAN-02 functional mode extension (15 Dec 2026)
Operator elected to include the four modes explicitly listed at 6060 in manual v1.6 p15: 1 position, 3 speed, 6 origin finding, 7 CANopen interpolation. The restricted software PASS remains valid for its original scope and does not authorize motion. No repeat of accepted R01/R02, SDO, nominal SYNC/cache tests. New functional extension remains OPEN.
| Case | Acceptance evidence | Existing implementation / gap |
|---|---|---|
| M00 entry | unit identity, qualified cold entry, independently measured signed command/feedback scale, physical travel/stop reserve, independent cutoff and exact transport disposition | D06 reference capture only; new DREG4REF selector exposes only c. One stationary sample set is not calibration. |
| M01 mode 1 | reviewed bounded absolute and controller-relative position moves; measured tracking, direction, terminal disable/physical stop | DREG4J J2-only, requires reviewed profile; J1/J3 not yet enabled |
| M03 mode 3 | bounded speed tracking, reversal, sustained/live change and independently measured stop | DREG4V J2-only, requires reviewed profile; WL-PANIC-01/W-CAN-01 open |
| M07 mode 7 | physical withheld/applied target discrimination, healthy replacement, bounded synchronized trajectory, measured tracking/stop | DREG4S J2-only, requires reviewed profile; earlier AS/AT/AF and F are cache/register only; sustained deadline qualification CAN-03 |
| M06 mode 6 | reviewed origin method and mechanical reference, verified coordinate change, repeatability and independent stop | No dedicated reviewed physical qualification path; do not change saved origin or enable automatic power-on homing without separate review |
| M09 containment | independent physical stopping and no automatic restart | Retain R01/R02 lockout policy; no rearm, retries or follow-on motion after failed/ambiguous state |
Execution order: M00, M01, M03, M07, M06; independent review gates apply before each motion case. Start with J1 reference-only if its actual safe inhibited state can be independently established. Reuse existing D06 reference capture and require measured physical output angle (relative to a defined datum) plus measurement uncertainty. J2/J3 need separate unit-specific evidence. Existing motion profile loader requires exact reviewed transport fingerprint and independent calibration/motion evidence; no synthetic approval, generic profile transplant or automatic motion campaign. This commit adds the dedicated reference-only selector and records the plan; no new powered-motion path, no host or ESP build run here. Production hold stays active. R02 final disabled state remains unverified; if physical state is unknown, establish independent safe containment before capture and stop on a rejected entry.

### J3 initial node discovery and address commissioning candidate (15 Dec 2026)
Operator reports same model as J1; previously recorded M8010BE17B100L, physical label review remains independent. D04E: 210 received frames, heartbeat701/state05/1000ms, TPDO181 and381, application TX0, zero CAN errors/drops. Configured diagnostic node3 explains all frames counted as other. D05-d on actual node1: 23/23 valid uploads and TX, HB05, 2615=1 CW0002 SW0414 alarm0 mode1 producer1000 consumer007F03E8, actual001B771E cache0 velocity0 current8 voltage2C3D, profile1500/20000 velocity target0 gear32768/8192 SYNC0 RPDO4 501/typeFF TPDO4 481/typeFF, all transport counters clean. Sampled cold baseline matches J1 except intended address assignment; current limit and full PDO maps not yet checked. CAN discovery PASS; physical and motion qualification pending.
DADDR (source75eb1ce, build81594a3) adds fenced J3-only address configuration; old bus node1 r with continuous independent physical torque isolation and known clean cold history, verify existing J1-like baseline and PDO identifiers/mapping, optional single CW0, three disabled snapshots, one 2615:00 u16=3, confirm address register while old bus remains, verify disabled state, one 2614:00 u16=1, bounded poll for flag2. AVATAR manual v1.6 documents save and power reenergization for new address. Do not auto-retry writes or power cycle before confirmed save; no enable, NMT, HB, SYNC, PDO or target commands. Save may persist current configuration; do not copy another unit's encoder/offset/target. After confirmed save and controlled power cycle, DADDR node3 a checks retained baseline and expected PDO IDs; if mismatch, stop for review rather than blindly overwrite. No changes to motion admission or J1/J2 tests. Build and hardware validation pending. No actual motor configuration performed by repository update.

### J3 DADDR first configuration attempt — save not reached
Operator log: entry HB05 mode1 CW0002 SW0414 PWM0111 alarm0 SYNC0 cache0 velocity demand0 actual1799970 velocity1 current8. All printed baseline checks matched including eight original PDO COB-IDs, RPDO4/TPDO4 typeFF and mapping. DADDR_END INCOMPLETE, node1, requests89 reads86, disable_attempts1 address_attempts1 save_attempts0, fence89/89 fail0, TEC0 REC0 errors0 drops0 quiet1 reasonUNEXPECTED_RX. Source sequence reached address attempt only after three disabled snapshot checks; no confirmed post-address register readback or save. Unexpected RX could reflect a changed heartbeat/PDO address; actual offending frame and active SDO address unknown. Do not assume address write acknowledged or persisted, do not repeat write or cycle power blindly. Next use existing passive D04E capture with only J3 connected and continuous independent torque inhibition, then correlated read-only discovery before any save continuation. No firmware change in this follow-up.

### J3 immediate address transition confirmed — save-only continuation
Following incomplete DADDR node1 address write, passive D04E on node3 received 210 frames (10 HB703 state05, 200 TPDO183/383, other0 invalid0 errors0), zero TX, TEC0 REC0 drops0. Confirms current heartbeat and observed PDO addresses switched immediately, not persistence or all COB-IDs. No motor power cycle reported. Source2978755 adds DADDR node3 selector s: verify J1-like baseline, actual node register3, all eight node3 PDO COB-IDs and existing RPDO4/TPDO4 mappings, three stable healthy disabled snapshots, accepted save flag0/2, then one 2614:00 u16=1 and poll flag2. No address or controlword rewrite, no motion, no NMT, no reset. Requires only J3 connected, continuous independent physical torque isolation and reviewed persistent settings. If mismatch or save failure, stop; no blind retry. Build and hardware validation pending. Controlled power cycle and read-only node3 baseline verification after successful save are required to establish persistence.

### J3 node3 SDO timeout; explicit legacy SDO continuation candidate
DADDR node3 s: first upload 6040 timed out; requests1 reads0 address/disable/save attempts0, fence1/1 fail0, TEC0 REC0 errors0 drops0 quiet1. Combined with prior HB703/TPDO183/383 capture, indicates partial address transition is plausible; active SDO routing not established. Source0a1912d adds explicit l (save-only) and d (read-only) selections in node3 image: heartbeat/PDO monitoring remains node3, SDO request601; first correlated upload must reply581 or583, then exact observed response ID locked for all subsequent exchanges. No automatic fallback or address rewrite. l requires verified unsaved address change, complete matching baseline with 2615=3 and all new PDO IDs, three stable disabled snapshots, accepted save flag, independent physical isolation and sole J3; only one save write then flag2 readback. No retries on ambiguous replies or transport errors, no enable, target or reset. If old SDO also times out or mappings mismatch, stop for review. Build/hardware pending; persistence not established. 
