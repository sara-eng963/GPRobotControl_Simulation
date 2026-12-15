# J1 — CAN and Joint Drive qualification handoff

**Disposition (14 Dec 2026 UTC): PARTIAL — Batch 1 attempted; production probe evidence rejected; no state-changing or motion release.**

**Scope:** One physical AVATAR actuator on the ESP32-WROOM-32 / SN65HVD230 bench at 1 Mbit/s (GPIO21 TX, GPIO22 RX, COM3). STM32 FDCAN, multi-axis synchronization and robot-level coordination are outside the present qualification scope. A software or register-level PASS is not a physical safety or motion release. Dates embedded in evidence folders are UTC; the session extended into 15 December in Cairo.

**Repository:** `sara-eng963/GPRobotControl_Simulation`, `hardware/motor-regression`. Latest reviewed code: [`b873fac246985aacda3c296e6ef876539a6782ee`](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/b873fac246985aacda3c296e6ef876539a6782ee). Earlier archived runs retain their original revisions; this commit does not retroactively qualify them. See `Firmware/ESP32/Tests/ESP32_Motor_Testing/REGRESSION_RUNBOOK.md`, `IMPLEMENTATION_CHECKPOINT.md`, `ESP32_TWAI_BACKEND_AUDIT.md` and `tools/REGRESSION_WORKFLOW.md`.

**Tracker:** [Motor Testing — 05 Joint verification](https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit?gid=104#gid=104), with `03 Actuators` and `04 Findings` for profile data and common defects. The spreadsheet uses BLOCKED for unresolved REVIEW where the full row criterion is unmet; retain original report verdicts below.

## 1. Verified identity and baseline

| Item | Observed / recorded | Interpretation |
|---|---|---|
| Physical joint / CAN node | J1 / 1 | D04E raw HB `0x701`, D05-d `2615=1`; SDO `601/581` |
| Model | M8010BE17B100L | Exact variant operator-confirmed 15 Dec 2026; catalogue p. 6: 101:1, 36 V ±10%, 3.5 A, 51 Nm rated reducer, 70 Nm peak, 0–15 output rpm; not independent photo evidence |
| Supply | 34 V | Historical operator entry; catalogue range 32.4–39.6 V now recorded in runner profile |
| Profile recognition | Historical `nameplate_matches_profile=false` | Corrected profile accepts confirmed variant and legacy family aliases; historical verdict unchanged |
| Device identity | 1018:01 `0x331`; :02 `0x1`; :03 `0x100`; :04 `0x237` | Same reported serial as J2; not unique physical identity |
| Cold NMT / control / status / alarm | `05` / `0002` / `0414` / `0000` | Register observation, not torque verification |
| Requested mode | Historical 6060 = 1 | 15 Dec standalone 6061 probe timed out in observed NMT05; actual mode unverified |
| Producer 1017 / consumer 1016:01 | 1000 ms / `0x007F03E8` (127, 1000 ms) | J2 consumer is 2000 ms; do not assume common defaults |
| SYNC / synchronization control | 1005 = `0x80`; 261C = 0 | Read-only, no functional SYNC test |
| Target / profile / acceleration | 607A=0; 60FF=0; 6081=1500; 6083=20000 | Raw values, not approved motion limits or physically verified units |
| Electronic gear | 260A=32768, 260B=8192 | Raw ratio 4:1; not calibrated command/feedback scale |
| Stationary encoder reference | 16 samples, mean 1800012.812 counts; span 1 | D06-c REVIEW; physical zero/direction/scale unmeasured |

## 2. Communication and PDO mapping

Passive discovery received 210 frames in 10 s, no application TX, errors or drops. HB `701#05` at ~1 s, TPDO1 `181` DLC6 and TPDO3 `381` DLC8 at ~100 ms. D04E had a node-2 filter, so its summary counted these frames as `other`; the raw IDs establish node 1. D02 completed 111 position + 111 status uploads (222/222 TX). D05-d completed 23/23 reads. D03-a completed 43/43 uploads; the map readback is verified, not command execution.

| PDO | COB-ID | Transmission type | Mapping / payload length |
|---|---|---|---|
| RPDO1 | 201 | FF | 6040:16 + 6060:8 + 607A:32 (7 bytes) |
| RPDO2 | 301 | FF | 607A:32 + 6081:32 (8 bytes) |
| RPDO3 | 401 | FF | 6040:16 + 6060:8 + 60FF:32 (7 bytes) |
| RPDO4 | 501 | FF | 607A:32 (4 bytes) |
| TPDO1 | 181 | FF | 6064:32 + 6041:16 (6 bytes) |
| TPDO2 | 281 | FF | 6064:32 + 6041:16 (6 bytes) |
| TPDO3 | 381 | FF | 6064:32 + 606C:32 (8 bytes); SDO 606C width differs (16 bits) |
| TPDO4 | 481 | FF | 6064:32 + 6041:16 (6 bytes); mapping readback, wire trigger untested |

TPDO4 inhibit and event timers (`1803:03`, `1803:05`) both read zero. Production requires synchronous RPDO4 type 1 and a 100 ms producer; these are commissioned settings, not the observed cold defaults. J1 has not yet received configuration writes.

## 3. Failed and blocked cases — root cause separation

| Case | Evidence | Assessment / required action |
|---|---|---|
| PROD-identity/startup/feedback/heartbeat | All four original FAIL: `NUL byte in case evidence`. DPROD.log has a NUL at byte offset 13 (before `HOST_INPUT,r`); all 17 SDO records, `PROD_HEARTBEAT`, clean 17/17 TX terminal diagnostics and `PROD_END,COMPLETE` are present. | Evidence handling issue. Preserve original FAIL; revalidate original raw records under corrected, tested parser rather than blind repeat. 1017 and RPDO4 type genuinely differ from commissioned expectations; this is not a motor transport failure. |
| D03-s | `2620:00` TIMEOUT, 29 valid uploads, 30/30 TX, no errors/drops, no explicit SDO abort. | Original acquisition FAIL. J2 also exhibited this object timeout; do not automatically grant J2's quarantine/exception to J1. Determine whether optional or required; verify per-unit behavior and bounded recovery. |
| D03-cold/r/a | Acquisition succeeded; REVIEW for mapping discrepancy. | Cold type FF vs required type 01; map/COB-IDs verified. Assess cold defaults separately from commissioned targets. |
| D03-mode | Original BLOCKED; 15 Dec standalone acquisition FAIL/TIMEOUT | Valid TX and healthy baseline; object-level no-response observed. Actual-mode proof remains blocked. | 
| D03-limit / D04 | BLOCKED (not reached after D03-s). | Dedicated 2620 observation/recovery as applicable, full measured heartbeat/feedback diagnostic. |
| D06-c / 2A-UI | Raw stationary reference REVIEW; external UI/nameplate record BLOCKED. | Calibration and measured limits deferred; no physical position release. |

Original Batch 1 counts: **15 PASS, 5 FAIL, 4 REVIEW, 4 BLOCKED** (28 rows). Do not reinterpret the four production failures as four independent CAN failures. Neither a NUL-free subset nor an observed vendor deviation grants an automatic PASS.

### 15 Dec follow-up: actual-mode read

15 Dec 2026, J1 M8010BE17B100L/node 1, standalone D03 mode selector; operator serial transcript (exact firmware HEAD and measured supply not printed). Observed 701#05, 6041:00 u16=0414, 260E:00 u16=0000, then exact 601#4061600000000000 TX completed (callback success and frame match); 6061:00 TIMEOUT, no SDO response or explicit abort. 3/3 TX, 2 valid uploads, 1 timeout, 36 TPDO frames observed, TEC/REC/bus errors/RX drops/callback drops=0; no writes or motion command. D03 ACQUISITION FAIL/STOPPED is preserved; actual-mode verification remains BLOCKED. This reproduces J2 object-level silence in another actuator family, not proof of universal unsupported OD or active mode. No independent physical calibration or enable/stop qualification. Prior requested mode1 snapshot is historical, not contemporaneous with this probe.

### 15 Dec follow-up: fresh commissioning baseline

15 Dec 2026 standalone J1/node1 D05-d: COMPLETE_READ_ONLY 23/23 uploads and 23/23 TX, four 701#05 heartbeats at ~1000 ms; TEC/REC/bus errors/RX drops/callback drops=0. Node 2615=1, CW0002/SW0414/alarm0000, 6060=1, 1017=1000ms, 1016:00=1, 1016:01=007F03E8 (127/1000ms), actual6064=001B774A, target607A=0, 606C=0, current6078=8, 6079=2C16 (11286/327=34.51V drive-reported, not independent supply measurement), 6081=1500, 6083=20000, 60FF=0, 260A/B=32768/8192, 261C=0, RPDO4 ID501/typeFF, TPDO4 ID481/typeFF. Fresh baseline matches historical cold settings; stale/zero cache is not neutral, consumer timing differs from J2/production candidate. No NMT, heartbeat restoration, writes, SYNC or motion. Firmware HEAD not printed. Actual-mode, vendor enable/stop and mode7 261C policy still unresolved. D05 m/t remain J2-only, do not bypass locks or extrapolate J2 enable behavior to J1.

### 15 Dec follow-up: PRE-OP OD exception characterization

15 Dec 2026 J1/node1 standalone D04I operator transcript: initial HB05 (3 consecutive, 70 TPDOs), baseline mode1/CW0002/SW0414/alarm0/1017=1000/typeFF; addressed NMT PRE-OP 000#8001 confirmed, five HB7F and zero TPDO. 6061:00 and 2620:00 each TIMEOUT_250MS without explicit abort; distinct 6041 readback succeeded after each, four consecutive HB7F and no TPDO per subsequent observation; final seven-field baseline unchanged. 26/26 TX, TEC/REC/bus errors/RX drops/callback drops=0, characterization complete, left PRE-OP. No SDO writes, NMT Start, SYNC or motion. This is successful state/exception characterization, not actual-mode or travel-limit proof. Exact firmware HEAD and independent physical inhibition evidence not included in transcript. Retain historic batch verdicts.

### 15 Dec follow-up: mode-7 compatibility

15 Dec 2026 J1/node1 standalone D04J: HB7F and zero TPDOs before/after; precondition 6060=1, CW0002/SW0414/alarm0, 1017=1000ms, RPDO4 type FF. One 6060:00 u8=7 write (601#2F60600007000000) acknowledged (581#6060600000000000), subsequent matching mode7 readbacks before and after 6061 probe. 6061 TIMEOUT_250MS without explicit abort. Other baseline fields unchanged; 23/23 TX, TEC/REC/bus errors/RX drops/callback drops=0. D04J REQUESTED_MODE_READBACK PASS; ACTUAL_MODE_READBACK UNVERIFIED. Left PRE-OP, requested mode7; no NMT Start, enable, target, SYNC, save or automatic restore. Operator transcript; firmware HEAD and independent physical inhibition evidence not included. No actual-mode or motion authorization inferred.

### 15 Dec follow-up: startup profile readback

15 Dec 2026 J1/node1 standalone adapted D04K operator transcript: PRE-OP mode7/CW0002/SW0414/alarm0, initial consumer127/1000ms, producer1000ms, typeFF. Three volatile writes ACK and verified: 1016:01=007F07D0, 1017=100, 1403:02=1. All 11 profile fields match, RPDO4 501 mapping607A0020, TPDO4 481 typeFF mapping60640020/60410010. 261C:00 u16=0 before and after profile writes (also previously 0 before mode7 request). 35 HB7F spaced 100000us, no TPDO. 57/57 TX, zero TEC/REC/bus errors/RX drops/callback drops. D04K CONFIGURATION_READBACK PASS. Left PRE-OP with requested mode7, no heartbeat restoration, NMT Start, enable, targets, SYNC, save. Functional synchronization and active-mode proof remain open; no physical torque/stop qualification inferred. Exact HEAD not printed; output identifies adapted J1 path. No repeat nominal configuration required.

### 15 Dec follow-up: heartbeat withdrawal

15 Dec 2026 J1/node1 D04L operator transcript: initial PRE-OP HB7F (35 consecutive, no TPDO), mode7/CW0002/SW0414/alarm0, producer100ms, consumer127/2000ms, RPDO4 type1. 30 controller heartbeats at nominal 100ms, 29 drive heartbeats during train. Last controller TX observation 9420499us; 21 drive heartbeats during withdrawal, observed 04 at elapsed 2039869us. 39/39 TX, TEC/REC/bus errors/RX drops/callback drops=0. D04L characterization complete; no recovery sent. PASS for observed watchdog state transition, not alarm-register verification or physical stop. No exact firmware HEAD or independent torque-inhibition evidence printed. Next D04M passive 04 alarm readback; keep existing state, no heartbeat restoration.

### 15 Dec follow-up: watchdog alarm readback

15 Dec 2026 J1/node1 D04M operator transcript: 35 consecutive HB04 before and after four valid SDO uploads; no TPDOs. 260E:00=0020, 6041:00=0414, 6040:00=0002, 6060:00=7. 4/4 TX, zero TEC/REC/bus errors/RX drops/callback drops. D04M characterization complete, stable 04, no recovery sent. PASS alarm register and state readback. Healthy PRE-OP and watchdog alarm share CW/SW on this bench: statusword alone is insufficient to distinguish watchdog condition. Production must consider heartbeat state and vendor alarm evidence, not just statusword. No physical stop evidence; exact firmware HEAD and independent inhibition evidence not printed.

### 15 Dec follow-up: watchdog recovery and profile observation

15 Dec 2026 J1/node1 D04N operator transcript Pasted text(20261215-101027).txt: initial HB04 and alarm0020, mode7/CW0002/SW0414, configured consumer127/2000ms, producer100ms, RPDO4 type1. 30 controller heartbeats, 29 drive RX, mean/min/max 100071/99999/102060us. PRE-OP and alarm0 recovered without explicit reset or controlword. Planning snapshot actual6064=001B7741, target607A=0, velocity606C=0, current6078=8, voltage6079=2C08, 6081=0, 6083=20000. Earlier D05-d 6081=1500; intervening mode/config/watchdog stages did not sample 6081, so cause/timing of change cannot be isolated. Do not infer neutral target from zero or assume profile retention. Alarm returned at observed 2329881us since last controller TX (D04L 2039869us); final 04/0020 and unchanged CW/SW/mode and profile, 64/64 TX, zero TEC/REC/bus errors/RX drops/callback drops. PASS register-level recovery and watchdog return, not physical stop, active mode, or restart qualification. Exact firmware HEAD/independent inhibition not printed. No further recovery required merely to reproduce results. Keep J1 inhibited in current alarm state.

### 15 Dec follow-up: disable-only entry guard

15 Dec 2026 J1/node1 D05-b operator transcript Pasted text(20261215-101534).txt: adapted b/B path built and executed. Initial HB04/0020, mode7, CW0002/SW0414, producer100ms, consumer127/2000ms, RPDO4 type1, 6081=0, 60FF=0, 606C=0. Inhibited controller HB recovery observed PRE-OP/alarm0 and unchanged baseline. Post-recovery 606C returned signed16 raw FFFF (-1 count, nominal -0.1 motor rpm per manual); exact-zero guard correctly stopped before any controlword or target write. D05_CONTROL_END STOPPED steps=0, cache_ack=0; D05_J1_DISABLE_END STOPPED reason READBACK_MISMATCH. 68/68 TX and zero TEC/REC/bus errors/RX drops/callback drops before and after trace; terminal RX NOT_RUN, final alarm recurrence not verified by this run. Do not treat this as a failed disable command, CAN transport fault, confirmed motion, or successful stop. Independent physical inhibition and final safe state must be maintained/verified; no further heartbeat restoration authorized here. Review stationary signed velocity variation and position evidence before defining a defensible guard; no unconditional bypass. Exact firmware HEAD not printed. CAN-02 remains open.

### 15 Dec follow-up: final alarm state after D05-b

15 Dec 2026 J1 D04M follow-up after D05-b guard stop: stable HB04 (35 before, 36 after), no TPDO, alarm260E=0020, CW6040=0002, SW6041=0414, requested6060=7. Four successful uploads and 4/4 TX; zero TEC/REC/bus errors/RX drops/callback drops. No heartbeat restoration or writes. Terminal register state now verified; D05-b remains stopped with zero controlword writes. No physical stop or actual-mode claim.

Shared behavioral FSM: [AVATAR_CAN_FSM.md](AVATAR_CAN_FSM.md).

### 15 Dec follow-up: C07 encoder-variation guard

15 Dec 2026 J1 revised D05-b C07: STOPPED before controller heartbeat restoration or controlword write, 19/19 TX, all CAN/error/drop counters zero. Existing HB04/0020, CW0002/SW0414, requested mode7, consumer127/2000ms, producer100ms, RPDO4 type1, 6081=0, 60FF=0 confirmed. Voltage raw 2C08. First three velocity/position pairs +1/001B773C, +1/001B773B, 0/001B773E; signed positions 1799996,1799995,1799998; span3 exceeds provisional diagnostic bound2. This is a guard stop, not a failed disable transition. No heartbeat restoration attempted, no writes. No inference of motion or physical stop. Do not repeatedly widen the guard. Add standalone D05-n read-only 60 paired feedback samples, nominal 50ms spacing plus SDO processing, exact initial/final alarm/profile checks and no recovery; characterize actual variability before deciding a defensible diagnostic criterion. Existing b limits unchanged. New selector uncompiled/unrun.

### 15 Dec follow-up: feedback characterization and alarm-state diagnostic

15 Dec 2026 J1 D05-n summary: COMPLETE_READ_ONLY, 60 samples, 59 velocity samples within raw +/-1, min1799996/max1800000, span4, first1799996/last1799998, delta2. 140/140 TX, zero TEC/REC/errors/RX drops/callback drops; final stable HB04. No heartbeat restoration or writes. PASS data acquisition, not stationary qualification. Raw sample list was not supplied; magnitude/time of one velocity outlier unknown. C07 stationary guard remains unresolved, no threshold increase. Separate C08 proposed alarm-state disable observation from exact known 04/0020 mode7 CW0002/SW0414, zero speed/velocity-demand settings; strict alarm-only RX and freshness, rated-voltage readback, one CW0000, readback and continued alarm observation. No heartbeat restoration, targets, NMT, SYNC or enable, no automatic restart. Continuous independent physical inhibition remains mandatory. Different context than C07; not a workaround or evidence of physical torque removal. Candidate not build-verified.

### 15 Dec follow-up: C08 diagnostic classifier correction

15 Dec 2026 J1 D05-q C08 operator summary: STOPPED attempted=0 acked=0 UNEXPECTED_STATE; 1/1 TX (601 upload 260E), zero CAN errors/drops. No CW write or HB recovery. Source review identified a diagnostic defect: alarm-only classifier accepted exclusively HB04 and ran before SDO transaction matching, so even a valid solicited 581 reply was rejected. Exact rejected frame omitted from supplied summary; source defect confirmed, observed frame identity not independently confirmed. Fix scoped to in-flight SDO classification in alarm-only mode: route SDO replies through existing exact node/index/subindex/type/width/deadline checks. Orphan SDO, non-HB04 unsolicited traffic, stale heartbeat, existing entry guards and one-disable-only restriction unchanged. C08 still unverified; corrected code not build/hardware verified.

### 15 Dec follow-up: C08 alarm-state disable observation

15 Dec 2026 J1 D05-q C08: operator summary COMPLETE_REGISTER_ONLY attempted=1 acked=1 reason=NONE, 38/38 TX, zero TEC/REC/bus errors/RX drops/callback drops. Reviewed corrected source be94ae5 requires initial HB04/alarm0020/CW0002/SW0414/requested mode7, zero speed and velocity demand, rated voltage, and profile; one CW0000 write then ACK and exact CW0000 readback, SW0414 or0434, alarm0020 and continued HB04. Exact final SW value not included in submitted summary; do not choose between 0414/0434 until full readback line available. Target cache unchanged, checked mode/configuration retained per completion predicates. Before position001B773A, after001B773D, delta+3 raw counts; velocities0/0. PASS register-level alarm-state disable observation, no heartbeat restoration or other state-changing writes. No physical torque removal, stationary bound, active mode or recovery qualification inferred. C07 healthy PRE-OP response remains open. No repeat of C08 necessary.

### 15 Dec follow-up: N10 recovery with retained CW0000

15 Dec 2026 J1 D05-h N10: operator summary COMPLETE_REGISTER_ONLY, hb_sent=10, preop_seen=1, relatched=1, reason=NONE; 52/52 TX, zero TEC/REC/bus errors/RX drops/callback drops. Final stable HB04 (35 consecutive, zero TPDO), CW0000/SW0414/alarm0020, actual001B773C, target00000000, velocity0000. Reviewed candidate source 5dc4865 requires initial exact alarm baseline CW0000, accepted SW0414/0434, requested mode7, known heartbeat/PDO profile, zero speed/velocity demand, rated voltage and near-zero signed velocity; then PRE-OP/alarm0 and retained CW0000/target, and final alarm recurrence with same controlword and target. PASS register-level recovery and retention in this context. Exact entry/recovered SW, timing trace and firmware HEAD not included in supplied summary. Final target differs from actual: not neutral. No SDO downloads, NMT, SYNC, enable or physical stop/torque qualification. C07 remains open, N09 blocked; no further repeat of this recovery needed.

### 15 Dec follow-up: retained profile and P06 candidate

15 Dec 2026 J1 post-N10 D05-d COMPLETE_READ_ONLY: 23/23 uploads and TX, stable HB04, no errors/drops. 2615=1, CW0000/SW0414/alarm0020, requested6060=7, 1017=100, 1016:00=1/:01=007F07D0, 6064=001B773C, 607A=0 (not neutral), 606C=1, 6078=8, 6079=2C08, 6081=0, 6083=20000, 60FF=0, 260A/B=32768/8192, 261C=0, RPDO4 501/type1, TPDO4 481/typeFF. No recovery or writes. Configuration retention confirmed within sampled fields. 261C remains zero independently of configured RPDO4 type1; no functional SYNC evidence added. P06 proposed D05-f/F isolated alarm-state one fresh actual-position 607A write/readback, strict current alarm and CW0000/SW0414/profile/mapping, existing +/-1 velocity and <=2-count diagnostic envelope unchanged, fresh sample/frame checks, verify retained state and 261C0, no heartbeat restoration/NMT/enable/RPDO/SYNC. This is a distinct alarm-state cache experiment, not proof of actual-mode, absolute execution or calibrated physical neutrality. Continuous independent hardware torque inhibition with CAN alive mandatory. Stop on first mismatch; no retries, no widened tolerance. New candidate not build-tested.

### 15 Dec follow-up: P06 register success and transport fault

15 Dec 2026 J1 D05-f/P06 operator log Pasted text(20261215-104903).txt: initial stable HB04 (35), CW0000/SW0414/alarm0020/requested7, actual001B773C, target0, profile and velocity demand0, SYNC control261C=0, SYNC COB80/RPDO4 501 type1 map607A0020. Five stationary position samples and fresh pre-write sample all001B773D, accepted velocity 0/-1. Exact SDO download601#237A60003D771B00 acknowledged581#607A600000000000. Post-write actual and target001B773D, sampled span0, same CW/SW/alarm and profile, 261C0; final35 HB04/no TPDO and target readback unchanged. Firmware COMPLETE_REGISTER_ONLY attempted1/acked1. Register behavior VERIFIED in this context, not physical neutrality/torque or actual mode. TRANSPORT FAIL: 59/59 TX but REC87, TEC0, 10 bus-error events (8 stuff, 2 bit), no RX/callback/trace drops. Error cluster timestamps64682427–64739138us (56.711ms), after post-write velocity response at64680917us and before next observed HB at64760202us; overlaps subsequent 261C upload. Causality/root cause unestablished. Diagnostic completion marker did not enforce clean bus counters: do not promote to unconditional P06 PASS or use to authorize further state-changing tests. OPEN J1-CAN-01. Maintain independent hardware inhibition; no heartbeat restoration, PDO or SYNC while fault unresolved. Next existing D04E passive 10s observation (application TX0, normal CAN ACK possible), inspect heartbeat distribution and all CAN counters/error traces; no repeat cache write. If errors persist, verify physical bus wiring, termination, supply/transceiver and bit timing with appropriate isolated/deenergized checks before further commands. A clean passive interval alone does not establish root cause or loaded transport reliability. Future test acceptance must include explicit transport gate; no firmware changes in this evidence-only commit.

### 15 Dec follow-up: transport incident non-reproduced, cache retained

15 Dec 2026 J1-CAN-01 follow-up: operator reports possible accidental wiring disturbance during P06; cause not independently confirmed. D04E 10 s passive application TX0, 100/100 HB04, no PDO/other/invalid, zero TEC/REC/errors/drops/callback errors. Subsequent D05-d COMPLETE_READ_ONLY 23/23 uploads and TX, stable HB04, zero TEC/REC/errors/drops/callback errors. CW0000/SW0414/alarm0020/requested7; actual and retained target both001B773D, velocity0, current8, voltage2C08, profile0, acceleration20000, velocity demand0, 261C0, producer100, consumer127/2000, RPDO4 501/type1, TPDO4 481/typeFF. P06 register transition and cache retention independently corroborated on clean read-only run. Original P06 transport FAIL retained, event not reproduced; immediate passive/read-only follow-up gate satisfied, no additional duplicate nominal tests. Root cause remains unconfirmed, not a claim of full transport reliability. CAN-01 baseline work package remains CLOSED; CAN-02 IN PROGRESS and CAN-03 PAUSED. Next prioritize production commissioning contract and existing J2 AS/AT/AF evidence, not repeated J1 nominal watchdog/cache tests. Actual-mode/enable criteria and 261C disposition remain unresolved; no powered motion or authorization relaxation.

## 4. Next actions, in priority order

1. Correct and unit-test pre-handshake UART noise handling in the runner/exporter, preserving raw bytes and strict checks during test transactions and reset transitions. Reassess the original DPROD evidence and report, with source hashes retained. Do not suppress corruption within test records.
2. Confirm measured supply and independent physical limits before state changes. Exact variant and catalogue ratio/rating are now recorded; per-unit identity, calibration and permitted state-changing profile remain independent of J2.
3. Finish only missing Batch 1 checks with an independently inhibited bench: 2620/no-response and recovery criteria, D04 freshness/controlled observations, external nameplate/config record. 6061 silence is now characterized; resolve actual-mode verification rather than repeating identical probes. Establish per-J1 evidence before granting any vendor-specific exception.
4. Implement/review J1's inhibited commissioning entry and sequence before running Batch 2; verify 100 ms producer, type 1 RPDO4 and approved consumer configuration, profile speed/acceleration, NMT, mode and watchdog response, readbacks, persistence and safe terminal state. Do not force a J2 sequence onto J1. Then qualify Batch 3 selected-node read-only timing/stress without repeating accepted J2-only evidence as J1 evidence.
5. Batch 4 remains deferred until transport disposition, calibrated fixture, per-unit profile and independent stop/restart measurements are approved. Position, reversal, continuous/live velocity and moving 500 Hz PDO/SYNC are not tested on J1. No autonomous movement or restart.

## 5. Production-code implications

| Area | Action to review before production release |
|---|---|
| `CANComm/CANopen` and production master | Keep node-parametric COB-IDs; verify per-unit identity and exact correlated SDO replies. Distinguish no-response from explicit abort. Do not retry unsafe writes or allow malformed evidence to qualify a drive. |
| `ServoDrive/AvatarM` / commissioning port | Cold 1000 ms/type FF must not be mistaken for commissioned 100 ms/type 1. Consumer differs on J1; establish required settings and verify readbacks before allowing control. |
| Mode and status handling | 6060 is requested mode, not proof of actual mode. `0414`/`0434`/`0437` vendor behavior on J2 is a lead, not a J1 qualification. |
| Position and velocity | 32-bit PDO vs 16-bit SDO velocity; use correct signedness/width. Do not infer command scale from electronic gear or stationary counts. |
| Transport and evidence tooling | Shared ISR assertion and heartbeat ACK issues (J2) remain open; no moving J1 release based on clean nominal captures. Review F13–F15 in tracker. |

## 6. Exact recorded Batch 1 verdicts

| Test ID | Recorded verdict | Recorded reason |
|---|---|---|
| PROD-identity | FAIL | NUL byte in case evidence |
| PROD-startup | FAIL | NUL byte in case evidence |
| PROD-feedback | FAIL | NUL byte in case evidence |
| PROD-heartbeat | FAIL | NUL byte in case evidence |
| D01 | PASS | Backend initialized; no actuator qualification |
| D05-d | PASS | Original 23-register discovery complete; raw configuration only |
| D03-cold | REVIEW | Acquisition passed; mapping discrepancy requires comparison |
| D02 | PASS | Original D02 acquisition; same-drive cross-read consistency |
| D03-r | REVIEW | Acquisition passed; mapping discrepancy requires comparison |
| D03-a | REVIEW | Acquisition passed; mapping discrepancy requires comparison |
| D03-p | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-v | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-1 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-2 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-3 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-4 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-5 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-6 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-7 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-8 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-9 | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D03-extra | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D06-c | REVIEW | 16 samples acquired; independent angle and scaling not qualified |
| D03-s | FAIL | Original D03 acquisition failed or stopped |
| D03-mode | BLOCKED | Not reached |
| D03-limit | BLOCKED | Not reached |
| D04 | BLOCKED | Not reached |
| 2A-UI | BLOCKED | External/manual evidence required; no automated dispatch |

## 7. Evidence provenance

- `J1_node1_20261214T224350Z`: `metadata.json`, `DPROD.log/.serial`, `DREG.build.json`, `D02.log`, `D05-d.log`, `D03-*`, `D06-c.log`, `report.json`, `report.csv`, `report.md`.
- Source fingerprint `6ae17d7bc856e72cd85b00478fe1b9816e6b466a9ef2ab865bf650f5af52b94c`; tracked changes empty in metadata. Model entry and supply are operator inputs, not independent measurements by this review.
- Passive D04E discovery supplied in conversation; not a file in this ZIP.
- `J1_Batch1.zip` — SHA-256 `2ad587966108a844e5d5849e2613304355eed6b565a6b7ce200a2c807dafd6c7`

## Living-document status and update rule

**Full qualification: PARTIAL — Batch 1 incomplete.** Update this file in place on every accepted or failed run, retaining original verdicts, exact evidence paths, revisions and production-code implications. Only change the full qualification status to CLOSED when all applicable release gates are satisfied or formally excluded with reviewed justification; a reduced-scope campaign closure is not full release. Do not duplicate raw ZIP captures in Git.

15 Dec 2026 DCAN02 first hardware attempt at requested 15db65a: STOPPED ENTRY_PROFILE, 22/22 TX fence before/after, zero TEC/REC/errors/drops/error events, quiet1, hb_sent0/rpdo0/sync0. Source order: 21 exact profile checks then 261D current-limit upload, before 607A. No mismatch, timeout or SDO match failure marker in provided excerpt; the 261D value-range predicate is the likely cause, actual raw value absent. No state-changing command or SYNC executed; no qualification credit for P05. New r selector reads only 261D in existing HB04 and reports raw value plus candidate comparison, no configuration write. G prints value before predicate and uses distinct CURRENT_LIMIT_OUTSIDE_CANDIDATE reason. Range unchanged. Do not interpret 261D as a safety-rated clamp or automatically modify it. P04 and C07 remain required; no omission or waiver. New diagnostic build not yet verified.

15 Dec 2026 DCAN02-r operator result at requested 0f9d071 (build/flash verified by operator): COMPLETE_READ_ONLY, 261D=7003 (0x1B5B), within_candidate=0, fence before1/after1/fail0, TEC/REC/errors/drops/error events/trace drops all zero, quiet1, reasonNONE. Confirms entry rejection was current-limit configuration, not transport. Manual v1.6 p15 describes current threshold with units mA and last digit time-to-alarm encoding; 7003 is interpreted as approximately 7 A with 3 s delay, not an instantaneous clamp. Catalogue 20260730 p6 M8010(B)E17B100L rated current 3.5 A. Candidate test range 10..3509 is deliberately conservative and not a manufacturer-qualified maximum setting; 7003 is outside this candidate, not proof the drive is defective or incorrectly factory-configured. Q02-C remains BLOCKED pending reviewed J1-specific threshold and delay for this fixture/drive, including independent physical inhibition; no change to 261D or the guard authorized. Do not repeat r or G against unchanged settings. Use manufacturer/qualified commissioning review of current threshold and delay; verify approved readback before any guarded state-changing experiment. Q02-A active mode and Q02-B controlword remain required. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED. No firmware or production changes in this commit.

15 Dec 2026 DCAN02-a operator result at requested 540fbfc: COMPLETE_READ_ONLY 12/12, hb_sent/rpdo/sync=0, TEC/REC/errors/drops/event and trace drops=0, fence12/12 fail0, quiet1. Build and execution verified by operator; exact local HEAD not printed. J1 2601=6 (manual documented 0/1; historical J2=7), 2613=0, 2618=506, 2619=0, 60FD=0, CW0000/SW0414/alarm0020, 6060=7, 261C=0, 6078=8 (0.004A nominal), 6079=11272 (34.47V nominal). 2618 is documented stationary maximum output raw 0..609, low digit appears to encode alarm timing; detailed interpretation not independently verified. 2601 discrepancy prevents use as a binary enable indicator; do not infer a bitfield or physical torque state. Zero sampled PWM/current do not establish continuous physical inhibition. 261D=7003 remains outside conservative candidate. All read-only information targeted in Q02 obtained; repeating nominal uploads will not resolve actual-mode indication, controlword transition or SYNC policy. User restricted work to uploads only; no state-changing command proposed or authorized under this constraint. Q02-A/B/C remain unresolved; seek manufacturer written clarification for 2601, 6061/active-mode evidence, J1 261D allowed threshold/delay and 261C restart behavior. No firmware change. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED.


15 Dec 2026 operator explicitly approved candidate J1 261D=3503 and reported independent hardware torque inhibition. Catalogue p6 establishes 3.5A rated current; manual v1.6 p15 describes current threshold and last-digit alarm delay. 3503 is an operator-approved engineering candidate retaining the observed 3s delay, not a manufacturer-qualified overload setting or approval of powered motion. DCAN02-C adds an isolated J1/node1 configuration-only selector, exact HB04/CW0000/alarm0020/requested7/261C0 and known watchdog/PDO, rated voltage, sampled near-stationary and cache guards. One exact 261D u16 download from known 7003 to 3503, exact ACK, immediate and delayed readback, terminal retained alarm/control/cache/config context, cumulative error gate, no retries, save, reset, automatic rollback or continuation. Already-3503 readback is accepted without a download. Any other old setting or failed/ambiguous response stops. C TX allowlist permits only SDO uploads and the one exact protection download. Existing G path now requires exact approved candidate rather than broad range; other gates unchanged. Separate explicit G run only after C verified and continuous independent hardware torque inhibition with logic alive. Build and physical results pending. Q02-A/B remain open; no test credit or closure inferred. CAN-01 CLOSED, CAN-03 PAUSED.

15 Dec 2026 DCAN02-C at requested 52533a2: COMPLETE_REGISTER_ONLY, old261D=7003/readback3503, attempted1/acked1, immediate/delayed readback verified, retained HB04/CW0000/SW0414/alarm0020/requested7/cache001B773D/261C0. Sampled actual001B773D then001B773E, current8, voltage11259, fence42/42 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. No HB restoration, NMT, PDO, SYNC, save or reset. Operator-approved candidate configuration verified, not a physical protection trip test. Subsequent G: 3503 retained, snapshot0 HB04/0020 pos001B773E, snapshot1 HB7F/0000 pos001B773D; CW0000 SW0414 requested7 cache001B773D sync0 unchanged, voltage11272/11259 current8. STOPPED CACHE_NOT_FRESH_EQUAL after recovery and before NMT Start, hb_sent2/gap100008us/rpdo0/sync0/span1/fence63/63 fail0, all bus and event counters zero, quiet1. Exact rejected position and age absent; do not attribute conclusively to jitter. Recovery observation verified; P05 incomplete. Operator explicitly accepts observed one-count fluctuation. Revised G only uses |sampled actual-cache| <=1 raw count in independently torque-inhibited same-target register experiment, preserving <=2 total span (including cache), idle velocity, software-observed position age 0..20ms, all transport/state/heartbeat predicates and existing current limit. C retains exact equality. At most five read-only feedback pairs per gate; log delta/age/span and stop on any transaction or state error. No changed target, enable, extra configuration download, production tolerance change or claim of calibrated physical neutrality. Verify 261D=3503 after recovery and immediately before the pre-SYNC freshness check. New build/run pending. Do not repeat C after successful readback; run G only if eligible HB04 entry and independent physical inhibition remain verified. Q02-A/B remain required; CAN-01 CLOSED, CAN-03 PAUSED.

### J1-CAN02-RPDO4-01: unexpected controlword change before SYNC (15 Dec 2026)

Operator transcript from requested 5451164: 261D=3503 retained, target001B773D, initial HB04/CW0000/SW0414/alarm0020/requested7/261C0. Recovery HB7F/alarm0 then addressed NMT Start HB05/alarm0, same CW/SW/mode/cache/sync. All three freshness gates PASS first attempt (deltas +1/0/0 counts, ages70/71/81us, span1). One same-target RPDO4 sent and matched TPDO4 received (source requires this before snapshot3); first subsequent CW6040 upload returned 002F instead of 0000. STOPPED READBACK, hb_sent2, max gap99952us, rpdo1, sync0, span1, fence81/81 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. No explicit CW or target SDO downloads; no SYNC. Thus 002F was observed after RPDO4 and before SYNC, not an independently established causal mechanism. No post-RPDO SW/alarm/cache/261C/physical output readbacks, no observed terminal watchdog recurrence in this run. Do not infer actuation or safe stop. RPDO4 may modify control state even without SYNC; 002F has enable-like bits per vendor CW table. Prior J2 CW0002 cache-only tests do not qualify this J1 CW0000 condition. Production implication: treat RPDO4 as potentially actuating, prohibit before full commissioning and authorization; do not assume withholding SYNC is sufficient safety containment. Preserve fail-closed guard; never accept 002F as benign or automatically restore heartbeat/retry/SYNC. Next, if independent hardware torque inhibition persists and HB04 is established, use existing DCAN02-a once for terminal read-only context (CW/SW/alarm/261C/PWM/current etc.), no reflash or state-changing action; if HB04 not observed, stop and verify independently. No new firmware in this evidence commit. Q02-A/B/C remain open; Q02-C newly failed controlword-retention predicate. CAN-01 CLOSED, CAN-03 PAUSED.

15 Dec 2026 J1 post-RPDO4-01 DCAN02-a stopped on unsolicited 381 DLC8 before any application TX, reads0/12, fence0/0/fail0, all CAN/error/drop counters zero, quiet1. 381 is mapped J1 TPDO3, but its arrival alone does not prove HB05, physical enable or watchdog failure. Old audit assumed HB04 and rejected TPDOs without discovering state. Corrected only a selector: 3.5s passive observation (application TX0), accepts exact known J1 TPDO1/3/4 IDs and lengths as evidence, records raw last frames/counts and actual HB04/05/7F transitions; requires >=3 consecutive fresh heartbeat observations before 16 SDO uploads, locks discovered state during snapshot, stops on boot/reset/unknown traffic/changed state/transport failure. Added cache, actual position, velocity and 261D to terminal snapshot. No control commands, downloads, NMT, heartbeat restoration, RPDO or SYNC; upload-only TX guard retained. C/G/r behavior unchanged; do not run G again against unexpected 002F. Passive HB05 or persistent PDO is an unresolved state observation, not safety proof. Maintain independent hardware inhibition. Candidate build and run pending. No CAN02 closure credit or SYNC verdict inferred from zero-TX stop. CAN-01 CLOSED, CAN-03 PAUSED.

15 Dec 2026 DCAN02-a post-RPDO4-01 at requested b8aa81e: COMPLETE_READ_ONLY 16/16; passive HB04 35 consecutive, changes0, TPDO1/3 35 each, TPDO4 0, application TX0; final TPDO1/3 36 each, last181 data37771B003704, last381 data38771B0000000000. CW002F SW0437 alarm0020 261C0, PWM2613 FF88 (signed -120 raw), current8, cache001B773D actual001B7738 (sampled delta -5 counts, no physical displacement inference), velocity FFFF, requested7, 2601=7, 2618=506, 2619=0, 60FD=0, 261D=3503, voltage11259. Fence16/16 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. Confirms persistent enable-like register state and unsolicited TPDO during HB04; no SYNC and no physical stop proof. Previous PWM0/2601=6 sampled earlier in alarm state, not contemporaneous immediately before RPDO. Do not infer causation or actual torque from snapshots. Next D selector proposed for explicit operator authorization with continuous independently verified hardware torque inhibition: bounded passive actual-state discovery then exact alarm-state entry checks incl CW002F/SW0437/0020, requested7/sync0, retained cache001B773D, limit3503, zero speed demands, rated voltage, small sampled velocity/current. At most one exact CW0000 SDO download, ACK and immediate/delayed readback of CW/SW/alarm/PWM/current/cache/position/velocity/mode/limit. D TX allowlist uploads and exact one disable download only; no heartbeat restoration, NMT, RPDO, SYNC, changed target, save, retry or automatic restart. Accept only observed retained CW0000 and conservative SW0414/0434 with unchanged cache and alarm. Diagnostic state observation, not proof of physical torque removal or healthy-mode7 transition C07. G remains locked by entry/transition guards; no rerun G or SYNC authorized from 002F. Build/run pending. CAN-02 open, CAN-03 paused. No production change.
