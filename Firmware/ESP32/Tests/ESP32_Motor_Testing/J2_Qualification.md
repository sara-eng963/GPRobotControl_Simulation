# J2 — CAN and Joint Drive qualification handoff

**Disposition (14 Dec 2026 UTC): COMMUNICATION / SCHEDULED COMMISSIONING CAMPAIGN CLOSED; FULL SINGLE-ACTUATOR QUALIFICATION PARTIAL — CALIBRATION AND MOTION DEFERRED.**

**Scope:** One physical AVATAR actuator on the ESP32-WROOM-32 / SN65HVD230 bench at 1 Mbit/s (GPIO21 TX, GPIO22 RX, COM3). STM32 FDCAN, multi-axis synchronization and robot-level coordination are outside the present qualification scope. A software or register-level PASS is not a physical safety or motion release. Dates embedded in evidence folders are UTC; the session extended into 15 December in Cairo.

**Repository:** `sara-eng963/GPRobotControl_Simulation`, `hardware/motor-regression`. Latest reviewed code: [`b873fac246985aacda3c296e6ef876539a6782ee`](https://github.com/sara-eng963/GPRobotControl_Simulation/commit/b873fac246985aacda3c296e6ef876539a6782ee). Earlier archived runs retain their original revisions; this commit does not retroactively qualify them. See `Firmware/ESP32/Tests/ESP32_Motor_Testing/REGRESSION_RUNBOOK.md`, `IMPLEMENTATION_CHECKPOINT.md`, `ESP32_TWAI_BACKEND_AUDIT.md` and `tools/REGRESSION_WORKFLOW.md`.

**Tracker:** [Motor Testing — 05 Joint verification](https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit?gid=104#gid=104), with `03 Actuators` and `04 Findings` for profile data and common defects. The spreadsheet uses BLOCKED for unresolved REVIEW where the full row criterion is unmet; retain original report verdicts below.

### Historical SYNC evidence (cross-reference, 15 Dec 2026)

CAN_HARDWARE_AUDIT.md records D08-AS PASS_CACHE_ONLY, D08-AT
PASS_STREAM_CACHE_ONLY (5000 cycles, 2 ms, max cycle 557 us, max feedback
266 us), and D08-AF PASS_CACHE_ONLY (5/5 checks) on 13 Dec. These support
J2 inhibited cache behavior, not physical tracking or current-campaign
closure. AS observed 261C=1 after SYNC without an explicit 261C write;
261C is separate from RPDO4 transmission type. Preserve the current
campaign verdicts below and do not repeat nominal accepted historical
tests solely for more samples. 6061, qualified enable, calibration,
transport fault containment and measured stop remain open.

## 1. Identity and commissioning profile

| Item | Observed / recorded | Qualification limit |
|---|---|---|
| Physical joint / node | J2 / 2 | SDO `602/582`, HB `702`, RPDO4 `502`, TPDO4 `482` |
| Model | M8025BE25B100L | Exact variant operator-confirmed 15 Dec 2026; catalogue p. 9: 101:1, 36 V ±10%, 7 A, 87 Nm rated reducer, 204 Nm peak, 0–10 output rpm; not independent photo evidence |
| Supply | 34 V operator entry | Reviewed runner profile 32.4–39.6 V; independent mechanical release not implied |
| Identity | `0x331`, `1`, `0x100`, `0x237` | Duplicate serial observed; joint assignment + verified node identify bench unit |
| Electronic gear | 32768 / 8192 | Raw 4:1; not physical scaling. Catalogue reduction 101:1 matches operator-confirmed variant. |
| Cold baseline | NMT05, CW0002/SW0414, alarm0, requested mode1; 1017=1000 ms, RPDO4 type255 | Production commissioned targets differ |
| Commissioned baseline | 1017=100 ms, 1016:01=007F07D0 (127/2000 ms), RPDO4 type1, SYNC080 | 11-field configuration readback verified; actual mode/physical motion not established |
| RPDO4 / TPDO4 | 502: 607A:00 32 bits; 482: 6064:00 32 + 6041:00 16, DLC6 | Mapping, inhibited target cache and read-only/nominal timing evidence; moving 500 Hz pending |
| Other PDOs | RPDO1/2/3 202/302/402; TPDO1/2/3 182/282/382 | TPDO3 velocity mapped 32-bit vs SDO606C 16-bit; historical nominal signed velocity observations |

## 2. Latest accepted work — do not replay without a relevant change

| Test group | Accepted result | Limit |
|---|---|---|
| Batch 1 / DPROD / D02 / D03 / D05-d | Production master identity, feedback, HB PASS; nominal SDO and map acquisition accepted. Cold 1000/type FF and optional object timeouts assessed vendor-specific. | Not full production initialization or physical calibration. |
| Batch 2A | Configuration 8/16/32-bit write/readback, silent STOP behavior, SDO silence and PRE-OP recovery/repeatability exercised. | D04D original observed-04 criterion unmet; D04-fast REVIEW; no physical stop inference. |
| Batch 2B | D04I/J vendor-specific, D04K all 11 fields, D03-abort/modes timeouts with quarantine, D03-recover, D04L/M/N accepted. D04N latest 64/64 TX, 0 errors/drops. | 6061 actual mode and 2620 access unresolved; watchdog register behavior only. |
| Batch 2C | Latest grouped campaign 2C-entry, D05-p/r/t PASS; D05-t 220/220 TX, 0 errors/drops. | D05-t logical six-step controlword response, not physical enable/stop approval. |
| D08-a | 20 matching map values, 5 observed types, cold position interface acquired. | Read-only. |
| DREG3R | 5000 paired 2 ms cycles, 10000 SDO reads, max release-to-pair 695 us; 4000 mixed reads, max request-to-RX 343 us; 16002/16002 TX, zero errors/drops. | Nominal single-node burst, not moving PDO/SYNC or WCET. |
| DREG4P/K | 16000 motion-order read-only uploads; 4000 active heartbeat/stationary feedback reads; clean transport. | Does not reproduce the moving ACK fault or SDK assertion. |
| DREG4W | 100 motor RPM achieved, 437 feedback samples, 4 commands, 144 heartbeat records; stage7 COMPLETE; fenced 3836/3836, error events0; retained warm entry recorded. | REVIEW: independent physical stopping/elapsed travel/dwell absent; cold-entry provenance issue. No motion release. |
| D08-x | Isolated no-peer ACK classified and failed TX contained. | Latest transport diagnostic PASS, not root-cause closure. |
| D08-y | 12000/12000 isolated self-receptions; fence before/after12000, fail0; max TX771 us/cycle979 us; errors/drops0. | PASS, no external arbitration induced. |
| D08-AR | Firmware `PASS_RESET_CACHE_ONLY`: staged target retained out of active cache, NMT04/alarm0020, CW0002/SW0414, no post-reset HB/RPDO/SYNC/config TX, clean counters. | Original automated FAIL: two NUL bytes offsets15/31 before `HOST_INPUT,r` (offset1364). Diagnostic records intact; parser/evidence review remains. Pending target may still exist; no physical restart proof. |

The two earlier cold-labelled 2B/2C entry failures were retained configuration mismatches, not CAN failures. Latest 2B passed after actual cold entry. Its mode7/state04/alarm0020 terminal state could not satisfy warm mode1 2C; later `2C-remaining` succeeded following the required cold checkpoint. No automatic heartbeat restoration or unsafe state repair was used.

## 3. Open issues and production implications

| Priority / area | Evidence / issue | Required disposition |
|---|---|---|
| Critical: WL-PANIC-01 | ESP-IDF v6.1 TWAI ISR assertion `_node_isr_main` at `esp_twai_onchip.c:299` during live velocity test. | Preserve exact SDK/source fingerprint. Determine cause or demonstrate bounded containment on reviewed configuration. Do not infer closure from nominal self-reception. |
| Critical: moving ACK fault (W-CAN-01) | Earlier controller heartbeat `77F` ACK loss, TEC8, no verified ordinary stop. Separate from ISR assertion and earlier defective wiring. | Verify electrical/driver cause or bounded containment; reviewed independent fault-stop evidence required before expanded motion. Latest transport code rejects ambiguous completion and blocks follow-on traffic, not proof of root-cause fix. |
| High: evidence parser/exporter | D08-AR startup NUL rejected the capture. J1 DPROD reproduces startup noise; latest isolated and reset folders omitted from consolidated ZIP. | Preserve raw bytes and source verdicts; isolate startup noise with strict transaction/reset checks; fix inclusion/provenance rules and revalidate without replaying accepted hardware tests. |
| High: cold vs commissioned settings | 1000 ms/type FF cold vs 100 ms/type1 production. | `canopen_master` / commissioning port must establish and read back required settings at each applicable startup. Controlled save/power-cycle persistence remains outstanding. |
| High: vendor OD and mode | 6061, 2620, 6502 and invalid identity subindex exhibited no-response in tested states. | Classify per object, state and unit, not as universal unsupported abort. Keep required actual-mode verification fail-closed until qualified alternative/vendor evidence. |
| Critical: control/status semantics | D05-t six-step vendor sequence passed register-level criterion; 0007 can yield 0437, 0414/0434 noncanonical; 0000 not physical stop evidence. | Resolve vendor-specific state mapping and safe readiness/disable behavior in `ServoDrive/CiA402`, `AvatarM` and production commissioning logic. Do not infer torque from statusword alone. |
| High: position scale and limits | D06-c raw reference, gear readback, no independent measured angle, zero or command scaling. | Calibration deferred by operator. Record direction, zero, measured signed command/feedback scaling, travel bounds and stopping reserve before position/motion release. |
| High: functional motion | Extended DREG4J/V/S code implemented at b873fac; final firmware build was interrupted during implementation; no hardware validation of those paths. | Build and validate only after reviewed calibration/transport prerequisites; relative move is controller-calculated absolute target, not vendor-native relative trigger. Independent normal-stop, fault-stop and restart evidence required. |

## 4. Remaining work — no repeat of accepted nominal tests

- **Evidence-only:** reconcile isolated x/y PASS and D08-AR source FAIL with the consolidation logic. Preserve all source logs. Reassess D04-fast and DREG4W REVIEW; independent stop evidence is not recoverable from register feedback alone.
- **Commissioning gaps:** controlled persistence and external UI/nameplate/rating evidence; actual-mode compatibility and vendor OD limits; review additional blocked D05 and D08 legacy paths against current requirements. Do not mark overlapping or historical tests PASS by equivalence without traceability.
- **Transport gate:** close or demonstrate approved bounded containment for both historical faults on the exact reviewed build. Nominal pass evidence does not establish moving fault containment. Fix runner/exporter evidence integrity independently.
- **Calibration:** explicitly deferred, not waived. Establish independent physical scale, direction, zero, travel and stop envelope when work resumes.
- **Motion:** build-verify and execute reviewed absolute/controller-relative position, reversal, continuous/live velocity, and moving 500 Hz streaming profiles only after gates close. Capture independent physical stop and tracking measurements; isolated fault-stop and inhibited restart observation are separate requirements. No automatic motion after faults.
- **Closure:** produce a qualification ZIP with full evidence and exact scope. J2 can remain a communication reference while other motors undergo read-only discovery; cannot be declared production-ready for motion.

## 5. Evidence summary and exact recorded test inventory

`J2_CAN_Qualification.zip` consolidated report: **41 PASS, 13 VENDOR_SPECIFIC, 4 REVIEW, 54 BLOCKED, 20 NOT APPLICABLE**. It predates inclusion of the two newest isolated diagnostics and reset capture; those are documented separately, not silently added to the original counts. BLOCKED includes unintegrated/legacy/overlapping cases and absent prerequisites; it is not a count of motor defects. The 20 N/A rows include excluded/other scopes. No system-level tests are required for the current single-actuator scope.

### Accepted and reviewed entries (source report)

| Test ID | Recorded verdict | Recorded reason |
|---|---|---|
| PROD-identity | PASS | AVATAR identity uploads match the selected profile |
| PROD-startup | VENDOR_SPECIFIC | Verified J2 cold defaults 1000 ms and type 255. Commissioned targets are 100 ms and type 1. |
| PROD-feedback | PASS | Correlated statusword and actual-position uploads |
| PROD-heartbeat | PASS | PROD_HEARTBEAT,seen=1,state=5,controller_tx=0 |
| D01 | PASS | Backend initialized; no actuator qualification |
| D05-d | PASS | Original 23-register discovery complete; raw configuration only |
| D03-cold | VENDOR_SPECIFIC | Verified PDO4 COB-IDs and mappings. RPDO4 type 255 is the J2 cold default; the commissioned type is 1. |
| D02 | PASS | Original D02 acquisition; same-drive cross-read consistency |
| D03-r | VENDOR_SPECIFIC | Verified PDO4 COB-IDs and mappings. RPDO4 type 255 is the J2 cold default; the commissioned type is 1. |
| D03-a | VENDOR_SPECIFIC | Verified PDO4 COB-IDs and mappings. RPDO4 type 255 is the J2 cold default; the commissioned type is 1. |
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
| D03-s | VENDOR_SPECIFIC | Original D03 acquisition failed or stopped; original acquisition criterion failed, known J2 timeout reproduced with clean receive-only quarantine |
| D03-mode | VENDOR_SPECIFIC | Original D03 acquisition failed or stopped; original acquisition criterion failed, known J2 timeout reproduced with clean receive-only quarantine |
| D03-limit | VENDOR_SPECIFIC | Original D03 acquisition failed or stopped; original acquisition criterion failed, known J2 timeout reproduced with clean receive-only quarantine |
| D04 | VENDOR_SPECIFIC | Cold heartbeat timing verified. The idle TPDO4 latch agrees with type 255 and event timer zero; triggered feedback and fault return require separate evidence. |
| 2A-entry | PASS | Reviewed 2A entry register baseline; physical inhibition independent |
| D04B | PASS | Original D04B scope only; no physical stop or torque qualification |
| D04C | PASS | Original D04C scope only; no physical stop or torque qualification |
| D04-fast | REVIEW | Original D04 requires timing/counter and controlled loss/return review |
| D04D | VENDOR_SPECIFIC | Original 04 heartbeat criterion FAIL; J2 post-STOP silence and single-read timeout reproduced by D04E/F; actual state unconfirmed |
| D04E | PASS | Original D04E scope only; no physical stop or torque qualification |
| D04F | PASS | Original D04F scope only; no physical stop or torque qualification |
| D04G | PASS | Original D04G scope only; no physical stop or torque qualification |
| D04H | PASS | Original D04H scope only; no physical stop or torque qualification |
| 2B-entry | PASS | Cold J2 entry register baseline; independent inhibition required |
| D04I | VENDOR_SPECIFIC | J2 PRE-OP OD timeouts reproduced; actual mode and max position unverified |
| D04J | VENDOR_SPECIFIC | Requested mode7 readback PASS; actual mode remains unverified |
| D04K | PASS | Original eleven-field configuration readback; no functional mode or motion claim |
| D03-abort | VENDOR_SPECIFIC | Original OD criterion FAIL; exact PRE-OP J2 timeout reproduced after clean receive-only quarantine |
| D03-modes | VENDOR_SPECIFIC | Original OD criterion FAIL; exact PRE-OP J2 timeout reproduced after clean receive-only quarantine |
| D03-recover | PASS | Acquisition only; compare raw OD/mapping to 2A |
| D04L | PASS | Bounded heartbeat train and watchdog-associated 04 observed; physical stop not qualified |
| D04M | PASS | Original stable 04/0020 alarm readback |
| D04N | PASS | Inhibited heartbeat recovery and watchdog return; no restart authorization |
| 2C-entry | PASS | J2 default mode1 entry baseline |
| D05-p | PASS | 20 original profile samples; observed retention and watchdog-associated speed reset reproduced |
| D05-r | PASS | Register readiness and final watchdog alarm; no target neutrality or enable authorization |
| D05-t | PASS | Original six-step register-only vendor response and watchdog return; no physical enable or stop qualification |
| D08-a | PASS | Position interface acquired with 20 matching map values and five observed types; no actuation |
| DREG3R-entry | PASS | Read-only entry and snapshot verified |
| DREG3R-paired | PASS | 5000 paired cycles within 2ms |
| DREG3R-stress | PASS | 4000 mixed reads within 2ms |
| DREG4P | PASS | 16000 motion-order read-only uploads; clean timed transport |
| DREG4K | PASS | Original K: active controller heartbeat and 4000 stationary feedback reads; disabled final state |
| DREG4W | REVIEW | Firmware reports completed bounded trial; independent physical stop and evidence provenance still required |
| PHYSICAL-NORMAL-STOP | REVIEW | Zero demand and disabled feedback verified in the serial trace; independent measured stop and stationary dwell missing |

### Remaining blocked entries (source report; reconcile by requirement)

| Test ID | Recorded verdict | Recorded reason |
|---|---|---|
| 2A-UI | BLOCKED | Missing a paired operator nameplate/UI and fixture check record for the selected run. |
| D05-k | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D05-a | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D05-o | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D05-g | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D05-s | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D05-m | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D05-v | BLOCKED | State-changing bring-up procedure. Requires a reviewed J2 staging and cleanup sequence with continuous physical inhibition. |
| D08-i | BLOCKED | Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria. |
| D08-c | BLOCKED | Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria. |
| D08-n | BLOCKED | Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria. |
| D08-v | BLOCKED | Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria. |
| D08-A | BLOCKED | Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria. |
| D08-p | BLOCKED | Current evidence has no accepted J2 commissioning capture for this stage. Read-only and inhibited staged writes have different entry and completion criteria. |
| 2A-PERSISTENCE | BLOCKED | No controlled presave and post-repower pair establishes persistence of each configuration field. |
| D07-r | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D07-x | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D07-y | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D07-z | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D08-t | BLOCKED | Legacy timing capture remains outside this evidence window. Contemporary DREG3R and DREG4K cover their stated workloads without awarding legacy variant credit. |
| D08-b | BLOCKED | Requires the specific timed, watchdog or recovery stimulus and clean terminal evidence; burst reads alone do not exercise it. |
| D08-z | BLOCKED | Legacy timing capture remains outside this evidence window. Contemporary DREG3R and DREG4K cover their stated workloads without awarding legacy variant credit. |
| D08-u | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D08-AS | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D08-AT | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D08-AF | BLOCKED | RPDO/SYNC diagnostic can change a latent demand or logical state. Needs a separately reviewed inhibited setup and verified neutral exit. |
| D08-AR | BLOCKED | Inhibited intentional reset candidate is available. Pending correlated reset and post-watchdog evidence for this build. |
| D08-KA | BLOCKED | Legacy timing capture remains outside this evidence window. Contemporary DREG3R and DREG4K cover their stated workloads without awarding legacy variant credit. |
| D08-KP | BLOCKED | Legacy timing capture remains outside this evidence window. Contemporary DREG3R and DREG4K cover their stated workloads without awarding legacy variant credit. |
| D08-KT | BLOCKED | Requires the specific timed, watchdog or recovery stimulus and clean terminal evidence; burst reads alone do not exercise it. |
| D08-G | BLOCKED | Requires the specific timed, watchdog or recovery stimulus and clean terminal evidence; burst reads alone do not exercise it. |
| D08-GP | BLOCKED | Requires the specific timed, watchdog or recovery stimulus and clean terminal evidence; burst reads alone do not exercise it. |
| D08-RH | BLOCKED | Requires the specific timed, watchdog or recovery stimulus and clean terminal evidence; burst reads alone do not exercise it. |
| D08-x | BLOCKED | Fenced no-peer ACK diagnostic is available in the separate isolated scope. A new correlated capture is pending. |
| D08-y | BLOCKED | Fenced real-driver self-reception is available in the separate isolated scope. A new correlated capture is pending. |
| D13.01 | BLOCKED | No timed independent cutoff measurement and reset-latch observation for this fixture in the selected runs. |
| DREG4V-reversal | BLOCKED | Reviewed transport and calibrated travel required |
| DREG4V-continuous | BLOCKED | Reviewed transport and calibrated travel required |
| DREG4V-live | BLOCKED | Reviewed transport and calibrated travel required |
| D08-W | BLOCKED | Original WL-PANIC-01 motion lock; no automatic motion authorization |
| D08-W100 | BLOCKED | Original WL-PANIC-01 motion lock; no automatic motion authorization |
| D08-WV | BLOCKED | Original WL-PANIC-01 motion lock; no automatic motion authorization |
| D08-WC | BLOCKED | Original WL-PANIC-01 motion lock; no automatic motion authorization |
| D08-WL | BLOCKED | Original WL-PANIC-01 motion lock; no automatic motion authorization |
| D08-WA | BLOCKED | Original WL-PANIC-01 motion lock; no automatic motion authorization |
| D06-m | BLOCKED | Missing released J2 travel, command/feedback calibration, control sequence and verified stop profile. |
| D07-m | BLOCKED | Missing released J2 travel, command/feedback calibration, control sequence and verified stop profile. |
| D08-m | BLOCKED | Missing released J2 travel, command/feedback calibration, control sequence and verified stop profile. |
| D11 | BLOCKED | Missing released J2 travel, command/feedback calibration, control sequence and verified stop profile. |
| D12 | BLOCKED | Missing released J2 travel, command/feedback calibration, control sequence and verified stop profile. |
| PHYSICAL-CALIBRATION | BLOCKED | Missing independently measured direction, scale, calibrated travel and reviewed stop limits |
| PHYSICAL-500HZ-POSITION | BLOCKED | Needs released position profile, changed-target/SYNC qualification in motion, and transport fault containment |
| PHYSICAL-RESTART-INHIBIT | BLOCKED | Separate isolated reset/watchdog containment and independently observed no-restart evidence required |
| PHYSICAL-FAULT-STOP | BLOCKED | Separate isolated physical fault-stop fixture and independently measured stopping limits required |

### Additional diagnostic archive

| Test | Recorded verdict | Qualification interpretation |
|---|---|---|
| D08-x | PASS | No-peer ACK failure contained; actual moving ACK cause open |
| D08-y | PASS | Clean 12000-frame isolated self-reception; external arbitration not tested |
| D08-AR | FAIL | Startup NUL in log; firmware reported cache-only pass; evidence integrity and independent restart observation remain open |

## 6. Evidence provenance

- `qualification_J2_20261214T223810Z_7fce2b3a/report.json` and its referenced source folders (archive below).
- `J2_node2_20261214T210558Z`: Batch 1; `campaign_J2_batch2_20261214T215544Z_ffc68c2e` and `J2_node2_20261214T215633Z`: map/2B; `campaign_J2_batch2_20261214T222428Z_c8c4150e`, `J2_node2_20261214T222436Z`, `J2_node2_20261214T222708Z`: completed 2C.
- `campaign_J2_batch3_20261214T212552Z_1a6f72a9`: DREG3R; `campaign_J2_batch4_20261214T212804Z_08ee539c`: DREG4P/K/W.
- `campaign_J2_batch3_20261214T223251Z_4433642a`: DREG3X/Y isolated tests; `campaign_J2_batch3_20261214T223612Z_87a8e8a2`: DREG3A reset capture, original parser FAIL. Raw `.serial`, `.log`, reports and build evidence retained in `J2_Transport_Reset_Evidence.zip`.
- Latest consolidation/source fingerprint `6ae17d7bc856e72cd85b00478fe1b9816e6b466a9ef2ab865bf650f5af52b94c`; original earlier individual run revisions preserved in reports.
- `J2_CAN_Qualification.zip` — SHA-256 `83b37dd63d80a90c378db10025377c6883d213480a8eddbabc4c8c5115f6f335`
- `J2_Transport_Reset_Evidence.zip` — SHA-256 `ab12b22330ab16e9dcf3cc70e761ec17561bd90f2e28f08b4bd6012fc1928be2`

## Living-document status and update rule

**Full qualification: PARTIAL — communication campaign closed; motion deferred.** Update this file in place on every accepted or failed run, retaining original verdicts, exact evidence paths, revisions and production-code implications. Only change the full qualification status to CLOSED when all applicable release gates are satisfied or formally excluded with reviewed justification; a reduced-scope campaign closure is not full release. Do not duplicate raw ZIP captures in Git.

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

### J2 current discovery and 1000 ms consumer candidate (15 Dec 2026)
Operator D05-d: COMPLETE_READ_ONLY, HB05, 23/23 uploads and TX, zero TEC/REC/errors/drops/callback drops/error events. Node2, CW0002/SW0414/alarm0/requested1, producer1000 ms, consumer127/2000ms (007F07D0), actual0AF278AB, cache0, velocity0, current8, voltage2BEE, 6081=1500, 6083=100, velocity target0, gear32768/8192, SYNC0, RPDO4 502/type255, TPDO4 482/type255. Discovery did not read 2613 or 261D; D05 legacy transport printed tx_fence=0 despite build option. Operator requested consumer1000 ms (007F03E8), not producer change. DMODE1 J2/node2 configuration-only candidate: node-addressed uploads, a audit or r independently torque-isolated configuration; check observed clean baseline, shared electrical/profile checks, if necessary one CW0 download and three verified stationary disabled snapshots, one volatile consumer download if required, exact immediate readback and final disabled snapshot, strict J2 TX allowlist (uploads, one zero CW and one exact consumer download only), no HB restoration, NMT, motion, RPDO, SYNC or save. CMake admits J2 only for this image's isolated config/audit; J2 motion path unreachable. J1 motion behavior unchanged. Build and hardware validation pending; no claim that 1000 ms has been applied or persists across resets. J2 motion-specific qualification and other modes remain open.

### J2 1000 ms heartbeat consumer hardware PASS (15 Dec 2026)
DMODE1 configuration-only J2/node2 operator transcript: initial HB05, mode1, CW0002/SW0414, alarm0, PWM0202, SYNC0, cache0, velocity target0, actual183662773, velocity FFFF, producer1000, consumer007F07D0, limit7003, current16, voltage11246. One CW0 download and one volatile 1016:01 download, verified old007F07D0/new007F03E8, CW0000/PWM0000/enable0. COMPLETE_REGISTER_ONLY, disable_attempts1, consumer_attempts1, TX85, heartbeat TX0, quiet1, reasonNONE; TX fence85/85 fail0, error events/trace drops0, arbitration recovered0. Configuration readback and register-level disable verified; no movement, heartbeat restoration, NMT, SYNC, RPDO or persistent save. Keep independent physical torque isolation. Current limit7003 retained; no claim of calibrated motion/stop limits, physical torque removal or persistence across reset. The configuration-only image remains motion locked. Next requirement is a reviewed J2-specific motion profile and transport disposition; do not transfer J1 raw displacement or speed limits merely from node addressing or common register signatures.

### Shared functional mode campaign addressing refactor (15 Dec 2026)
Operator requests reuse of J1's exact Mode1/3/7 and disabled switching campaigns. Source changes 284a732, 8d7785b, 57889e6, 6a23aae, build 0295226: compute CAN identifiers from TEST_NODE; physical TEST_JOINT is independent. DMODE1/3/7 accept J1 or J2 functional candidates, DMODESW accepts assigned J1..J6 subject to existing disabled-entry/profile guards. J1 numerical parameters, motion sequences, timing, settling and acceptance criteria unchanged. J2 uses the same raw-count candidate envelope, not calibrated physical travel; local authorization still requires verified physical envelope, stopping reserve, independently reviewed containment of earlier moving CAN/driver faults, known clean command history and all existing isolation/entry checks. J2 prior configuration-only path retained as DMODE1CFG. Existing isolated Mode7 diagnostic images retain J1/node1 restrictions. No general fault recovery, no production qualification, no approved J3 motion profile. Build/hardware qualification pending.

### J2 shared Mode1 moving functional trial — interrupted by ACK error (15 Dec 2026)
Operator transcript after configurable-node refactor 018f432 (exact flashed HEAD not printed): HB05, requested1, CW0000/SW0414/PWM0/alarm0/SYNC0/cache0/velocity target0, actual183662767, idle0, producer1000, consumer007F03E8, limit7003, current8, voltage11246. Healthy disabled admission, isolated preparation, neutral reference183662767, step131072, 6081=100, 6083=1000. Enabled stationary and two complete absolute movements verified: target183793839 actual183793834 (5-count final error); return target183662767 actual183662750 (17-count final error). Third move toward183531695 interrupted after actual183654515, velocityFC0D, SW0037 at last printed sample. MODE1_ABORT TX armed1; D2D_BUS_ERROR t10893432 flags00000010 ack_err1, other error flags0. DMODE1_END STOPPED moves2/10, tx1242,hb57,disable_verified0,stop_attempted0,fault_cw0_readback0,TEC8 REC0 errors1 drops0 quiet1 reasonTX; fence1242/1242 fail0, event1/trace drops0, arbitration recovered0. Physical movement reported by operator context; independent stop/direction measurements not supplied. Node-addressing and two absolute movement/settling subcases functionally demonstrated, entire campaign FAIL/INCOMPLETE; relative and remaining absolute cases not run. Same ACK-error category as earlier W-CAN-01; exact failed frame and root cause not established, no ISR panic in this transcript. No automatic retry/rearm, no heartbeat restoration or SYNC from unknown terminal state. Independently establish physical safe condition with cutoff; assess moving electrical/transport fault and instrument exact failing frame before further energized trials. No J1 changes or production qualification.

### Mode1 post-fault entry and explicit recovery integration
Latest operator a audit and normal r attempt: two clean 16-upload sessions, HB04, mode1, CW002F/SW0037/alarm0020, PWM FD64/FE63, SYNC0, retained cache0AF078AF, actual183591657/659, velocity0/FFFF, producer1000, consumer007F03E8, limit3503, current8, voltage11246. BOOT_WATCHDOG_LOCKOUT is correct; no additional ACK event or verified physical disable. Source 3bc9c38 and b799ab8 reuse D07-X zero CW alarm-state operation as explicit Mode1 b, J2 only, continuous independently verified physical torque isolation; exact stopped SDO absolute signature, stable samples, at most one CW0 and three disabled readbacks incl PWM0, unchanged cache/profile, no HB restoration, target, PDO/SYNC, NMT, save or arm. This exact mode1/profile integration is new, not yet hardware qualified. Mode1 c reuses clean SDO shutdown watchdog restart checks with heartbeat transition and verified disabled readback, existing fresh neutral preparation and separate arm; only for independently established clean completed SDO history and pending clearance. Completion of b is not evidence of that history and does not authorize c. Normal r and ten-move campaign unchanged. Mode3/7 existing clean restart paths retained, mode switching not modified. Unknown/interrupted pending demand, root ACK source, physical fault containment and post-fault movement release remain open. Added host predicates, build and test execution pending. No automatic restart or production release.

### Mode1 extended rerun — clean CAN, final relative settling timeout (15 Dec 2026)
Operator terminal excerpt: moves9/10, TX7381, HB386, fence7381/7381 fail0, TEC0 REC0 errors0 drops0, error events/trace drops0, arbitration recovered0, quiet1. Last target183591703, actual183591664–665, residual38–39 counts versus existing32-count tolerance; SW0437 and velocity FFFF/0000/0001 in supplied samples. SETTLE_TIMEOUT armed1, stop_attempted1, fault_cw0_readback1, disable_verified0. Final relative return inferred from unchanged campaign order; full startup and earlier per-move logs absent, exact flashed commit and recovery selector not established. Nine completed movements reported; full campaign FAIL/INCOMPLETE. Clean transport during this run is strong positive regression evidence, not root-cause resolution of intermittent ACK failures. Fault CW0 readback successful, physical stop/PWM and full disable not established. Preserve existing tolerance and prior J1 PASS; no firmware change or rearm authorization. Review full motion log and vendor positioning accuracy/settling specification before deciding on joint-specific acceptance criterion.

### Mode1 J2 movement-settling tolerance adjustment
Operator requests relaxed functional endpoint acceptance after 38–39-count residual in final relative return, with target-reached status, stationary velocity and clean CAN. Commit 965375e changes J2 moving-target settling only to 48 raw counts; J1 retains 32. Stationary/disabled settling, travel/overshoot envelope, relative command bounds, final return guard, velocity/status checks, consecutive samples, deadlines, transport and fault lockout unchanged. Provisional engineering test threshold, not vendor accuracy or calibrated angular tolerance. Earlier 9/10 result remains incomplete; build and new hardware acceptance pending. Prior fault disable readback does not establish full stop or pending clearance.

### Mode1 J2 settling-time adjustment supersedes 48-count acceptance
Operator requests original accuracy and longer observation instead. Commit 356027f restores 32 raw counts for all settling checks, extends only J2 absolute and relative moving-target settling deadline from 12 s to 20 s; J1 remains 12 s. Overall session deadline 120 s, stationary windows, travel/overshoot, current/velocity/status, consecutive samples, transport and fault handling unchanged. Provisional observation budget, not evidence of rated holding duration. Prior final residual appeared stable at 38–39 counts, so extra time may not resolve the discrepancy. Build and hardware validation pending; earlier 9/10 result remains incomplete, no new movement authorization.

### J2 Mode1 extended campaign — functional PASS (15 Dec 2026)
Operator terminal transcript following 32-count restoration / 20s J2 moving-settle window (requested head e86ef84, exact flashed SHA not printed). COMPLETE_REVIEW_REQUIRED, moves10/10, TX5493, HB292, disable_verified1, stop_attempted0, fault_cw0_readback0, TEC0 REC0 errors0 drops0 quiet1 reasonNONE. Fence5493/5493 fail0; error events/trace drops0; arbitration recovered0. Last commanded target183591717 settled actual183591694 (23 counts); terminal stationary anchor183591695 actual183591720 (25 counts), reported peak26. Full absolute/relative campaign completion and normal register-level disable accepted; no repeat required for same functional scope. No evidence that the extended timeout was needed on this run, no causal claim of correction of prior steady-state discrepancy. Clean transport regression positive, intermittent ACK root cause not conclusively closed. Startup/recovery selector and full per-move log not supplied; independent physical direction/stop and post-fault pending-clearance evidence remain separate. Mode3 next after qualified entry; Mode7 and mode switching pending. No source or production release changes.

### J2 Mode3 extended campaign and clean-shutdown restart — functional PASS
Operator terminal excerpt: MODE3_RESTART_CONTINUATION communication1 prepared1 motion_complete1; COMPLETE_REVIEW_REQUIRED moves9/9 zero_stops7/7 TX4803 HB177 disable_verified1 stop_attempted0 fault_cw0_readback0 TEC0 REC0 errors0 drops0 quiet1 reasonNONE. Fence4803/4803 fail0, error events/trace drops0, arbitration recovered0. Final zero segment raw speed -1..3, delta3077 counts, settle372295us, 19 samples; disabled stationary check consecutive3 transients0 delta11. Accept full Mode3 functional movement and ordinary zero-demand stops with normal register-level disable, plus reported clean SDO-only restart continuation. Full entry/per-segment logs and exact flashed SHA not supplied; physical direction/speed/stop and independent containment remain separate. No repeat required for same functional scope. Mode7 and mode switching pending, intermittent ACK root cause not established. No firmware or production changes.

### J2 Mode7 extended 500Hz interpolation — functional PASS
Operator terminal excerpt: COMPLETE_REVIEW_REQUIRED cycles13500/13500 RPDO13500 SYNC13500 TX27804 HB309 disable_verified1 stop_attempted0 fault_cw0_readback0 pending0 TEC0 REC0 errors0 drops0 quiet1 reasonNONE. Reference183630170, actual min183613785 max183646569, peak previous-target error1395 within existing2048-count bound; final_hold_errors0. Last committed and staged command183630170, last TPDO actual183630180, pending0. Accept completed bidirectional functional interpolation campaign, nominal27s at 2ms per cycle, with normal register-level disable. Full entry/restart, timing extrema, fence counters, exact flashed SHA and physical direction/stop observations not supplied; no independent wire-timing or calibrated motion inference. No repeat required for identical functional scope. Mode switching remains pending. Intermittent ACK root cause and fault-recovery/physical containment qualification remain separate; no production release or source changes.

### J2 post-Mode7 switching entry audit and isolated clean handoff candidate
Operator DMODESW a: HB04 mode7 CW0000 SW0434 PWM0000 alarm0020 sync1 cache183630170 actual183630171 velocity0 current8 producer100 consumer007F07D0 limit3503 voltage11233. COMPLETE_READ_ONLY_ENTRY 39/39 clean uploads, zero mode/CW/HB/NMT/RPDO/SYNC writes, zero errors/drops, quiet1. Existing normal r blocks this watchdog profile. Commits 7e69109 and e521b6d add a distinct c path for J1/J2 only, independently qualified clean completed Mode7 history, pending clearance and continuous physical torque isolation required; stable exact disabled watchdog signature, restore heartbeat only, verify 05/7F and three healthy disabled snapshots retaining cache/SYNC/profile, then six unchanged requested-mode edges with fresh disabled readbacks, heartbeat service and no enable/target/RPDO/SYNC/NMT/reset. No recovery from interrupted streaming or unknown history. On completion heartbeat stops; no automatic rearm. Added 11 host predicate assertions, not executed here; ESP build/hardware pending. This is an isolated switching candidate, not proof that Mode7 pending buffers can be cleared after faults or that active mode handoff is qualified. Full shared recovery transport refactor remains open.

### J2 clean Mode7 watchdog handoff and requested-mode switching — functional PASS
Operator DMODESW c transcript following requested head 8c809a9 (exact flashed SHA not supplied). Entry HB04, mode7 CW0000 SW0434 PWM0000 alarm0020 SYNC1 cache183630170 actual183630171 velocity -1 current8, producer100 consumer007F07D0 limit3503 voltage11233. Heartbeat recovery HB05/alarm0000 with same CW/SW/PWM/cache/SYNC and actual, three verified healthy disabled observations; MODESW_RESTART_READY communication1 verified_disabled1 retained_sync1 pending_clearance=NOT_INFERRED. All six directed requested-mode edges 7->1->3->7->3->1->7 passed, CW0000 SW0434 PWM0000 alarm0, unchanged cache183630170 and actual183630171 (position_delta0), signed velocity -1..1, SYNC1 retained across every edge. COMPLETE_REQUESTED_MODE_SWITCH edges6/6 requests287 reads281 mode_write_attempts6 disable_write_attempts0 enable0 hb_tx3 nmt0 rpdo0 sync0, TX fence290/290 fail0, error events/trace drops0, arbitration recovered0, TEC0 REC0 errors0 drops0 quiet1 reasonNONE. Accept isolated clean completed Mode7 communication handoff and disabled requested-mode switching in tested profile; no repeat needed. J2 Modes1/3/7 and six disabled switching edges now functionally complete. Retained SYNC must be explicitly accounted for in production mode-specific initialization; no inference of active-mode handoff, physical torque removal, hidden pending-demand clearance or recovery after interrupted streaming. Heartbeat ends at session exit, watchdog may recur. Production commissioning, independent physical stop/containment, calibration and intermittent ACK root-cause disposition remain separate. No firmware changes.
