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
| TR00-RX | D04E existing no application TX, default timing, 10s | Report IDs, heartbeat states and counters; distinguish observable bus activity from silence. Controller normally acknowledges incoming frames (not true silent listen-only). | Completed observation; zero frames, peer state unverified |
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

## TR00-RX result — 2026-12-14

J2/node2, D04E, 1 Mbit/s, TX21/RX22, sample request0, fence0, retry0. 10 seconds, total=0 hb=0 pdo=0 other=0 invalid=0 errors=0. State0 TEC0 REC0 bus errors0 RX drops0, TX blocked NO, attempts0 successes0, callback/trace drops0, TX queue free4. No application TX. This confirms no observable frames at the ESP32 in this window, not physical bus voltage, drive power, NMT STOP, or healthy communication. With previous 100ms producer setting retained and active, ~100 heartbeat frames expected. Together with TR01 zero unrelated frames and first-request missing ACK, current incident prioritizes power/connection/transceiver/reference/motor CAN state. Prior D05-t ACK after 20 successful heartbeats and J4 intermittent errors remain separate valid evidence. No timing sweep or fence comparison until live traffic restored. Check setup with independent inhibition; deenergize before wiring changes. If no obvious setup problem, use independent listen-only scope/analyzer to establish actual bus traffic; verify supply and transceiver TX/RX levels. Do not restore controller heartbeat to force recovery. Repeat receive-only observation using same configuration, not blind active retry.

## Independent review disposition — 2026-12-14

User supplied independent source review (pre-latest pull). Evaluated against shared diagnostic backend, not a claim about production STM32 or separate timed path.

| Item | Disposition / required engineering action |
|---|---|
| RX drop permanently latches receive failure | Intentional diagnostic fail-closed criterion. Production should separate latched fault/command inhibit from ability to drain RX and maintain monitoring. Count and expose drops; never silently clear a missed feedback event. Test overflow and explicit recovery. |
| TX permanent lockout | Correct diagnostic first-error stop. Production needs explicit transport state, bounded error classes and supervised recovery; do not remove latch or retry every loop blindly. Pending TX must be reconciled before reuse. |
| 100ms blocking TX | Confirmed incompatible with 2ms cyclic deadline if used for real-time path. Define per-transaction absolute deadlines and single owner; timed backend separately exists. No unverified PDO fire-and-forget. |
| Global static TX frame and payload | Concurrency defect if multiple producers call directly; use single transport owner, immutable owned frame storage until completion. A stack-local frame without lifecycle guarantee is unsafe. Enforce callback identity and detect stale completion. |
| Single-entry completion queue | Appropriate for exactly one outstanding request; not inherently a deadlock. Multiple in-flight frames require matching completion IDs, ownership and measured capacity. Distinguish driver depth4 from callback queue depth1. |
| Hardware acceptance filters | Evaluate under realistic load; original ESP32 has limited mask/dual-filter expressiveness, not arbitrary exact CANopen whitelist. Preserve diagnostic accept-all mode and necessary EMCY, heartbeat, feedback and management frames. Filtering is not an ACK cure. |
| ISR workload | ESP-IDF receive-from-ISR API is required in RX callback; existing extraction, validation and bounded queue copy are broadly appropriate. Measure ISR latency and queue loss before redesign. Move application decoding to task. |
| RX queue32 | Size from measured burst rate and maximum service gap, not arbitrary 64/128. Instrument high-water, drops and latency; test both nominal and overflow. Larger queue alone can hide stale data. |
| SYNC jitter | One deadline-driven scheduler with ordered RPDO completion and SYNC release; do not bypass ownership guard or transmit SYNC before complete target set. CAN arbitration priority does not preempt a frame already on wire. |
| Heartbeat watchdog | Motor watchdog concerns received controller heartbeats, not directly ESP RX drops. Monitor per-node freshness and controller heartbeat scheduling separately. Inhibit motion on missing feedback. |
| Bus-off | State-change diagnostics; explicit controlled recovery using SDK API (twai_node_recover); validate pending frames, neutralization and independent rearm. Never auto-resume motion. |
| TX mailbox and retries | Submission success != ACK/complete. Record matching callback, error flags and counters; keep single-shot for diagnostic A/B. Evaluate deadline-aware retry only after classifying errors and ensuring command semantics; do not conceal failures. |

Reference: [ESP-IDF v6.1.1 TWAI guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html). Proposed future work: first a host-testable single-owner transport contract and fault-state policy, then ESP diagnostic implementation and separate timed-path qualification. No source changes authorized by this audit entry; no claims of fixes validated. Current immediate blocker is observed bus silence, not queue overflow or sustained timing.

### Interpretation correction — TR00-RX repeat, 2026-12-14
Second D04E 10s window reported total/hb/pdo/other/invalid/errors=0, all bus and diagnostic counters zero, application attempts0. Observation completed; traffic absent at the application receive interface, not a transport qualification FAIL by itself. Heartbeat producer100ms was read back in earlier D05-t and actual 04/7F heartbeats were observed then, but current NMT/controller state and retained producer configuration are unknown. TR01 active SDO missing ACK remains FAIL independently. No assumption that D04E issues requests or that a silent peer must be disconnected. Next discriminator: independently verify peer traffic with a suitable silent observer or vendor interface under inhibited conditions (only one active controller for active read-only queries); read 1017 and present status if communication available. Do not count D04E as proof of physical fault. No change to firmware or motion gates.

## TR02 — default timing, TX fence ON — 2026-12-14
J2/node2 standalone D02, request sample0, fence1, retry0. First 602#4064600000000000 failed: 0/1 TX and SDO, unrelated0; submit ESP_OK at1560579us, return1560781us, ACK error1560967us, matching unsuccessful callback1561023us, task return1561101us. State0 TEC8 REC0 bus errors1 RX drops0, TX blocked YES, callback/trace drops0. Fence before1 after0 fail0: pre-fence passed, post-fence not reached on unsuccessful callback. Same first-frame failure as TR01; no evidence that guard fixes ACK or that lifecycle reuse caused either failure. Peer availability unverified, prior two receive-only windows silent. TR02 FAIL for communication, fence comparison inconclusive. No motion or configuration writes. Do not run an exhaustive timing sweep on an unverified peer; one alternate sample-point read-only comparison may help distinguish reception timing, but absence of ACK at another setting does not establish hardware root cause. Verify physical measurements and peer availability if still silent. Exact tested SHA/ELF not supplied.

## TR03 — requested sample point 750 permill, fence OFF — 2026-12-14
J2/node2 standalone D02, 1 Mbit/s, TX21 RX22, sample requested750, fence0, retry0. First 602#4064600000000000 failed: 0/1 TX and SDO, unrelated0. Submit ESP_OK at2160511us, return2160726us, ACK error2160911us, matching unsuccessful callback2160975us, task return2161193us. State0 TEC8 REC0 bus errors1 RX drops0 TX blocked YES, callback/trace drops0. ACK flag0x10 only. Same first-frame failure as TR01/TR02; requested timing not independently measured. No evidence that this sample-point change fixes current failure, and no valid timing-margin comparison without verified active peer. Stop timing sweep; current failure may differ from historical intermittent failure on active bus. Independent source/SDK/driver review requested; preserve strict diagnostic gates, no heartbeat restoration or motor writes. Exact tested Git SHA/ELF not supplied.

## Independent review disposition and TR08 / DACK design — 2026-12-14

User supplied a second independent review. Accept the RX/ACK-detection-path hypothesis and separation of historical intermittent events from the current persistent first-frame failure. Neither is established as root cause. Correct two review assumptions: (1) Bosch CAN fault-confinement exception means an error-passive transmitter missing ACK and seeing no dominant bit in its passive error flag does not continue incrementing TEC merely for that ACK error; bus-off is not inevitable, and the proposed timing estimate is invalid. (2) Espressif TWAI loopback transmits on the physical bus as well as receiving its own frame; it is not a guaranteed internal-only loopback. SN65HVD230 RS high disables the driver but leaves the receiver active. Normal D04E acknowledges valid received frames; listen-only removes ACK participation and is not a like-for-like test on a two-node bus. Defer listen-only and synthetic loopback until an appropriate isolated setup is available.

References: [CAN fault confinement](https://esd.cs.ucr.edu/webres/can20.pdf), [ESP-IDF TWAI modes and frame ownership](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/twai.html), [TI SN65HVD230](https://www.ti.com/product/SN65HVD230).

TR08 / DACK: standalone J2/node2 only, same backend and baseline timing/retry settings, compile-time self-test flag enabled only for TEST=DACK. One explicit operator-authorized read-only SDO 602#4064600000000000, no heartbeat restoration, NMT, writes, SYNC, loopback or retries. Drain prior traffic, reject unexpected stale SDO, observe bounded response window even if TX callback fails. Log RX counts, matched response/abort, raw response, original TWAI counters and self-test mode. A valid matched response demonstrates bidirectional application communication at that moment, not normal-mode ACK reliability. Self-test TX success with no response is inconclusive; TX failure in self-test suggests another transmit/driver/physical issue but is not proof. Preserve previous failures; no normal qualification PASS from this test. Confirm supply and independent inhibition before probe. No automatic repeated run.

Changes: fbafdb9 DACK source; c920cbe backend opt-in flag; dd6357a build definition; cebd3af selector. Compile and hardware validation pending; no production changes. Use a dedicated build directory:
```powershell
git pull --ff-only; idf.py -B D:\gp-twai -DTEST=DACK -DTEST_JOINT=2 -DTEST_NODE=2 -DTWAI_DIAG_SAMPLE_PERMILL=0 -DTWAI_DIAG_TX_FENCE=OFF -p COM3 build flash monitor
```
Expected TWAI_ACK_PROBE,self_test=1,loopback=0,normal_ack_qualification=0. Enter r once only after setup confirmation. Record DACK_PROBE, DACK_RX, optional DACK_RESPONSE and TWAI counters. Stop after result. No further timing sweep.

## TR08 / DACK result — 2026-12-14
J2/node2, standalone DACK, 1Mbit/s GPIO21/22, self_test1 loopback0 normal_ack_qualification0, sample request0, fence0, retry0. One 602#4064600000000000 read-only request. Submit ESP_OK at10390179us, return10390378us, matching successful callback10390625us, task wait return10390680us. DACK probe start10390138us, return10390693us. Prior RX0/HB0, after RX0/HB0, RX error0, reply NONE. State0 TEC0 REC0 bus errors0 RX drops0, TX blocked NO, attempts1 successes1, callback/error trace drops0. Self-test transmission completed as configured without ACK requirement. No wire waveform, peer reception or bidirectional communication verified; no SDO response, no normal-mode qualification. Result: diagnostic completed, peer/path isolation inconclusive. Together with TR01-03 and TR00-RX, no evidence that more sample-point or lifecycle sweeps on unchanged setup will discriminate current failure. Next inspect actual motor supply and transceiver VCC/RS/reference without wiring changes, then isolated external loopback or independent waveform observation if available. For SN65HVD230, RS high disables driver while receiver remains active; do not assume breakout pin routing. No motor power cycle requested for voltage checks. Do not measure resistance on an energized bus. Do not send synthetic loopback frames on connected actuator bus; ESP32 TWAI loopback may transmit externally. Exact tested SHA/ELF not supplied. No production transport or firmware changes in this entry.

## TR09 / DACKL — matched self-reception probe
Operator confirms motor supply, transceiver supply, common ground and CANH/CANL setup checks correct; exact measured values and waveform not provided. RS is not exposed on breakout; no module modification requested. DACKL adds self-reception to the same single read-only SDO 602#4064600000000000, self-test1, loopback1, default sample point, retry0, no heartbeat restoration or writes. Unlike synthetic loopback, this uses only the reviewed read-only request on the existing inhibited J2 setup, with no rewiring or arbitrary frame. Counts exact own request echoes separately from independent motor responses. ESP32 self-reception relies on TX/RX signal path; a matched echo supports local path operation at that instant, but is not remote ACK or end-to-end validation. No echo warrants investigation of RX callback/driver and external transceiver path, not automatic conclusion of failed hardware. No further TX after one probe. [Espressif guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/twai.html). Changes 8978516, 9b1f951, 7fe85d9, b18ea7e. Build/hardware not yet validated. No production behavior changes.

## Physical setup correction and TR01R — 2026-12-14
Operator reported that the earlier termination check did not meet the approximately 60 ohm requirement and identified and corrected a defective wire. Exact resistance before/after, wire identity and waveform not supplied. This invalidates assuming unchanged healthy physical setup for TR01–TR03/TR08; retain their measured failures, but do not attribute them to TWAI code. TR09/DACKL deferred. Next TR01R: repeat original standalone D02 at default sample point, fence OFF, retry0, confirmed correct termination, rated supply and independent torque inhibition. Target 222/222 valid reads and all counters clean. A pass supports the physical fault hypothesis for the persistent J2 incident but does not independently prove the root cause of the earlier intermittent J2/J4 faults. No backend changes.

## TR01R — repaired wiring baseline PASS — 2026-12-14
Operator reported defective wire corrected, then ran standalone D02 baseline per requested command. Console excerpt Pasted text(20261214-174542).txt starts at READ28; initial configuration header and exact tested SHA/ELF not included. Final summary 111/111 position and 111/111 status, 222/222 matching successful TX completions, all timeout/abort/wrong/malformed/backend/alarm counts zero. State0 TEC0 REC0 bus errors0 RX drops0 TX blocked NO; diagnostic callback/error/trace drops0, queue free4. Unrelated frames311. Position observed latency min35 median9824 p99/max9828us; status min9797 median9822 p99/max9826us; software dequeue times, not wire latency. Visible position values 181947474–181947477, SW0414. D02 COMMUNICATION PASS; physical/reference laboratory acceptance pending. The corrected wiring is strongly supported as cause of persistent first-frame failure and receive silence; no timing or lifecycle modification required for recovery. Exact pre/post resistance not supplied; no claim that all historical intermittent J2/J4 errors or WL-PANIC-01 are resolved. TR09 deferred. Preserve TR01–03 and TR08 failures as observed on defective setup, not valid comparative backend qualifications. Next: matched D02 fence-on comparison on repaired setup (default timing, retry0), then decide whether separate timed lifecycle stress is warranted; no motion or configuration writes. No firmware changes in this entry.

## TR02R — repaired wiring, default sample point, fence ON — 2026-12-14
Operator console summary: 111/111 valid position, 111/111 status; all timeout/abort/wrong/malformed/backend/alarm counters0. State0 TEC0 REC0 bus errors0 RX drops0 TX blocked NO. Attempts222 successes222, callback/error/trace drops0, queue free4. Fence before222 after222 fail0. Unrelated RX329. Position latency min20 median9794 p99 9794 max9806us; status min9744 median9792 p99/max9793us; observed software latency, not wire latency. D02 COMMUNICATION PASS; laboratory acceptance pending physical/reference comparison. Combined repaired baseline TR01R+TR02R 444/444 valid reads with clean counters. Fence compatible with low-rate diagnostic traffic, no demonstrated causal prevention of historical ISR panic. No need to sweep sample points now that baseline is healthy. Resume interrupted regression only through its normal readiness gates; exact tested SHA/ELF and configuration header not supplied in excerpt. No firmware changes.

## D05-t retest after wiring repair — 2026-12-14
Operator supplied terminal excerpt: D05_STARTUP PASS; D05_PROFILE_END alarm_write0 recovery0 healthy_write0 alarm_return1 samples1 reason COMPLETE; D05_TERMINAL_RX PASS heartbeats29. ALARM_RETURN speed0 accel100 velocity target0 CW0000 SW0434 alarm0020 position0AD84C52. TWAI state0 TEC0 REC0 bus errors0 RX drops0 TX blocked NO; attempts220 successes220, callback/error/trace drops0 queue free4. No recurrence of earlier ACK failure in this run; aggregate TR01R+TR02R+D05 retest 664/664 successful transmissions (444 read-only, 220 mixed D05 traffic). Full D05_CONTROL_END and step evidence not supplied; do not mark six-step controlword/cache characterization PASS from tail alone. Logical controlword testing is not physical torque or motion qualification. No firmware change. Historical intermittent faults and ISR panic remain open.

## D05-t full register acceptance — 2026-12-14
Follow-up console evidence confirms BUFFERED_TRACE count593 overflow0; six control steps complete1 each: commanded/readback 0000/0000 SW0414, 0006/0006 SW0434, 0007/0007 SW0437, 000F/000F SW0437, 0002/0002 SW0434, 0000/0000 SW0434; step alarms0000. Cache raw0AD84C51 acknowledged, D05_CONTROL_END COMPLETE_REGISTER_ONLY steps6 cache_ack1 alarm_return1 reason NONE. Final CW0000 SW0434 alarm0020; terminal RX PASS heartbeats29; attempts220 successes220, zero errors/drops. D05-t standalone register-level PASS, closes prior tail-evidence gap. No physical torque, motion or stop qualification. Automated regression run manifest is not edited or retroactively marked passed; standalone evidence and runner results remain distinct.

## D08-t entry stop and mode1 read-only follow-up — 2026-12-14
After D05-t, D08-t stopped at 6060=1 (expected7); attempted0 valid0 late0, hb13, TPDO1/3 zero, attempts9 successes9, all CAN/error/drop counters0, TX unblocked. Legacy baseline short-circuits before reading 607A/6064, so printed cache/actual zero are unpopulated variables, not motor measurements. Classification BLOCKED_ENTRY, not timing or CAN failure. D08-t requires exact mode7 alarm baseline including RPDO4 type1 and 261C=0, whereas D05-t leaves mode1. Avoid mode writes/power cycle solely for transport stress. Added separate uppercase L selector for J2/node2, commit fb1b5cb. Original t baseline and all write/motion paths unchanged. L retains fixed identity, CW0 SW0434 alarm0020, HB100ms consumer127/2000ms, profile speed0 velocity target0, mode1, heartbeat/freshness/receive allowlist/deadline guards. Snapshot 1403:02,261C and 607A and require unchanged at each interburst check. Same 10x100 2ms alternating reads, no controller HB, NMT, PDO, SYNC or downloads. Distinct D08_L_END and D08_L_CONFIG; shared timing stats. No physical motion/streaming qualification. Build and hardware validation pending; no regression manifest changed.
