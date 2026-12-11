# AVATAR M CAN hardware verification
Baseline production revision: a84b235e0cc6f23c8c9b3992157853b94210b18b.
Reference: AVATAR M CANopen manual v1.6, catalogue July 2026. Tracker: [Motor Testing](https://docs.google.com/spreadsheets/d/1qWkT1-qarhgvgO4xDyINfiQd4TCtGEFTHb7IwXttxQk/edit).

## Method
Compare manual claims, vendor UI observations, real CAN frame captures and canonical production implementation. Record index/subindex, direction, COB-ID, DLC, payload, width, signedness, raw and physical values, response, persistence, firmware identity and conditions. PASS means the exact criterion was observed; timeout is not proof of unsupported access. Distinguish test harness success from production integration. Never use an unverified absolute target or bypass enable/stop gates. Motion tests require approved supply, fixture, brake and independent stop. All evidence below is from operator-pasted serial logs dated 2026-12-11, not independently captured by reviewer.

## Bench: M8025B, planned J2, node 2
ESP32 TWAI 1 Mbit/s, GPIO21 TX, GPIO22 RX, SN65HVD230. Initial 120 ohm bus corrected to 60 ohm by adding motor-end termination; initial D02 transmit failure (TEC 8, bus errors 1) resolved after correcting reversed CANH/CANL. Identity 1018:01=0x331, :02=1, :03=0x100, :04=0x237 (not verified unique serial).

## Test execution
| Test | Result | Evidence |
|---|---|---|
| D01 | PASS controller only | Backend ready, counters zero, TX not requested |
| D02 | PASS communication | 111/111 position + 111/111 status reads; zero errors, drops, aborts; 1397 unrelated frames discarded; max software-observed latency 9843 us (not wire latency) |
| D03 snapshot | PARTIAL | 29 valid reads, 6061 timeout at 50 and 250 ms, 2620 timeout at 50 ms; no bus errors |
| D03 PDO4 | PASS acquisition / configuration mismatch | 11/11 reads; RPDO4 type 255 instead of 1; TPDO4 mapping matches; functional behavior pending |
| D03 all PDO mappings | PASS acquisition | 43/43 reads; all 8 mappings acquired; TPDO3 differs from manual; timers and functional qualification pending |
| D04 passive | PASS producer observation / expected idle feedback absence | 15 heartbeats, 14 intervals; no TPDO4; missing-feedback detection at 3 s; loss/recovery pending |
| D04B | PASS configuration | RPDO4 transmission type 255→1; raw ACK and readback; mapping and baseline unchanged |
| D04C | PASS configuration | 16-bit producer write 1000→100 ms; 32-bit consumer same-value write; raw ACK/readback; passive period retest pending |
| D05–D12 | NOT RUN | Locked motion tests until safety, calibration and configuration gates are met |

## Verified read command catalog
All SDO requests use ID 0x602, DLC 8, 40 index-low index-high sub 00 00 00 00; responses ID 0x582, DLC 8. Observed expedited response specifiers 4F (1 byte), 4B (2), 43 (4). This contradicts the response-ID table on manual p16 (examples and p20 correctly imply 0x580+node).
| Object | Bytes | Observed raw | Manual page / note |
|---|---:|---|---|
| 6041:00 | 2 | 0x0414 | 15; noncanonical state |
| 6040:00 | 2 | 0x0002 | 15 |
| 260E:00 | 2 | 0 | 13 |
| 6064:00 | 4 | 142220863 initial D02 | 14; signed position scaling pending |
| 6060:00 | 1 | 1 | 15; requested mode only |
| 6061:00 | - | TIMEOUT | not listed; test in mode 7 before deciding fallback |
| 1000:00 | 4 | 0x20192 | 12 |
| 1018:01–04 | 4 each | 0x331,1,0x100,0x237 | 12 |
| 1005:00 | 4 | 0x80 | 12 |
| 1017:00 | 2 | 1000 | 12; actual period pending |
| 1016:00 | 1 | 1 | 12 |
| 1016:01 | 4 | 0x007F07D0 | 12; node 127, 2000 ms |
| 2600:00 | 2 | 0 | 12; vendor label Modbus enable |
| 2601:00 | 2 | 7 | 12; outside documented 0–1 range; do not infer enable state |
| 260A:00 | 2 | 32768 unsigned | 13 |
| 260B:00 | 2 | 8192 unsigned | 13 |
| 6081:00 | 4 | 1500 | 13; documented rpm, measured scaling pending |
| 6083:00 | 4 | 100 | 13; documented rpm/s |
| 60F9:01/02 | 2 each | 3000/10 | 13 |
| 60FB:01/02 | 2 each | 3000/3000 | 13 |
| 2615:00 | 2 | 2 | 14 |
| 2619:00 | 2 | 0 | 14 |
| 261C:00 | 2 | 0 | 14; internal sync setting distinct from RPDO4 transmission type |
| 261D:00 | 2 | 7003 | 15; vendor encoding requires review |
| 261F:00 | 4 | 0xFFFFFFFF | 8; limit meaning/activation pending |
| 2620:00 | - | TIMEOUT | 8; max limit, read access unresolved |

Raw examples: 602#4064600000000000 -> 582#436460003F1E7A08; 602#4041600000000000 -> 582#4B41600014040000. Unsolicited 182#4F1E7A081404 (6 bytes) and 382#4F1E7A0800000000 (8 bytes). TPDO3 differs from manual p24; vendor UI suggests position + velocity; width/order need mapping readback.

## Production discrepancies / open gates
- Boot requires 6061 readback of mode 7; timeout in mode 1 documented, do not silently bypass.
- Standard CiA402 decoder returns UNKNOWN for 0414; qualify vendor state transitions, not just fault bit.
- D03B raw SDO readback confirms RPDO4 type FF despite manual p22 default 1. Explicit startup write and readback gate needed; actual latching remains to be qualified.
- TPDO4 parser accepts DLC >=6; actual DLC and malformed rejection pending.
- Position scaling 32768 units/motor revolution assumption needs measured target and feedback scaling, direction and zero per joint.
- 2601 readback 7 vs documented 0–1: resolve before using as safety criterion.
- 500 Hz timing, NMT, heartbeat loss/recovery, SDO writes, PDO behavior, brake and motion safety not qualified by these read tests.

## Remaining audit coverage
Read and write widths/ACK/abort, object access and ranges (avoid destructive writes), all RPDO/TPDO mapping and actual wire layouts, event timers, SYNC latching and persistence, NMT states, heartbeat timing/watchdog, modes 1/3/6/7 where mechanically safe and applicable, motion scaling, enable/disable/stop/fault recovery, bounded single-axis timing and six-axis integration. Separate reference-only commands from production requirements. Record exact observed frames and test conditions in dated evidence files as available. No blanket write sweep.

## D03B — production PDO4 mapping evidence (2026-12-11)
Test source revision e3626285cb5080b733c0c4199ad8ecead2811593; M8025B J2 node 2, 1 Mbit/s. Read-only; no NMT, SDO writes, RPDO or SYNC. All 11 SDO reads valid, zero TEC/REC/bus errors/RX drops, TX unblocked. 45 unsolicited TPDO frames observed, 32 logged. Status 0414, alarm 0. Operator-provided monitor capture.

| OD | Read response data (ID 582, DLC 8) | Actual | Manual expectation | Verdict |
|---|---|---|---|---|
| 1603:00 | 4F03160001000000 | 1 | 1 | PASS |
| 1603:01 | 4303160120007A60 | 607A0020 | 607A0020 | PASS |
| 1403:01 | 4303140102050000 | 502 | 502 | PASS |
| 1403:02 | 4F031402FF000000 | 255 | 1 | CONFIGURATION MISMATCH (capability not failed) |
| 1A03:00 | 4F031A0002000000 | 2 | 2 | PASS |
| 1A03:01 | 43031A0120006460 | 60640020 | 60640020 | PASS |
| 1A03:02 | 43031A0210004160 | 60410010 | 60410010 | PASS |
| 1803:01 | 4303180182040000 | 482 | 482 | PASS |
| 1803:02 | 4F031802FF000000 | 255 | 255 | PASS |

RPDO4 mapped length 32 bits; TPDO4 mapped length 48 bits. No actual RPDO4 or TPDO4 data frame exchanged in this test; wire codec, feedback timing, SYNC application and persistence remain unverified. 255 is unsigned for transmission type; the generic signed column showing -1 is not the semantic value. Firmware action: add explicit 1403:02 configuration and verified readback before allowing synchronized targets, subject to safe write/behavior tests. Next: reset ESP32 and run D03 command a for all PDO mappings; no motor power cycle required for this read-only run with motion independently inhibited. PDO timers and remaining OD reads separately pending.

## D03C — complete PDO mapping readback (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, same test source as D03B. 43/43 valid SDO reads, 114 unsolicited TPDOs (32 logged), TEC/REC/bus errors/RX drops all 0. Operator log; no writes or motion commands. Status 0414, alarm 0.

| PDO | COB-ID | Ordered mapping words | Mapped bytes | Transmission type | Comparison |
|---|---|---|---:|---:|---|
| RPDO1 | 202 | 60400010, 60600008, 607A0020 | 7 | 255 | Manual matches |
| RPDO2 | 302 | 607A0020, 60810020 | 8 | 255 | Manual matches |
| RPDO3 | 402 | 60400010, 60600008, 60FF0020 | 7 | 255 | Manual matches |
| RPDO4 | 502 | 607A0020 | 4 | 255 | Config differs from documented default 1; capability pending |
| TPDO1 | 182 | 60640020, 60410010 | 6 | 255 | Manual matches |
| TPDO2 | 282 | 60640020, 60410010 | 6 | 255 | Manual matches |
| TPDO3 | 382 | 60640020, 606C0020 | 8 | 255 | Manual p24 differs: actual position + 32-bit velocity, not velocity + statusword |
| TPDO4 | 482 | 60640020, 60410010 | 6 | 255 | Manual matches |

Raw evidence: 602#40021A0100000000 -> 582#43021A0120006460; 602#40021A0200000000 -> 582#43021A0220006C60. Unsolicited 382#331E7A0800000000 (DLC8; mapped position 0x087A1E33, velocity raw zero), 182#331E7A081404 (DLC6; same position, status 0414). Independent moving-speed signedness/scaling and SDO velocity width remain pending. Manual p24 mapping table and DLC examples are also internally inconsistent. All 8 PDO COB-IDs and ordered mapped widths verified, not all actual command/feedback exchanges. No evidence of a defective actuator. RPDO4 configuration may be writable; ESP32 ACK/readback and actual synchronization still pending. D03 core mapping acquisition complete; remaining optional snapshot objects and PDO timers deferred, not passed. Next D04 passive heartbeat/feedback observation, with no expectation that TPDO4 is periodic at idle. No motion authorized.

## D04 — passive heartbeat and feedback supervision (2026-12-11)
M8025B node 2. Readback 1017:00=1000 ms, 1016:00=1, 1016:01=007F07D0 (monitored node 127, 2000 ms). TPDO4 ID 482 and mappings 60640020,60410010 reconfirmed. 15 seconds observation: 15 valid heartbeats (all state 05), 14 interarrival intervals, min 990000 us, mean 999285 us, max 1000000 us. No heartbeat timeout at diagnostic threshold 1500 ms, no malformed frames, no CAN errors or drops. No TPDO4 received in idle; controller diagnostic feedback timeout fired at 3 seconds, mask 02 retained. No actual motor fault inferred; no RPDO/SYNC/heartbeat TX, so this is consistent with command-triggered TPDO4 (manual p24), not proof of its response trigger. The observed timestamps are software dequeue times, not on-wire jitter. Zero-filled position/status on AGE lines are uninitialized feedback placeholders, not motor measurements. Actual heartbeat loss/return and motor watchdog stopping not tested. Production 100 ms producer and 300 ms timeout remain unqualified.

Next D04B: guarded 8-bit SDO write of 1403:02=1 (node 2 only), verify baseline status/controlword/mode/alarm and RPDO4 mapping before write, capture exact ACK and readback, recheck baseline. No save, enable, target, mode, NMT or SYNC commands. Independent motion inhibition, correct supply, fixture, brake and independent stop required; current supply approval remains unverified. No retries on ambiguity; verify state independently. D05 remains locked; do not arm until its prerequisites are established. D04B source added at 3ef29a1, registered at 96334cf; compilation/physical result pending.

## D04B — RPDO4 configuration write (2026-12-11)
M8025B J2 node 2, 1 Mbit/s. Operator monitor log; source added 3ef29a1, CMake registration 96334cf. Pre/post: 2615=2, 6040=0002, 6041=0414, 260E=0, 6060=1, 1603:00=1, 1603:01=607A0020, 1403:01=502. All 18 reads and one write acknowledgment successful; TEC/REC/bus errors/RX drops 0, TX not blocked. Exact DLC8 frames:

| Operation | CAN ID | Payload |
|---|---|---|
| Initial upload | 602 | 4003140200000000 |
| Before | 582 | 4F031402FF000000 |
| Download type 1 | 602 | 2F03140201000000 |
| Write ACK | 582 | 6003140200000000 |
| Readback upload | 602 | 4003140200000000 |
| After | 582 | 4F03140201000000 |

PASS: expedited 8-bit SDO write and matching ACK, RPDO4 type configuration 255 to 1, unchanged mapped target and COB-ID, no change in observed status/controlword/mode/alarm. No target, enable, SYNC, NMT or save sent. The earlier default comparison mismatch is a configuration finding, not a motor capability failure. Previous general-save/restart persistence mismatch remains open; no new power cycle performed. Functional SYNC latching, production BOOT enforcement and motion safety remain unqualified. Initial cancelled confirmation sent no commands. Initial local Git pull conflict prevented D04B build; stale D01 was flashed before correction; subsequent D04B output verified correct target. Next: qualify non-motion 16-bit and 32-bit SDO configuration writes, NMT and heartbeat separately before locked motion tests. No motion authorized.

## D04C — 16-bit and 32-bit heartbeat configuration (2026-12-11)
M8025B J2 node 2, 1 Mbit/s. Operator monitor log; test registered at 531c0367665496fab713a535a5852ec2c66d0a85. All 16 uploads and two download acknowledgments successful; TEC/REC/bus errors/RX drops zero, TX unblocked. Exact DLC8 frames:

| Operation | CAN ID | Payload |
|---|---|---|
| Consumer 32-bit download | 602 | 23161001D0077F00 |
| Matching ACK | 582 | 6016100100000000 |
| Consumer upload | 602 | 4016100100000000 |
| Consumer readback | 582 | 43161001D0077F00 |
| Producer 16-bit download | 602 | 2B17100064000000 |
| Matching ACK | 582 | 6017100000000000 |
| Producer upload | 602 | 4017100000000000 |
| Producer readback | 582 | 4B17100064000000 |

PASS: u32 same-value download accepted and readback preserved (1016:01=007F07D0; node 127, timeout 2000 ms); u16 download accepted and readback changed 1017:00 from 1000 to 100 ms. D04B RPDO4 type 1 retained across ESP32 firmware change (no motor power cycle); 6040=0002, 6041=0414, 260E=0 unchanged. With D04B, all three expedited download widths and corresponding ACK formats physically verified using the test protocol component. All three upload widths previously verified. This is not exhaustive production master validation, malformed-response testing or proof that a different u32 value takes effect. No save, motion, NMT, controller heartbeat or SYNC sent. Next: D04 passive at node 2, heartbeat timeout 300 ms, feedback timeout 3000 ms, duration 10 s, r. Verify actual 100 ms heartbeat with software dequeue timestamps and no heartbeat loss; idle TPDO4 absence expected. Motor watchdog behavior, persistence and synchronized execution pending. No motion authorized.

## D04 — 100 ms production heartbeat retest (2026-12-11)
M8025B J2 node 2, 1 Mbit/s. D04C configuration retained across ESP32 reflash: 1017:00=100 ms, 1016:01=007F07D0 (node 127, 2000 ms). Passive observation 10 s; diagnostic controller heartbeat timeout 300 ms, feedback timeout 3000 ms. Received 100 valid heartbeats, 99 intervals min/mean/max all 100000 us (software dequeue timestamps), state 05 throughout, no malformed frames or heartbeat losses, TEC/REC/bus errors/RX drops zero, TX unblocked. No TPDO4 received without commands; diagnostic timeout at 3 s and latch 02 retained. PASS producer configuration and observed cadence; no on-wire jitter bound, no actual heartbeat loss/return, consumer watchdog, persistence or cyclic feedback qualification. No movement, NMT, RPDO, controller heartbeat or SYNC transmitted. Next qualify remaining non-motion read-only OD exceptions and NMT state transitions before guarded motion tests. No motion authorization.

## D03D — supplemental OD acquisition (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, test source cbb4784cde753f5abb4ff11e8891a58385c63b15. Nine valid uploads (including status/alarm), no aborts or timeouts, TEC/REC/bus errors/RX drops zero, TX unblocked; 40 unsolicited TPDOs (32 logged). All DLC8 replies on 582:

| OD | SDO reply payload | Width (bits) | Raw value |
|---|---|---:|---:|
| 606C:00 | 4B6C600001000000 | 16 | 1 |
| 6078:00 | 4B78600010000000 | 16 | 16 |
| 6079:00 | 4B796000EE260000 | 16 | 9966 |
| 2612:00 | 4B12260016000000 | 16 | 22 |
| 2613:00 | 4B1326002C010000 | 16 | 300 |
| 607A:00 | 437A600000000000 | 32 | 0 |
| 60FF:00 | 43FF600000000000 | 32 | 0 |

606C expedited SDO is 16-bit whereas verified TPDO3 mapping is 606C0020 (32-bit). Example TPDO3 382#3B1E7A0800000000 and SDO velocity raw 1 are not simultaneous; signedness/scale and extension behavior at nonzero speed remain unqualified. 607A target zero while observed TPDO1 position 0x087A1E3B (142220859); do not assume zero is neutral or enable with stale target. Status 0414, alarm 0. Voltage raw 9966 is not an independent supply measurement and cannot clear the electrical safety gate. Acquisition PASS; engineering-unit scaling, writes to targets, PDO timers, 6061 and 2620 exceptions, malformed/abort handling and functional tests pending. No motion authorized. Next isolate read-only PDO communication timer probes, before NMT transitions or enable.

## D03E — TPDO4 timer readback (2026-12-11)
M8025B J2 node 2, 1 Mbit/s; test revision f66c70de2da893fe9f1c6e493c78ae898664fa02. Two independent read-only runs, each 3 valid uploads (status, alarm, timer), zero TEC/REC/bus errors/RX drops; status 0414, alarm 0. Exact DLC8 frames:

| OD | Request 602 | Reply 582 | Width | Value |
|---|---|---|---|---|
| 1803:03 inhibit time | 4003180300000000 | 4B03180300000000 | 16 bits | 0 |
| 1803:05 event timer | 4003180500000000 | 4B03180500000000 | 16 bits | 0 |

Both timer objects readable. Zero event timer is consistent with no periodic idle TPDO4 in D04; exact response trigger remains unverified. No timer writes performed or recommended at this stage. TPDO1/3 observed approximately every 100 ms in both runs; no TPDO4 observed. No motion commands. Remaining read-only exceptions 6061 and 2620, malformed/abort handling, non-production PDO timers and functional qualification remain open. Next qualify NMT pre-operational and stop state transitions independently of motion, with explicit independent inhibition and no automatic restart.

## D04D — NMT pre-operational and stopped transitions (2026-12-11)
M8025B J2 node 2, 1 Mbit/s; test registered at 5073615f02d7b27554f903153d1ce451d046b0bb. Baseline 7/7 uploads: 2615=2, 6040=0002, 6041=0414, 260E=0, 6060=1, 1017=100 ms, 1403:02=1. In 1.5 s operational observation: 15 heartbeats 702#05 and 30 unsolicited TPDOs. NMT 000 DLC2 8002 sent; first 702#7F observed 1031 us after TX request (software timestamps), 16 consecutive pre-op heartbeats and zero unsolicited TPDOs; same 7/7 uploads valid in pre-op. PASS observed pre-operational transition and SDO availability; absence of unsolicited PDOs does not independently prove RPDO gating. NMT 000 DLC2 0202 sent; backend completed TX, but no heartbeat or TPDO observed in next 1.5 s. Expected stopped heartbeat 04 unconfirmed; no SDO probe after stop. CAN counters zero, error-active, TX not blocked. This is an unresolved behavior difference, not proven actuator failure or proof of state 04. No NMT Start/reset, enable, SYNC or targets sent. Do not infer torque removal from NMT stop. Next passive receive-only application observation for 10 s without actuator power cycle or NMT commands; if silent, retain state as unknown and investigate documented recovery under approved independent inhibition. No motion authorized.

## F06 — NMT discrepancy closure checklist (added 2026-12-11)
Track in Google Sheet tabs 02 Command checks, 05 Joint verification and finding F06. Each item has its own evidence and verdict per physical actuator; do not close F06 merely because communication returns. D04D establishes pre-op heartbeat/SDO availability and unsolicited PDO suppression; stopped heartbeat remains unknown. The manual p29/p31 interpretations in the existing finding require reconciliation with the exact manual or manufacturer confirmation.

| Check ID | Follow-up | Acceptance / evidence | Initial status |
|---|---|---|---|
| C06.06 | D04E passive post-stop capture | 10 s, no application TX; raw frame counts, state bytes, CAN counters; distinguish observed silence from proven stopped state | NOT RUN |
| C06.07 | Stopped-state SDO access | One bounded known read after passive capture; record reply, explicit abort or timeout; no retries or writes; compare with documented behavior | NOT RUN |
| C06.08 | Recovery from silent stop to pre-op | Under independent inhibition and approved supply/fixture, single node-addressed pre-op command; capture heartbeat 7F and known SDO read; no automatic start/enable | NOT RUN |
| C06.09 | Repeatability of stop/recovery | Repeat guarded pre-op/stop/recovery, record silence duration, state, transport counters, and configuration before/after; no reset or automatic start | NOT RUN |
| C06.10 | Stale-target and output isolation across NMT recovery | Mock first, then approved independent-inhibition bench; verify stale demands cannot be applied, safe reinitialization and no unintended restart; do not send targets until separately approved | BLOCKED |
| C07.07 | Distinguish stopped/silent/alarm states in production | Host replay of 05, 7F, 04, missing heartbeat, boot 00 and confirmed alarm evidence; all non-ready/ambiguous states deny motion, no automatic re-arm; validate against physical evidence | NOT RUN |

Existing required parent checks remain open: C06.01 reset communication and boot-up/state/configuration persistence; C06.02 explicit NMT Start with guarded neutral target and independent inhibition; C06.03 incoming PDO rejection in pre-op (outgoing PDO suppression already observed); C06.04 stopped communication gating; C07.05 heartbeat state/alarm interpretation; C17.01 controller heartbeat loss and measured motor response. C16.01/02/03 production commissioning, explicit PDO config and no stale targets remain open. No new powered movement until safety gate C15.03 cleared; NMT Stop is not a safety stop. Do not issue reset/start or target commands simply to resolve silence. D04E is implemented (1f09c3e), other new cases are planned, not yet implemented or run. F06 closure requires evidence-backed vendor behavior, documented recovery, production fail-closed regression and per-model applicability; carry unresolved items into release review.

Other deferred issues remain explicitly open: 6061 timeout in mode 1 (retest safely in mode 7, C04.03/C09.02); 2620 timeout and OD access/abort behavior (C02.04/C04.04); nonproduction PDO timers; TPDO3 width/sign/scale (F02); actual RPDO4/SYNC/TPDO4 behavior and persistence (F01/C12/C15); target neutralization and noncanonical status decoder (C08/C16); voltage/fixture/brake approval (F07). No blanket PASS for partial evidence.

## D04E — passive post-stop observation (2026-12-11)
M8025B J2 node 2, 1 Mbit/s; registered at 1f09c3e118beecbf320a80faa2e9566045cc18c3. Ten-second capture after D04D NMT Stop: total=0, hb=0, pdo=0, other=0, invalid=0, errors=0; TEC/REC/bus errors/RX drops all zero, TX not blocked. C06.06 PASS observation criterion only. No application TX, no SDO or NMT. Quiet bus is not proof of connectivity or state 04; cannot infer physical stop, torque inhibition or device failure. F06 remains IN REVIEW. C06.07 next: single 6041:00 read while preserving current state and independent inhibition, record backend TX outcome and valid SDO/abort/no-response; no retry, no writes, no state transition. If TX itself fails, distinguish transport failure from application-level timeout; do not retry blindly.

## D04F — bounded post-stop SDO probe (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, source registered at 1793137. After D04D NMT Stop and D04E passive silence, a 200 ms silent precheck passed; one 602 DLC8 4041600000000000 request sent, backend TX completion observed 891 us after software request timestamp. No reply or abort in 250 ms observation. TEC/REC/bus errors/RX drops zero, TX not blocked. C06.07 PASS characterization: no SDO response after Stop under tested conditions, not proof of state 04 or normative compliance. No retry, writes, NMT, target or SYNC. F06 remains IN REVIEW. C06.08 next: guarded single 000 DLC2 8002 NMT Pre-operational from silent baseline, observe 702#7F and known SDO read, check retained configuration and baseline control/status/alarm; no automatic Start/reset/enable. No motion authorized.

## D04G — guarded pre-operational recovery (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, registered at fea58ed9c503ec6b0404818c15a64616de26cc5b. 300 ms silent precheck passed. Single NMT 000 DLC2 8002 transmitted; first 702#7F observed 1133 us after software TX request (247 us after backend TX completion), 16 consecutive 7F heartbeats, zero TPDOs in 1.5 s. Twelve valid SDO reads confirm retained node=2, 6040=0002, 6041=0414, alarm=0, mode=1, producer=100 ms, 1403:02=1, 1016 count=1 and consumer=007F07D0, 1603 count=1 and map=607A0020, 1403:01=502. All CAN error/drop counters zero. C06.08 PASS; node left pre-operational. No reset, start, enable, target, save or SYNC. C06.06/.07/.08 now PASS; F06 remains IN REVIEW pending repeatability, stopped-state interpretation, stale-target isolation and production classification. Software timestamps not physical latency bounds. Next C06.09: three guarded pre-op -> Stop -> passive silence + bounded status read -> pre-op cycles, verify configuration each cycle; independent inhibition required, no automatic restart or NMT Start. A silent bus alone does not prove torque inhibition or state 04.

## D04H — NMT Stop/recovery repeatability (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, test registered at fda2ac931a48709b95178473179c106632b29718. Operator log: CYCLE 1/2/3 PASS, each 000#0202 followed by 1.5 s silence and one 602#4041600000000000 read with TX completion and no response within 250 ms; then 000#8002, 16 consecutive 702#7F heartbeats per recovery and no unsolicited TPDO. Initial pre-op 15 heartbeats. All 48 baseline uploads valid (12 before first cycle, 12 after each recovery), unchanged node 2, 6040=2, 6041=0414, alarm 0, mode 1, producer 100 ms, consumer 007F07D0, RPDO4 type 1, map 607A0020, ID 502. Software request-to-first-7F times 528, 552, 514 us; mean 531.3 us, not a physical latency bound. TEC/REC/bus errors/RX drops zero, TX not blocked. C06.09 PASS. Left pre-op, no NMT Start/reset, writes, targets or SYNC. F06 remains IN REVIEW: state 04 never observed, production fail-closed classification, incoming PDO gating and stale target isolation still pending. Behavior established for this physical unit only. Next use pre-op state for isolated read-only 6061 and 2620 re-probes; record whether prior mode-1 operational timeouts persist. No motion authorization.

## D03F — isolated mode-display re-probe and unexpected selection (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, test revision 7b301d9. First run: 6041=0414 and 260E=0 valid; 602#4061600000000000 transmitted, no 6061 reply within 50 ms, zero CAN errors. Prior timeout at 250 ms remains relevant. Second run: 6041 and 260E valid; actual request 602#406C600000000000, response 582#4B6C6000FFFFFFFF, expedited width 16 bits, raw FFFF interpreted signed -1. The unused bytes are also FF; do not treat them as a 32-bit SDO value. Unsolicited TPDO3 velocity bytes were zero in non-simultaneous idle samples. This does not establish signed moving-speed scaling. 2620 was NOT tested in this second run. Source inspection confirms m maps to 6061, lowercase l to 2620 and digit 1 to 606C; actual entered character is unknown. Both runs showed unsolicited TPDO1/3, unlike D04H pre-op observations; NMT state was not explicitly captured and cannot be assumed pre-op. No state command issued by D03. Investigate state before further mode/limit conclusions. C04.03 remains BLOCKED; 2620 and TPDO3 follow-ups remain open. Next: unambiguous full-word selectors, passive node heartbeat capture before reads, and explicit selected OD printout. No writes or motion authorized.

## D03F corrected selectors and intervening cold restart (2026-12-11)
Operator confirms actuator supply was removed and restored between D04H and subsequent D03 runs. Thus the change from pre-op to operational is consistent with cold startup, not evidence of spontaneous state change. D03 revision c4d99bf confirmed node 2 heartbeat 702#05 in both runs and consecutive observed heartbeat timestamps spaced 1000000 us (one interval per run); 1000 ms producer configuration suspected, not yet read back. Both statusword 0414 and alarm 0 reads succeeded. Exact requests 602#4020260000000000 (2620:00) and 602#4061600000000000 (6061:00) transmitted with no response or abort within 50 ms; all CAN error counters zero. Previous operational 6061 timeout at 250 ms also recorded. C04.03 remains BLOCKED, 2620 position limit unverified; no inference that either object is unsupported in all states/modes. Next cold-start read-only configuration snapshot of node, mode, control/status/alarm, 1017, 1016, RPDO4 and TPDO4 config before any writes. No save occurred in D04B/C; distinguish volatile changes from saved settings. Check startup enforcement of both heartbeat and RPDO4 type. No motion authorized.

## D03G — cold-start configuration readback (2026-12-11)
M8025B J2 node 2 at 1 Mbit/s; source 08719c7. Operator-confirmed power cycle after D04H; no saves during D04B/C. 17/17 SDO uploads valid, 108 unsolicited TPDOs (32 logged), five heartbeats 702#05 separated by 1000000 us in software timestamps; CAN counters all zero. Exact cold-start readbacks:

| OD | DLC8 reply on 582 | Value after power cycle | Previous value |
|---|---|---|---|
| 2615:00 | 4B15260002000000 | 2 | 2 |
| 6040:00 | 4B40600002000000 | 2 | 2 |
| 6041:00 | 4B41600014040000 | 0414 | 0414 |
| 260E:00 | 4B0E260000000000 | 0 | 0 |
| 6060:00 | 4F60600001000000 | 1 | 1 |
| 1017:00 | 4B171000E8030000 | 1000 ms | 100 ms |
| 1016:00 | 4F16100001000000 | 1 | 1 |
| 1016:01 | 43161001D0077F00 | 007F07D0 | 007F07D0 |
| 1603:00 | 4F03160001000000 | 1 | 1 |
| 1603:01 | 4303160120007A60 | 607A0020 | 607A0020 |
| 1403:01 | 4303140102050000 | 502 | 502 |
| 1403:02 | 4F031402FF000000 | 255 (unsigned) | 1 |
| 1A03:00 | 4F031A0002000000 | 2 | 2 |
| 1A03:01 | 43031A0120006460 | 60640020 | 60640020 |
| 1A03:02 | 43031A0210004160 | 60410010 | 60410010 |
| 1803:01 | 4303180182040000 | 482 | 482 |
| 1803:02 | 4F031802FF000000 | 255 | 255 |

C15.04 PASS characterization: observed volatile 1017=100 and 1403:02=1 reverted to prior stored values; node and mappings retained. This does not prove factory defaults or that an explicit vendor save cannot retain these settings. Historical C15.02 saved-persistence mismatch remains. C16.02 commissioning must configure and verify 1403:02=1 and required TPDO4 mapping; verify 1017=100 ms and consumer requirements before declaring readiness. Do not interpret unsigned type FF as signed -1. NMT operational after power cycle does not imply drive readiness. F01/F10 open for production enforcement and watchdog validation. Next: reconcile mode-display and maximum-limit timeouts in verified pre-op, using one bounded guarded NMT pre-op transition and two isolated read probes. No NMT Start/reset, enable, target, writes or SYNC. No motion authorized.

## D04I — verified pre-operational OD exception characterization (2026-12-11)
M8025B J2 node 2, 1 Mbit/s, test registered at 1f448dea51040057407170e2ec31606a5ced5f2b. Initial operational: three 702#05 heartbeats, 70 unsolicited PDOs in 3.5 s, seven valid baseline reads (node 2, 6040=2, 6041=0414, 260E=0, 6060=1, 1017=1000, 1403:02=FF). NMT 000#8002 sent once; four consecutive 702#7F, zero PDOs; same seven baseline reads successful. 602#4061600000000000 (6061) and 602#4020260000000000 (2620) each transmitted and no reply/abort within 250 ms in verified pre-op. Known 6041 read succeeded immediately after each timeout; four 7F heartbeats and zero PDOs observed after each; final seven baseline reads unchanged. 23 valid baseline/status uploads, two intentional bounded timeouts, zero TEC/REC/bus errors/RX drops. Node left PRE-OP. No mode changes, writes, Start/reset, enable, target or SYNC. F11/F12: state-dependent access not demonstrated in mode 1; no proof of unsupported OD in all modes. C04.03/.07 remain blocked, C04.08 remains open pending documented access/independent limit validation. No repeated identical reads needed. Next prioritize non-motion production state-classification/negative protocol tests on host, and resolve electrical approval before any mode write or physical motion. Do not bypass actual-mode readiness check or assume zero target safe.

## Host regression baseline and targeted hardware-evidence replay (2026-12-11)
Operator WSL ctest log: 5/5 passed, 0.03 s total: canopen_management_test, avatar_m_drive_test, canopen_master_test, canopen_bounded_rx_test, joint_drive_boot_test. No physical actuator exercised. Existing tests verify NMT encoding, SDO widths/abort, raw heartbeat preservation (04/7F), vendor 04 alarm interpretation, master heartbeat deadline/owner permission, six RPDO4 then SYNC ordering, bounded receive, and BOOT authorization and identity/fault rejection. Coverage gaps: existing BOOT mock always returns 6061=7; no explicit mode display timeout/wrong width/wrong value. Existing master regression does not replay post-stop silence and recovery with revoked permission. Source review: canopen_master_healthy rejects non-operational/missing heartbeat; target/SYNC functions gate on explicit drive_command_permission, not live heartbeat readiness. Supervisor integration must prove revocation and no re-arm; do not confuse a test that explicitly revokes permission with automatic fault handling. New test-only commits 5030ba5 (BOOT node 2 mode timeout/wrong value/wrong width) and f5182e2 (master state replay 7F/04/00/55 and silence, explicit revocation, restored communication without re-grant). Pending local compile and run. No production changes. C07.07 and F11 remain open, C06.10 blocked; host baseline alone closes no outstanding hardware criterion.

## Targeted host regression results (2026-12-11)
Operator WSL ctest: canopen_master_test and joint_drive_boot_test 2/2 PASS, 0.01 s. New master replay: silence beyond 300 ms denies readiness; node 2 heartbeat 7F, 04, 00 and 55 each yielded ready=0, permission=0 after explicit supervisor revocation simulated by fixture; restored fresh operational traffic restores readiness without granting permission or emitting RPDO/SYNC. New BOOT cases: 6061 timeout, wrong value and wrong width each yielded axis=2, error=9 (BOOT_ERROR_MODE_VERIFICATION), zero controlword writes/targets, no automatic BOOT restart. Existing assertions also PASS. Test-only commits 5030ba5 and f5182e2; production unchanged. C07.07 partial: host classification and explicit permission retention verified, but automatic supervisor revocation/real alarm interpretation require further integrated evidence. C04.07 remains blocked for actual mode-7 compatibility; safe rejection verified. Next run existing stm32_state_machine_alignment and p04_integrated_production_scenarios to establish supervisor regression baseline; existing P02 checks stale heartbeat at startup gate and held-button recovery; P04 tests containment and restart inhibition under other injected faults. Do not equate these with exact post-stop replay in the integrated supervisor. No new overall required check closed.

## Integrated Supervisor regression baseline (2026-12-11)
Operator WSL ctest log: stm32_state_machine_alignment PASS (27.89 s), p04_integrated_production_scenarios PASS (7.30 s), 2/2 PASS, total 35.20 s. All P04-01 through P04-10 plus P04-BOUNDARY passed with injected time. All 19 listed mutations rejected, including stale-axis watchdog bypass, BOOT permission bypass, queue overload and unauthenticated guided-target dispatch. Existing P02 BOOT heartbeat/safety gate, motion feedback/poll/revocation, RESET and stale-feedback handling passed. Native production-source behavioral evidence with mock scheduling only; no measured hardware timing or WCET. Exact NMT post-stop sequence through Supervisor remains unqualified. C07.07 and C06.10 remain open; C16.02 startup RPDO4 type enforcement and heartbeat readback pending. No production changes and no new complete physical acceptance criteria closed. Next inspect and implement configuration enforcement as a separately reviewed firmware change, with regression tests and no powered movement until electrical/independent safety prerequisites are approved.

## F06 targeted Supervisor containment result (2026-12-11)
Operator WSL log at branch head 2198b4a: stm32_state_machine_alignment PASS (28.51 s total). Five decoded-state cases each report revoked=1, recovery_no_rearm=1: node 2 heartbeat age 301 ms, pre-op 7F, vendor alarm 04, boot-up 00, unknown state. Production Supervisor containment called actual master health predicate via test port; fault code E111, FAULT, inhibited restart and zero fake target commands checked. All existing P04 scenarios and 19 mutations passed. C07.07 host behavioral portion verified; vendor meaning of 04 and physical application remain unresolved, so full criterion remains open. C06.10 physical stale-target isolation remains blocked. No production changes, no physical stopping or WCET evidence. Next review startup configuration enforcement at the existing commissioning interface, including RPDO4 type 1 and heartbeat producer readback, before implementing production changes. Maintain independent motion inhibition.

## Startup configuration enforcement implementation (pending validation)
Existing commissioning architecture extended, not duplicated. Single AVATAR M profile requires producer 100 ms, SYNC 080, RPDO4 ID/type/count/target mapping, TPDO4 ID/type/count/position/status mapping. BOOT configures RPDO4 type 1 and checks full raw values and widths per axis after mode selection/verification and before NMT Start; existing heartbeat consumer, mode 6061 and independent authorization gates retained. Only confirmed volatile settings written; PDO maps are checked, never rewritten or saved. No new motion behavior authorized. Added nonblocking master allowlisted requests and node-2 mock fault injection for abort, timeout, wrong width and wrong values; simulator models commissioned PDO contract only, not unverified asynchronous behavior. Source modifications require local host compile/regression and physical inhibited commissioning qualification; no hardware PASS claimed. F01/F10/C16.02 pending qualification. No changes to trajectory/control algorithms.

Final sequencing review: perform the PDO4 write and complete profile readback last, after mode selection, to guard against possible configuration side effects. A mock mode-selection side effect intentionally restores type FF; this is a test stimulus, not observed actuator behavior. Added production-adapter profile assertions against independent node-2 raw values and updated the existing C2B pre-enable-only fixture to satisfy the extended interface without inventing successful configuration reads. All new checks remain pending execution.

## Startup configuration enforcement — targeted host results (2026-12-11)
Operator WSL ctest log for updated implementation: avatar_m_node_sim_test, canopen_master_test, joint_drive_boot_test, 3/3 PASS (0.03 s). Exact RPDO4 node-2 type-1 download and all 11 allowlisted upload addresses passed; invalid profile index and configuration write while authorized rejected. BOOT mock verifies six RPDO4 writes and 66 startup readbacks; 34 injected failures (one write abort, 11 wrong values, 11 wrong widths, 11 timeouts) each fail before NMT Start, zero controlword writes/targets, axis 2 identified. Cold values 1000 ms and FF explicitly rejected; all earlier mode and NMT regressions passed. Simulation baseline passed but does not prove asynchronous physical behavior. C16.02 host implementation verified; full regression, target build and inhibited physical qualification pending. F01/F10 remain IN REVIEW; F11 mode-7 hardware compatibility and F12 limit access unchanged. No hardware criterion closed. Note diagnostic currently prints zero actual value for failed read, not a real readback; failure is nonetheless rejected. Next run full registered host suite including adapter ABI, restart-gate and production Supervisor tests, then check target builds before physical qualification.

## Full registered host regression after startup enforcement (2026-12-11)
Operator WSL: ctest --test-dir build/hardware-audit --output-on-failure -j4, 67/67 PASS, zero failures, wall time 75.90 s. Includes production alignment/P04, portable protocol, CANopen management/master/drive/BOOT, supervisor interface, IPC, storage, trajectory, hand-guidance, Renode QSPI and 500 Hz timing-model regressions. No detected regression in registered suite. Standalone CI scripts run_a02_1_canopen_adapter_abi.py and run_drive_restart_gate_tests.py were not listed by name in the supplied CTest log; execute separately before independent CM7/CM4 Debug/Release build/link and integration checks. No measured target timing or physical validation claimed. C16.01 and C16.02 full criteria remain open; F01/F10 implemented and host-regression verified, physical enforcement/functional watchdog pending. F11 and F12 remain unresolved; do not bypass readiness or flash for motion.

## Standalone CI and target builds (2026-12-11)
Operator source head 0faff1472cf660c99d6e23b868d3464b4046172d. A02 adapter ABI PASS (both views sizeof432 align8 SDO376 initialized409 owner416 permission408); real adapters and authorization vetoes pass. C2B policy, five mutations and BOOT enable-gate removal mutation pass. CM7 Debug and Release 103 TUs, CM4 Debug and Release 48 TUs all compile/link PASS. Text/data/bss: CM7 Debug 232768/112/114640; Release 118388/112/114640; CM4 Debug 34800/100/38656; Release 20584/100/38648 bytes. No physical timing or commissioning qualification. Return to motor testing.

## D04J mode 7 compatibility test (pending execution)
Repository retry successful: source 716fa8341fe334f8111f92f8f8490a21d6acdade; selector 83a0b8e97020df40e9dca9d13b2fb303cdbac4c3. Node 2 only. Requires independently verified model-specific supply, secured unloaded fixture, physical torque inhibition and stop. Existing PRE-OP heartbeat and exact baseline required. One volatile 6060:00=7 write, requested-mode readback, bounded 6061 probe (250 ms), unchanged 6040/6041/260E, heartbeat and no TPDO. No NMT, enable, target, SYNC, save, retries or automatic restore. Requested-mode ACK/readback does not prove actual mode. If status changes or unexpected traffic occurs, stop with no further writes; independent inhibition remains required. Source and selector verified in repository, ESP-IDF build and hardware result pending. No production code changes. F11 remains BLOCKED pending actual mode compatibility.

## D04J physical result — node 2 M8025, requested interpolation mode (2026-12-11)
ESP32 TWAI 1 Mbit/s GPIO21/22, COM3. Pre-op 3 consecutive 702#7F, no TPDO. Seven baseline reads: 2615=2 (u16), 6040=2 (u16), 6041=0414 (u16), 260E=0 (u16), 6060=1 (u8), 1017=1000 (u16), 1403:02=FF (u8). Single volatile write 602#2F60600007000000 requested 12419229 us, TX observed 12423907 us, ACK 582#6060600000000000 observed 12428774 us. Readback 602#4060600000000000 -> 582#4F60600007000000. All seven post-write reads matched except intended mode change 1->7. Three further 7F heartbeats, zero TPDO. Actual-mode probe 602#4061600000000000 requested 16060279 us, TX observed 16060734 us; no reply/abort within 250 ms. All seven final baseline reads matched post-write values, four further 7F heartbeats, zero TPDO. 21 valid baseline uploads, one write ACK, one intentional bounded timeout; TEC/REC/bus errors/RX drops=0, TX blocked NO. D04J requested mode readback PASS; actual mode UNVERIFIED. No NMT, controlword writes, targets, SYNC or save. Left PRE-OP with requested mode 7; independent physical inhibition required. The timeout is reproduced in requested modes 1 and 7 (mode 1 also observed operational); does not prove unsupported across all states. Production BOOT would reject the observed mode-7 pre-op timeout. Retain fail-closed behavior; do not treat 6060 as actual mode proof. F11 remains BLOCKED for full compatibility, C04.07 remains BLOCKED; mode 7 write/readback component now verified. C09.02 criteria must be checked against actual tracker wording before status change. Next qualify inhibited non-motion startup configuration in requested mode 7 or seek manufacturer clarification on actual-mode evidence; do not send NMT Start or enable just to bypass 6061. No physical motion or torque-inhibition proof from this log.

## D04K physical startup profile readback — PASS (2026-12-11)
Node 2 M8025, requested mode 7, PRE-OP. 45 valid uploads, 2 write ACKs; 1017:00 1000->100 (602#2B17100064000000 -> 582#6017100000000000), 1403:02 FF->1 (602#2F03140201000000 -> 582#6003140200000000). All 11 final fields match production profile with exact widths: 1017:00 u16=100, 1005:00 u32=80h, 1403:01 u32=502h, 1403:02 u8=1, 1603:00 u8=1, 1603:01 u32=607A0020h, 1803:01 u32=482h, 1803:02 u8=FFh, 1A03:00 u8=2, 1A03:01 u32=60640020h, 1A03:02 u32=60410010h. 2615=2, 6040=0002, 6041=0414, 260E=0, 6060=7, 1016:00=1 and 1016:01=007F07D0 unchanged. Initial 3 heartbeats at ~1 s; final 35 at ~100 ms (34 intervals, mean 100.294 ms, software observation timestamps); no TPDOs in observation windows. TEC/REC/bus errors/RX drops 0, TX not blocked. Left PRE-OP, no NMT, controlword, target, SYNC or persistence command. D04K validates isolated configuration operations, not full production BOOT: C16.02 still requires inhibited real commissioning, F11 actual-mode proof unresolved, other joints unverified. F01/F10 remain IN REVIEW for functional SYNC/consumer behavior. Next D04L (a6f8d32, b3c67b2): bounded 30 controller heartbeats 77F#05 nominal 100 ms, then 3 s silence, monitor node2 heartbeat, optionally known read-only status/alarm if still pre-op. No automatic recovery or re-arm, no writes, NMT, target or SYNC. Requires independent physical inhibition and approved supply; a watchdog alarm may latch. A lack of 04 in pre-op is inconclusive, not a failed motor or proof of watchdog absence. Source pending local build and execution.

## D04L heartbeat-consumer physical characterization (2026-12-11)
Node 2 M8025, requested mode 7, PRE-OP, 1016:01=007F07D0, 1017=100, RPDO4 type 1; 9 valid baseline reads, 35 initial 7F heartbeats and no PDO. 30 controller 77F#05 TX completed; 31 drive 7F heartbeats during train. First/last controller TX trace 14457103/17640463 us, mean 109.771 ms across 29 intervals (software observations); nominal 100 ms generation criterion not met, likely relative scheduling plus tick/transport overhead, cause not isolated. Last TX completion marker 17640462 us; 20 further 7F heartbeats followed by 702#04 at 19650161 us, reported elapsed 2009890 us. No recovery, reset, NMT, targets or SYNC; zero CAN errors/drops, TX not blocked. Distinguishes watchdog-associated 04 from the silent NMT Stop observed earlier. Does not prove physical torque removal or register-level alarm cause; C17.01 remains BLOCKED, C07.04 timing partial, C07.05/07 pending full state/alarm evidence. D04M source 012cea0 added for passive 04 observation and read-only 260E/6041/6040/6060 if stable 04; bounded 250 ms, stops at first unsuccessful read; no controller heartbeat, recovery or writes. Do not power-cycle or clear alarm to run this test; if no stable 04, observe only. Build/run pending; independent inhibition and approved power required. No production changes.

## D04M alarm readback — PASS (operator log)
Node 2, 35 consecutive 702#04 before SDO, no TPDO. Four matched expedited uploads: 260E:00 u16=0020 (602#400E260000000000 -> 582#4B0E260020000000), 6041:00 u16=0414, 6040:00 u16=0002, 6060:00 u8=7. 36 further 04 heartbeats, no TPDO; TEC/REC/bus errors/RX drops zero, TX not blocked. D04L/M jointly confirm watchdog-associated 04 and alarm 0020, with SDO access still available, distinct from silent NMT Stop. C07.07 host replay/containment and physical classification criterion met for node 2; C07.05 physical boot-up capture and C17.01 physical stop/recovery remain open. No physical stopping or restart qualification. Existing production classification retained. No recovery sent.

## Motor test usability cleanup — 0357b7d
All prior long run-confirmation phrases in D04B–M, D05–06 and D07–12 shared stream runner replaced with one common header helper: enter exactly r then Enter; other nonempty input cancels. D02–04 already have short run commands; D02 intermediate c and D03 diagnostic selectors retained. Passive D01/D04E and single-read D04F behavior unchanged. Existing safety preconditions, locked motion profiles, frame sequences and test acceptance criteria retained. D02 and D04B–M support CMake TEST_NODE (default 2, valid 1..126; 127 reserved for controller), selected node printed, RPDO4/TPDO4 COB-IDs calculated from it. Other motors still require confirmed baseline, correct CAN IDs and model-specific approval; D03/D04 runtime node selection unchanged; D05–12 locked per-actuator/group profiles unchanged. Example: idf.py -DTEST=D04M -DTEST_NODE=2 build; idf.py -p COM3 flash monitor. Explicit node selection recommended because CMake caches it. No production firmware changes; source review only, ESP-IDF regression build/run pending. D04L nominal 100 ms timing correction remains pending; do not rerun on a latched alarm without a separately approved recovery.

## D04N watchdog recovery and timing follow-up (pending)
D04L relative scheduling advanced each deadline from TX completion, producing 109.771 ms mean; change to absolute 100 ms deadline increments, with late/short-spacing guards and no catch-up burst. D04N uses the same absolute scheduling, reports min/mean/max observed TX-completion intervals, requires stable existing 04 and 260E=0020, 6040=0002/6041=0414, requested mode7 and audited heartbeat/PDO settings. Explicit r then Enter only after approved supply and independent physical torque inhibition/stop verified. Sends 30 controller heartbeat frames only (77F#05), reads alarm and unchanged baseline, observes 3 s withdrawal and final alarm. Stops on unexpected NMT/PDO, invalid SDO or schedule error, never sends controlword/NMT/SYNC/target/reset/config writes; no automatic retries or authorization. Heartbeat restoration can clear drive alarm, so independent inhibition is mandatory. Recovery observation is not proof of safe torque removal or restart under load. C07.04 timing and C17.01 physical recovery pending. No production firmware changes. D04N and simplified console/TEST_NODE source require ESP-IDF compilation and execution.

## D04N physical result — PASS for inhibited watchdog recovery and heartbeat timing
Node 2, 35 initial 04 heartbeats, 24/24 valid SDO uploads across three snapshots. 30 controller 77F#05 transmissions; 29 intervals mean 100.071 ms, min 99.995, max 102.076 (software TX-completion timestamps). First observed 7F at 5830138 us, 41.824 ms after first observed TX completion 5788314 us. Alarm 260E 0020->0000 following heartbeat restoration, then 0020 after withdrawal; 04 observed 2139.903 ms after last TX completion. Intermediate read-only SDO traffic occurred before second timeout; effect on timeout not isolated. 6040=0002, 6041=0414, requested mode7, 1016:01=007F07D0, 1017=100, 1403:02=1 unchanged across all snapshots. Zero CAN errors/drops, TX not blocked. No NMT, writes, SYNC or targets. D04N also demonstrates updated r console and selected node 2 build on this test. C07.04 generation PASS for this bounded ESP32 window; not STM32 timing qualification. C17.01 still blocked for physical stop/restart under motion. F06/F10 software and inhibited communication recovery evidence recorded; retain independent restart authorization because alarm self-clears. Actuator left in watchdog alarm; no motion authorization. Proceed to D05 readiness only, not more D04 variants. Prior measured 30.43–30.48 V below exact M8025B catalogue lower bound if 36 V ±10% applies; verify exact nameplate, approved supply and fixture/independent stop/brake. D05 profile stays locked pending approved neutral target, verified mode1 baseline and control/stop sequence. No physical enable test authorized by this log.

## D05 preparation — first D03 preflight blocked by retained watchdog alarm
Operator log: 35 initial 702#04 heartbeats, valid SDO replies 2615=2, 6040=0002, 6041=0414, 260E=0020. The D03 p selector (1bd33bc) correctly stopped on nonzero alarm at fourth upload; valid=3, errors=1 (application-level alarm rejection), zero CAN errors/drops, TX not blocked, no TPDO. This is the expected retained D04N watchdog alarm, not a new transport or motor failure. No mode/target/speed/acceleration preflight evidence obtained. Before repeating, confirm approved supply and independent physical inhibition, perform approved alarm recovery (a safe cold restart may reset volatile settings; verify rather than assume), then rerun read-only D03 p. D05 remains locked; do not bypass alarm checks or disable heartbeat watchdog to make preflight pass. No production or test code change needed.

## Combined D05 planning snapshot without power cycling
User prefers fewer, larger functional tests. D04N successful heartbeat restoration already proves 0020 clears without power cycling. Commit 8ac82dd extends the existing recovered alarm-free window with bounded read-only 6064/607A/606C/6078/6079/6081/6083 uploads, verifies alarm/control/status again before timeout, and prints D05_PLANNING_SNAPSHOT. No additional mode, target, controlword, reset, NMT or SYNC writes; watchdog configuration is unchanged. Normal withdrawal then re-latches the alarm. This is planning evidence in requested mode 7, not a qualified mode 1 enable baseline. Source not yet compiled or executed; approved supply, fixture and independent physical torque inhibition remain prerequisites. No additional D04 variants planned. D05 must account for active heartbeat supervision and a qualified neutral-target/stop sequence before enabling; the locked profile remains untouched.

## Combined D04N planning snapshot — physical result
Operator log: 34 valid expedited SDO reads, 30 controller heartbeats, mean 99.995 ms, min 99.848, max 100.008; alarm 0020->0, observed 7F, read-only planning snapshot 6064=087A1E40 (142220864), 607A=0, 606C u16 raw=0, 6078 u16 raw=8, 6079 u16 raw=26E0h (9952), 6081 u32=0, 6083 u32=100. Alarm/control/status rechecked 0/0002/0414. Requested mode remains 7, target differs from feedback; neither neutral target nor actual-mode/position scaling qualified. After withdrawal, 04/0020 reappeared at observed 2369.897 ms from last controller heartbeat, with intervening SDOs; not isolated watchdog timing. Zero CAN errors/drops, no NMT, writes, motion or SYNC. D05 remains locked. User explicitly requires exhaustive individual test coverage but simplified execution: group compatible checks in functional suites with shared helpers, one flash/run per suite where feasible, individual criterion IDs/results and raw evidence preserved, fail-closed dependent phases, explicit physical safety boundary before enabling and no automatic recovery/rearm across it. Retain existing legacy tests and historical evidence; no reduction in scope or acceptance criteria. Avoid repeated power cycling or artificial file proliferation. Next consolidate D05 preparation and qualified enable/hold/stop/disable within one test entrypoint; maintain heartbeat supervision, no motion until model-specific supply, fixture/brake, independent stop and neutral/limits/sequence verified. Do not assume position count equality proves neutralization across modes; mode1 profile requires separate evidence. This workflow plan does not constitute implemented suite consolidation or motion approval.

## D05 consolidated preparation entrypoint — a8a870a / c060072 (pending physical execution)
D05 now runs an inhibited preparation phase using shared D04N SDO/heartbeat helpers, rather than adding another D04 variant. Existing D04N evidence retained; source extraction requires regression rebuild. Current starting baseline 04/0020, node selected via TEST_NODE, control 0002/status 0414/requested mode7/100 ms producer/type1/consumer node127 2000 ms. With explicit r and independently approved supply/fixture/brake/physical inhibition/stop, 30 controller heartbeat frames restore 7F and alarm0; read initial position/target; issue one volatile 6060=1 request in PRE-OP only, check exact ACK and requested-mode readback, recheck alarm/control/status and read 13 planning fields (actual and target position, velocity/current/voltage, speed/accel, gear numerator/denominator, current limit, special mode, synchronization setting, minimum-position raw). Reject other controller heartbeat, unexpected NMT/TPDO, renewed alarm and mismatches; bounded window before watchdog timeout. No controlword/target/NMT/SYNC/save or reset in prep. 6061 actual-mode verification, neutral target semantics, scaling, physical limits and verified stop/enable sequence remain unresolved. Per-subtest results D05.01–14; motion checks explicitly BLOCKED in prep, and legacy motion implementation retains approved=false plus functional_sequence_qualified=false because active heartbeat/NMT/fault supervision remains to be integrated. Do not bypass either lock. Requested mode1 left if acknowledged, heartbeat withdrawal may re-latch 0020; no power cycle or automatic restoration. Compile/run on ESP32 pending; no production changes or physical motion approval. Future consolidation into the same D05 entrypoint after qualification, no scope reduction.
