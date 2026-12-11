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
| D03 PDO4 | NOT RUN | Read-only mapping acquisition, followed by functional tests later |
| D03 other PDOs/timers | PARTIAL | TPDO1 and TPDO3 unsolicited frames observed; mapping readback and timers pending |
| D04–D12 | NOT RUN | Review each test against hardware evidence before execution |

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
- Vendor UI observed RPDO4 type FF after restart despite p22 default 1; verify raw readback and safe startup configuration.
- TPDO4 parser accepts DLC >=6; actual DLC and malformed rejection pending.
- Position scaling 32768 units/motor revolution assumption needs measured target and feedback scaling, direction and zero per joint.
- 2601 readback 7 vs documented 0–1: resolve before using as safety criterion.
- 500 Hz timing, NMT, heartbeat loss/recovery, SDO writes, PDO behavior, brake and motion safety not qualified by these read tests.

## Remaining audit coverage
Read and write widths/ACK/abort, object access and ranges (avoid destructive writes), all RPDO/TPDO mapping and actual wire layouts, event timers, SYNC latching and persistence, NMT states, heartbeat timing/watchdog, modes 1/3/6/7 where mechanically safe and applicable, motion scaling, enable/disable/stop/fault recovery, bounded single-axis timing and six-axis integration. Separate reference-only commands from production requirements. Record exact observed frames and test conditions in dated evidence files as available. No blanket write sweep.
