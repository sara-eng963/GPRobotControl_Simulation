# J6 transport investigation — 2026-12-15

**Disposition:** OPEN — normal-mode transport not qualified; motion blocked.  
**Scope:** single isolated J6/node 6, M6030G9 wrist actuator family, ESP32 TWAI, 1 Mbit/s, GPIO21/22, ESP-IDF 6.1.1. Physical nameplate and measured electrical values were not supplied in this session. Operator reports setup appears fine within available checks; no specific wiring correction reported. No oscilloscope or STM32 CAN setup available; vendor adapter excluded by operator choice.

## Provenance and safety
- Sara's baseline: [hardware/motor-regression 0a79188](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/0a7918807e034129e9f0c3e9170582d4cfef2864), tested in a separate detached worktree.
- Our characterization baseline: [testing/j4 e976fbd](https://github.com/sara-eng963/GPRobotControl_Simulation/tree/e976fbd5d37fd2d0c5bce8be2fff96d514d7976c); exact local HEAD/dirty-state for CH01-B not supplied with console excerpt.
- Motor had been power-cycled at start of this investigation; do not assume the earlier CH14P alarm/commissioning state survived. Observed HB 05, SW0414, producer approximately 1000 ms, TPDO1/3 approximately 100 ms; no proof of physical torque isolation from register values.
- All experiments described here are read-only or application-RX-only. Independent continuous torque inhibition, secured unloaded fixture, independent cutoff, correct rated supply, verified termination, sole active controller required. No writes, NMT, controller heartbeat restoration, SYNC, target or motion authorized.
- Evidence below transcribes operator console excerpts supplied in chat, not complete archived raw serial captures. Preserve original raw logs separately; unknown metadata remains unknown. No hardware execution by the documentation author.

## Experiment results

| Test | Requested sample point / fence | Valid reads or probes | ACK / bit / form / stuff | Disposition |
|---|---|---|---|---|
| TR00-RX | default / OFF | 210 RX (10 HB, 200 PDO) in 10 s, no application TX | 0/0/0/0 | observation clean in window |
| TR01 | default / OFF | 2/3 attempted of planned 222 | 1/0/2/0 | FAIL |
| TR02 | default / ON | 19/20 attempted of 222 | 1/0/1/0 | FAIL |
| TR00-RX-EXT | default / OFF | 120 s, zero application TX; final RX totals not supplied | 0/0/1/0 | strict FAIL |
| TR03 | 750 permill / OFF | 29/30 attempted of 222 | 1/0/0/0 | FAIL |
| TR04 | 800 permill / OFF | 4/5 attempted of 222 | 0/1/0/0 | FAIL |
| TR05 | 875 permill / OFF | 4/5 attempted of 222 | 1/0/0/0 | FAIL |
| TR08 DACK | default / OFF; self-test, no loopback | one TX + matched motor response | 0/0/0/0 | diagnostic successful only |
| TR09 DACKL | default / OFF; self-test + loopback | one TX, exact echo, matched motor response | 0/0/1/0 | diagnostic objectives achieved; strict FAIL |
| CH01-B (menu 2) | independent characterization backend, single-shot + guarded ACK retry | 2/222 valid, 3 physical attempts, 1 recovered read | 1/0/0/1 | incomplete; strict FAIL |
| TR01 repeat | default / OFF | 10/11 attempted of 222 | 1/0/1/0 | FAIL; no documented physical repair |

TR03–05 and final repeat settings are from instructed commands; startup banners not included in excerpts. All D02 trials stop on first fatal transaction error; counts and durations are not statistical failure-rate estimates. Final TEC8/REC0, no RX/callback/trace drops, matched failed TX callback, TX blocked in the six failed D02 trials. D02 observed reply times around 9.8 ms reflect software observation, not CAN wire latency.

## Trace evidence and analysis by experiment

### TR00-RX / TR01
Initial D04E: 10 s, 210 frames, HB05, 10 HB, 200 PDO, no errors or application TX. Normal TWAI reception can ACK; this is not true listen-only.
TR01: two valid initial reads (6064 position 1714519 and 6041 status 0414). Third request 6064 failed. Form flags 04 at 11608724 and 62980876 us, prior to first application TX at 78773466 us. ACK flag 10 at 83113331 us, matched unsuccessful callback 83113335 us. ELF prefix 408bcedf6 reported. No evidence that previous application TX buffer reuse is necessary for form errors.

### TR02
19/20, first failure on 6041, request 7913117 us, ACK flag10 at 7913262 us, matching callback 7913266 us. Form flag04 at 7499338 us between SDO transactions. Fence before20 after19 fail0: no fence failure, failed TX did not reach post-check. Status0414, position 1714519–1714520. Different observation duration from TR01; no proven reliability improvement.

### Extended D04E
Local source edit only: duration banner 10->120 s and timer 10000000->120000000 us. ELF prefix 2a9b17dee. First 64 frames printed by design; final app_main return at 120335 ms. Final TEC0 REC0 bus errors1, RX drops0, attempts0 successes0, TX blocked NO; form flag04 at 24095320 us. No final HB/PDO totals in supplied excerpt. Confirms form error without application TX. Does not identify emitting node, electrical waveform, or driver root cause.

### TR03–05
TR03 750: final phase 100_READS, read30 (6041), ACK flag10 at 9473282 us, callback 9473290 us; 15/15 position, 14/15 status.
TR04 800: read5 (6064), bit flag02 at 3023216 us, callback 3023224 us; 4/5 overall.
TR05 875: read5 (6064), ACK flag10 at 2523281 us, callback 2523289 us; 4/5 overall.
No validated alternate timing. TR06 requires validated timing, therefore blocked. TR07 independent hardware comparison unavailable. Do not continue indefinite sample-point sweeps.

### TR08 / TR09
Local adaptation of Sara's DACK.c J2 compile guard to J6, heartbeat 702->706, response 582->586, SDO build/parse node2->6, logged request 602->606. DACKL shares the same source. No backend changes.
TR08 ELF 119f6ebf3: self_test=1 loopback=0, retry0. Prior433 frames/21 HB. Probe start20613113, return20613553 us, successful matching TX callback, reply MATCHED_POSITION, 586#4364600055291A00 (0x001A2955=1714517). Echo0, bus errors0, TEC/REC0.
TR09 ELF 7b97f033c: self_test=1 loopback=1, retry0. Prior167 frames/8 HB. Probe start8043104, return8043535 us; exact echo1; reply 586#436460004A291A00 (0x001A294A=1714506). Form flag04 at 1986451 us, about 6.057 s before probe; bus errors1, TEC/REC0 at end. No drops.
Both probes demonstrate bidirectional application communication at that instant; TR09 additionally demonstrates self-reception. Self-test disables ACK requirement, and loopback can transmit on physical bus. Neither result qualifies normal ACK behavior, nor proves bypassing ACK solves intermittent faults.

### CH01-B
Original label J6-SARA-TR01-20261215, original FAIL. Initial health clean. First 6064 TX at 17393756 us, ACK flag10 at 17394073 us; matching failed callback, TEC0->8, REC0. 70 ms guard accepted; second attempt at17474921 us successful, reply 586#4364600056291A00 (1714518), elapsed139843 us. Next read 6041 returns0414, TEC falls to6. While awaiting initial confirmation, idle event at34344041 us flag08 (stuff error), REC1, bus2. Stop UNEXPECTED_IDLE_TRANSPORT_EVENT. Summary logical2 attempts3 tx_success2 valid2 first1 recovered1 ack_errors1 other_failures0; acquisition INCOMPLETE strict_transport FAIL motion BLOCKED.
Source check: ch_transport.c check_idle rejects new errors/pending error events; idle fault not included in other_failures counter. Report raw event and stop reason independently. 139.843 ms recovery is ~70x intended 2 ms cycle; not production real-time recovery. No bit/idle retry or budget increase.

### Final TR01 repeat
10/11 valid (6064 5/6, 6041 5/5). Form flag04 at76652900 us, ACK flag10 at84053289 us on 6064, matching failed callback84053294 us. No drops, TEC8 REC0, TX blocked YES. No new mechanism; no reported repair, so not a repaired-baseline comparison.

## Cross-joint comparison
See [Sara's audit](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/0a7918807e034129e9f0c3e9170582d4cfef2864/Firmware/ESP32/Tests/ESP32_Motor_Testing/ESP32_TWAI_BACKEND_AUDIT.md). J2 D05-t ACK on 21st controller HB; later silent bus and first-request ACK failure TR01/02/03, DACK no motor response. Defective wire/termination corrected: TR01R and TR02R 222/222 each, D05-t 220/220 TX, zero errors. Subsequently DREG4W intermittent HB ACK despite fence at ~9.832 s into nonzero demand; ordinary stop unverified. Later clean bounded rerun does not close intermittent fault or ISR assertion WL-PANIC-01. J4 prior ACK and bit failures also recorded in audit; form/stuff on J2 not confirmed in reviewed sources. J6 differs from J2 persistent silent incident because live traffic and matched responses continue. Shared mechanisms possible, not proven identical causes.

## Conclusions and next decision
1. Physical path and both endpoints work intermittently; root cause remains open. Form/stuff events without application TX weaken application TX reuse as sole explanation; signal integrity, timing, CAN interfaces and SDK/driver remain hypotheses.
2. Fence and sample-point changes did not eliminate errors. Guarded ACK recovery demonstrated once in this trial, but does not address idle faults or meet real-time deadlines.
3. Stop repeated unchanged D02 trials. Physical checks exhausted within currently available resources, not independent electrical qualification. Preserve evidence and reopen hardware isolation when meaningful new equipment or correction is available.
4. Continue software development using Sara's common transport architecture. Next **build-only DREG4P** in Sara's detached worktree, dedicated build directory. Review M6030G9 OD widths, stationary entry assumptions, compile guards and timed backend before any flash/authorization. DREG4P is distinct from D02/CH backend; read-only stress still not production qualification. No source changes to shared branch.
   ```powershell
   idf.py -B build_timed_j6 -DTEST=DREG4P -DTEST_JOINT=6 -DTEST_NODE=6 -DD2D_TX_IDLE_FENCE=ON -DTWAI_DIAG_SAMPLE_PERMILL=0 -DTWAI_DIAG_TX_FENCE=OFF build
   ```
   Status: NOT RUN; build result pending. If later approved, keep independent inhibition, strict fault stops and record entry BLOCKED separately from acquisition FAIL.
5. CH14P-S0/S1 remain suspended, current cold state not their required stable04/0020 profile. No commissioning writes, heartbeat recovery, motion or 500 Hz hardware qualification authorized by this record. Offline scheduling, policy and shared firmware review may continue.

## Required workflow for subsequent tests
Before running: identify hypothesis, exact code revision/local changes, firmware/SDK/ELF, motor/node, physical and power history, settings, acceptance criteria and safety gates. After each run: archive complete raw serial/build logs when available; record per-test evidence, counters/timestamps, PASS/FAIL/BLOCKED/INCOMPLETE independently of physical qualification, analysis, limitations and next decision. Commit documentation to testing/j4 before advancing. Never erase failed evidence or inherit PASS across joints. If write access unavailable, prepare local documentation commit and explicitly report it as not pushed. Do not modify Sara's branches or main. Preserve local uncommitted work.
