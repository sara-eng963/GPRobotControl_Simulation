# Motor regression checkpoint

**Latest CAN-02 cumulative status (15 Dec 2026):** J1 healthy PRE-OP disable and Operational logical enable sequence verified at register level; first synchronous cache application and watchdog/disable retention of 261C=1 verified in earlier runs; independent active mode BLOCKED (6061 timeout in Operational disabled context as well as earlier contexts); second marker/restore and healthy Operational disable remain incomplete. Latest B stopped on sampled position span5 after one RPDO4 with no SYNC. No further powered command authorized from interrupted state. See latest evidence entry below.

Branch `hardware/motor-regression`. Implementation and offline verification only. Historical hardware evidence remains in place. No serial port was opened during implementation.

Current qualification covers one ESP32-connected actuator. STM32 FDCAN, six-axis integration and robot-level coordination are out of scope. The current J2 continuation is `--phase 2C-remaining`. The older grouped `--remaining-j2` sequence is available for a fixture that still needs the cold map audit and 2B.


## 15 December 2026 — CAN-01 baseline and requirements freeze

**CAN-01: CLOSED (baseline scope only).** Operator-reported Ubuntu/WSL results for
`hardware/motor-regression` at `0a7918807e034129e9f0c3e9170582d4cfef2864`:
clean initial Git status, host Debug build with ENABLE_SILKIT=OFF, CTest 67/67
(0 failures, 79.14 s), and `python3 -m unittest test_regression_runner -v`
60/60 (0 failures, 0.106 s). These are operator transcripts, not independently
executed by the reviewing agent. SIL Kit, ESP32 build and physical verification
are not established by these results.

- Working branch remains hardware/motor-regression. Ubuntu ~/freertos-pc-test
  is for host/simulation/Python tests; the Windows clone is for ESP-IDF and
  hardware execution. No new branches and no changes to teammate branches.
- Required production scope: six-axis Classical CANopen, 1 Mbit/s, AVATAR mode 7,
  nominal 500 Hz / 2 ms cycles, verified RPDO4/TPDO4 mapping and SYNC behavior,
  bounded execution, per-axis fresh feedback, fault latch and explicit
  authorization before restart. Physical scope J1–J3 only.
- Existing candidate configuration (not a qualified safety limit): node 127,
  controller and drive producer heartbeat 100 ms, drive consumer 2000 ms,
  host heartbeat timeout 300 ms, RPDO4 type 1, TPDO4 type 255, current path
  feedback age limit 20 ms. CAN-02/03 must resolve the vendor mode/status,
  261C, freshness, transport completion, timing and stop/recovery contracts.
  Per-unit calibration, rated supply, physical limits and independent stop
  remain open. Position/velocity service modes require an explicit use case.
- Important branch comparison: release/can-production-finalization at
  ae69dde4e9af has 12 commits unique relative to motor-regression and is 550
  commits behind it; merge base a84b235e0cc6f23c8c9b3992157853b94210b18b.
  Its portable master, confirmed-cycle, commissioning, strict PDO and
  conversion changes overlap CAN-02/03. Review and reconcile those changes
  against current motor-regression before implementing duplicates. Do not
  delete the release branch or blindly merge divergent history; no branch
  deletion authorized by this checkpoint. Its historical verification does
  not qualify the integrated revision.
- Next work package CAN-02: compare existing release candidate changes with
  motor-regression, retain applicable verified improvements, resolve actual
  actuator variant/profile and vendor commissioning evidence. CAN-03 follows
  with cyclic/transport integration. No motion or physical release authorized.


## 15 December 2026 — CAN-02 commissioning reconciliation

CAN-02 remains IN PROGRESS. Imported reviewed requested/active mode checks,
pre-enable/early-enable rejection, and calibrated conversion helpers with
negative regression cases in `459438033deb45453e90103668406408dc8c137d`.
Operator reported 67/67 host CTest PASS (84.12 s) after the requested pull/build;
the submitted excerpt does not show HEAD, so exact local revision is not
independently confirmed. No hardware or ESP-IDF build evidence is added.
Exact J1–J3 nameplates, 6061 behavior, 261C disposition, physical calibration
and appropriate supply remain open. Do not assume the J2 101:1 provisional
profile is correct or waive active-mode and safe-state checks.

## CAN-02 actuator variant update (15 Dec 2026)

Operator confirmed J1/J3 M8010BE17B100L and J2 M8025BE25B100L. AVATAR catalogue pp. 6 and 9 specify 101:1 mechanical reduction for all three, 36 V ±10%, 3.5 A for J1/J3 and 7 A for J2. J1/J3 Python profiles now record these ratings and accept the exact suffix; J2 ratio remains unchanged. Added regression coverage for profile recognition and supply bounds. Historical aliases and verdicts preserved. Exact label information is operator-reported, not independent photographic evidence. The ratio is nominal, not measured command/feedback calibration. No motion limits or new physical authorization inferred. Specifications table left to operator. Python regression verification pending; CAN-02 stays IN PROGRESS for vendor commissioning and qualification gates.

## CAN-02 verification and disposition (15 Dec 2026)

Operator transcript confirms fast-forward to 6001d8b and Python 61/61 PASS
(0.089 s); host 67/67 previously reported. Profile and software commissioning
corrections verified to the extent of these host tests. CAN-02 remains BLOCKED
for full actuator commissioning acceptance, not failed on software. Continue
independent CAN-03 work; do not authorize powered motion.

Manual v1.6 pp. 14–15: 261C:00 is u16, independent of 1403:02;
zero disables internal synchronization, nonzero enables the internal 2 ms
time benchmark synchronization, 255 selects the external DIR mechanism.
Section 10.3 pp. 28–29 specifies one RPDO4/TPDO4 pair per addressed actuator,
then SYNC within the 2 ms interpolation period. It does not specify a
mandatory 261C initialization value for mode 7. Do not write an assumed
value or equate it with RPDO transmission type. Historical J2 AS/AT/AF
records in CAN_HARDWARE_AUDIT.md support cache-level synchronization only:
AS delayed cache until SYNC, 261C observed 1 afterward with no explicit
261C write; AT 5000/5000 changed-cache cycles at 2 ms, max cycle 557 us,
max feedback 266 us; AF withheld/replacement/duplicate SYNC checks 5/5.
Retain those historical observations without upgrading current campaign
BLOCKED rows or repeating accepted nominal trials. W showed retained
261C=1 at velocity entry and explicit clear/readback for mode 3; no general
production mode-switch policy is yet qualified.

Mode 6060=7 requested readback observed, 6061 silent in tested J2 states;
manual's work-mode list does not establish a substitute active-mode check.
Keep fail-closed BOOT. Observed 0007/0437 and 0414/0434 require vendor
controlword/state disposition and independently qualified safe enable/stop.
Do not treat heartbeat recovery as authorization (manual p. 30 explicitly
describes resumed operation on heartbeat return). Carry per-unit inhibited
configuration/evidence to CAN-06 and independent motion/stop/calibration
to CAN-07; unresolved actual-mode and enable criteria remain blockers.
Vendor clarification or reviewed equivalent evidence is required before
releasing a production commissioning sequence.

CAN-03 first isolated change: reuse the release candidate's portable signed
32-bit wire decode and boundary tests. Existing strict DLC checks retained.
No hardware transport or motion behavior added by this change; host
verification pending. Further master/transport reconciliation follows.

## CAN-03 portable master reconciliation (15 Dec 2026)

Operator reports 67/67 CTest PASS (73.64 s) after requested signed PDO
revision cf5c9b1; HEAD not shown in excerpt. Reuse release candidate's
canonical master, confirmed-cycle and sticky fault latch, tests and source
ownership checks. Retain motor-regression's receive-only API and its
no-heartbeat regression; receive-only polling does not arm a confirmed cycle.
CM7 source/header forward to the root implementation, keeping existing build
entry paths. Mark current physical TWAI and FDCAN backends as requiring
confirmed-cycle callbacks but leave callbacks unset; motion permission denied
until transport qualification. Raw diagnostic APIs and read-only DPROD remain
separate. SIL Kit explicitly queue-only. Existing FDCAN target work deferred.
No claims of hardware timing, EMCY containment, independent stop, remote
cache purge or ESP32 build success. Host build/test of this integration
pending. Review fault traffic and actual ESP32 timestamps in next work.

## CAN-03 confirmed-cycle follow-up (15 Dec 2026)

Operator reports 67/67 host CTest PASS (74.41 s) after requested b5781f3
pull/build; transcript excerpt omits HEAD. Added conservative default
CiA 301 EMCY COB-ID handling for configured nodes while strict motion
permission is granted or during confirmed cycle. Error, reset and malformed
emergency frames latch permission; healthy heartbeat cannot rearm.
Added host fixtures for poll and in-cycle arrival. Actual vendor EMCY
support/configuration remains unverified. Host verification pending.

TWAI inspection: existing TX callback time is an observation (upper bound),
RX queue stores only CanFrame, and the generic send waits up to 100 ms.
There is no defensible receive timestamp lower bound or absolute-deadline
confirmed adapter yet. Do not bind those callbacks by pretending dequeue
time is a wire timestamp. Physical backend motion veto retained. Review
ESP-IDF timestamp capability and driver ordering before implementing a
confirmed adapter; WL-PANIC-01 and W-CAN-01 still open.

## CAN-03 transport capability review (15 Dec 2026)

Operator reports 67/67 CTest PASS (74.32 s) after requested 9bb5003
pull/build; submitted excerpt omits HEAD. Default-EMCY host regression
reported passing; physical AVATAR EMCY support remains unverified.

ESP-IDF v6.1 source reviewed: components/esp_hal_twai/esp32/include/hal/twai_ll.h
sets received header timestamp to zero (line 827); the driver
components/esp_driver_twai/esp_twai_onchip.c substitutes esp_timer_get_time()
in _node_parse_rx if hardware did not populate it (lines 657–659).
See https://github.com/espressif/esp-idf/blob/v6.1/components/esp_driver_twai/esp_twai_onchip.c#L650-L661
and https://github.com/espressif/esp-idf/blob/v6.1/components/esp_hal_twai/esp32/include/hal/twai_ll.h#L827.
Merely enabling timestamp_resolution_hz therefore does not establish the
required wire receive lower bound on the original ESP32. Do not relax the
portable timing contract or bind unqualified callbacks. Need a separately
verified correlation mechanism or final MCU transport with hardware
timestamps. First compile existing DPROD image on installed Windows ESP-IDF,
without flash; check actual local SDK implementation. Keep production motion
veto, prior hardware evidence and open TWAI failure investigations intact.

## Current work order (15 Dec 2026)

Operator requires CAN-02 closure before CAN-03 resumes. CAN-02 IN PROGRESS;
CAN-03 PAUSED. Preserve existing commits and verified host results.
Windows DPROD build at f8f182c was interrupted by dependency-file/path-length
failure; retry deferred.

Closure order:
1. Resolve mode verification (6060 vs silent 6061), vendor control/status
   semantics (0414/0434, 0007/0437), and mode-7 261C initialization/retention
   using manufacturer clarification or independently reviewed equivalent
   evidence. Preserve prior J2 D04J/D05-t/AS/AT/AF observations; do not repeat
   accepted tests solely for counts.
2. Implement and regress the supported commissioning contract without
   converting silence to success or weakening motion authorization.
3. Review closure evidence and remaining per-unit commissioning, calibration,
   and stop dependencies. Preserve CAN-06/CAN-07 scope; do not silently waive
   or reassign unmet CAN-02 criteria.
No motion or state-changing hardware procedure authorized by this update.

## CAN-02 J1 actual-mode probe (15 Dec 2026)

15 Dec 2026, J1 M8010BE17B100L/node 1, standalone D03 mode selector; operator serial transcript (exact firmware HEAD and measured supply not printed). Observed 701#05, 6041:00 u16=0414, 260E:00 u16=0000, then exact 601#4061600000000000 TX completed (callback success and frame match); 6061:00 TIMEOUT, no SDO response or explicit abort. 3/3 TX, 2 valid uploads, 1 timeout, 36 TPDO frames observed, TEC/REC/bus errors/RX drops/callback drops=0; no writes or motion command. D03 ACQUISITION FAIL/STOPPED is preserved; actual-mode verification remains BLOCKED. This reproduces J2 object-level silence in another actuator family, not proof of universal unsupported OD or active mode. No independent physical calibration or enable/stop qualification. Prior requested mode1 snapshot is historical, not contemporaneous with this probe.

Both observed AVATAR families exhibit silence for 6061. Do not replace required mode evidence with an ACK or bypass on timeout. Next resolve vendor-specific commissioning contract using existing J2 evidence and manufacturer clarification; no further identical J1/J2 reads. CAN-03 remains paused.

## CAN-02 J1 fresh baseline (15 Dec 2026)

15 Dec 2026 standalone J1/node1 D05-d: COMPLETE_READ_ONLY 23/23 uploads and 23/23 TX, four 701#05 heartbeats at ~1000 ms; TEC/REC/bus errors/RX drops/callback drops=0. Node 2615=1, CW0002/SW0414/alarm0000, 6060=1, 1017=1000ms, 1016:00=1, 1016:01=007F03E8 (127/1000ms), actual6064=001B774A, target607A=0, 606C=0, current6078=8, 6079=2C16 (11286/327=34.51V drive-reported, not independent supply measurement), 6081=1500, 6083=20000, 60FF=0, 260A/B=32768/8192, 261C=0, RPDO4 ID501/typeFF, TPDO4 ID481/typeFF. Fresh baseline matches historical cold settings; stale/zero cache is not neutral, consumer timing differs from J2/production candidate. No NMT, heartbeat restoration, writes, SYNC or motion. Firmware HEAD not printed. Actual-mode, vendor enable/stop and mode7 261C policy still unresolved. D05 m/t remain J2-only, do not bypass locks or extrapolate J2 enable behavior to J1.

No further identical discovery needed. Use existing vendor-specific J2 register evidence and manufacturer clarification for unresolved semantics; no J1 state-changing selector authorized.

## CAN-02 J1 D04I (15 Dec 2026)

15 Dec 2026 J1/node1 standalone D04I operator transcript: initial HB05 (3 consecutive, 70 TPDOs), baseline mode1/CW0002/SW0414/alarm0/1017=1000/typeFF; addressed NMT PRE-OP 000#8001 confirmed, five HB7F and zero TPDO. 6061:00 and 2620:00 each TIMEOUT_250MS without explicit abort; distinct 6041 readback succeeded after each, four consecutive HB7F and no TPDO per subsequent observation; final seven-field baseline unchanged. 26/26 TX, TEC/REC/bus errors/RX drops/callback drops=0, characterization complete, left PRE-OP. No SDO writes, NMT Start, SYNC or motion. This is successful state/exception characterization, not actual-mode or travel-limit proof. Exact firmware HEAD and independent physical inhibition evidence not included in transcript. Retain historic batch verdicts.

Next existing D04J mode-7 request/readback is conditional on independently verified continuous physical torque inhibition and its unchanged live PRE-OP baseline checks. No actual-mode exception or motion release.

## CAN-02 J1 D04J (15 Dec 2026)

15 Dec 2026 J1/node1 standalone D04J: HB7F and zero TPDOs before/after; precondition 6060=1, CW0002/SW0414/alarm0, 1017=1000ms, RPDO4 type FF. One 6060:00 u8=7 write (601#2F60600007000000) acknowledged (581#6060600000000000), subsequent matching mode7 readbacks before and after 6061 probe. 6061 TIMEOUT_250MS without explicit abort. Other baseline fields unchanged; 23/23 TX, TEC/REC/bus errors/RX drops/callback drops=0. D04J REQUESTED_MODE_READBACK PASS; ACTUAL_MODE_READBACK UNVERIFIED. Left PRE-OP, requested mode7; no NMT Start, enable, target, SYNC, save or automatic restore. Operator transcript; firmware HEAD and independent physical inhibition evidence not included. No actual-mode or motion authorization inferred.

Both tested actuator families accept mode7 requests while 6061 remains silent. Do not infer active mode, replace the mode check with unconditional success, or authorize motion. CAN-03 remains paused.

## CAN-02 J1 D04K candidate (15 Dec 2026)

Adapt existing inhibited PRE-OP configuration test to observed J1/node1
consumer default 127/1000 ms (0x007F03E8). Retain all original baseline,
PDO profile and state checks; for J1 only, confirm this exact consumer
before writing 127/2000 ms, read it back with complete baseline, then
perform existing producer 100 ms and RPDO4 type 1 writes. Read 261C before
and after, never write it. No NMT Start, heartbeat restoration, enable,
targets, SYNC or save. J2 existing baseline and two writes unchanged.
Require independent continuous physical torque inhibition, rated supply,
secured unloaded fixture and independent stop. No retries after mismatch.
Candidate not built or tested on hardware by reviewer; no actual-mode
proof or motion qualification. User may run only with all prerequisites.

## CAN-02 J1 D04K verification (15 Dec 2026)

15 Dec 2026 J1/node1 standalone adapted D04K operator transcript: PRE-OP mode7/CW0002/SW0414/alarm0, initial consumer127/1000ms, producer1000ms, typeFF. Three volatile writes ACK and verified: 1016:01=007F07D0, 1017=100, 1403:02=1. All 11 profile fields match, RPDO4 501 mapping607A0020, TPDO4 481 typeFF mapping60640020/60410010. 261C:00 u16=0 before and after profile writes (also previously 0 before mode7 request). 35 HB7F spaced 100000us, no TPDO. 57/57 TX, zero TEC/REC/bus errors/RX drops/callback drops. D04K CONFIGURATION_READBACK PASS. Left PRE-OP with requested mode7, no heartbeat restoration, NMT Start, enable, targets, SYNC, save. Functional synchronization and active-mode proof remain open; no physical torque/stop qualification inferred. Exact HEAD not printed; output identifies adapted J1 path. No repeat nominal configuration required.

## CAN-02 J1 D04L (15 Dec 2026)

15 Dec 2026 J1/node1 D04L operator transcript: initial PRE-OP HB7F (35 consecutive, no TPDO), mode7/CW0002/SW0414/alarm0, producer100ms, consumer127/2000ms, RPDO4 type1. 30 controller heartbeats at nominal 100ms, 29 drive heartbeats during train. Last controller TX observation 9420499us; 21 drive heartbeats during withdrawal, observed 04 at elapsed 2039869us. 39/39 TX, TEC/REC/bus errors/RX drops/callback drops=0. D04L characterization complete; no recovery sent. PASS for observed watchdog state transition, not alarm-register verification or physical stop. No exact firmware HEAD or independent torque-inhibition evidence printed. Next D04M passive 04 alarm readback; keep existing state, no heartbeat restoration.

## CAN-02 J1 D04M (15 Dec 2026)

15 Dec 2026 J1/node1 D04M operator transcript: 35 consecutive HB04 before and after four valid SDO uploads; no TPDOs. 260E:00=0020, 6041:00=0414, 6040:00=0002, 6060:00=7. 4/4 TX, zero TEC/REC/bus errors/RX drops/callback drops. D04M characterization complete, stable 04, no recovery sent. PASS alarm register and state readback. Healthy PRE-OP and watchdog alarm share CW/SW on this bench: statusword alone is insufficient to distinguish watchdog condition. Production must consider heartbeat state and vendor alarm evidence, not just statusword. No physical stop evidence; exact firmware HEAD and independent inhibition evidence not printed.

## CAN-02 J1 D04N (15 Dec 2026)

15 Dec 2026 J1/node1 D04N operator transcript Pasted text(20261215-101027).txt: initial HB04 and alarm0020, mode7/CW0002/SW0414, configured consumer127/2000ms, producer100ms, RPDO4 type1. 30 controller heartbeats, 29 drive RX, mean/min/max 100071/99999/102060us. PRE-OP and alarm0 recovered without explicit reset or controlword. Planning snapshot actual6064=001B7741, target607A=0, velocity606C=0, current6078=8, voltage6079=2C08, 6081=0, 6083=20000. Earlier D05-d 6081=1500; intervening mode/config/watchdog stages did not sample 6081, so cause/timing of change cannot be isolated. Do not infer neutral target from zero or assume profile retention. Alarm returned at observed 2329881us since last controller TX (D04L 2039869us); final 04/0020 and unchanged CW/SW/mode and profile, 64/64 TX, zero TEC/REC/bus errors/RX drops/callback drops. PASS register-level recovery and watchdog return, not physical stop, active mode, or restart qualification. Exact firmware HEAD/independent inhibition not printed. No further recovery required merely to reproduce results. Keep J1 inhibited in current alarm state.

J1 startup and heartbeat behavior now characterized at register level. Resolve remaining vendor active-mode and enable/disable contract and mode-7 SYNC semantics using existing evidence, without repeating accepted tests. No J1 D05 state-changing sequence approved. CAN-03 remains paused.

## CAN-02 J1 D05-b candidate (15 Dec 2026)

Add separate J1/node1 disable-only selector b with explicit B confirmation,
exact D04N 04/0020 mode7 CW0002/SW0414 configuration, zero profile speed,
zero velocity target and stationary velocity readback prerequisites.
Bounded inhibited heartbeat recovery, one CW0000 request and register
observation, then heartbeat withdrawal and terminal 04 monitoring.
No NMT, profile/mode/target writes, SYNC, enable requests or save.
No target neutrality inferred; do not extend J2 t profile to J1.
The existing J2 control characterization and default mode1 expectations
are unchanged. Independent continuous physical torque inhibition remains
mandatory including heartbeat recovery; cutoff alone insufficient.
Candidate source reviewed, not compiled or hardware validated by reviewer.
A PASS would establish only the observed register-level disable response,
not active mode, physical stop or enable semantics.

## CAN-02 J1 D05-b result (15 Dec 2026)

15 Dec 2026 J1/node1 D05-b operator transcript Pasted text(20261215-101534).txt: adapted b/B path built and executed. Initial HB04/0020, mode7, CW0002/SW0414, producer100ms, consumer127/2000ms, RPDO4 type1, 6081=0, 60FF=0, 606C=0. Inhibited controller HB recovery observed PRE-OP/alarm0 and unchanged baseline. Post-recovery 606C returned signed16 raw FFFF (-1 count, nominal -0.1 motor rpm per manual); exact-zero guard correctly stopped before any controlword or target write. D05_CONTROL_END STOPPED steps=0, cache_ack=0; D05_J1_DISABLE_END STOPPED reason READBACK_MISMATCH. 68/68 TX and zero TEC/REC/bus errors/RX drops/callback drops before and after trace; terminal RX NOT_RUN, final alarm recurrence not verified by this run. Do not treat this as a failed disable command, CAN transport fault, confirmed motion, or successful stop. Independent physical inhibition and final safe state must be maintained/verified; no further heartbeat restoration authorized here. Review stationary signed velocity variation and position evidence before defining a defensible guard; no unconditional bypass. Exact firmware HEAD not printed. CAN-02 remains open.

## CAN-02 J1 post-D05-b terminal verification (15 Dec 2026)

15 Dec 2026 J1 D04M follow-up after D05-b guard stop: stable HB04 (35 before, 36 after), no TPDO, alarm260E=0020, CW6040=0002, SW6041=0414, requested6060=7. Four successful uploads and 4/4 TX; zero TEC/REC/bus errors/RX drops/callback drops. No heartbeat restoration or writes. Terminal register state now verified; D05-b remains stopped with zero controlword writes. No physical stop or actual-mode claim.

Added [AVATAR_CAN_FSM.md](AVATAR_CAN_FSM.md) as an evidence-driven model of independent NMT, drive-register and configuration dimensions. Existing audit and joint evidence remain authoritative. CAN-02 open, no production or test behavior changes.

## Shared AVATAR FSM scope (15 Dec 2026)

Confirmed single behavioral FSM for J1–J3, with transition IDs independent of joint, per-model/node parameters, and per-joint evidence coverage. J3 remains unqualified. J2 historic evidence is to be reconciled before retesting. Current J1 C07 mode7 disable-only result remains STOPPED before write; test source and authorization guards unchanged in this documentation-only increment.

## CAN-02 C07 revised J1 disable diagnostic (15 Dec 2026)

D05-b now checks five signed velocity/position pairs in each of three windows plus the control response, total span <=2 raw counts, velocity raw restricted to 0/1/FFFF. Prior J1 D06-c stationary span1; previous D05-b stopped on FFFF. Diagnostic bounds only, not calibrated physical limits. Maintain exact alarm/mode/CW/SW, zero velocity demand and zero profile speed guards, add rated-voltage and RPDO4 type readbacks. Continuous independent physical inhibition mandatory, no target/mode/NMT/SYNC/enable writes. Existing J2 paths unchanged. C07 remains pending hardware evidence; source changes not compiled or run by reviewer.

## CAN-02 J1 C07 observation (15 Dec 2026)

15 Dec 2026 J1 revised D05-b C07: STOPPED before controller heartbeat restoration or controlword write, 19/19 TX, all CAN/error/drop counters zero. Existing HB04/0020, CW0002/SW0414, requested mode7, consumer127/2000ms, producer100ms, RPDO4 type1, 6081=0, 60FF=0 confirmed. Voltage raw 2C08. First three velocity/position pairs +1/001B773C, +1/001B773B, 0/001B773E; signed positions 1799996,1799995,1799998; span3 exceeds provisional diagnostic bound2. This is a guard stop, not a failed disable transition. No heartbeat restoration attempted, no writes. No inference of motion or physical stop. Do not repeatedly widen the guard. Add standalone D05-n read-only 60 paired feedback samples, nominal 50ms spacing plus SDO processing, exact initial/final alarm/profile checks and no recovery; characterize actual variability before deciding a defensible diagnostic criterion. Existing b limits unchanged. New selector uncompiled/unrun.

## CAN-02 J1 feedback characterization (15 Dec 2026)

15 Dec 2026 J1 D05-n summary: COMPLETE_READ_ONLY, 60 samples, 59 velocity samples within raw +/-1, min1799996/max1800000, span4, first1799996/last1799998, delta2. 140/140 TX, zero TEC/REC/errors/RX drops/callback drops; final stable HB04. No heartbeat restoration or writes. PASS data acquisition, not stationary qualification. Raw sample list was not supplied; magnitude/time of one velocity outlier unknown. C07 stationary guard remains unresolved, no threshold increase. Separate C08 proposed alarm-state disable observation from exact known 04/0020 mode7 CW0002/SW0414, zero speed/velocity-demand settings; strict alarm-only RX and freshness, rated-voltage readback, one CW0000, readback and continued alarm observation. No heartbeat restoration, targets, NMT, SYNC or enable, no automatic restart. Continuous independent physical inhibition remains mandatory. Different context than C07; not a workaround or evidence of physical torque removal. Candidate not build-verified.

## CAN-02 J1 C08 diagnostic correction (15 Dec 2026)

15 Dec 2026 J1 D05-q C08 operator summary: STOPPED attempted=0 acked=0 UNEXPECTED_STATE; 1/1 TX (601 upload 260E), zero CAN errors/drops. No CW write or HB recovery. Source review identified a diagnostic defect: alarm-only classifier accepted exclusively HB04 and ran before SDO transaction matching, so even a valid solicited 581 reply was rejected. Exact rejected frame omitted from supplied summary; source defect confirmed, observed frame identity not independently confirmed. Fix scoped to in-flight SDO classification in alarm-only mode: route SDO replies through existing exact node/index/subindex/type/width/deadline checks. Orphan SDO, non-HB04 unsolicited traffic, stale heartbeat, existing entry guards and one-disable-only restriction unchanged. C08 still unverified; corrected code not build/hardware verified.

## CAN-02 J1 C08 result (15 Dec 2026)

15 Dec 2026 J1 D05-q C08: operator summary COMPLETE_REGISTER_ONLY attempted=1 acked=1 reason=NONE, 38/38 TX, zero TEC/REC/bus errors/RX drops/callback drops. Reviewed corrected source be94ae5 requires initial HB04/alarm0020/CW0002/SW0414/requested mode7, zero speed and velocity demand, rated voltage, and profile; one CW0000 write then ACK and exact CW0000 readback, SW0414 or0434, alarm0020 and continued HB04. Exact final SW value not included in submitted summary; do not choose between 0414/0434 until full readback line available. Target cache unchanged, checked mode/configuration retained per completion predicates. Before position001B773A, after001B773D, delta+3 raw counts; velocities0/0. PASS register-level alarm-state disable observation, no heartbeat restoration or other state-changing writes. No physical torque removal, stationary bound, active mode or recovery qualification inferred. C07 healthy PRE-OP response remains open. No repeat of C08 necessary.

## CAN-02 N10 J1 recovery with CW0000 (15 Dec 2026)

After C08, add D05-h / H candidate: exact existing HB04/alarm0020, CW0000 and accepted SW0414/0434, requested mode7, profile/velocity demand zero, rated voltage, known heartbeat/PDO configuration, near-zero signed velocity. Snapshot target/actual, 10 controller heartbeats at 100ms, verify PRE-OP/alarm0 and retained CW0000/target, cease heartbeat and verify final HB04/alarm0020 and retained CW0000/target. No SDO downloads, NMT, SYNC, target, enable or restart. Retained target may be non-neutral; continuous independently verified hardware torque inhibition with logic powered mandatory, cutoff alone insufficient. C07 unchanged, N09 blocked. No new verified FSM edge until evidence; candidate not compiled or hardware validated by reviewer.

## CAN-02 J1 N10 result (15 Dec 2026)

15 Dec 2026 J1 D05-h N10: operator summary COMPLETE_REGISTER_ONLY, hb_sent=10, preop_seen=1, relatched=1, reason=NONE; 52/52 TX, zero TEC/REC/bus errors/RX drops/callback drops. Final stable HB04 (35 consecutive, zero TPDO), CW0000/SW0414/alarm0020, actual001B773C, target00000000, velocity0000. Reviewed candidate source 5dc4865 requires initial exact alarm baseline CW0000, accepted SW0414/0434, requested mode7, known heartbeat/PDO profile, zero speed/velocity demand, rated voltage and near-zero signed velocity; then PRE-OP/alarm0 and retained CW0000/target, and final alarm recurrence with same controlword and target. PASS register-level recovery and retention in this context. Exact entry/recovered SW, timing trace and firmware HEAD not included in supplied summary. Final target differs from actual: not neutral. No SDO downloads, NMT, SYNC, enable or physical stop/torque qualification. C07 remains open, N09 blocked; no further repeat of this recovery needed.

## CAN-02 J1 retained profile and P06 (15 Dec 2026)

15 Dec 2026 J1 post-N10 D05-d COMPLETE_READ_ONLY: 23/23 uploads and TX, stable HB04, no errors/drops. 2615=1, CW0000/SW0414/alarm0020, requested6060=7, 1017=100, 1016:00=1/:01=007F07D0, 6064=001B773C, 607A=0 (not neutral), 606C=1, 6078=8, 6079=2C08, 6081=0, 6083=20000, 60FF=0, 260A/B=32768/8192, 261C=0, RPDO4 501/type1, TPDO4 481/typeFF. No recovery or writes. Configuration retention confirmed within sampled fields. 261C remains zero independently of configured RPDO4 type1; no functional SYNC evidence added. P06 proposed D05-f/F isolated alarm-state one fresh actual-position 607A write/readback, strict current alarm and CW0000/SW0414/profile/mapping, existing +/-1 velocity and <=2-count diagnostic envelope unchanged, fresh sample/frame checks, verify retained state and 261C0, no heartbeat restoration/NMT/enable/RPDO/SYNC. This is a distinct alarm-state cache experiment, not proof of actual-mode, absolute execution or calibrated physical neutrality. Continuous independent hardware torque inhibition with CAN alive mandatory. Stop on first mismatch; no retries, no widened tolerance. New candidate not build-tested.

## CAN-02 J1 P06 split verdict (15 Dec 2026)

15 Dec 2026 J1 D05-f/P06 operator log Pasted text(20261215-104903).txt: initial stable HB04 (35), CW0000/SW0414/alarm0020/requested7, actual001B773C, target0, profile and velocity demand0, SYNC control261C=0, SYNC COB80/RPDO4 501 type1 map607A0020. Five stationary position samples and fresh pre-write sample all001B773D, accepted velocity 0/-1. Exact SDO download601#237A60003D771B00 acknowledged581#607A600000000000. Post-write actual and target001B773D, sampled span0, same CW/SW/alarm and profile, 261C0; final35 HB04/no TPDO and target readback unchanged. Firmware COMPLETE_REGISTER_ONLY attempted1/acked1. Register behavior VERIFIED in this context, not physical neutrality/torque or actual mode. TRANSPORT FAIL: 59/59 TX but REC87, TEC0, 10 bus-error events (8 stuff, 2 bit), no RX/callback/trace drops. Error cluster timestamps64682427–64739138us (56.711ms), after post-write velocity response at64680917us and before next observed HB at64760202us; overlaps subsequent 261C upload. Causality/root cause unestablished. Diagnostic completion marker did not enforce clean bus counters: do not promote to unconditional P06 PASS or use to authorize further state-changing tests. OPEN J1-CAN-01. Maintain independent hardware inhibition; no heartbeat restoration, PDO or SYNC while fault unresolved. Next existing D04E passive 10s observation (application TX0, normal CAN ACK possible), inspect heartbeat distribution and all CAN counters/error traces; no repeat cache write. If errors persist, verify physical bus wiring, termination, supply/transceiver and bit timing with appropriate isolated/deenergized checks before further commands. A clean passive interval alone does not establish root cause or loaded transport reliability. Future test acceptance must include explicit transport gate; no firmware changes in this evidence-only commit.

## CAN-02 J1 transport follow-up and scope discipline (15 Dec 2026)

15 Dec 2026 J1-CAN-01 follow-up: operator reports possible accidental wiring disturbance during P06; cause not independently confirmed. D04E 10 s passive application TX0, 100/100 HB04, no PDO/other/invalid, zero TEC/REC/errors/drops/callback errors. Subsequent D05-d COMPLETE_READ_ONLY 23/23 uploads and TX, stable HB04, zero TEC/REC/errors/drops/callback errors. CW0000/SW0414/alarm0020/requested7; actual and retained target both001B773D, velocity0, current8, voltage2C08, profile0, acceleration20000, velocity demand0, 261C0, producer100, consumer127/2000, RPDO4 501/type1, TPDO4 481/typeFF. P06 register transition and cache retention independently corroborated on clean read-only run. Original P06 transport FAIL retained, event not reproduced; immediate passive/read-only follow-up gate satisfied, no additional duplicate nominal tests. Root cause remains unconfirmed, not a claim of full transport reliability. CAN-01 baseline work package remains CLOSED; CAN-02 IN PROGRESS and CAN-03 PAUSED. Next prioritize production commissioning contract and existing J2 AS/AT/AF evidence, not repeated J1 nominal watchdog/cache tests. Actual-mode/enable criteria and 261C disposition remain unresolved; no powered motion or authorization relaxation.

## CAN-02 production and shared FSM gap reconciliation (15 Dec 2026)

### AVATAR conservative pre-SYNC candidate (CAN-02)

The shared startup profile now additionally uploads 260E:00 (u16 alarm=0) and 261C:00 (u16 pre-SYNC baseline=0) before NMT Start. Any nonzero value, missing response or wrong width fails the existing startup gate. This is a conservative candidate restriction based on observed pre-SYNC baseline, not an asserted mandatory manufacturer value. No 261C write or implicit normalization is introduced. J2 AS/AT/AF establish cache behavior after SYNC, not actual-mode proof. A retained 1 or other value requires reviewed vendor-specific handling; do not restart automatically. J1 P06 and subsequent D05-d establish register-level cache equality and retention only. Simulation returns an explicit zero pre-SYNC fixture for 261C, not a model of its internal transitions. No changes to the active-mode, pre-enable status, motion permission or recovery restrictions. Existing 11-check DPROD captures remain historical evidence only; the revised 13-check/19-upload parser requires new schema for new captures, without rerunning accepted nominal tests now.

Reconciled J2 reset/Start/Stop/PDO gating and cache evidence into AVATAR_CAN_FSM.md section 6; preserve per-unit gaps and physical release blockers. Extended shared profile to 13 read checks, exact SDO fixtures, simulated u16 alarm and explicit zero pre-SYNC fixture, DPROD parser/inventory and Python fixture. Existing BOOT checks reject nonzero alarm/SYNC baseline before NMT Start; no mode/status or motion gates weakened. No new hardware test requested. Existing host startup fault injection iterates all checks. Build/CTest/Python not executed by reviewer; verify integrated revision. CAN-02 remains IN PROGRESS, CAN-03 PAUSED; 6061 and vendor enable semantics remain blockers, as does reviewed 261C policy.

## CAN-02 closure batch (15 Dec 2026)

15 Dec 2026 operator-reported host regression after requested 72b774d pull/build: 67/67 PASS, 0 failures, 77.32s. Local HEAD omitted. Offline tools/can02_closure.py checks branch/clean tracked source, reuses reported host evidence only if host tree unchanged (optional full rebuild), runs Python regression and emits one verdict with preserved register evidence and explicit mode/enable/SYNC blockers. DPROD assessor independently checks emitted 13-entry expectation schema; fixtures reject wrong widths and false expected values for 260E/261C. No CAN transmission. Reviewer did not execute the new batch locally. Manual v1.6 p15 describes vendor CW/SW bits and 6060 work mode; pp28–29 describe RPDO4/SYNC timing; pp14–15 describe 261C values but do not settle supported pre-SYNC initialization/retention or independent active-mode criterion. No new nominal hardware runs requested. CAN-02 open and CAN-03 paused.

## CAN-02 targeted hardware campaign (15 Dec 2026)

### CAN-02 targeted hardware closure campaign (15 Dec 2026)

No repeat of verified nominal NMT/watchdog/cache or 5000-cycle J2 tests.

| ID | Missing evidence / test | Acceptance / limits |
|---|---|---|
| Q02-A / P04 | Independent active-mode indication: inspect manufacturer-supported live indication / protocol trace; correlate with requested mode transitions, do not repeat bare 6061 timeouts | PASS only for documented independent active mode or reviewed mode-discriminating functional evidence under separately approved physical qualification. 6060 ACK/readback, TPDO4 or cache staging alone are insufficient. Currently BLOCKED. |
| Q02-B / C07 | At next legitimate CW0002, requested7, HB04/alarm0020 entry, use existing guarded D05-b to recover to healthy PRE-OP and characterize the transition with its exact entry/feedback checks; do not restore CW0002 merely to reproduce entry. Evaluate raw CW/SW bits using vendor p15; compare against already observed mode1 J2 C01–06. | Exact 0000 ACK/readback, documented status response and no unexpected state/alarm/position changes. This closes the specific register edge only. Any mode7 enable-like transition requires reviewed vendor sequence and independent physical qualification; no raw-status proof of torque. Currently BLOCKED by current CW0000 entry and vendor enable criteria. |
| Q02-C / P05 | DCAN02: J1 existing HB04/0020/CW0000/requested7, retained cache; one same-target RPDO4 followed by one SYNC; read 261C before recovery, after PRE-OP recovery, after Start, after RPDO (before SYNC), after SYNC, after PRE-OP and after alarm recurrence. | Exact approved entry, current limit within J1 nominal rating encoding, fresh equal cache, zero profile/velocity demand, independent continuous hardware inhibition, unchanged CW0000, accepted raw SW0414/0434, sampled position span<=2 and low speed; exact mapped frames, clean bus, no retries. Distinguish observed 0/1 transition from mandatory vendor initialization policy. Stop if pre-SYNC value unexpectedly changes, other unsupported values or any guard fails. Intentional observation delay not production 2ms cycle. No new target, SDO downloads, enable, mode change or reset. |

DCAN02 is a new isolated candidate, built only for J1/node1 with TX idle fence. It is **not** a complete CAN-02 closure test, and P04 and C07 are explicitly reported BLOCKED/NOT_RUN rather than falsely passed. The physical test is conditional on independent torque inhibition with logic alive, not an emergency cutoff alone. The selected diagnostic current-feedback raw cap 100 and existing position/velocity guards are conservative observations, not calibrated safety limits. Initial current-limit register 261D may differ; stop rather than change it. TX/RX ordering uses software callback observations, not qualified hardware freshness timestamps. Candidate requires ESP-IDF compile and bench verification. No production or other joint changes. Retain vendor clarification requirement for 261C supported restart/mode-change behavior, active-mode indication and safe enable semantics. No automatic recovery after any failure.

## After J2_Qualification_Next.zip

- Reuse the accepted D08-a and 2B through D04N captures. Run `--phase 2C-remaining` for 2C only. Type `cold` at the physical checkpoint after actual motor repower. The latest state `04` with mode 7 and alarm `0020` is the expected D04N exit and cannot authorize 2C by heartbeat restoration.
- Three separate reviewed Batch 4 motion entry points implement calibrated absolute and controller-relative targets, bounded reversal and live/continuous velocity, and 500 Hz single-axis streaming. They require calibrated fixture data, exact transport review evidence, live entry checks and individual attended arming. The operator supplies independent motion, normal stop, physical fault and restart observations for consolidation. Begin with the runbook's calibration procedure.
- The timed TWAI path now rejects ACK/error evidence even with nominal callback completion and latches before a follow-on command. SDK assertion root cause and the intermittent ACK source remain unresolved. No firmware was flashed during this work. Hardware motion remains pending approved calibration, transport disposition and attended testing.

## J2 follow-up

- Consolidation starts with `J2_node2_20261214T210558Z` and retains source verdicts. The matched cold defaults are 1,000 ms and RPDO4 type 255. A separate event-timer read accounts for the idle TPDO4 diagnostic. D06 reference still requires independent calibration.
- The latest 2B and 2C cold-labelled captures are retained PRE-OP mode1, 100 ms and type 1. 2B stays cold-gated. The existing inhibited D05 p/r sequence now accepts the exact warm 2C entry when selected explicitly, with no changes to its live firmware guards.
- Added dedicated cold position-interface audit, isolated ACK/self-reception, and inhibited intentional-reset paths. The bounded W image now enforces its cold prerequisites before recovery. The most recent bounded trace contains zero and disable evidence. Physical normal-stop requires the separate hashed observation record.
- The audit preserves WL-PANIC-01 and the heartbeat ACK fault as separate open issues. Expanded motion, calibrated travel and physical moving fault-stop remain locked. The runbook has the exact attended commands and offline ZIP export.
- Follow-up verification includes 58 runner tests, static Python and diff checks, read-only replay and builds for DREG2R, DREG2C, DREG3X, DREG3Y, DREG3A, DREG3R and DREG4W. New hardware paths are pending attended execution.

## Baseline at 9812663

- Canonical CANopen/PDO sources feed the ESP32 harness. DPROD uses the production master's bounded receive-only path. The six-axis Joint Drive ports are exercised by host fixtures.
- The CLI selects actual joint/node and startup, validates per-unit identity and J2 supply, runs the available chains, records UART and build artifacts, and validates evidence and source digests before resume.
- Batch 1 has a production read-only probe. Batch 2 uses the original inhibited J2 chains. Batch 3 defaults to per-unit timing and stress. Batch 4 has guarded transport preflight and one attended bounded J2 velocity candidate.
- Verified offline with 57 runner tests, all four standalone host fixtures through the common CLI, five native CAN fixtures, production state-machine alignment and P04 on Ubuntu/WSL, Python compilation, CRLF-aware diff checks, and all ten ESP-IDF 6.1 campaign builds.
- This baseline included broader system validation. Use the current scope and runbook for J2 completion.


15 Dec 2026 closure-batch operator transcript: fast-forward 72b774d..8ca7674, exact CAN02_BEGIN HEAD 8ca7674f237d65b44481b2a7922c97b96b7d9fa2. SOURCE PASS, HOST PASS_REPORTED 67/67 (77.32s), PYTHON PASS 61/61 (0.122s), NMT_WATCHDOG/CACHE/SYNC_CACHE VERIFIED_REGISTER. ACTUAL_MODE, ENABLE_STATE and SYNC_POLICY BLOCKED; CAN02_END BLOCKED. No serial access or motor commands. All current offline checks passed; the host result remains operator-reported with original local HEAD omitted. Do not repeat the completed offline or nominal hardware cases merely to obtain a CLOSED label. Next hardware qualification is conditional on reviewed vendor-specific acceptance criteria for P04, C07/C01–C06 and P05; no new test firmware or motion authorization is introduced by this result. CAN-01 CLOSED; CAN-03 PAUSED.

DCAN02 review correction: enforce cumulative error-event gate (additive d2d diagnostic accessor; existing behavior unchanged), and exact sampled cache equality with <=20ms software-observed position freshness immediately before NMT Start, RPDO4 and SYNC. No extra SDO downloads or weakened guards. New test image still requires build verification; all prior motion profiles remain locked.

15 Dec 2026 DCAN02 first hardware attempt at requested 15db65a: STOPPED ENTRY_PROFILE, 22/22 TX fence before/after, zero TEC/REC/errors/drops/error events, quiet1, hb_sent0/rpdo0/sync0. Source order: 21 exact profile checks then 261D current-limit upload, before 607A. No mismatch, timeout or SDO match failure marker in provided excerpt; the 261D value-range predicate is the likely cause, actual raw value absent. No state-changing command or SYNC executed; no qualification credit for P05. New r selector reads only 261D in existing HB04 and reports raw value plus candidate comparison, no configuration write. G prints value before predicate and uses distinct CURRENT_LIMIT_OUTSIDE_CANDIDATE reason. Range unchanged. Do not interpret 261D as a safety-rated clamp or automatically modify it. P04 and C07 remain required; no omission or waiver. New diagnostic build not yet verified.

15 Dec 2026 DCAN02-r operator result at requested 0f9d071 (build/flash verified by operator): COMPLETE_READ_ONLY, 261D=7003 (0x1B5B), within_candidate=0, fence before1/after1/fail0, TEC/REC/errors/drops/error events/trace drops all zero, quiet1, reasonNONE. Confirms entry rejection was current-limit configuration, not transport. Manual v1.6 p15 describes current threshold with units mA and last digit time-to-alarm encoding; 7003 is interpreted as approximately 7 A with 3 s delay, not an instantaneous clamp. Catalogue 20260730 p6 M8010(B)E17B100L rated current 3.5 A. Candidate test range 10..3509 is deliberately conservative and not a manufacturer-qualified maximum setting; 7003 is outside this candidate, not proof the drive is defective or incorrectly factory-configured. Q02-C remains BLOCKED pending reviewed J1-specific threshold and delay for this fixture/drive, including independent physical inhibition; no change to 261D or the guard authorized. Do not repeat r or G against unchanged settings. Use manufacturer/qualified commissioning review of current threshold and delay; verify approved readback before any guarded state-changing experiment. Q02-A active mode and Q02-B controlword remain required. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED. No firmware or production changes in this commit.

15 Dec 2026: user cannot access vendor commissioning software and requests ESP32 uploads only. Rechecked AVATAR CANopen manual v1.6 pp12–15: 2601:00 u16 is drive-output enable setting (documented 0/1, R/W; historical J2 readbacks outside range), 2613:00 u16 raw signed PWM, 2618:00 u16 stationary output setting, 2619:00 u16 special-mode setting distinct from 6060, 60FD:00 u16 input-port state. Manual lists 6060 work mode but not 6061; no independent active-mode proof or model-specific 261D threshold/delay established. DCAN02-a adds one 12-upload audit for these five registers and seven live context fields (6040/6041/260E/6060/261C/6078/6079) in existing HB04. Previous 261D=7003 already known and not repeated. Read-only selections a/r now enforce upload-only TX guard on all outbound frames. Preserve actual values even outside manual ranges; stop on timeout/malformed or unexpected traffic rather than corrupt transaction evidence. No HB restoration, NMT, download, PDO, SYNC, current-limit change or relaxed authorization. Readbacks do not qualify physical output or active mode. No fresh build verified; Q02-A/B/C remain open.

15 Dec 2026 DCAN02-a operator result at requested 540fbfc: COMPLETE_READ_ONLY 12/12, hb_sent/rpdo/sync=0, TEC/REC/errors/drops/event and trace drops=0, fence12/12 fail0, quiet1. Build and execution verified by operator; exact local HEAD not printed. J1 2601=6 (manual documented 0/1; historical J2=7), 2613=0, 2618=506, 2619=0, 60FD=0, CW0000/SW0414/alarm0020, 6060=7, 261C=0, 6078=8 (0.004A nominal), 6079=11272 (34.47V nominal). 2618 is documented stationary maximum output raw 0..609, low digit appears to encode alarm timing; detailed interpretation not independently verified. 2601 discrepancy prevents use as a binary enable indicator; do not infer a bitfield or physical torque state. Zero sampled PWM/current do not establish continuous physical inhibition. 261D=7003 remains outside conservative candidate. All read-only information targeted in Q02 obtained; repeating nominal uploads will not resolve actual-mode indication, controlword transition or SYNC policy. User restricted work to uploads only; no state-changing command proposed or authorized under this constraint. Q02-A/B/C remain unresolved; seek manufacturer written clarification for 2601, 6061/active-mode evidence, J1 261D allowed threshold/delay and 261C restart behavior. No firmware change. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED.

### CAN-02 stopping rule: completed software verification vs blocked hardware qualification (15 Dec 2026)

Re-reviewed StateMachine/Tests/test_joint_drive_boot.c: F04 explicitly injects 0414/0434 and premature 0437 after non-enable CW; F11 injects 6061 timeout/wrong value/wrong width; F01/F10 loops over every startup check including vendor alarm and 261C for readback mismatch, wrong width and timeout, before NMT Start. These cases were already covered in operator-reported 67/67 host run at requested 72b774d; Python 61/61 at exact 8ca7674. No repeat host suite is required for unchanged production source. DCAN02-r/a successfully acquired the remaining targeted read-only evidence; repeated SDO probes against unchanged state add no closure credit. Software fail-closed commissioning verification COMPLETE for current scope. Hardware positive-path qualification remains BLOCKED (P04 actual-mode, C07/mode7 enable sequence, P05 first SYNC/current-limit entry and supported 261C retention). Manufacturer/qualified commissioning clarification required before those state-changing tests: documented active-mode indicator, supported mode7 control/status sequence and 2601 encoding, approved J1 261D threshold/delay, 261C first-SYNC/restart policy. Independent physical inhibition remains a prerequisite for state-changing bench tests. Do not bypass or mark any missing test passed; no additional test code or production change justified by existing data. CAN-02 remains IN PROGRESS with external dependency; do not reopen CAN-01 or resume CAN-03 without operator direction. Do not treat completion of fail-closed verification as hardware commissioning or powered motion authorization.


15 Dec 2026 operator explicitly approved candidate J1 261D=3503 and reported independent hardware torque inhibition. Catalogue p6 establishes 3.5A rated current; manual v1.6 p15 describes current threshold and last-digit alarm delay. 3503 is an operator-approved engineering candidate retaining the observed 3s delay, not a manufacturer-qualified overload setting or approval of powered motion. DCAN02-C adds an isolated J1/node1 configuration-only selector, exact HB04/CW0000/alarm0020/requested7/261C0 and known watchdog/PDO, rated voltage, sampled near-stationary and cache guards. One exact 261D u16 download from known 7003 to 3503, exact ACK, immediate and delayed readback, terminal retained alarm/control/cache/config context, cumulative error gate, no retries, save, reset, automatic rollback or continuation. Already-3503 readback is accepted without a download. Any other old setting or failed/ambiguous response stops. C TX allowlist permits only SDO uploads and the one exact protection download. Existing G path now requires exact approved candidate rather than broad range; other gates unchanged. Separate explicit G run only after C verified and continuous independent hardware torque inhibition with logic alive. Build and physical results pending. Q02-A/B remain open; no test credit or closure inferred. CAN-01 CLOSED, CAN-03 PAUSED.

15 Dec 2026 DCAN02-C at requested 52533a2: COMPLETE_REGISTER_ONLY, old261D=7003/readback3503, attempted1/acked1, immediate/delayed readback verified, retained HB04/CW0000/SW0414/alarm0020/requested7/cache001B773D/261C0. Sampled actual001B773D then001B773E, current8, voltage11259, fence42/42 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. No HB restoration, NMT, PDO, SYNC, save or reset. Operator-approved candidate configuration verified, not a physical protection trip test. Subsequent G: 3503 retained, snapshot0 HB04/0020 pos001B773E, snapshot1 HB7F/0000 pos001B773D; CW0000 SW0414 requested7 cache001B773D sync0 unchanged, voltage11272/11259 current8. STOPPED CACHE_NOT_FRESH_EQUAL after recovery and before NMT Start, hb_sent2/gap100008us/rpdo0/sync0/span1/fence63/63 fail0, all bus and event counters zero, quiet1. Exact rejected position and age absent; do not attribute conclusively to jitter. Recovery observation verified; P05 incomplete. Operator explicitly accepts observed one-count fluctuation. Revised G only uses |sampled actual-cache| <=1 raw count in independently torque-inhibited same-target register experiment, preserving <=2 total span (including cache), idle velocity, software-observed position age 0..20ms, all transport/state/heartbeat predicates and existing current limit. C retains exact equality. At most five read-only feedback pairs per gate; log delta/age/span and stop on any transaction or state error. No changed target, enable, extra configuration download, production tolerance change or claim of calibrated physical neutrality. Verify 261D=3503 after recovery and immediately before the pre-SYNC freshness check. New build/run pending. Do not repeat C after successful readback; run G only if eligible HB04 entry and independent physical inhibition remain verified. Q02-A/B remain required; CAN-01 CLOSED, CAN-03 PAUSED.

### J1-CAN02-RPDO4-01: unexpected controlword change before SYNC (15 Dec 2026)

Operator transcript from requested 5451164: 261D=3503 retained, target001B773D, initial HB04/CW0000/SW0414/alarm0020/requested7/261C0. Recovery HB7F/alarm0 then addressed NMT Start HB05/alarm0, same CW/SW/mode/cache/sync. All three freshness gates PASS first attempt (deltas +1/0/0 counts, ages70/71/81us, span1). One same-target RPDO4 sent and matched TPDO4 received (source requires this before snapshot3); first subsequent CW6040 upload returned 002F instead of 0000. STOPPED READBACK, hb_sent2, max gap99952us, rpdo1, sync0, span1, fence81/81 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. No explicit CW or target SDO downloads; no SYNC. Thus 002F was observed after RPDO4 and before SYNC, not an independently established causal mechanism. No post-RPDO SW/alarm/cache/261C/physical output readbacks, no observed terminal watchdog recurrence in this run. Do not infer actuation or safe stop. RPDO4 may modify control state even without SYNC; 002F has enable-like bits per vendor CW table. Prior J2 CW0002 cache-only tests do not qualify this J1 CW0000 condition. Production implication: treat RPDO4 as potentially actuating, prohibit before full commissioning and authorization; do not assume withholding SYNC is sufficient safety containment. Preserve fail-closed guard; never accept 002F as benign or automatically restore heartbeat/retry/SYNC. Next, if independent hardware torque inhibition persists and HB04 is established, use existing DCAN02-a once for terminal read-only context (CW/SW/alarm/261C/PWM/current etc.), no reflash or state-changing action; if HB04 not observed, stop and verify independently. No new firmware in this evidence commit. Q02-A/B/C remain open; Q02-C newly failed controlword-retention predicate. CAN-01 CLOSED, CAN-03 PAUSED.

15 Dec 2026 J1 post-RPDO4-01 DCAN02-a stopped on unsolicited 381 DLC8 before any application TX, reads0/12, fence0/0/fail0, all CAN/error/drop counters zero, quiet1. 381 is mapped J1 TPDO3, but its arrival alone does not prove HB05, physical enable or watchdog failure. Old audit assumed HB04 and rejected TPDOs without discovering state. Corrected only a selector: 3.5s passive observation (application TX0), accepts exact known J1 TPDO1/3/4 IDs and lengths as evidence, records raw last frames/counts and actual HB04/05/7F transitions; requires >=3 consecutive fresh heartbeat observations before 16 SDO uploads, locks discovered state during snapshot, stops on boot/reset/unknown traffic/changed state/transport failure. Added cache, actual position, velocity and 261D to terminal snapshot. No control commands, downloads, NMT, heartbeat restoration, RPDO or SYNC; upload-only TX guard retained. C/G/r behavior unchanged; do not run G again against unexpected 002F. Passive HB05 or persistent PDO is an unresolved state observation, not safety proof. Maintain independent hardware inhibition. Candidate build and run pending. No CAN02 closure credit or SYNC verdict inferred from zero-TX stop. CAN-01 CLOSED, CAN-03 PAUSED.

15 Dec 2026 DCAN02-a post-RPDO4-01 at requested b8aa81e: COMPLETE_READ_ONLY 16/16; passive HB04 35 consecutive, changes0, TPDO1/3 35 each, TPDO4 0, application TX0; final TPDO1/3 36 each, last181 data37771B003704, last381 data38771B0000000000. CW002F SW0437 alarm0020 261C0, PWM2613 FF88 (signed -120 raw), current8, cache001B773D actual001B7738 (sampled delta -5 counts, no physical displacement inference), velocity FFFF, requested7, 2601=7, 2618=506, 2619=0, 60FD=0, 261D=3503, voltage11259. Fence16/16 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. Confirms persistent enable-like register state and unsolicited TPDO during HB04; no SYNC and no physical stop proof. Previous PWM0/2601=6 sampled earlier in alarm state, not contemporaneous immediately before RPDO. Do not infer causation or actual torque from snapshots. Next D selector proposed for explicit operator authorization with continuous independently verified hardware torque inhibition: bounded passive actual-state discovery then exact alarm-state entry checks incl CW002F/SW0437/0020, requested7/sync0, retained cache001B773D, limit3503, zero speed demands, rated voltage, small sampled velocity/current. At most one exact CW0000 SDO download, ACK and immediate/delayed readback of CW/SW/alarm/PWM/current/cache/position/velocity/mode/limit. D TX allowlist uploads and exact one disable download only; no heartbeat restoration, NMT, RPDO, SYNC, changed target, save, retry or automatic restart. Accept only observed retained CW0000 and conservative SW0414/0434 with unchanged cache and alarm. Diagnostic state observation, not proof of physical torque removal or healthy-mode7 transition C07. G remains locked by entry/transition guards; no rerun G or SYNC authorized from 002F. Build/run pending. CAN-02 open, CAN-03 paused. No production change.

15 Dec 2026 DCAN02-D at requested c0889b5: COMPLETE_REGISTER_ONLY, attempted1/acked1, before HB04/CW002F/SW0437/alarm0020/261C0/PWM003A/current8/cache001B773D/actual001B7746/vel0000/requested7/261D3503/voltage11259. After CW0000/SW0434/PWM0000/actual001B7745/velFFFF; retained CW0000/SW0434/PWM0000/actual001B7741/vel0000, same alarm/cache/mode/sync/current-limit/voltage. Passive HB04 35, TPDO1/3 each35; final HB04 38, TPDO1/3 each39, last181 data41771B003404, last381 data41771B0000000000. Fence46/46 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1, hb_sent/rpdo/sync=0. Alarm-state explicit disable from unexpected enable-like register pattern VERIFIED (register scope). PWM zero observed, not physical torque or stop proof. Position samples changed and retained cache is 4 raw counts below final sampled position, so the earlier G entry is no longer eligible; do not loosen its span/freshness checks. D does not establish that prior staged RPDO4 is discarded; no SYNC or heartbeat restoration against unverified pending demand. No duplicate C/D/a needed. Q02-A actual-mode, Q02-B healthy mode7 transitions (distinct from verified alarm-state disable), Q02-C functional SYNC and pending-buffer/reset policy remain open. Next valid campaign requires controlled clean-start commissioning and qualified independent torque inhibition, reviewed neutral-target/pending-buffer handling and explicit test authorization; do not treat watchdog or CW0000 as reset of pending target. No source change or new hardware authorization in evidence commit. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED.

### J1 cold-start observation (15 Dec 2026)
D05-d after operator-reported power cycle: COMPLETE_READ_ONLY 23/23, HB05, CW0002/SW0414/alarm0000, requested mode1, producer1000, consumer007F03E8, actual001B7748, target0, velocity0/current8/voltage11259, profile1500/accel20000/velocity demand0, 261C0, RPDO4 501/typeFF, TPDO4 481/typeFF. TX23/23, TEC/REC/errors/drops/error events/trace drops0. Confirms cold defaults after power cycle (N01 observed J1); volatile mode/heartbeat/PDO configuration must be reapplied. 261D not read and hidden pending buffer clearing not independently verified. Zero target cache is not neutral. No repeat discovery required.

### CAN-02 consolidated J1 batch (candidate, not run)
DCAN02-B is a separate, locally authorized inhibited qualification; old C/D/G guards unchanged. Continuous independently verified hardware torque inhibition with logic powered, secured unloaded fixture, rated supply, independent cutoff and sole controller are mandatory, especially for explicit logical enable and one-count changed-cache markers. No physical movement authorized. B checks exact cold HB05 baseline, mapped PDOs, actual 261D (only known 7003 or approved candidate3503 accepted), addressed PRE-OP, requested mode7, zero profile/velocity demand, 100ms producer/2000ms consumer, RPDO4 type1, current-limit candidate readback. Healthy C07 CW0002->0000 in PRE-OP, fresh neutral cache SDO and heartbeat, addressed Start. Then observes mode7 Operational CW0006/0007/000F candidate pairs based on prior J2 evidence; stops on any mismatch. Only in this deliberately authorized logical enable window may CW002F be accepted after RPDO4 (never accept that transition from disabled state); two one-count-different cache targets (marker then anchor) must remain held until SYNC and be read back after SYNC, with correlated TPDO4 and 261C=1. Final explicit CW0000 and sampled PWM0, neutral cache, Operational 6061 probe in new disabled mode7 context, bounded late-SDO quarantine, PRE-OP then watchdog observation and terminal readback. 6061 timeout/abort remains BLOCKED, mismatch FAIL; even successful register-level cache observations do not prove mechanical tracking or mode-specific physical execution. B-specific sampled stationary span4 derives from J1 D05-n observed variation; existing G span2 unchanged; fresh actual vs anchor ±1, age <=20ms, near-zero sampled velocity/current guard and rated voltage retained. These are observations, not safety-rated/calibrated motion limits. Exact mapped frames, bounded transactions, cumulative zero transport errors, one-shot TX permit, no retries, save/reset or automatic rearm. On any failed dependency stop all further active commands, independently establish safe condition; no automatic recovery or SYNC. Build and physical qualification pending. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED. No production or teammate branch changes.

### J1 DCAN02-B partial result and settling correction (15 Dec 2026)
Operator log from requested e05afb6: cold HB05 (3 consecutive, TPDO1/3 35 each), current limit 7003 after motor power cycle; addressed PRE-OP and ACK/readback for requested mode7, profile0, consumer2000ms, producer100ms, RPDO4 type1 and current candidate3503. C07 healthy PRE-OP CW0002/SW0414 -> CW0000/SW0414; sampled PWM FF71 -> 0, alarm0 throughout, target0, 261C0, current16 and voltage11259. Position 001B773A -> 001B773D, span3. B_VERDICT configuration1 healthy_disable1 logical_enable0 sync_cache0 actual_modeNOT_RUN final_disable0 terminal0. STOPPED VELOCITY, 93/93 TX fence, TEC/REC/errors/drops/events/trace drops0, hb_sent/rpdo/sync/markers0. Source shows feedback guard stopped before target download; rejected raw velocity was not logged, so noise/transient is a hypothesis, not a confirmed drive defect. Preserve configuration and C07 evidence. Correction: B accepts either exact cold baseline or exact stable healthy disabled PRE-OP checkpoint with no PDO during passive entry, zero target/profile/velocity demand/PWM, expected control/status, no alarm, mode7, current limit3503, heartbeat and all mappings reverified read-only. No configuration or C07 writes repeated in resume; recorded prior evidence only. Acquire a new position reference in a bounded read-only settling window after disable: up to 25 samples/2.5s, five consecutive velocity samples in unchanged 0/+1/-1 raw envelope, entire position window <=4 counts, log each sample and actual rejected velocity in later gates. No target or heartbeat until settling succeeds and existing snapshot/freshness gates pass. Active test constraints, all transport and inhibition requirements unchanged. No widening velocity or position tolerances, no skipping verification, no automatic alarm recovery. Build and resumed run pending; J1 operational logical enable, actual mode and SYNC remain open. CAN-01 CLOSED, CAN-03 PAUSED. No production or teammate branch changes.

### J1 DCAN02-B resumed result (15 Dec 2026)
Operator transcript from requested f966561 (exact flashed HEAD not printed): resume verified stable HB7F/35, no PDO; five stationary velocity samples 0001/0000/0001/FFFF/0000, position span1, anchor001B773D; neutral target SDO acknowledged, PRE-OP heartbeat and NMT Start verified. Operational healthy logical sequence CW0000/SW0414 -> CW0006/SW0434 -> CW0007/SW0437 -> CW000F/SW0437, all alarm0 and requested mode7. First RPDO4 marker held old cache001B773D before SYNC, correlated TPDO4 observed; one SYNC then cache001B773E and 261C0->1, CW000F retained, SW0437->0037, alarm0. Manual v1.6 p15 defines bit10 goal achieved in position/speed modes; exact interpolation-mode semantics unqualified. Difference 0x0400 only; no change to lower drive-state bits. B stopped on exact SW comparison (B_SNAPSHOT_MISMATCH), not failed cache application or transport. B_VERDICT configuration1 healthy_disable1 logical_enable1 sync_cache0 actual_modeNOT_RUN final_disable0 terminal0; markers0 (complete marker predicate not met), rpdo1 sync1 hb8 span1, TX fence234/234 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. First synchronous cache application VERIFIED_REGISTER; full two-marker/restore/retention qualification PARTIAL. Actual-mode independent indication NOT RUN, explicit final disable and terminal watchdog snapshot NOT RUN. Do not infer physical position tracking, physical torque removal, or completed return to disabled state. Maintain independent physical inhibition; terminal state must be established independently before further state-changing traffic; do not rerun B from retained enabled/staged state. Engineering correction candidate: distinguish drive-state bits from target-reached bit; validate mode-specific bit10 separately without weakening alarm, lower-state, cache, feedback or transport guards. No firmware or production change in this evidence commit. CAN-01 CLOSED; CAN-02 IN PROGRESS; CAN-03 PAUSED.

### CAN-02 post-first-SYNC diagnostic correction and terminal-only recovery observation (15 Dec 2026)
B now separates the observed target-achievement bit10 change (0437->0037) from the enabled drive-state pattern only after first SYNC in the explicitly authorized enabled marker window; same exact lower/other status bits required, no relaxation of disabled status, alarm, velocity, position, transport or physical inhibition guards. Applies consistently to B SDO and TPDO observations. Original first SYNC evidence retained; second marker/restore and actual mode not yet run. New T selector is a separate bounded disable-only terminal observation for the interrupted f966561 run: passive stable HB04, exact existing node/configuration, alarm0020, marker cache001B773E, requested7, CW000F or002F and SW0037 or0437, 261C sampled 0 or1, existing current/voltage/velocity checks. One explicit CW0000 upload-verified download with unchanged cache, disabled status, zero sampled PWM, immediate and delayed snapshots, records 261C retention. No heartbeat restoration, NMT, RPDO, SYNC, changed target or automatic continuation. If entry differs, no download; do not rerun B or restore heartbeat from retained state. Physical torque inhibition and independent stop remain mandatory. T is not healthy operational final disable or full B terminal pass, and cannot establish actual operating mode. Build and hardware verification pending. No production code changes.

### J1 DCAN02-T terminal disable and SYNC retention verified (15 Dec 2026)
Operator transcript from requested 08a058f (exact flashed HEAD not printed): stable HB04, 35 consecutive heartbeats, TPDO1/3 35 each, zero application TX during passive observation. Before explicit disable: CW000F/SW0437/alarm0020/261C1, PWM0063, current8, target001B773E, actual001B7746, velocity0001, requested mode7, 261D3503, voltage11246. One acknowledged CW0000 download, after: CW0000/SW0434/alarm0020/261C1/PWM0/current8, unchanged target001B773E, actual001B7745, velocity0. Retained snapshot: CW0000/SW0434/alarm0020/261C1/PWM0/current16, same target, actual001B7741, velocity0. DCAN02_TERMINAL_SYNC before1 after1; COMPLETE_REGISTER_ONLY attempted1 acked1, hb_sent/rpdo/sync0, fence46/46 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1. Final HB04 39 consecutive and TPDO1/3 39 each. Observed 261C retained across watchdog recurrence and explicit disable; alarm-state disable confirmed with retained SYNC configuration, not a physical torque-removal test or healthy Operational disable. Cache also retained. No physical displacement inference from encoder samples. Prior C07, operational logical enable, and first SYNC application evidence preserved. Remaining: second marker and neutral-cache restoration, independent actual-mode indication (6061), healthy Operational disable/PRE-OP/watchdog terminal campaign, production integration/regression. Existing corrected B source at 08a058f includes the narrow post-first-SYNC bit10 handling and is already flashed per operator transcript. No new firmware change needed for B. T terminal HB04/261C1/nonzero cache is not eligible for B resume (requires exact healthy PRE-OP with zero cache/261C0); do not restore heartbeat or attempt to clear retained synchronization automatically. Next run only from independently established cold commissioning baseline using approved lab power-cycle procedure with continuous independent hardware torque inhibition, secured unloaded fixture, rated supply, independent cutoff, sole controller. B handles cold configuration and full bounded campaign; no additional discovery or repeated C/D/T necessary. No motion authorization or CAN02 closure claimed. CAN-01 CLOSED; CAN-02 IN PROGRESS; CAN-03 PAUSED. No production or teammate branch changes.

### J1 DCAN02-B cold repeat and next diagnostic correction (15 Dec 2026)
Operator run using corrected B after verified cold HB05: 261D7003 again confirms volatility. Configuration ACK/readback, C07 and settling PASS (initial velocity0005 then five zero samples; constant position001B773C), neutral cache and Operational CW0006/SW0434, CW0007/SW0437, CW000F/SW0437 all passed. Before RPDO actual001B773A vs anchor001B773C; five fresh samples all delta -2 (55–59us age), total span3. STOPPED CACHE_NOT_FRESH_EQUAL, TX fence271/271, hb8, rpdo0/sync0, all CAN/transport error counters zero, quiet1. No final disable or terminal observation; no physical motion or noise inference. Prior first SYNC and T retention evidence preserved. B now spaces remaining freshness retries by existing 80ms observation interval with RX and heartbeat checks, at most four waits per gate; unchanged ±1 criterion, span4, velocity and 20ms freshness limits. Actual-mode 6061 probe moved to verified Operational disabled mode7 context before any logical enable, with zero PWM, known target and no alarm, existing bounded timeout and late-SDO quarantine; explicit wrong mode stops, timeout/abort remains BLOCKED for independent active-mode qualification. Subsequent inhibited register-only experiment remains separate from production mode approval. Post-probe disabled snapshot required; no duplicate probe. No change to production guards, target limits or independent hardware inhibition. Current interrupted run left logical enable observed; do not restore heartbeat or rerun B against retained state. Approved lab shutdown/cold-start procedure required before corrected B. No repeated C/D/G or separate discovery; build and hardware verification pending. CAN-01 CLOSED, CAN-02 IN PROGRESS, CAN-03 PAUSED. Scope CAN-02 vendor commissioning contract, CAN-03 cyclic transport, CAN-06 per-actuator, CAN-07 motion/stop/calibration unchanged.

### J1 DCAN02-B actual-mode probe and withheld-SYNC result (15 Dec 2026)
Operator transcript from requested 7b7a6d7 (exact flashed HEAD not printed): cold HB05, limit7003, startup six writes acknowledged/read back, C07 healthy PRE-OP disable confirmed; first settling velocity FFF6 (-10 signed raw), then five accepted samples (-1,0,1,-1,-1), span1, anchor001B7740. Neutral cache SDO and addressed Start observed. In healthy Operational HB05/CW0000/SW0414/alarm0/requested7/PWM0, B_ACTUAL_MODE TIMEOUT_BLOCKED for 6061; bounded quarantine completed and post-mode snapshot confirmed unchanged state. Independent active-mode indication unavailable in this additional context; no repeat identical 6061 probe warranted. Operational CW0006/SW0434, CW0007/SW0437, CW000F/SW0437 ACK/readback again. One RPDO4 with marker anchor+1 (001B7741 per source) sent, correlated TPDO4 observed, withheld-SYNC snapshot retained old cache001B7740, CW000F/SW0437, alarm0, 261C0. Actual sampled 001B773D then 001B773C (delta -3/-4), fresh age64/68us; span exceeded 4 to 5, STOPPED POSITION_SPAN. Fence311/311 fail0, TEC/REC/errors/drops/events/trace drops0, quiet1, hb15/rpdo1/sync0/markers0. B_VERDICT config1 healthy_disable1 logical_enable1 sync_cache0 actual_modeTIMEOUT_BLOCKED final_disable0 terminal0. No physical displacement or noise cause established. Prior first SYNC application, watchdog retention and alarm disable evidence retained, not invalidated. This run may have staged an uncommitted target and was last seen logically enabled; maintain independent physical inhibition and establish safe condition with approved laboratory shutdown, no heartbeat restoration/SYNC/retry. No duplicate B campaign or arbitrary widening of stationary bounds recommended. Existing D/T exact-cache selectors do not cover this run; do not invoke them as a general stop function. Remaining CAN-02: independently documented actual-mode indication or reviewed mode-discriminating functional evidence, second marker/restore and healthy Operational disable/terminal observation (not verified), integrate confirmed vendor register behavior and host regression. CAN-02 cannot be marked CLOSED from this transcript; production motion remains blocked. CAN-01 CLOSED, CAN-03 PAUSED per operator scope. No firmware/production change in evidence commit.

### CAN-02 physical AVATAR mode-display capability decision (15 Dec 2026)
Operator authorized removing dependence on 6061 and continuing other tests. Based on J1/J2 repeated timeouts (including healthy Operational disabled mode7) and manual v1.6 listing 6060 but not 6061, classify the tested hardware profile as MODE_DISPLAY_UNAVAILABLE_OBSERVED, not universally absent on all vendor firmware. Physical STM32 application selects explicit capability flag; shared commissioning port rejects 6061 requests in that policy, BOOT skips active-display transaction and completes requested-mode and startup-profile readback in PRE-OP. Before NMT Start it reports BOOT_ERROR_MODE_VERIFICATION because no independently validated alternative exists yet. No fabricated active-mode success, no enable/target authorization, no change to CiA402 support or modeled display in simulation. Host fake regression added for no 6061 query, all PRE-OP readbacks, fail-closed terminal and no retry/enable/target; old supported-display failure cases retained. Existing closure tool updated to report cumulative register-level J1 results separately from actual-mode blocker. No more identical hardware 6061 probes; continue independent offline CAN checks. Latest interrupted B may retain staged demand; no restoration of heartbeat/SYNC, approved shutdown and independent hardware inhibition mandatory. Second target restore and healthy Operational final disable not verified. Full host build/regression and STM32 build pending; no hardware approval. CAN-02 remains IN PROGRESS/BLOCKED for active-mode qualification; user decision to remove the unavailable interface is recorded, not a waiver of active-mode evidence. CAN-01 CLOSED, no changes to teammate branch.

### CAN-02 host regression after mode-display compatibility change (15 Dec 2026)
Operator-reported WSL CTest result following the requested pull/build/test command for 5343739: 100% tests passed, 0 failed out of 67, 75.75s elapsed; external_memory 7 tests/35.09s*proc, renode 6/22.89s*proc, timing_model 1/12.20s*proc. HOST_REGRESSION PASS_REPORTED; exact local HEAD and build transcript not supplied. Repository branch head verified as 5343739 before this evidence-only commit. This supports the shared BOOT regression but does not qualify physical STM32 composition or motion. No more 6061 hardware probes; vendor clarification sought on whether 6060 readback represents active or only requested mode, or alternate active-mode indication. Remaining hardware: second SYNC/target restoration and healthy Operational disable/terminal observation; latest interrupted B may have staged a target, so maintain independent inhibition and approved shutdown, no heartbeat restoration or SYNC from retained state. Production active-mode gate remains fail-closed. CAN-01 CLOSED, CAN-02 IN PROGRESS/BLOCKED, CAN-03 PAUSED. No source changes in this evidence commit.

### DCAN02-F targeted remaining register checks (15 Dec 2026)
New F selector reuses cold commissioning/neutral cache and explicitly inhibited logical FSM prerequisites but omits the already unresponsive 6061 query; no change to production active-mode blocker or existing B/C/D/G/T semantics. Same two one-count markers with exact withheld/applied cache values, matching TPDO4, 261C, bounded freshness, feedback span, velocity, alarm and CAN checks. On successful pair, or ONLY a POSITION_SPAN/CACHE_NOT_FRESH_EQUAL marker failure after verified full logical enable, clean/fresh transport, stable Operational state and no unmatched PDO, enters independent disable-only tail. Stops controller HB, records exact CW/SW/alarm/cache/261C/current/voltage and raw feedback, checks unchanged configuration, then permits only a single explicit CW0000 SDO download plus reads; no NMT, RPDO, SYNC or additional HB. Feedback variation is recorded rather than blocking this zero-controlword disable verification; no weakened active marker or enable guards. Healthy OP disable requires CW0000 readback, accepted disabled raw SW, PWM0, alarm0 and exact cache/SYNC retained. Then read-only watchdog HB04/0020 terminal verification. Tail cannot declare failed markers passed; may report healthy_disable1/terminal1 with sync_restore0. If pending/ambiguous PDO, unexpected state, transport error or wrong readback prevents entry, no automatic recovery. A staged demand may persist even after disable; no pending target clearance claim. No physical stop/motion proof. Current previous run may retain pending demand; independently establish safe condition and use approved cold-start procedure before F, never restore HB or SYNC from interrupted state. Build and hardware verification pending. No new 6061 evidence required; vendor response remains outstanding, CAN-02 not closed. No production or teammate branch changes.

### DCAN02-F first run and single-sample velocity diagnostic correction (15 Dec 2026)
Operator transcript from requested 2c4e6ad: cold HB05, limit7003, six startup writes verified, C07 CW0002->0000/SW0414, settled initial FFFB then five near-zero samples, anchor001B7743 span1, neutral cache and Start HB05 verified; 6061 skipped with UNAVAILABLE_PREVIOUSLY_OBSERVED. CW0006 ACK/readback; TPDO1 shows SW0434; next SDO velocity FFFD (-3 signed raw), actual001B7741. STOPPED VELOCITY; TX fence202/202 fail0, hb6/rpdo0/sync0, no CAN/transport errors, quiet1. F_RESULT all zero; full logical enable, SYNC and final disable not attempted in this run. Cumulative earlier evidence remains valid. Operator considers ±1 overly restrictive. F now treats a single SDO velocity outlier as a bounded read-only settling window (up to five paired samples, 20ms between, two consecutive original-envelope samples after an outlier). Every position sample still counts toward existing span. No numerical widening of uncalibrated raw velocity or position limits, no motion safety inference; TPDO3 checks still active. The disable-only tail may now follow a verified partial CW0006/0007/000F transition after a feedback-only failure, only with exact fresh register-state checks and clean transport, no pending unmatched PDO. One CW0000 only, no further demand, SYNC or heartbeat restoration. Partial disable logged separately and cannot satisfy full-enable healthy disable. Existing independent physical inhibition mandatory; current run stopped after CW0006 without explicit disable, establish approved shutdown/cold commissioning baseline before any retry. No production or teammate changes; source build and hardware verification pending. CAN-02 remains open pending second SYNC restoration, full-enable healthy Operational disable, and vendor-supported mode evidence.
