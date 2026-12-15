# AVATAR M CANopen — observed finite-state model

**Status: PARTIAL / CAN-02 open.** Evidence-driven behavioral model, not a motion authorization or a complete CiA 402 implementation. One shared vendor behavioral model for J1–J3. J1 and J2 provide current physical evidence; J3 is unqualified. J4–J6 outside this campaign. Model the actuator as concurrent NMT, logical drive, and configuration/cache dimensions; physical inhibition and controller authorization are independent constraints.

## Scope and parameterization

| Joint | Operator-reported exact model | Node | Qualification |
|---|---|---|---|
| J1 | M8010BE17B100L | 1 verified | Partial |
| J2 | M8025BE25B100L | 2 verified | Partial |
| J3 | M8010BE17B100L | Not yet verified | No accepted physical evidence |

Use one set of state/transition IDs and parameterize addresses by node, with model-specific electrical/mechanical limits and per-unit calibration from the joint profiles. Identical model labels are not a substitute for verification on each physical unit. A shared edge denotes a candidate vendor behavior, not proof for every joint. Preserve mode-, NMT-, firmware- and state-dependent differences as guarded branches of the common model rather than creating separate joint FSMs. Firmware identity, physical safeguards and motion permission are independent evidence.

## 1. NMT and vendor watchdog

Solid arrows are observed transitions in the indicated context, not guaranteed behavior in all modes or on all units. Power-on observation is a cold-baseline observation, not a captured complete boot sequence.

```mermaid
stateDiagram-v2
    state "Power off" as OFF
    state "Operational / HB 05" as OP
    state "Pre-operational / HB 7F" as PRE
    state "Watchdog alarm / HB 04" as WD
    OFF --> OP: N01 cold-start observation
    OP --> PRE: N02 addressed PRE-OP
    PRE --> WD: N03 N05 application silence
    WD --> PRE: N04 N10 heartbeat returns in PRE-OP context
    WD --> OP: N06 alternate recovery context
    state "NMT Stop / heartbeat silence" as STOP
    state "Boot-up / HB 00" as BOOT
    PRE --> OP: N11 addressed Start
    PRE --> STOP: N12 addressed Stop
    STOP --> PRE: N12 addressed PRE-OP
    PRE --> BOOT: N07 addressed reset
    BOOT --> PRE: N07 subsequent HB 7F
```

| ID | Observed transition / event | Evidence | Status |
|---|---|---|---|
| N01 | J2 power cycle to HB05, requested mode1, producer1000ms, typeFF, target0, 261C=0; consumer retained 127/2000 | D05-d after reported repower, audit | OBSERVED J2 |
| N02 | HB05 to HB7F, TPDO silence, CW0002/SW0414 unchanged | J1 D04I | VERIFIED J1 |
| N03 | HB7F to HB04, alarm0020, CW0002/SW0414 unchanged | J1 D04L/D04M: 2039869us since last controller HB | VERIFIED J1 |
| N04 | HB04 to HB7F, alarm clears, same CW/SW, mode7 requested | J1 D04N | VERIFIED J1 |
| N05 | HB7F to HB04 again, alarm0020 | J1 D04N: 2329881us observed; intervening SDO reads | VERIFIED J1 |
| N06 | HB04 to HB05 in different J2 context | J2 D08-B, CW0000/SW0434 mode7, neutral cache | OBSERVED J2 |
| N07 | Reset communication/application retention | J2 D05-K/A: boot00 then PRE-OP; distinct producer retention | VERIFIED J2 register-only |
| N11 | Addressed Start from refreshed PRE-OP cache, then PRE-OP | J2 D05-O | VERIFIED J2 register-only |
| N12 | Addressed Stop silence and PRE-OP recovery | J2 D04H | VERIFIED J2 communication-only |
| N08 | Heartbeat loss with ongoing SDO traffic | J2 D08-G vs GP, differing observations | OPEN |
| N09 | Recovery when enable-like state retained | Not authorized; independent stop and explicit recovery policy required | BLOCKED |
| N10 | HB04/alarm0020/CW0000 to healthy PRE-OP, retained CW0000, then watchdog recurrence | J1 D05-h: 10 controller HB, final CW0000/SW0414/alarm0020, target unchanged | VERIFIED J1 register-only |

## 2. Logical drive register observations (not physical torque)

These are exact observed CW/SW pairs, not canonical CiA 402 state names or a sequence to execute. Do not use these arrows to enable hardware. Evidence from J2 D05-t is mode1-specific; J1 mode7 remains incomplete.

```mermaid
stateDiagram-v2
    state "CW 0002 / SW 0414" as A
    state "CW 0000 / SW 0414" as B
    state "CW 0006 / SW 0434" as C
    state "CW 0007 / SW 0437" as D
    state "CW 000F / SW 0437" as E
    state "CW 0002 / SW 0434" as F
    state "CW 0000 / SW 0434" as G
    A --> B: C01 observed CW 0000
    B --> C: C02 observed CW 0006
    C --> D: C03 observed CW 0007
    D --> E: C04 observed CW 000F
    E --> F: C05 observed CW 0002
    F --> G: C06 observed CW 0000
    state "Alarm 0020 / HB 04 / CW 0002 / SW 0414" as WA
    state "Alarm 0020 / HB 04 / CW 0000 / SW 0414 or 0434" as WB
    WA --> WB: C08 observed alarm-state disable
    state "Healthy PRE-OP / alarm 0000 / CW 0000 / SW 0414 or 0434" as WC
    state "Alarm 0020 / HB 04 / CW 0000 / SW 0414" as WF
    WB --> WC: N10 heartbeat recovery observed
    WC --> WF: N10 watchdog recurrence observed
```

J2 audit records six ACK/readback pairs and final watchdog04/0020, not physical stop/enable qualification. J1 D05-b stopped before a controlword write because signed velocity raw FFFF differed from exact zero. Follow-up D04M verified its terminal HB04/0020, CW0002/SW0414, requested mode7. J1 disable transition remains OPEN; do not relax the guard without review. Identical CW/SW can coexist with healthy PRE-OP and watchdog alarm.

## 3. Configuration and retained register dimensions

```mermaid
stateDiagram-v2
    state "Cold-like configuration / requested mode 1" as BASE
    state "Requested mode 7 / default PDO timing" as M7
    state "Commissioned profile / requested mode 7" as CFG
    BASE --> M7: P01 requested mode change
    M7 --> CFG: P02 startup profile configuration
    CFG --> CFG: P03 retention over watchdog cycle
    state "Alarm-state target cache zero / non-neutral" as K0
    state "Alarm-state target cache equals sampled actual" as K1
    K0 --> K1: P06 observed SDO write and readback
```

| Register | Initial J1 | After D04K / D04N | Interpretation |
|---|---|---|---|
| 6060 requested mode | 1 | 7 | Verified requested, not actual |
| 6061 actual mode | Timeout | Timeout | OPEN; no explicit abort, no proof of unsupported object |
| 1017 producer | 1000 ms | 100 ms | Configure and verify every cold startup |
| 1016:01 consumer | 007F03E8 | 007F07D0 | Node127, 1000 to 2000 ms |
| 1005 SYNC ID | 080 | 080 | Verified |
| 1403:02 RPDO4 type | FF | 01 | Verified configuration only |
| 1603:01 RPDO4 map | 607A0020 | 607A0020 | Target position |
| 1803:02 TPDO4 type | FF | FF | Verified |
| 1A03:01/02 TPDO4 map | 60640020 / 60410010 | Same | Actual position and status |
| 261C vendor SYNC control | 0 | 0 at D04K and post-N10 D05-d | No SYNC sent; independent of RPDO4 type1 |
| 6081 profile speed | 1500 | 0 at D04N | Cause of change unisolated |
| 6083 acceleration | 20000 | 20000 | Observed retained |
| 607A target cache | 0 | 0 at D04N | Not equal to 6064; NOT neutral |
| 260E alarm | 0 | 0 or 0020 by watchdog phase | Separate from SW |

J2 AS/AT/AF show register-level SYNC/cache behavior including 261C=1 after SYNC activity and 5000 changed-cache cycles at 2ms; they do not establish mechanical tracking or J1 equivalence. Determine vendor-supported 261C initialization/retention semantics and actual-mode evidence before production release.

## 4. Shared transition coverage

This matrix is an index of evidence already reconciled into this model, not a new test plan or the authoritative qualification log. "Review" means existing audit evidence needs reconciliation before deciding whether another test is needed. "Not run" never means unsupported. Do not count a J2 result as a J1/J3 pass.

| ID | Behavior / context | J1 | J2 | J3 |
|---|---|---|---|---|
| N01 | Cold-start / retained defaults | Cold-like baseline observed; power-cycle evidence not isolated here | Observed | Not run |
| N02 | Operational to PRE-OP | Verified D04I | Review | Not run |
| N03/N05 | Watchdog transition and recurrence from PRE-OP | Verified D04L/M/N | Review exact context | Not run |
| N04 | Watchdog recovery to PRE-OP | Verified D04N | Review exact context | Not run |
| N06 | Alternate watchdog recovery to Operational | Not run in this context | Observed D08-B | Not run |
| N07 | NMT reset and retention | Open | Verified D05-K/A | Not run |
| N11 | NMT Start | Not run | Verified D05-O | Not run |
| N12 | NMT Stop and PRE-OP recovery | Not run | Verified D04H | Not run |
| N08 | Watchdog with ongoing application traffic | Open | Partial D08-G/GP | Not run |
| N09 | Recovery with retained enable-like state | Blocked | Blocked | Blocked |
| N10 | Watchdog recovery with CW0000 retained | VERIFIED D05-h register-only | Review D08-B exact context | Not run |
| C01–C06 | Logical CW/SW observations in mode 1 | Not run | Verified register-only D05-t | Not run |
| C07 | CW0000 response from healthy PRE-OP mode7 CW0002/SW0414 | OPEN: STOPPED before write; D05-n span4, 59/60 near-zero | Review exact context | Not run |
| C08 | CW0000 response while watchdog alarm04/0020 remains active | VERIFIED register-only D05-q: CW0000, SW0414 or0434, HB04/alarm0020 retained | Review | Not run |
| P01 | Requested mode1 to mode7 | Verified D04J | Observed historical mode changes | Not run |
| P02 | Startup configuration writes/readback | Verified D04K | Verified register-level audit | Not run |
| P03 | Checked profile retention across watchdog | Verified D04N, limited fields | Review exact context | Not run |
| P04 | Actual-mode verification | Open, 6061 timeout | Open, 6061 timeout | Not run |
| P05 | SYNC/cache behavior, 261C semantics | 261C=0 retained post-N10; functional SYNC open | Partial AS/AT/AF | Not run |
| P06 | Alarm-state fresh actual-position cache write/readback, CW0000 | VERIFIED register-only D05-f, clean D05-d retention; original transport event not reproduced | PRE-OP cache staging verified, different context | Not run |
| P07 | RPDO4 observable gating in PRE-OP/Stop | Not run | Verified D05-G/S | Not run |
| P08 | Changed cache / withheld / replacement / duplicate SYNC | Not run | Verified sampled cache AS/AT/AF; internal 261C semantics partial | Not run |

All C01–C06 edges describe the exact J2 mode1 observation sequence, not J1 mode7 predictions. C07 is the current unresolved transition. Revised D05-b uses five signed-velocity/position samples in each of the alarm-entry, recovered PRE-OP, and post-disable windows, plus the control response sample. Diagnostic raw velocity values restricted to 0/+1/-1 and a total encoder span of at most two counts across the session, based on J1 prior stationary evidence and existing neutral-reference convention. All other inhibition/state/zero-demand checks retained, with rated-voltage readback and explicit RPDO4 type check. This is not a calibrated movement limit or proof of physical inhibition. Revised D05-b stopped at 3 samples with encoder span 3 (bound 2), no heartbeat restoration or write, 19/19 TX. D05-n completed 60 feedback pairs in 04/0020: span4, net delta2, 59/60 near-zero, clean transport. Outlier raw value unavailable in supplied summary. Do not widen C07 guard; C08 is a distinct alarm-state disable-only observation with no heartbeat restoration. Corrected D05-q completed on J1: one CW0000 acknowledged and read back, HB04/alarm0020 retained, 38/38 TX, no errors/drops. Exact final SW omitted from summary (accepted set 0414/0434). Encoder endpoints differ by three counts; not physical stop proof. C07 remains open. Do not force an unexpected observation into an existing state; add a context-specific branch or mark the response uncharacterized. The shared production controller must retain its own explicit authorization/fault latch independent of vendor-reported recovery.

### J1-CAN-01 transport incident and clean follow-up

15 Dec 2026 J1 D05-f/P06 operator log Pasted text(20261215-104903).txt: initial stable HB04 (35), CW0000/SW0414/alarm0020/requested7, actual001B773C, target0, profile and velocity demand0, SYNC control261C=0, SYNC COB80/RPDO4 501 type1 map607A0020. Five stationary position samples and fresh pre-write sample all001B773D, accepted velocity 0/-1. Exact SDO download601#237A60003D771B00 acknowledged581#607A600000000000. Post-write actual and target001B773D, sampled span0, same CW/SW/alarm and profile, 261C0; final35 HB04/no TPDO and target readback unchanged. Firmware COMPLETE_REGISTER_ONLY attempted1/acked1. Register behavior VERIFIED in this context, not physical neutrality/torque or actual mode. TRANSPORT FAIL: 59/59 TX but REC87, TEC0, 10 bus-error events (8 stuff, 2 bit), no RX/callback/trace drops. Error cluster timestamps64682427–64739138us (56.711ms), after post-write velocity response at64680917us and before next observed HB at64760202us; overlaps subsequent 261C upload. Causality/root cause unestablished. Diagnostic completion marker did not enforce clean bus counters: do not promote to unconditional P06 PASS or use to authorize further state-changing tests. OPEN J1-CAN-01. Maintain independent hardware inhibition; no heartbeat restoration, PDO or SYNC while fault unresolved. Next existing D04E passive 10s observation (application TX0, normal CAN ACK possible), inspect heartbeat distribution and all CAN counters/error traces; no repeat cache write. If errors persist, verify physical bus wiring, termination, supply/transceiver and bit timing with appropriate isolated/deenergized checks before further commands. A clean passive interval alone does not establish root cause or loaded transport reliability. Future test acceptance must include explicit transport gate; no firmware changes in this evidence-only commit.

15 Dec 2026 J1-CAN-01 follow-up: operator reports possible accidental wiring disturbance during P06; cause not independently confirmed. D04E 10 s passive application TX0, 100/100 HB04, no PDO/other/invalid, zero TEC/REC/errors/drops/callback errors. Subsequent D05-d COMPLETE_READ_ONLY 23/23 uploads and TX, stable HB04, zero TEC/REC/errors/drops/callback errors. CW0000/SW0414/alarm0020/requested7; actual and retained target both001B773D, velocity0, current8, voltage2C08, profile0, acceleration20000, velocity demand0, 261C0, producer100, consumer127/2000, RPDO4 501/type1, TPDO4 481/typeFF. P06 register transition and cache retention independently corroborated on clean read-only run. Original P06 transport FAIL retained, event not reproduced; immediate passive/read-only follow-up gate satisfied, no additional duplicate nominal tests. Root cause remains unconfirmed, not a claim of full transport reliability. CAN-01 baseline work package remains CLOSED; CAN-02 IN PROGRESS and CAN-03 PAUSED. Next prioritize production commissioning contract and existing J2 AS/AT/AF evidence, not repeated J1 nominal watchdog/cache tests. Actual-mode/enable criteria and 261C disposition remain unresolved; no powered motion or authorization relaxation.

## 5. Model maintenance and closure

Use a transition identity and exact source/target predicate, event, guard, register write/readback, model/node, test ID, evidence commit and verdict for each new observation. Distinguish VERIFIED register behavior, OBSERVED limited evidence, OPEN, BLOCKED, and FAIL/STOPPED. Update an existing edge when evidence accumulates; never mark a planned edge verified. Keep the raw captures and per-joint qualification documents authoritative. No automatic controller rearm on drive recovery; no claim of safety-rated stop from CAN status.

Sources: [CAN_HARDWARE_AUDIT.md](CAN_HARDWARE_AUDIT.md), [J1_Qualification.md](J1_Qualification.md), [J2_Qualification.md](J2_Qualification.md), [IMPLEMENTATION_CHECKPOINT.md](IMPLEMENTATION_CHECKPOINT.md). Initial model includes evidence through 15 Dec 2026; older J2 reset/mode/transport evidence requires further reconciliation rather than re-testing by default.

## 6. FSM gap disposition and production release criteria

This is the consolidated shared model, not a separate tracker. All existing evidence is retained. The model is complete as a map of known observations and explicit gaps, not as a fully qualified actuator implementation.

| Gap / transition | Reconciled evidence | Disposition / owner |
|---|---|---|
| N07 reset communication / application | J2 D05-K: boot00 then 7F, retained 100ms/mode7/type1/cache; D05-A: boot00 then 7F, producer reverts to 1000ms, other listed fields retained | Verified J2 register context; J1/J3 unit commissioning CAN-06 |
| N11 NMT Start and PRE-OP | J2 D05-O isolated Start after fresh cache, 05 and TPDO1 status0414, then PRE-OP | Verified J2 register context; CAN-06 per-unit |
| N12 NMT Stop and recovery | J2 D04H three cycles Stop silence/SDO timeout, addressed PRE-OP restores 7F | Verified J2 communication; not torque stop |
| P07 RPDO4 gating | J2 D05-G/S no observed cache effect or TPDO4 in PRE-OP/Stop, cache unchanged after recovery | Verified sampled register behavior; hidden pending-buffer invalidation unknown, CAN-03/CAN-07 |
| N08 application traffic and watchdog | J2 G no alarm under continued SDOs for 2.976s; GP application silence alarm after 2.131s from HB, retained CW000F/SW0437 | Partial; do not rely on vendor timeout as safety-rated stop; CAN-03 fault handling, CAN-07 stop validation |
| C07 / C01–06 mode7 enable semantics | J1 healthy PRE-OP disable attempt stopped on diagnostic span; J2 mode1 observed 0007/0437 | CAN-02 blocker: vendor-supported state/enable interpretation or reviewed equivalent; never classify 0414/0434 as safe from raw status alone |
| P04 actual mode | 6060 requested7 confirmed; 6061 silent on both families | CAN-02 blocker: manufacturer evidence of active-mode indication or reviewed equivalent; keep BOOT fail-closed |
| P05 / P08 SYNC control | J2 AS/AT/AF cache staging, 5000 cycles, withheld/replacement/duplicate; 261C=1 after SYNC without explicit write; J1 261C0 retained before SYNC | CAN-02 conservative startup gate 261C=0; exact 261C transition/reset policy remains open. No arbitrary write or mode proof. CAN-03 strict cyclic transport, CAN-06 per-unit |
| P06 cache initialization | J1 alarm-state write/readback, clean retention; J2 PRE-OP cache staging | Register verified in stated contexts; physical command/feedback equivalence and calibration CAN-07 |
| N09 / C09 fault recovery authorization | Drive can clear alarm when heartbeat returns | Block autonomous rearm; controller latch independent of drive. Actual enabled recovery not authorized; CAN-03/CAN-07 |
| G01 physical conversion / stopping | Nominal profiles known; effective gains, zero, travel and independent stop unqualified | CAN-07, no powered motion release |
| G02 unit and multi-axis evidence | J3 not tested; J1/J2 partial, six-axis integration unverified | CAN-06/CAN-08, no cross-joint inference |

**Production controller overlay** (normative proposed policy, not observed motor transitions):

```mermaid
stateDiagram-v2
    [*] --> Unqualified
    Unqualified --> ConfigChecking: explicit commissioning request
    ConfigChecking --> Blocked: missing actual mode or unqualified vendor state
    ConfigChecking --> Blocked: alarm or unknown retained SYNC control
    ConfigChecking --> AwaitAuthorization: all qualified checks satisfied
    AwaitAuthorization --> Blocked: fault or authorization loss
    AwaitAuthorization --> Authorized: independent reviewed safety and explicit approval
    Authorized --> Blocked: transport / feedback / alarm / stop fault
    Blocked --> Unqualified: explicit reviewed reset only
```

No heartbeat-return edge to Authorized. AwaitAuthorization and Authorized are target architecture states; current physical commissioning remains blocked. This diagram does not implement or authorize a new hardware command.

CAN-02 is not CLOSED until the actual-mode and vendor enable/state criteria and supported SYNC initialization policy are reviewed, the production code matches the contract, and host regression passes. Do not create another nominal bench campaign to make the matrix look complete. Record unresolved criteria as blockers, not PASS. CAN-01 remains CLOSED; CAN-03 PAUSED by operator instruction.

### Single closure batch

Run `python3 tools/can02_closure.py` from this directory, or invoke by its repository-relative path. The batch reuses the 67/67 operator-reported host run when host source is unchanged; `--full-host` requests a fresh build/CTest. All independent offline checks run without CAN transmission. Three blockers cannot be promoted by passing simulation. Manufacturer clarification targets (manual v1.6 pp14–15,28–30): whether 6060 readback certifies active mode or which supported indication does; exact vendor mode7 enable/disable and statusword acceptance sequence including 0007/0437 and 0414/0434; 261C initialization and retention across SYNC, mode changes and reset. After review, qualify missing evidence in one guarded batch only; do not repeat established nominal cases or weaken independent hardware inhibition. Update this existing section and checkpoint; no extra tracker.


15 Dec 2026 closure-batch operator transcript: fast-forward 72b774d..8ca7674, exact CAN02_BEGIN HEAD 8ca7674f237d65b44481b2a7922c97b96b7d9fa2. SOURCE PASS, HOST PASS_REPORTED 67/67 (77.32s), PYTHON PASS 61/61 (0.122s), NMT_WATCHDOG/CACHE/SYNC_CACHE VERIFIED_REGISTER. ACTUAL_MODE, ENABLE_STATE and SYNC_POLICY BLOCKED; CAN02_END BLOCKED. No serial access or motor commands. All current offline checks passed; the host result remains operator-reported with original local HEAD omitted. Do not repeat the completed offline or nominal hardware cases merely to obtain a CLOSED label. Next hardware qualification is conditional on reviewed vendor-specific acceptance criteria for P04, C07/C01–C06 and P05; no new test firmware or motion authorization is introduced by this result. CAN-01 CLOSED; CAN-03 PAUSED.

### CAN-02 targeted hardware closure campaign (15 Dec 2026)

No repeat of verified nominal NMT/watchdog/cache or 5000-cycle J2 tests.

| ID | Missing evidence / test | Acceptance / limits |
|---|---|---|
| Q02-A / P04 | Independent active-mode indication: inspect manufacturer-supported live indication / protocol trace; correlate with requested mode transitions, do not repeat bare 6061 timeouts | PASS only for documented independent active mode or reviewed mode-discriminating functional evidence under separately approved physical qualification. 6060 ACK/readback, TPDO4 or cache staging alone are insufficient. Currently BLOCKED. |
| Q02-B / C07 | At next legitimate CW0002, requested7, HB04/alarm0020 entry, use existing guarded D05-b to recover to healthy PRE-OP and characterize the transition with its exact entry/feedback checks; do not restore CW0002 merely to reproduce entry. Evaluate raw CW/SW bits using vendor p15; compare against already observed mode1 J2 C01–06. | Exact 0000 ACK/readback, documented status response and no unexpected state/alarm/position changes. This closes the specific register edge only. Any mode7 enable-like transition requires reviewed vendor sequence and independent physical qualification; no raw-status proof of torque. Currently BLOCKED by current CW0000 entry and vendor enable criteria. |
| Q02-C / P05 | DCAN02: J1 existing HB04/0020/CW0000/requested7, retained cache; one same-target RPDO4 followed by one SYNC; read 261C before recovery, after PRE-OP recovery, after Start, after RPDO (before SYNC), after SYNC, after PRE-OP and after alarm recurrence. | Exact approved entry, current limit within J1 nominal rating encoding, fresh equal cache, zero profile/velocity demand, independent continuous hardware inhibition, unchanged CW0000, accepted raw SW0414/0434, sampled position span<=2 and low speed; exact mapped frames, clean bus, no retries. Distinguish observed 0/1 transition from mandatory vendor initialization policy. Stop if pre-SYNC value unexpectedly changes, other unsupported values or any guard fails. Intentional observation delay not production 2ms cycle. No new target, SDO downloads, enable, mode change or reset. |

DCAN02 is a new isolated candidate, built only for J1/node1 with TX idle fence. It is **not** a complete CAN-02 closure test, and P04 and C07 are explicitly reported BLOCKED/NOT_RUN rather than falsely passed. The physical test is conditional on independent torque inhibition with logic alive, not an emergency cutoff alone. The selected diagnostic current-feedback raw cap 100 and existing position/velocity guards are conservative observations, not calibrated safety limits. Initial current-limit register 261D may differ; stop rather than change it. TX/RX ordering uses software callback observations, not qualified hardware freshness timestamps. Candidate requires ESP-IDF compile and bench verification. No production or other joint changes. Retain vendor clarification requirement for 261C supported restart/mode-change behavior, active-mode indication and safe enable semantics. No automatic recovery after any failure.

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
