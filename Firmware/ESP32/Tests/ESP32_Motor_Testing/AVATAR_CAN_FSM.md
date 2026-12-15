# AVATAR M CANopen — observed finite-state model

**Status: PARTIAL / CAN-02 open.** Evidence-driven behavioral model, not a motion authorization or a complete CiA 402 implementation. Scope J1 and J2; J3 unqualified. J4–J6 outside this campaign. Model the actuator as concurrent NMT, logical drive, and configuration/cache dimensions; physical inhibition and controller authorization are independent constraints.

## 1. NMT and vendor watchdog

Solid arrows are observed transitions in the indicated context, not guaranteed behavior in all modes or on all units. Power-on observation is a cold-baseline observation, not a captured complete boot sequence.

```mermaid
stateDiagram-v2
    state "Power off" as OFF
    state "Operational / HB 05" as OP
    state "Pre-operational / HB 7F" as PRE
    state "Watchdog alarm / HB 04" as WD
    OFF --> OP: J2 cold-start observation
    OP --> PRE: J1 D04I addressed PRE-OP
    PRE --> WD: J1 D04L application silence
    WD --> PRE: J1 D04N heartbeat returns
    PRE --> WD: J1 D04N silence again
    WD --> OP: J2 D08-B observed recovery in its mode-7 context
```

| ID | Observed transition / event | Evidence | Status |
|---|---|---|---|
| N01 | J2 power cycle to HB05, requested mode1, producer1000ms, typeFF, target0, 261C=0; consumer retained 127/2000 | D05-d after reported repower, audit | OBSERVED J2 |
| N02 | HB05 to HB7F, TPDO silence, CW0002/SW0414 unchanged | J1 D04I | VERIFIED J1 |
| N03 | HB7F to HB04, alarm0020, CW0002/SW0414 unchanged | J1 D04L/D04M: 2039869us since last controller HB | VERIFIED J1 |
| N04 | HB04 to HB7F, alarm clears, same CW/SW, mode7 requested | J1 D04N | VERIFIED J1 |
| N05 | HB7F to HB04 again, alarm0020 | J1 D04N: 2329881us observed; intervening SDO reads | VERIFIED J1 |
| N06 | HB04 to HB05 in different J2 context | J2 D08-B, CW0000/SW0434 mode7, neutral cache | OBSERVED J2 |
| N07 | Reset communication/application, cold vs warm retention matrix | Existing J2 audit evidence to reconcile; J1/J3 coverage not established here | PARTIAL |
| N08 | Heartbeat loss with ongoing SDO traffic | J2 D08-G vs GP, differing observations | OPEN |
| N09 | Recovery when enable-like state retained | Not authorized; independent stop and explicit recovery policy required | BLOCKED |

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
    A --> B: J2 observed 0000
    B --> C: J2 observed 0006
    C --> D: J2 observed 0007
    D --> E: J2 observed 000F
    E --> F: J2 observed 0002
    F --> G: J2 observed 0000
```

J2 audit records six ACK/readback pairs and final watchdog04/0020, not physical stop/enable qualification. J1 D05-b stopped before a controlword write because signed velocity raw FFFF differed from exact zero. Follow-up D04M verified its terminal HB04/0020, CW0002/SW0414, requested mode7. J1 disable transition remains OPEN; do not relax the guard without review. Identical CW/SW can coexist with healthy PRE-OP and watchdog alarm.

## 3. Configuration and retained register dimensions

```mermaid
stateDiagram-v2
    state "Cold-like configuration / requested mode 1" as BASE
    state "Requested mode 7 / default PDO timing" as M7
    state "Commissioned profile / requested mode 7" as CFG
    BASE --> M7: J1 D04J write ACK and readback
    M7 --> CFG: J1 D04K three verified writes
    CFG --> CFG: J1 D04N watchdog cycle retained checked fields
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
| 261C vendor SYNC control | 0 | 0 at D04K | No SYNC sent; later value not sampled in D04N |
| 6081 profile speed | 1500 | 0 at D04N | Cause of change unisolated |
| 6083 acceleration | 20000 | 20000 | Observed retained |
| 607A target cache | 0 | 0 at D04N | Not equal to 6064; NOT neutral |
| 260E alarm | 0 | 0 or 0020 by watchdog phase | Separate from SW |

J2 AS/AT/AF show register-level SYNC/cache behavior including 261C=1 after SYNC activity and 5000 changed-cache cycles at 2ms; they do not establish mechanical tracking or J1 equivalence. Determine vendor-supported 261C initialization/retention semantics and actual-mode evidence before production release.

## 4. Model maintenance and closure

Use a transition identity and exact source/target predicate, event, guard, register write/readback, model/node, test ID, evidence commit and verdict for each new observation. Distinguish VERIFIED register behavior, OBSERVED limited evidence, OPEN, BLOCKED, and FAIL/STOPPED. Update an existing edge when evidence accumulates; never mark a planned edge verified. Keep the raw captures and per-joint qualification documents authoritative. No automatic controller rearm on drive recovery; no claim of safety-rated stop from CAN status.

Sources: [CAN_HARDWARE_AUDIT.md](CAN_HARDWARE_AUDIT.md), [J1_Qualification.md](J1_Qualification.md), [J2_Qualification.md](J2_Qualification.md), [IMPLEMENTATION_CHECKPOINT.md](IMPLEMENTATION_CHECKPOINT.md). Initial model includes evidence through 15 Dec 2026; older J2 reset/mode/transport evidence requires further reconciliation rather than re-testing by default.
