# GP Robot Studio — Validation

Record measured results separately from implementation status. Normal completion is not production qualification.

## Current regression baseline

Desktop session-control baseline: `2ea040c`. Activity log changes are desktop-only and do not alter firmware or wire timing.

| Joint | Mode 1 | Mode 3 | Mode 7 |
| --- | --- | --- | --- |
| J1 / node 1 | Pass observed (earlier Studio log) | Pass observed (earlier Studio log) | Not established here |
| J2 / node 2 | Pass reported by operator | Pass reported by operator | Pass reported by operator |
| J3 / node 3 | Not established here | Not established here | Pass observed (4500 cycles) |
| J4–J6 | Not qualified | Not qualified | Not qualified |

J1 earlier successful Studio baseline `99dd23c`: Mode 1 completed 10/10, final error 6 counts; Mode 3 completed 16/16, final velocity zero. J2 operator reported all modes passed after `2ea040c` (16 December 2026); individual final logs and timing metrics were not supplied with that report. Do not invent metrics or mark a specific stop/switch scenario passed from the report alone.

J3 Mode 7 hardware log, baseline `5d60628` (16 December 2026):

| Measurement | Observed | Acceptance |
| --- | --- | --- |
| Completed cycles | 4500/4500 | 4500 |
| RPDO / SYNC | 4500 / 4500 | matched |
| Pending flag | 0 | 0 |
| Maximum release lateness | 16 µs | ≤250 µs |
| Maximum slot lateness | 40 µs | ≤100 µs |
| Maximum cycle duration | 1644 µs | <2000 µs |
| Peak tracking error | 390 counts | ≤2048 counts |
| Final position error | 8 counts | within 32-count terminal hold |
| Final velocity | 0 raw | stationary |
| Final status | 5, mode 7, 4500/4500, SW 0x0434, NONE | verified terminal state |

Additional measured diagnostics: maximum SYNC interval error 120 µs, TPDO response 269 µs, 38 missed early-wake windows, dispatch maximum 329 µs. No separate acceptance threshold is claimed for interval error. The earlier 283 µs release miss aborted at cycle 14; the subsequent full run demonstrates improved scheduling, not a worst-case latency guarantee.

## Other evidence

- Detection and explicit transport requalification observed on physical motors; address commissioning 1→7→1 observed.
- J3 retained Mode 7 watchdog state recovered without motor repower; INITIALIZED reported NMT 127, CW/PWM/alarm/SYNC zero.
- J2 initialization with producer 1000 ms, timeout 1000 ms, limit 7003 succeeded after the node-independent classifier update.
- A later controller-heartbeat transmission failed with TEC 8, 141 cumulative bus errors, TX_CALLBACK_FAILED and lock LOCKED_CONTROLLER_HEARTBEAT_TX. ESP32 reset was used; general software transport recovery remains unresolved.

## Remaining qualification

Manual Stop during motion and staged-PDO interruption; same-session switching and repeated runs on all joints; independent pending-demand clearance and transport-fault recovery; J4–J6 motor compatibility and model-specific electrical/travel limits; multi-actuator bus operation and production safety validation. The fixed bench settings are not a universal motor envelope.

Tests under Studio/tests cover protocol parsing, decoder, desktop session authorization, activity history and portable C policies. Run `uv run pytest` and relevant C/firmware tests for the actual checkout. Unit tests are not evidence of motor movement or physical stopping. Preserve raw captures for measured hardware results.

### 16 December 2026: J2 same-session repeat (activity log)

After watchdog recovery and initialization at 1000 ms producer, 1000 ms consumer, current limit 3503, J2 Mode 1 passed 10/10 (reference 183795367, final 183795370, error 3 counts); Mode 3 passed 16/16 with final velocity +1 raw and SW 0434. Mode 7 preflight passed 4500/4500, but live stream failed at cycle 1751 with MOTION_RPDO_TX, confirmed RPDO/SYNC 1751 each, pending=1, peak error 389, release 1 us, slot 29 us, completed cycle max 1641 us. No terminal disable proof in supplied log. This repeat does not erase the earlier operator-reported pass; it establishes intermittent fault. See [TWAI design audit](TWAI_BACKEND_DESIGN.md). Exact low-level cause remains unknown.

### TWAI backend candidate verification

Portable C ownership policy: 96/96 input combinations passed with GCC, C11, -Wall -Wextra -Werror. The test enumerates descriptor ownership, callback/driver queue emptiness, driver idle, bus-off and callback loss. This does not test ESP-IDF driver integration, ISR scheduling, physical ACK or actual recovery. Full build, isolated normal-ACK peer stress campaign and motor qualification pending. No SDK patch applied.

### Shared watchdog fault-disable candidate

The J2 16 December log (NMT4, CW000F, SW0437, PWM0179, alarm0020, SYNC1; 23/23 clean CAN sends) is a regression fixture, not a node-specific exception. Shared policy tests cover all 126 permitted node IDs, idempotent disabled readback, mismatched node, moving state, other alarms, unsupported retained-enable mode, ambiguous disable and changed demand readback. Hardware and full firmware qualification are pending; no claim of physical stop or retained PDO clearance.

### 16 December 2026: J2 terminal disable and same-session regression

Operator-supplied activity log for 903ddc9: terminal disable verified CW0000, SW0434, PWM0000 with NMT4/alarm0020 and retained SYNC1/cache; 160/160 TX at subsequent failed current-increase request, zero bus errors. With current limit 3503, watchdog heartbeat restoration and initialization verified NMT127/CW0000/SYNC0. Mode 1 completed 10/10 and Mode 7 completed 4500/4500, RPDO=SYNC=4500, pending=0, peak error1398 counts, release max17 us, TPDO max253 us, cycle max1655 us. Final SW0434. Independent clearance of a prior hidden pending target was not established by this log. No general ACK-fault resolution inferred.

### Supply profile candidate

24 V and 36 V selected profiles remove the node-independent hardcoded 36 V initialization and parser window. The 24 V ±10% window is provisional based on nominal supply, not a vendor limit; no 24 V motion release. New tests cover profile mismatch and all node IDs for isolated fault disable in both voltage bands. Full build and hardware qualification pending.

### Strict TWAI epoch and driver race candidate

Shared adapter: passive error history cannot be erased by Detect; RX quarantines immediately on error callbacks/state transitions. Portable C policy test reproduced from the committed source and compiled with GCC C11, -Wall -Wextra -Werror: 112/112 cases passed (96 ownership combinations + 16 epoch-history combinations). This does not execute ESP-IDF, the ISR or hardware. Upstream v6.1.1 SDK patch context checked against the pinned source, but no build or J4–J6 hardware result. The optional driver override is restricted to D02; default Studio driver remains unchanged. The physical ACK root cause is open.

### Isolated initialization ACK recovery candidate

Added pure correlation/disposal tests and a scoped initialization integration path. ESP-IDF build, service-level injected failure campaign and physical J4-J6 verification pending. Not a qualified native retransmission, motion or ambiguous-target recovery solution. No modification to teammate branches.

### State-aware initialization write retry candidate

Added 882 fake-I/O initialization scenarios across nodes 1–126 covering unapplied and already-applied recovered disable/configuration commands, exhaustion, state drift, and unrelated TX failure. These are policy tests, not a hardware qualification. 24 V motion admission remains unchanged. J5's prior three recovered ACKs establish controller recovery only, not disable or initialization completion.

### Native ACK completion candidate

J5 native successful callback with TEC7 and dirty RX epoch reproduced in user log. Added pure policy tests for confirmed/failed callback combinations, counters, error attribution and native diagnostic frame exclusion. Not yet executed or hardware-qualified. Strict single-shot remains the motion build; native is isolated diagnostic only.
