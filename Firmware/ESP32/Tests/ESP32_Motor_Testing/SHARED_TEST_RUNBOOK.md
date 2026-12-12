# Shared ESP32 motor verification runbook

## Ownership and identity
Authoritative code: `hardware/esp32-bringup`. Both testers build the same shared code revision; do not fork the tests by joint. Each tester owns a separate audit and tracker tab. J4 uses its existing documentation branch and J4 Verification tab. Do not merge another tester's code or transfer a PASS between joints.

`TEST_JOINT` is physical assignment (1..6, 0=unassigned). `TEST_NODE` is the motor's **confirmed present** CANopen address (1..126), not necessarily the joint number. Node 127 is controller. J2 is confirmed M8025B/node 2; J4 tracker identifies M6030G947/24 V, but the current J4 CAN address must be confirmed from the actual unit. Earlier unassigned M6030G9 unit A was observed at node 1; this is not proof of J4 identity. Verify nameplate, supply, node and isolated bus separately for each unit. Do not use J2 supply or limits on J4.

## Standard operator workflow (ESP-IDF PowerShell)
On the J4 documentation branch, commit local documentation changes before synchronizing:
```powershell
git fetch origin
git merge origin/hardware/esp32-bringup
git rev-parse HEAD
git rev-parse origin/hardware/esp32-bringup
```
Do not overwrite code or resolve firmware conflicts independently. Shared revision and local merge SHA both belong in evidence.

From Firmware/ESP32/Tests/ESP32_Motor_Testing, set the actual node (example 1 **only after confirmation**), joint, and actual ESP32 COM port:
```powershell
$joint = 4
$node = 1
$port = 'COM3'
$test = 'D01'
idf.py -DTEST=$test -DTEST_JOINT=$joint -DTEST_NODE=$node build
idf.py -p $port flash monitor
```
J2 uses joint=2 and node=2. Every new test uses the same command with the selected test name. Exit monitor before changing builds. For D03/D04 use the same confirmed node at their runtime prompt. D05 subtests use ESP32 reset (not motor repower) to return to the menu when prerequisites permit. No automatic reruns or recovery after an unexpected state. Motor power cycle changes volatile settings; document it and recheck state/config.

## Test matrix
| Test | Objective | Current entry / availability |
|---|---|---|
| D01 | TWAI init | All joints; no app TX |
| D02 | SDO 6064/6041 reliability | All nodes; r then c after baseline comparison |
| D03 | Object dictionary, PDO mappings and cold baseline | All nodes; runtime node; cold, a, r, s, v or individual supported probes |
| D04 | Heartbeat and feedback freshness | All nodes; runtime node, approved timeouts and duration; r |
| D04B–D04N | Volatile PDO/heartbeat setup, NMT state, mode request, watchdog and recovery | All nodes; existing state-specific guards unchanged; follow console prerequisites in sequence |
| D05 d | Discovery of raw config, target, feedback and profile | All nodes; read-only; no recovery or writes |
| D05 p | Profile retention across watchdog transitions | All nodes with verified matching mode1/control/status/heartbeat baseline; independent physical torque inhibition required |
| D05 r | Profile restoration/readiness | Same guard as p; independent physical torque inhibition required |
| D05 t | Controlword and cache characterization | Reviewed J2/node2 only; logical enable requests require continuous independently verified physical torque inhibition; no movement trigger. Other joints report discovery and readiness evidence for review |
| D06 c | Stationary encoder reference capture | All assigned joints; read-only with independent physical inhibition; 16 samples, raw electronic gear settings and cache; record external output angle/uncertainty |
| D06 m | Bounded position calibration | Six distinct source-controlled joint profiles; all locked pending physical prerequisites |
| D07 r | Inhibited PDO4 reply before SYNC | Known disabled alarm baseline only; repeats existing cache without SYNC; physical torque inhibition mandatory |
| D07 m / D08 | Single-axis PDO/SYNC streaming | Per-joint profiles; all locked |
| D09/D10 | Two-/three-/six-axis group tests | Reviewed group profile, independent group fixture; locked |
| D11/D12 | Single-axis timing/trajectory tests | Per-joint profiles; all locked |

D04B–N preserve the existing tested order and prerequisites; D04J requests mode7 and D04N assumes it. D05 p/r/t require requested mode1. Use D05 d to record actual state before attempting any change; if mode or status differs, submit log to shared firmware owner for a reviewed inhibited transition. Do not improvise mode/controlword writes or reset/enable to force a test to pass. D05 d is a strict sequential upload; an unsupported object stops the sweep and is evidence to review, not an actuator failure. D05 r/p use provisional J2-compatible register hypotheses, not proof of shared physical semantics. Do not infer motion safety from raw position equality, zero speed or CAN status.

## Evidence and acceptance
For every run record physical joint, motor nameplate/model, actual CAN node, supply measurement, test/subtest, shared SHA, local SHA, full console log and relevant physical observations. PASS means the specific test scope was achieved. Record FAIL for an observed violated criterion, BLOCKED for missing prerequisites, NOT RUN otherwise. Register-only PASS never qualifies physical torque removal, motion scaling or safety. For mismatches, stop; send the complete log and request an owner-reviewed code/profile change. Preserve historical test evidence. Update only the assigned joint audit/tab.

Independent physical torque inhibition and an independently verified stop, secure unloaded fixture, appropriate brake/travel protection and correct supply are mandatory for all applicable tests. Keep inhibition through register-only tests even when logical enable is requested. Separate controlled physical tests require qualified procedures and limits. No test software is a safety-rated controller.

D06 reference capture: command c, no application writes or heartbeat transmission. A second externally measured stationary pose is useful only if independently established by an approved physical positioning procedure; the test does not authorize repositioning or brake release. A single capture does not establish scale. The existing powered D06 path assumes no controller heartbeat is required; this conflicts with observed J2 watchdog behavior and must be redesigned/reviewed before motion authorization, not unlocked merely by filling a profile.

D07 r is a separate register/protocol probe (d1ecb36). From known 04/0020, 0000/0434 and zero profile speed, it recovers heartbeat under independent physical inhibition, verifies mappings, requests mode7 and RPDO4 type1 if necessary, reads existing cache and actual position, then enters NMT operational only if guarded conditions match. Sends at most five identical existing-cache RPDO4 frames with no SYNC or controlword writes. Records pre-SYNC TPDO4 replies and software-observed timing; returns pre-op and withdraws heartbeat on successful path. On any mismatch stops sending; no blind cleanup or automatic restart. Physical inhibition must remain effective; independently verify safe state before handling. No SYNC, actual mode, position scaling or 500Hz acceptance inferred. Compile/run pending.

### J2 D07/D08 findings and current test paths (12 Dec)
D07 x: exact alarm-state disable characterization; y: single heartbeat, no RPDO; z: one existing-cache RPDO under independent physical inhibition. J2 causal investigation completed; RPDO4 reception reproduced 0000->002F with status0434->0437 without SYNC. Do not repeat solely for cleanup or assume other joints behave identically. Latest x cleanup passed, cache no longer within eight counts of actual. Do not run z/r on this stale cache. D08 t: J2/node2 read-only alarm-state 2ms SDO timing bursts, no heartbeat/NMT/PDO/SYNC/download; no motion qualification. D08 m remains locked. Other joints continue reviewed discovery/validation paths; no inherited J2 qualification. Refer to CAN_HARDWARE_AUDIT.md for evidence and production requirements.
