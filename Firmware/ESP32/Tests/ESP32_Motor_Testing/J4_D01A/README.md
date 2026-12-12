# J4_D01A — standalone read-only diagnostic
Owner permission reported by J4 operator on 2026-12-12. Separate ESP-IDF project, not a new selector in the shared suite. Uses ../components/can_protocol unchanged via EXTRA_COMPONENT_DIRS. Reviewed authoritative tip 404b16c2ecd7cbf4eff5ae46f6097718ec36d71d, backend blob 66042cdeefe2a35d018ab251c0a3dca652cee07f. Source authored and statically inspected, not ESP-IDF compiled or hardware tested yet. D02 remains FAIL.
## Build from shared ESP32_Motor_Testing directory
First synchronize local testing/j4 with remote documentation/test additions and authoritative branch, preserving local work. Stop on conflicts; do not overwrite shared files.
```powershell
git fetch origin
git merge --no-edit origin/testing/j4
git merge --no-edit origin/hardware/esp32-bringup
git rev-parse HEAD
git rev-parse origin/hardware/esp32-bringup
if (-not (Test-Path .\J4_D01A\sdkconfig)) { Copy-Item .\sdkconfig .\J4_D01A\sdkconfig }
idf.py -C J4_D01A -DTEST_JOINT=4 -DTEST_NODE=4 build
idf.py -C J4_D01A -p COM3 flash monitor
```
Copy only the existing local configuration into the isolated project if it is absent; no shared sdkconfig edits. Verify ESP32 target and flags. Builds use J4_D01A/build, not shared build. Never commit generated sdkconfig/build. If any compile failure, preserve full log and review this project rather than modify shared backend.
## Operation
Same isolated, secured, unloaded bench; correct per-joint supply, independent physical torque inhibition and stop; verify vendor baseline and node before operation. No active second CAN controller. Use genuine silent analyzer only if observing wire-level ACK. One selection per boot; no auto-retry or auto-advance. Reset only for a separately reviewed experiment.
- p: 5 second receive-only application traffic capture. Normal active controller ACKs received valid CAN frames; not true silent mode.
- a: 222 maximum identical 6064 read requests, 100 ms spacing.
- b: 222 maximum identical 6041 read requests, 100 ms spacing.
- x/y: position/status at 200 ms; defer until a/b evidence reviewed.
Each active session includes a 5 second no-app-TX baseline. Stop on failed transmit, malformed/wrong/unexpected SDO, timeout, alarm on status read, RX backend error, traffic table overflow. No application writes, NMT, heartbeat TX, SYNC, RPDO or arbitrary frames. Fixed position-only session does not independently poll status; physical inhibition and baseline verification are mandatory.
## Output / limitations
TRAFFIC lists count, DLC bit mask (bit n indicates observed DLC n), first/last observation, min/max observed gap, latest sample bytes per ID. Bounded 128-ID table; not full packet capture. ATTEMPT records request/confirmed TX completion/response software times, result, value, abort code, last unrelated ID/time before send and during response wait, response ID/data. All record printing deferred until session ends (except setup and fatal idle messages). Last preceding RX is software dequeue time, not exact wire time; no capture of unsolicited frames after an unsuccessful TX until external observation. Shared backend retains only final TX and bounded bus-error diagnostics; no per-attempt callback correlation accessor. A normal backend TX success is evidence of successful CAN transmission, not proof J4 alone ACKed. Shared backend API cannot inspect bus/error counters live without printing; RX errors and failed sends stop immediately, but other bus errors may only be visible at end. Any nonzero bus/error/drop counter, mismatch or missing baseline disqualifies acceptance. COMPLETE_PENDING_REVIEW is not PASS. Preserve all output, SHA and setup. D01A-P first; no subsequent session until review. No changes to Sara's backend or main CMake. 
