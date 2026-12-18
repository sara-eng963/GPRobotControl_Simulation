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

24 V and 36 V selected profiles remove the node-independent hardcoded 36 V initialization and parser window. The 24 V ±10% window is provisional based on nominal supply, not a vendor limit. At that time no 24 V motion release was given; supervised J6 bench admission followed on 18 December 2026 (see below). Tests cover profile mismatch and all node IDs for isolated fault disable in both voltage bands.

### Strict TWAI epoch and driver race candidate

Shared adapter: passive error history cannot be erased by Detect; RX quarantines immediately on error callbacks/state transitions. Portable C policy test reproduced from the committed source and compiled with GCC C11, -Wall -Wextra -Werror: 112/112 cases passed (96 ownership combinations + 16 epoch-history combinations). This does not execute ESP-IDF, the ISR or hardware. Upstream v6.1.1 SDK patch context checked against the pinned source, but no build or J4–J6 hardware result. The optional driver override is restricted to D02; default Studio driver remains unchanged. The physical ACK root cause is open.

### Isolated initialization ACK recovery candidate

Added pure correlation/disposal tests and a scoped initialization integration path. ESP-IDF build, service-level injected failure campaign and physical J4-J6 verification pending. Not a qualified native retransmission, motion or ambiguous-target recovery solution. No modification to teammate branches.

### State-aware initialization write retry candidate

Added 882 fake-I/O initialization scenarios across nodes 1–126 covering unapplied and already-applied recovered disable/configuration commands, exhaustion, state drift, and unrelated TX failure. These are policy tests, not a hardware qualification. 24 V motion admission remains unchanged. J5's prior three recovered ACKs establish controller recovery only, not disable or initialization completion.

### Native ACK completion candidate

J5 native successful callback with TEC7 and dirty RX epoch reproduced in user log. Added pure policy tests for confirmed/failed callback combinations, counters, error attribution and native diagnostic frame exclusion. Not yet executed or hardware-qualified. Strict single-shot remains the motion build; native is isolated diagnostic only.

### Tiva C Studio firmware implementation status

18 December 2026: the shared Studio `motor_service`/`studio_protocol` sources were linked with the Tiva C CAN0 platform adapter into a separate `studio_j6.bin` image; the proof-of-concept image, V5 `main.c` and its `j6_can.bin` target were preserved. Local verification with Arm GNU Toolchain 14.3.1:

- `build.ps1 -Studio`: compiles and links without warnings; `text=89788`, `data=2172`, `bss=2904`; image `91960` bytes, SP `0x20008000`, reset `0x0000173D`, SHA-256 `27AAB9F1AAC7EB4B4A6077C10815B9C617F36F9EFF112A2583AE9A66EEE95F3F`.
- `build.ps1` (V5): still builds `j6_can.bin`; SHA-256 `7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`, matching the CAN-19 characterization image.
- Implementation-only validation: CAN0 timing/DAR and staging order follow V5; RX FIFO, TX object pending mask, deadline prechecks, safe TX cancel, filter/clock/pad readback, separate NEWDAT clear and queue recovery were added/audited. No flash or motor movement was performed.

**Not yet hardware-validated.** The next action is operator-supervised flashing and J6 testing through the existing Robot Studio GUI (handshake, Detect, Initialize, Mode 3 at 100 RPM, velocity feedback, controlled stop, final disabled state). Record actual results separately; do not infer J6 compatibility from this build-only status.

### 18 December 2026: Tiva C Studio J6 bench progress

- **V5 baseline preserved separately:** `Firmware/TivaC/baseline/j6_can_v5.bin` is an exact copy of the CAN-19 V5 image (`7D2743A826118C62A5047C3F56AAA19C9A2150FE46DE18617809106DF071EE12`), with a full-flash backup alongside it and a restore note in `Firmware/TivaC/baseline/README.md`. The default `build.ps1`/`flash.ps1` targets still select V5; Studio remains a separate `-Studio` image.
- **Redundant lockouts removed / init false-failure removed:** The temporary `INIT_CONFIG_FINAL` 3×18-SDO snapshot loop after every field had already been written and freshly read back was removed; it added latency and could false-fail on harmless position vibration. The 24 V supply profile and its GUI mirror now report motion-qualified for supervised J6 bench testing; the existing firmware/gui disable, enable, transport, lease and stop checks remain, and no new gates were added.
- **Direct COM5 validation (no motion commanded):** with the functional Studio image on Tiva C, J6 node 6 on COM5: fresh `DETECT` returned OK (`node 6, NMT 4, configured 6, mode 3, SW 0x0434`); `MOTOR_INIT` with 24 V selected returned `INITIALIZED` (`nmt=5, mode=3, SW=0x0434, producer=1000 ms, consumer=0x007F07D0, current_limit=7003, voltage=8025 raw, profile 100/1000`); `MODE_PREPARE,3` returned `MODE_STATE,2,3,0,16,...` (prepared, drive not enabled). No Start/motion was issued in this validation.
- **Known behavior:** a `DETECT` command issued after initialization intentionally ends the active mode session via the protocol's non-Initialize `motor_service_mode_end()` path, stopping the controller heartbeat; the drive watchdog then transitions to NMT 4, so the completed detect reports `HEARTBEAT_CHANGED`. This does not affect the normal Connect → Detect → Initialize → Prepare → Start flow. GUI status polling every 250 ms keeps the initialized lease alive; long host gaps without polling intentionally end the session.
- **Tests/build:** `uv run pytest` 42 passed; portable C lifecycle/recovery test passed (`882 scenarios PASS`, `MOTOR_LIFECYCLE_POLICY PASS`); final clean `build.ps1 -Studio` produced `studio_j6.bin` SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB`; V5 rebuild reproduced `7D2743...`.
- **Still pending:** operator-supervised J6 motion through the Robot Studio GUI (Mode 3 Prepare/Start/feedback/Stop/final disabled state). Direct COM5 initialization and preparation are confirmed, not GUI motion or stopping.

### 18 December 2026: clean Studio flash recovered and COM5 handshake

- **Flash issue:** LM Flash Build 1613 had been failing partway through writes (`Programming error 0x1` at 0% or `0x4` near the tail) while backup/erase/read succeeded. Readback after the failed attempt contained only the first two 1 KiB pages of `studio_j6.bin`, so the clean image had not been programmed.
- **Recovery:** after reconnecting the LaunchPad DEBUG USB to a direct port, the verified command was a full erase plus manual ICDI JTAG programming at 500 kHz with the 16 MHz board clock: `LMFlash.exe -q manual -i ICDI --debug-port JTAG -s 500000 -x 16 -e all -v -r studio_j6.bin`.
- **Observed result:** `Erase Complete`; `Program Complete - 91816 Bytes Programmed`; `Verify Complete - Passed`; exit code `0`. The recurring `ftd2xx.dll` warnings are benign on this ICDI setup. COM5 at 115200 answered `HELLO,42` with `STUDIO,3,42,READY`, confirming the Studio image is running.
- **Image:** `studio_j6.bin`, SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB`. V5 baseline files and full backup remain intact.
- **Remaining:** GUI-driven J6 Detect/Initialize/Mode 3 Start/feedback/Stop/final-disabled validation. No motion was commanded during the flash recovery.

### 18 December 2026: Studio GUI J6 Mode 3 partial motion and SDO_TX fault

- **Session:** with the clean Studio image (`studio_j6.bin`, SHA-256 `F1BA59E26BC5FBFC6442E0F7DF34749356E98951E7575722F30F7515FBC149EB`) on Tiva C, COM5, J6 node 6, 24 V bench supply and independent torque inhibition maintained.
- **Successful setup (from raw traffic):** `STUDIO_BOOT,3`; second Detect at 11:58:43 returned `OK,6,5,6,0,1044,1,0,0`; Initialize at 11:58:57 returned `INITIALIZED,6,127,1,0,1044,0,0,0,0,0,4231639,1,16,100,8325072,7003,8052,0,100,0` (producer 100 ms, consumer `0x007F07D0` = 2000 ms, current limit 7003, `CW 0x0000`, `SW 0x0414`, position 4231639). `MODE_PREPARE,3,1200,7,20` succeeded at 11:59:06 (`MODE_STATE` state 2, mode 3, `0/16`, position 4231639, velocity 0, `SW 0x0414`).
- **Start and measured motion:** Start accepted at 11:59:09.656 (`MODE_STATE` state 3, `0/16`, position 4231639, velocity 0, `SW 0x0414`). Raw status samples confirmed bidirectional motion: step `1/16` at 11:59:10.906 (position `4247377`, velocity `131`, `SW 0x0037`); step `2/16` at 11:59:11.676 (position `4247716`, velocity `65485` = signed `-51`, `SW 0x0037`); step `3/16` at 11:59:12.436 (position `4237021`, velocity `65325` = signed `-211`, `SW 0x0037`). Last successful sample at 11:59:12.955: position `4235557`, velocity `65535` = `-1`, `SW 0x0437`.
- **Fault:** raw `TIVA_CAN_STATUS` at 11:59:13.025: `ready=1,fault=1,reason=ERROR_PASSIVE_OR_WARN,sts=43,err=0063,tec=99,rec=0,peak_tec=99,peak_rec=0,tx_ok=2658,tx_att=2659,rx_hw=2,ack=294,bit1=25,bit0=0,stuff=0,form=0,crc=0`. GUI polling reported fault at 11:59:13.246: `MODE_STATE,6,3,3,16,4235554,0,1079,SDO_TX` (state 6 fault, mode 3, step 3/16, position 4235554, velocity 0, `SW 0x0437`, reason `SDO_TX`). This was on the zero-velocity settle segment at step 3: the last successful sample read `SW 0x0437` (enabled, target reached, fault bit clear) and near-zero speed.
- **Diagnostic decoding:** `sts=0x43` sets EWARN (`0x40`) with LEC=3 (ACK error), no BOFF/EPASS bit; `err=0x0063` gives TEC=99 and REC=0. TEC crossed the 96 warning threshold, so `poll_status()` latched `ERROR_PASSIVE_OR_WARN` and aborted the SDO transmit; `exchange_sub()` mapped that send failure to `SDO_TX`. Only one submitted frame failed (`tx_ok=2658` vs `tx_att=2659`). Error counters show ACK/BIT1 errors (`ack=294`, `bit1=25`) with zero bit0/stuff/form/CRC errors and no RX overflow (`rx_hw=2`). The exact back-end reason was not known when the earlier event-only line was first analyzed; raw traffic supplied the details.
- **Interpretation / next action:** this is a CAN transport abort caused by ACK/BIT1 error accumulation (TEC=99, EWARN), not a drive alarm reported by the motor and not the earlier flash/readback issue. The same J6 ACK/BIT1 marginality was observed in CAN-17/CAN-19; high-rate Studio SDO polling may increase exposure. No code change or safety relaxation was made. Inspect/reseat and verify CANH/CANL connectors, termination, ground, supply and transceiver path, then after operator approval perform a supervised MCU (and drive if its heartbeat watchdog tripped) reset/power cycle and retry; capture raw `TIVA_CAN_STATUS` lines.
- **Lock/recovery:** `exchange_sub()` sets `sdo_uncertain=true` before sending and `lock("SDO_TX")` on failure. With the Tiva C optional recovery callbacks unset, this RAM lock is not cleared by `CAN_RECOVER`; it requires a supervised MCU reset/power cycle and fresh Detect/Initialize. Independent torque inhibition remains required. The controller heartbeat stops on fault, so the drive's configured 2000 ms node-127 consumer heartbeat may subsequently trip; drive state after the fault has not been independently captured.
- **Status:** partial motion only, Mode 3 did not complete 16/16, no controlled Stop was issued through the GUI and final disabled state was not verified. V5 baseline images remain preserved and unchanged.

### 18 December 2026: post-fault MCU reset; Initialize blocked by retained drive state

- **Raw traffic (12:13:52-12:14:17):** after a clean Tiva reboot (`TIVA_CAN_STATUS` `fault=0,reason=NONE,err=0000,tec=0,rec=0,peak_tec=0,peak_rec=0,tx_ok=23,tx_att=23,ack=0,bit1=0`), Detect returned `OK,6,4,6,15,1079,3,0,0`. `MOTOR_INIT,772949968,6,1000,1000,7003,100,100,1,24` returned `ERR,INIT_WATCHDOG_STATE` with `INIT_ENTRY,node=6,nmt=4,mode=3,cw=000f,sw=0437,pwm=ff7b,alarm=0020,sync=0,velocity=0000,producer=100,consumer=007f07d0,current_limit=7003,current=16,voltage=8038,cache=004091d7,velocity_target=00000000,position=4235197,profile_velocity=0,profile_acceleration=100,reason=INIT_WATCHDOG_STATE`.
- **Cause:** the Tiva reset cleared the firmware `SDO_TX` lock and its CAN counters are clean, but the drive was only reset at the MCU side and retained its enabled post-fault state: NMT=4 pre-operational, mode 3, `CW=0x000f`, `SW=0x0437`, nonzero PWM, alarm/heartbeat indicator `0x0020`, velocity zero. That is the expected drive-side consumer-heartbeat timeout after the controller stopped heartbeating. `motor_lifecycle_classify()` returns `ENTRY_BLOCKED`; `motor_initialization_run()` maps `nmt==4` to `INIT_WATCHDOG_STATE` because the qualified automatic watchdog-recovery signature requires `cw=0,pwm=0,SW=0x0414/0x0434`, not an enabled mode-3 state. Correct refusal by existing safety policy; no code/safety change.
- **Next step:** with independent torque inhibition maintained, power-cycle the drive/24 V supply, wait for boot, then Detect → Initialize. If `alarm=0020`/enabled state persists after a true drive power cycle, capture the drive display/status before retrying.

### 18 December 2026: recovery succeeded; Mode 1 run with 1000 ms producer faults HEARTBEAT_STALE

- **Recovery:** after drive power cycle, Detect `OK,6,5,6,0,1044,1,0,0`; Initialize with `MOTOR_INIT,...,6,1000,2000,7003,100,100,1,24` returned `INITIALIZED` (node 6, NMT 5, mode 1, `CW 0`, `SW 0x0414`, position 4235205, velocity -1, producer 1000 ms, consumer node 127 / 2000 ms, profile velocity 100, acceleration 100). The previous `INIT_WATCHDOG_STATE` refusal cleared with the true drive power cycle.
- **Run:** `MODE_PREPARE,...,1,1200,7,20` selected Mode 1 (position, 10 moves). Start accepted 12:18:16.994; motion confirmed through step 3/10 (e.g. 12:18:29.784 position 4177501, raw velocity 1020, `SW 0x0037`).
- **Fault:** 12:18:30.034 `MODE_STATE,6,1,3,10,4183395,1007,55,HEARTBEAT_STALE` (state 6, step 3/10, raw velocity 1007, `SW 0x0037`, still enabled/moving). `TIVA_CAN_STATUS` at 12:18:29.894: `fault=0,reason=NONE,sts=18,err=0007,tec=7,rec=0,peak_tec=71,peak_rec=0,tx_ok=9538,tx_att=9538,ack=737,bit1=73,bit0=0,stuff=0,form=0,crc=0`.
- **Cause:** no drive node-6 heartbeat received for >1.5 s (`fresh()`/`HEARTBEAT_STALE`). This session set the drive producer heartbeat to 1000 ms, leaving only 500 ms margin to the fixed 1500 ms freshness window; a missed/delayed heartbeat due to the still-present ACK/BIT1 physical-layer errors exceeds it. Not an SDO transmit failure (`tx_ok=tx_att`, TEC=7 < 96). On fault the firmware latch `HEARTBEAT_STALE` prevented the terminal disable branch from firing, and the already-running drive target was not stopped before heartbeat stopped.
- **Next step:** keep independent torque inhibition active; power-cycle drive and reset LaunchPad; inspect/reseat CAN wiring, 60 Ω termination, ground and transceiver (ACK/BIT1 errors still high); retry with **100 ms motor heartbeat** (not 1000 ms), 2000 ms consumer timeout. No code/safety changes.

### 18 December 2026: cold-boot initialization refused with INIT_DISABLE_READBACK

- **Events (12:21:35-12:22:06):** reconnect and Detect passed (`Node 6 | configured 6 | NMT 5 | mode 1 | SW 0x0414`); initialization returned `INIT_ENTRY,node=6,nmt=5,mode=1,cw=0002,sw=0414,pwm=ff45,alarm=0000,sync=0,velocity=0001,producer=1000,consumer=007f03e8,current_limit=7003,current=16,voltage=8038,cache=00000000,velocity_target=00000000,position=4235179,profile_velocity=1500,profile_acceleration=20000,reason=INIT_DISABLE_READBACK` and `ERR INIT_DISABLE_READBACK`. No motion was commanded.
- **Cause:** qualified cold entry (`NMT=5, CW=0x0002, SW=0x0414, mode 1, sync 0, cache 0`) triggered the cold disable write to `0x6040=0`; the write/readback succeeded, but the three follow-up snapshots did not all verify disabled state (`CW=0, PWM=0, SW=0x0414/0x0434`) plus unchanged motion state. Pre-write `pwm=ff45` was nonzero. The firmware returns `INIT_DISABLE_READBACK` and latches the lock; it does not log the failing post-write field. Not a CAN transport error; no safety check loosened.
- **Next step:** keep independent torque inhibition; leave the drive powered (do not return it to cold state), reset/power-cycle only the LaunchPad to clear the RAM lock; then Detect and Initialize. If the refusal repeats after the LaunchPad reset, preserve Raw traffic and post-failure drive state. This matches the earlier 11:54:50 occurrence that succeeded on retry after reset. No code change.
- **Correction:** raw traffic on the retry request shows `MOTOR_INIT,...,6,100,2000,7003,0,100,1,24`—the GUI did send 100 ms producer and 2000 ms consumer; the `INIT_ENTRY` values (1000/1000) were pre-write drive values, not GUI lag.

### 18 December 2026: Mode 3 reaches 6/16 after LaunchPad reset; SDO_TIMEOUT fault

- **Setup:** after the LaunchPad-only reset, `STUDIO_BOOT,3` at 12:24:42; Detect `OK,6,5,6,0,1044,1,0,0`; Initialize at 12:25:05 returned `INITIALIZED,6,127,1,0,1044,0,0,0,0,0,4235186,0,16,100,8325072,7003,8052,0,100,0` (node 6, NMT 127, mode 1, `CW 0`, `SW 0x0414`, producer 100 ms, consumer 2000 ms, current limit 7003, profile velocity 0, acceleration 100). The earlier `INIT_DISABLE_READBACK` refusal cleared on LaunchPad reset as before.
- **Mode 3 motion:** `MODE_PREPARE,717049623,3,1200,7,20` accepted (`MODE_STATE,2,3,0,16,4235186,1,1044,NONE`); Start accepted 12:25:13.859. Status polling showed real bidirectional motion through steps 1–5 (e.g. step 1 at 12:25:14.720 pos 4245505; step 3 at 12:25:16.518 pos 4237716, vel -224; step 5 at 12:25:18.049 pos 4246608; step 6 at 12:25:19.068 pos 4246020, vel -240; `SW 0x0437` at idle/settle samples, `0x0037` while moving).
- **Fault:** 12:25:19.649 `MODE_STATE,6,3,6,16,4241003,65241,1079,SDO_TIMEOUT` (state 6, mode 3, step 6/16, position 4241003, velocity raw 65241 = -295, `SW 0x0437`). Motor was still enabled/moving at the last successful sample; Mode 3 stopped at 6/16, no controlled Stop or final disabled state.
- **Raw transport status at 12:25:19.649:** `TIVA_CAN_STATUS,ready=1,fault=0,reason=NONE,sts=08,err=0015,tec=21,rec=0,peak_tec=61,peak_rec=0,tx_ok=4199,tx_att=4199,rx_hw=2,ack=329,bit1=28,bit0=0,stuff=0,form=0,crc=0`. Backend not faulted (`fault=0,reason=NONE`), every TX succeeded (`tx_ok=tx_att=4199`), TEC 21 now / peak 61 below EWARN threshold 96—so this is not the earlier EWARN/`SDO_TX` path. ACK/BIT1 physical error counters remain high.
- **Code path:** `exchange_sub()` (`motor_service.c:296-334`) successfully sent the SDO request, then no matching reply arrived within the 250 ms deadline (`deadline=now()+250000`, line 296), so it returned `lock("SDO_TIMEOUT")`. It is a lost/delayed SDO response on the still-marginal CAN link, not a drive alarm. The firmware latch stops heartbeat and (because `lock_reason` is set) did not issue a disable write to the moving drive; torque inhibition must remain active. With consumer timeout now 2000 ms, the drive may enter watchdog state after heartbeat stops.
- **Next action:** operator-supervised drive power-cycle plus LaunchPad reset (RAM `SDO_TIMEOUT` lock), inspect/repair physical CAN layer (connectors, 60 Ω termination, CANH/CANL/ground, transceiver, cable), then retry. Note Studio's cooperative `mode_tick()` samples 5 SDOs continuously while V5 Mode 3 paces at 50 ms; if physical wiring checks pass and timeouts recur, pace Studio motion sampling to reduce exposure without loosening safety. No code/safety changes.

### 18 December 2026: Mode 3 reaches 9/16 then repeats SDO_TIMEOUT

- **Setup:** Detect `OK,6,5,6,2,1044,1,0,0`; Initialize at 12:29:20 returned `INITIALIZED,6,127,1,0,1044,0,0,0,0,0,4202469,0,16,100,8325072,7003,8038,0,100,1` (node 6, NMT 127, mode 1, `CW=0`, `SW=0x0414`, position 4202469, velocity 0, producer 100 ms, consumer 2000 ms, current limit 7003, profile velocity 0, acceleration 100, `disable_writes=1`). Mode 3 Prepare accepted; Start 12:29:34.045.
- **Motion:** actual bidirectional motion through steps 1–9 (step 9 at 12:29:42.584 pos 4218682; last sample 12:29:44.106 step 9/16 pos 4220760 vel 1 SW `0x0437` enabled/target reached/stationary).
- **Fault:** 12:29:44.405 `MODE_STATE,6,3,9,16,4220764,1,1079,SDO_TIMEOUT` (state 6, mode 3, step 9/16, position 4220764, velocity 1, `SW 0x0437`).
- **Raw status 12:29:44.404:** `TIVA_CAN_STATUS,ready=1,fault=0,reason=NONE,sts=18,err=001B,tec=27,rec=0,peak_tec=72,peak_rec=0,tx_ok=7584,tx_att=7584,rx_hw=2,ack=617,bit1=74,bit0=0,stuff=0,form=0,crc=0`. Backend not faulted; all TX succeeded; TEC 27 current / peak 72 below 96; ACK/BIT1 error counters remain high. Same `exchange_sub()` 250 ms reply-wait timeout as CAN-28. No drive alarm.
- **Pattern/next step:** Studio runs since CAN-24 have reached 3/16 (`SDO_TX` EWARN), 6/16 and 9/16 (`SDO_TIMEOUT`) under persistent ACK/BIT1 errors, with no 16/16 completion. Lock stops heartbeat while drive enabled; keep independent torque inhibition, power-cycle drive and reset LaunchPad. Complete physical CAN checks (termination 60 Ω, connectors/ground, transceiver/cable); if still recurring, pace Studio mode-3 SDO polling to 50 ms (V5-style) without relaxing the 250 ms deadline or safety. Not 16/16, no controlled Stop/final disabled verified. No code/safety changes.
