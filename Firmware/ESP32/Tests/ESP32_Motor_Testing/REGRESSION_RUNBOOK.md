# Multi-actuator regression campaign

Source branch: `hardware/motor-regression`, based on `hardware/esp32-bringup`.
No production sources changed. Existing D01–D12 and D04B–N standalone targets, test bodies, repetition counts, hard guards and historical evidence retained. D06 adds only an entry point for its existing read-only capture; D05 adds only its read-only discovery entry point. DREG dispatches D01, D02, D03, D04 and those read-only entry points. This first implementation is a **candidate**, not an executed build or hardware result.

## Four batches

The exhaustive path inventory for the inspected test menus is `tools/regression_inventory.json` (115 distinct entries, including system, legacy and blocked procedures). It is not a claim that all 115 checks passed or a one-to-one crosswalk to every historical tracker row. Existing tracker rows and audit findings remain authoritative.

| Batch | Inventory | Automated in this revision |
|---|---:|---:|
| 1 Discovery and communication | 24 | 23 candidate entries |
| 2 Configuration and commissioning | 37 | 9 cases in 2A; 4 in candidate 2B-config (J2 only); remaining procedures retained |
| 3 Timing and fault containment | 38 | 0; profile/system qualification required |
| 4 Physical motion and integration | 16 | 0; existing locks/physical prerequisites retained |

## Start J3

Verify the actual nameplate, actual CAN node (not inferred from J3), correct model-rated supply and independently established continuous torque inhibition with CAN alive, secured unloaded stationary fixture, isolated 1 Mbit/s bus and independent cutoff. No assumption that J2 limits apply. Complete the original 2A reference capture before D02. Close other serial monitors. In ESP-IDF PowerShell from this directory:

```powershell
python tools/run_regression.py --batch 1 --joint 3 --port COM3 --power-state cold
```

The runner asks for confirmed node, actual nameplate, measured rated supply and explicit INHIBITED authorization. It first runs offline runner tests. It builds/flashes DREG once using a short checkout-specific directory under the OS temporary directory (override with `--build-dir D:\gp-dreg` on Windows), then selects original read-only tests over serial. The D02 original 2A comparison remains a local operator checkpoint. No motor power cycle or configuration write is automated. Each original subtest executes at most once in a fresh ESP32 boot; only an explicit NEXT acknowledged by DREG causes a software reboot. A returned function is not PASS. Stop on unexpected reset, failed acquisition, nonzero transport counters or D04 latch; do not automatically retry or advance. Mapping discrepancies and calibration review are distinct from acquisition success.

D04 requires all three operator-approved timing arguments `--hb-timeout`, `--feedback-timeout`, `--observe-seconds`; no fabricated defaults. If not supplied its row is BLOCKED. D06 captures 16 samples; no calibrated angle asserted. D03 retains original strict acquisition verdict. Default: failure stops the sequence. J2/node2 may opt into `--continue-known-od-timeouts` for the exact historical 2620/6061 terminal timeouts only, after unchanged read counts, clean counters and a 2.5 s same-driver receive-only quarantine (no orphan SDO or unexpected heartbeat/EMCY; at least two stable heartbeats). Original FAIL remains FAIL. This is a finite bench observation, not a proven bound or permission for writes/motion. Other joints have no inherited exception. After reviewing the raw log and establishing a safe new read-only baseline, explicit `--start <ID>` starts a separate evidence run, not an inherited PASS or automatic retry. `--only <ID>` executes exactly one automated Batch 1 case. Power history defaults to unknown; a cold snapshot needs operator-confirmed actual cold power-up, not just an ESP32 reset. No automatic motor power cycle. D04 is last because missing idle TPDO4 can deliberately latch feedback loss.

Use `python tools/run_regression.py --batch 2 --plan` (or 3/4) to inspect other batches. Batch 2 phase 2A has a separate J2-only candidate runner; remaining Batch 2 cases and Batches 3–4 are not automated. J2 hard-coded tests remain blocked on J3 until raw M8010 evidence and reviewed per-joint guards are available. Existing J2 motion lock WL-PANIC-01 remains unchanged. No second-board tests with a motor connected.

Evidence: `regression-results/J<joint>_node<node>_<UTC>/metadata.json`, `session.log`, individual logs and `results.csv`. CSV is per-case evidence, not automatic tracker status mutation. Retain all FAIL/REVIEW/BLOCKED/NOT RUN rows; don't promote a capture to full physical PASS. Compare raw configuration with 2A and manufacturer manual.

## Validation limitations

Source inspection and inventory uniqueness/count check completed through repository tools. Added offline runner tests; not executed here. Network and bench ESP-IDF toolchain unavailable in this environment; actual CMake build, image RAM/flash fit, serial prompt matching and hardware run are pending. A failed build/host test aborts before any automated CAN traffic. Do not interpret this candidate as a tested four-batch implementation.

### J2 runner validation — 14 Dec 2026
14/14 offline runner tests passed on bench PC. Initial configuration failed on reserved CMake TEST token; corrected at 10d6cff. Next attempt configured and generated successfully, but Windows ESP-IDF mbedTLS compilation failed opening a dependency file with CMake warning about object path length. No flash or application CAN traffic occurred. Short external build directory correction introduced; retry pending. Neither failure constitutes a motor failure or completed Batch 1.

### J2 first physical Batch 1 run — 14 Dec 2026
External short build directory resolved Windows build failure. User-provided terminal summary: D01/D02 and 12 other acquisition entries PASS (14 total); D03 r/a/cold and D06-c REVIEW (4); D04 BLOCKED (timing parameters absent); D03-s FAIL; D03-mode/limit, D05-d and 2A-UI NOT RUN. D03-s: 29 valid OD reads, 30/30 TX, 2620:00 no reply, no explicit abort, TEC/REC/bus errors/drops 0, TX not blocked. This reproduces historical J2 optional-object timeout in operational and PRE-OP tests including after prior motor power cycles. Original fail verdict and full logs retained. Full per-case log folder not independently reviewed here. First multi-test dispatch/reboot path physically exercised; not full suite acceptance. New isolation, power provenance, quarantine and continuation changes require another build and host/hardware verification.

### State-dependent sequence (reviewed against original source and audit)
- Cold discovery: confirm actual cold history before D03-cold; record raw state before configuration. ESP32 software reboot is not motor power cycling. A warm session may run independent read-only cases, but cannot claim a new cold observation.
- Configuration chain 2A: D04B → D04C → D04-fast (historical 100 ms heartbeat retest; independent review of expected idle-feedback latch) → D04D → D04E → D04F → D04G → D04H. Preserve motor power and retained configuration/state, especially between STOP and passive/probe/recovery tests. No automatic recovery of a failure.
- Configuration chain 2B: actual cold checkpoint before D04I (original guard requires 05, mode1, 1000 ms producer/type FF). D04I → D04J → D04K. Healthy PRE-OP OD exception probes are separate read-only experiments before D04L → D04M → D04N. N leaves 04/0020; do not send D03 healthy-only preflight or assume mode1.
- Separate D05 mode1 preparation and mode7 NMT reset/gate experiments: require original state-specific checks, not a single shared setup. Reset communication/app tests k/a start from exact neutral healthy PRE-OP mode7, 100 ms producer/type1; application reset may revert producer to 1000 ms. Gate/mode experiments o/g/s/m have separate 1000 ms producer entry guard. Do not force these conditions by unsupervised commands.
- Separate cold D08-I → C (mode7 PRE-OP, cache still zero before C); no motor repower between them. D08 lowercase a requires cold disabled mode1, uppercase A/AP requires verified disabled operational mode1; AS/AT/AF can use reviewed warm states. AR deliberately stages an unsynchronized marker then resets ESP32; terminal experiment, no further SYNC or automatic restart. The original shutdown instruction remains. GP and other fault tests are independent terminal experiments.
- D08 N/V/B contain historical fixed raw encoder-cache values (087A1E34 / 087A1E26); not reproducible simply by re-powering. Preserve original tests and evidence; a reusable regression variant needs reviewed per-run anchors and unchanged tolerances. Do not remove these cases or loosen guards to force acceptance.
- Original D04 cold observation used 1500 ms heartbeat timeout, 3000 ms feedback timeout, 15 s observation with verified 1000 ms producer; retest after D04C used 300/3000/10 s with 100 ms producer. These are two separate cases, not a universal parameter set.
Remaining Batch 2 and Batches 3–4 remain state-planned but not automated. No motor power cycle is initiated by runner or ESP32.

### J2 resumed Batch 1 run — 14 Dec 2026
User-provided log folder J2_node2_20261213T235833Z: D03-mode (6061) and D03-limit (2620) each returned two successful baseline uploads (6041=0414, 260E=0), one timeout, 3/3 physical TX confirmations, zero TEC/REC/bus errors/RX drops, no TX block; observed stable 05 heartbeat across receive-only quarantine, three and two heartbeats respectively. Both original acquisition verdicts remain FAIL; runner printed REG_EXPECTED_FAILURE_RETAINED for each, with explicit REG_RESTART and normal SW_CPU_RESET between cases. No evidence of transport failure or automatic motor repower. No D04 run because timing arguments absent. Prior snapshot run and resumed run are separate evidence records; NOT RUN in resumed CSV does not erase prior results. Firmware boot warning 4 MB physical flash versus 2 MB image header is retained as an unrelated configuration issue, not a proven cause of OD timeout.
D05-d (original 23-register read-only path) added to DREG before final D04. Candidate not yet built or physically executed. Original D04 timing values on J2 at 1000 ms producer were 1500 ms heartbeat timeout, 3000 ms feedback timeout, 15 s duration. Use those only for verified matching entry; do not assume cold power cycle from heartbeat cadence. D04 result is REVIEW pending independent assessment. 2A-UI remains manual. No write-capable test newly exposed.

### J2 Batch 1 final resumed run — 14 Dec 2026
User-reported run J2_node2_20261214T000240Z: D05-d PASS; D04 REVIEW, terminal latch required review, 15 displayed heartbeat samples, last three state05 with 1000000us intervals. Complete D04 counters, feedback latch and timing summary not supplied in this excerpt; no heartbeat/fault qualification beyond observed evidence inferred. Across three J2 runs all 23 Batch 1 automated paths were exercised, not all passed; the manual 2A-UI case remains separate. New cold-provenance and isolated execution options still require verification. No prior hardware results erased.

### Candidate Batch 2A — J2 first
Separate DREG2A image; original D04B–H and D04 bodies unchanged. Fresh D05 discovery is used as an additional read-only entry guard: 23 exact object/subindex/width rows, node2, state05, CW0002/SW0414/alarm0, requested mode1, producer1000ms, consumer node127/2000ms, known electronic gear and PDO4 settings, stationary raw velocity and model-rated supply (32.4–39.6 V). These checks are not independent physical torque inhibition. No state preparation or power cycle is automatically commanded.

Run only with independently verified continuous physical torque inhibition across all transitions, secured unloaded fixture, correct supply, sole controller and independent stop. Keep the motor powered throughout the chain. Choose actual power history; the warm command below assumes the same retained configuration from Batch 1:

```powershell
python tools/run_regression.py --batch 2 --phase 2A --joint 2 --node 2 --port COM3 --build-dir D:\gp-dreg --power-state warm --hb-timeout 300 --feedback-timeout 3000 --observe-seconds 10
```

Sequence: 2A-entry → D04B → D04C → D04-fast → D04D → D04E → D04F → D04G → D04H. Original state-changing tests retain their local r confirmation. D04-fast remains REVIEW; only the reviewed historical healthy idle-feedback-only pattern (100 ms producer, no heartbeat loss, no invalid frames, expected missing idle TPDO4 latch, clean counters, 80–120 ms observed heartbeat intervals) permits a separate local CONTINUE2A checkpoint. This extra conservative interval check is a runner decision, not a new manufacturer guarantee. D04D STOP must precede E/F and G; D04H retains all three cycles. Expect PRE-OP at completion; no NMT START, reset of actuator, enable, target, SYNC, save or automatic recovery added. Verify independent inhibition throughout. ESP32 software resets between tests require normal SW_CPU_RESET evidence. Unexpected outcome, cancellation or altered state stops the chain. Do not resume a stateful chain midstream or repeat blindly after partial writes; retain logs and review current baseline. Candidate source and host tests are committed but not compiled or executed on the bench yet. Batch 2B/3/4 are not authorized by this runner.

### J2 first 2A hardware run — 14 Dec 2026
Run J2_node2_20261214T001142Z: entry, D04B and D04C PASS; D04-fast REVIEW; D04D FAIL. PRE-OP SDO readback passed, addressed STOP TX completed, 1.5 s state observation found zero consecutive 04 heartbeats and zero TPDO. 16/16 TX completed, all reported transport counters zero, TX not blocked. This is consistent with the December 11 D04D documented missing STOP heartbeat, not a novel CAN transport failure. State04 and physical stop remain unconfirmed; no automatic recovery. D04D original verdict retained. Previous audit D04E/F/G/H were distinct follow-ups after this same D04D criterion failure, not evidence that D04D itself passed. To avoid repeating configuration writes, the new separate phase 2A-observe executes only original D04E ten-second passive capture and, if D04E acceptance passes, D04F single read. Requires operator-confirmed unchanged motor power, no intervening commands since D04D, continuous independent physical inhibition and original bench safeguards. No recovery, configuration or motor power cycle sent. Candidate host change pending execution. Full 2A remains strict until evidence review; do not label the chain PASS. 

```powershell
python tools/run_regression.py --batch 2 --phase 2A-observe --joint 2 --node 2 --port COM3 --build-dir D:\gp-dreg --power-state warm
```

### Reproduced J2 vendor-specific STOP communication behavior — 14 Dec 2026
Run J2_node2_20261214T002242Z: D04E PASS; D04F PASS, one completed TX and no response/abort, TEC/REC/bus errors/drops 0. D04D original expectation of observed 04 is not met; the combination of targeted STOP TX, prior healthy PRE-OP, subsequent passive silence and bounded read timeout reproduces the December 11 characterization on M8025B J2. This is an observed vendor-specific communication behavior, not proof of actual NMT state, formal vendor intent, normative CANopen compliance or physical torque removal. Do not inherit it on J3. 
D04D adds a total-RX count to the original 1.5 s STOP observation, without changing commands, timing or original verdict. In a future full 2A run, exact J2 STOP candidate evidence with zero RX and 16/16 TX is REVIEW until both D04E/F pass; then D04D row is VENDOR_SPECIFIC, explicitly retaining the failed original 04 criterion. Other mismatches stop. D04G/H remain guarded, local-confirmation tests. The new 2A-recover phase requires both original local evidence directories; runner verifies identity, order, raw D04D/E/F outcomes, and operator verifies retained power/state and no intervening commands. D04G still checks fresh passive silence; D04H retains all three original cycles. No actuator reset, enable, target, SYNC or automatic state repair. Candidate host changes and added instrumentation pending verification.

### J2 2A recovery completion — 14 Dec 2026
Run J2_node2_20261214T002641Z: D04G PASS, D04H PASS with all three repeatability cycles, 57/57 TX, zero TEC/REC/bus errors/RX drops, TX unblocked. Final mapping readbacks 1603:00=1,1603:01=607A0020,1403:01=502; left PRE-OP. Across three separate runs all nine 2A entries exercised; D04-fast remains REVIEW and D04D original 04 criterion unconfirmed with vendor-specific silence characterized. Single uninterrupted revised 2A branch not yet exercised. No physical stop or torque qualification.

### Candidate 2B-config — cold commissioning
Separate DREG2B image with original D04I/J/K and D05 read-only discovery. Safe operator-controlled motor cold restart required before this phase; no automatic power cycling. Entry requires verified cold disabled operational profile (including cache0,261C0,RPDO4 FF and producer1000), independently verified continuous torque inhibition, rated supply, secured unloaded fixture, independent stop and sole controller. Original local confirmation and checks retained. I/J known 6061/2620 timeout pattern classified VENDOR_SPECIFIC only when original characterization completes with clean counters; review checkpoint CONTINUE2B required. No actual mode verification inferred from 6060. K checks eleven fields; no motion or target command. Keep motor powered through I/J/K. Original OD abort/modes/recover and watchdog L/M/N remain pending separate automation. Candidate not built or tested here.

```powershell
python tools/run_regression.py --batch 2 --phase 2B-config --joint 2 --node 2 --port COM3 --build-dir D:\gp-dreg --power-state cold
```
