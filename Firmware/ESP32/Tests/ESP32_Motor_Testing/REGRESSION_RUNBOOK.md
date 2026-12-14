# Single-actuator ESP32 qualification

## Shortest remaining J2 sequence

The qualification scope is one J2 actuator through ESP32 TWAI, covering CAN transport and joint-drive behavior. STM32 FDCAN, six-axis integration and robot-level coordination are out of scope. Preserve their historical records outside the J2 acceptance decision.

### Continue after J2_Qualification_Next.zip

D08-a and 2B through D04N have accepted evidence. The last 2C run correctly found state `04`, requested mode 7, watchdog alarm `0020` and zero profile speed. Preserve that result. Start the existing inhibited mode-1 profile/readiness and separately authorized controlword phases with this command. The runner pauses before CAN access. Perform the safe motor power cycle then type `cold` when ready. It checks the actual disabled mode-1 entry before writes. Do not try to restore heartbeat from the retained mode-7 alarm.

```powershell
$j2 = @('--joint','2','--node','2','--model','M8025B','--port','COM3','--build-dir','D:\gp-dreg')
python tools/run_regression.py --batch 2 --phase 2C-remaining --power-state cold --run @j2
```

**Calibrate before creating motion profiles.** Under the approved isolated fixture procedure, establish the independent physical zero, positive direction and approved limits. With the drive torque independently inhibited, capture `D06-c` at the neutral and two externally measured positions on opposite sides. Reposition only under the separate approved fixture procedure, never using the runner. Pair each raw position with the independently measured output angle and instrument uncertainty. Compute signed feedback counts per degree from the change in raw feedback divided by the measured angle change. Confirm the zero-point residual within the fixture tolerance. Establish command scaling separately from an independently verified command-to-position measurement. Record raw command and feedback bounds, the stopping reserve, the reviewed controlword/status sequence and stopping limits. Gear ratio and a stationary encoder trace alone cannot establish those values.

```powershell
python tools/run_regression.py --batch 1 --only D06-c --power-state warm @j2
python tools/run_regression.py --motion-template position | Set-Content -Encoding utf8 J2-position.json
python tools/run_regression.py --motion-template velocity | Set-Content -Encoding utf8 J2-velocity.json
python tools/run_regression.py --motion-template stream | Set-Content -Encoding utf8 J2-stream.json
```

Templates are unapproved. Supply the measured calibration, reviewed control/stop sequences and supporting files relative to each profile. The transport SHA binds the assessment to the bench TX code, SDK driver and SDK configuration. The transport evidence must resolve or demonstrate containment of both open faults on the reviewed configuration before arming expanded motion. Position uses measured feedback-relative deltas converted to verified absolute SDO targets. It does not exercise a vendor-native relative trigger. Velocity uses a bounded sequence with zero before reversal, nonzero live steps and a continuous final demand. Streaming uses the existing verified-map scheduler at 2 ms with a reviewed bounded trajectory and zero-speed disabled exit. Position and streaming service a verified 127/2000 ms consumer only from a healthy, already prepared operational state. They never write consumer settings, request a mode or clear an alarm. Choose exactly the reviewed heartbeat policy in the profile.

```powershell
python tools/run_regression.py --batch 4 --motion-step position --motion-profile J2-position.json --run @j2
python tools/run_regression.py --batch 4 --motion-step velocity --motion-profile J2-velocity.json --run @j2
python tools/run_regression.py --batch 4 --motion-step stream --motion-profile J2-stream.json --run @j2
```

Execute one phase at a time in that order. For velocity, the CLI pauses for `cold` in the middle so the motor can be safely repowered. For position and streaming, verify the reviewed operational mode and neutral cache locally before typing `prepared`. Each test reads back the live profile before any enable. Separate local arming and a physically independent cutoff remain mandatory. A fault ends the phase. Use independent shutdown and verify safe state before any continuation. No successful nominal communication workload needs to be replayed to run these phases.

**Record physical evidence.** For each accepted motion phase include `--motion-observation '<run>/motion-observation.json'` in the offline export. The record identifies `joint`, `node`, `motion_step`, `observer`, `instrument`, `time_reference`, `log`, `log_sha256`, independent `capture` filename, and the approved `fixture_review` JSON filename and SHA under `fixture_review_sha256`. Include `movement_seen: true`, `unexpected_motion: false`, `automatic_rearm: false`, `cutoff_used_to_stop: false`, `cutoff_after_test: true` and measured `stop_ms`, `stationary_ms`, `travel_deg` and `peak_error_deg` (position/stream) or `peak_error_rpm` (velocity). The fixture review contains the same numeric names under `limits`, using maxima except for minimum stationary dwell. A clean firmware trace remains REVIEW without the independent record.

Perform any moving fault-stop trial only under an independently approved instrumented fault fixture. The runner does not inject a moving fault. `--fault-observation` correlates the stopped motion trace, the operator's exact `fault_type`, an independent `stationary_verified` observation and measured stopping time/travel against the hashed fixture limits. Use the same identity, log, measurement and review fields. `--restart-observation` attaches separate inhibited intentional-reset evidence after `--batch 3 --only D08-AR --power-state cold`. It requires the validated reset sequence, independent `inhibition_maintained: true`, `movement_seen: false` and `automatic_rearm: false`. Credit applies to the tested stimulus and fixture.

```powershell
python tools/run_regression.py --qualify-j2 --motion-observation '<run>\motion-observation.json' --fault-observation '<run>\fault-observation.json' --restart-observation '<run>\restart-observation.json' --export-zip 'J2_Qualification_ESP32_Final.zip'
```

Repeat `--motion-observation` for each measured phase. Omit any observation option for which independent evidence is unavailable. Existing ZIPs are never overwritten.

### Attended work available now

1. Import any existing independent stop measurement using the offline observation command below. The previous bounded velocity trace verified zero demand and disabled feedback following a retained warm entry. Credit it within that scope. Repeat a bounded run only to acquire missing evidence for an approved entry and instrumented stop once the fault plan permits.
2. Use the grouped Batch 2 continuation below after verifying a genuine cold J2 start with a secured fixture, rated supply, sole controller, independent cutoff and continuous independent torque inhibition. It runs the read-only position map audit first, then **D04I/J/K, OD and watchdog tail, D05 p/r, and separately authorized D05 t**. Completed Batch 1 discovery, Batch 2A and Batch 3 paired/stress are excluded. Keep motor power and inhibition unchanged through the map audit and 2B. At 2C, select a new verified cold mode 1 baseline unless the exact retained disabled mode 1 profile is available. After 2C p/r succeeds, retain power through the controlword continuation. An unverified entry blocks the corresponding state change.

```powershell
$j2 = @('--joint','2','--node','2','--model','M8025B','--port','COM3','--build-dir','D:\gp-dreg')
python tools/run_regression.py --batch 2 --remaining-j2 --power-state cold --run @j2
```

2B requires state `05`, producer 1,000 ms, RPDO4 type 255 and disabled mode 1. The captures labelled cold instead showed `7F`, 100 ms and type 1. If it recurs, preserve the live capture and verify that the motor supply was actually removed and restored. After a successful 2B-full or 2C-profile checkpoint, resume using its **child phase directory**, matching source and fresh live evidence:

```powershell
python tools/run_regression.py --batch 2 --resume-from '<successful phase directory>' --power-state warm --run @j2
```

If the map audit already passed and only 2B needs a fresh cold retry, use `python tools/run_regression.py --batch 2 --phase 2B-full --power-state cold @j2`. The full remaining campaign stops before commissioning if its cold map audit fails.

### Gates before the final motion session

| Gate | Shortest action and acceptance |
| --- | --- |
| Unresolved transport defects | Use the existing failing trace signatures to target a torque-inhibited investigation of the active heartbeat ACK loss and TX-slot ISR assertion. Establish a cause and verify the correction or demonstrate bounded fault containment for the released transport build. Nominal stress and isolated self-reception already have scoped evidence. Use the no-peer or self-reception procedures only if they differentiate a live hypothesis or validate a transport change. |
| Fixture and firmware validation | Populate the reviewed profiles above from independent measurements. The three Batch 4 paths and physical observation import are implemented. Their software checks and builds do not constitute hardware motion release. |
| Required attended validation | Use the three gated phases above after the transport and profile gates close. Record independent stopping at every endpoint. End with the separate fault-stop and restart evidence. Stop on the first failed guard or motion fault and retain independent inhibition. |

For persistence and vendor UI rows, collect the nameplate, UI/configuration and any required before/after power-cycle observations during the existing physical checkpoints. Use an intentional reset diagnostic only when it addresses a change or unresolved restart claim. The optional command `python tools/run_regression.py --batch 3 --only D08-AR --power-state cold @j2` needs independent continuous inhibition across reset. Shut down independently after the result and leave pending targets unresolved until reviewed. If a specific transport hypothesis needs the no-peer or self-reception fixture, use `python tools/run_regression.py --batch 3 --offline isolated @j2` with all actuators disconnected.

### Consolidate and export

Run `python tools/run_regression.py --qualify-j2` offline. The default cutoff includes the 21:05:58 Batch 1 run. Use `--export-zip 'J2_Qualification_ESP32.zip'` to write a new ZIP with the summary and referenced evidence. The command refuses to overwrite an existing ZIP. The report distinguishes register-only, independent and out-of-scope evidence and retains historical source verdicts in JSON.

For independent normal-stop review, place an observer record and its measurement capture alongside the original `DREG4W.log`. Use `Get-FileHash -Algorithm SHA256 '<run directory>\DREG4W.log'` and include the log digest in the record. The independent instrument needs a recorded time reference to zero demand. Enter measured values after review. Required JSON fields are `joint` (2), `node` (2), `log_sha256`, `capture` (measurement file name), `observer`, `instrument`, `time_reference`, `stop_ms`, `stationary_ms`, `movement_seen`, `unexpected_motion`, `cutoff_used_to_stop` and `cutoff_after_test`. The bounded-W criterion uses the existing 1,800 ms zero-demand budget and requires at least 500 ms independently measured stationary dwell. The measurement must show movement, ordinary stop without cutoff intervention, and independent shutdown after the test. Run `python tools/run_regression.py --qualify-j2 --observation '<run directory>\physical-stop.json'`. A qualifying observation applies only to this bounded run. It grants no motion authorization and cannot qualify fault-stop.

## Current bench entry point

Use the existing local `hardware/motor-regression` checkout. Run from this directory in the ESP-IDF 6.1 PowerShell. The ESP32-WROOM-32 bench uses 1 Mbit/s, TX GPIO21, RX GPIO22 and COM3.

```powershell
python tools/run_regression.py --check
python tools/run_regression.py
```

Select Batch 1–4, physical joint, actual CAN node and COLD or WARM, then enter `r`. COLD means the motor supply was cycled and the starting configuration has not been changed since that cycle. Flashing or resetting the ESP32 leaves the motor's power history unchanged.

For J2/node 2, use the commands below after verifying the nameplate and measuring supply. Replace the example voltage with the bench measurement and use `warm` for retained power. With `--run` the physical confirmations still apply.

```powershell
$j2 = @('--joint','2','--node','2','--model','M8025BE25B100L','--supply-v','36.0','--port','COM3','--build-dir','D:\gp-dreg','--run')
python tools/run_regression.py --batch 1 --power-state cold @j2
python tools/run_regression.py --batch 2 --power-state cold @j2
python tools/run_regression.py --batch 3 --power-state warm @j2
python tools/run_regression.py --batch 4 --power-state cold @j2
```

1. **Prepare the bench.** Verify termination, wiring, rated supply, sole CAN controller, secured stationary fixture, continuous independent torque inhibition for stationary work, and a tested independent motor-power cutoff. Confirm the physical label and CAN address. Preserve inhibition across every build, flash and state transition until an explicit motion checkpoint.
2. **Qualify communication and inhibited behavior.** Run Batch 1 after a genuine cold start and repeat warm discovery after configuration. Follow Batch 2 cold/warm checkpoints and keep the same actuator connected. Stop when the live state cannot satisfy the next stage. Read the correlated clock, counters and raw log for each vendor-specific or review row.
3. **Establish the timing baseline.** Run Batch 3 with the selected motor disabled and stationary. Its 2 ms paired uploads and mixed-read stress runs exercise the ESP32 transport. Isolated host and firmware fixtures use `--batch 3 --offline host` or `--batch 3 --offline esp32 --joint 2 --node 2 --port COM3`. Disconnect motor CAN before authorizing the offline firmware fixture.
4. **Use Batch 4 under local supervision.** It runs a disabled read-only preflight and, on reviewed J2, an inhibited active-mode transport test. It requests a new cold disabled checkpoint before offering one bounded 100 motor RPM trial. Authorize `ARM100` only with an unloaded, guarded, free-rotation fixture and verified independent cutoff at hand. Use `0` for ordinary early stop and the cutoff immediately on unexpected motion, lost feedback or controller failure. Use the cutoff after completion as directed. Record independent observed stop, elapsed time, travel and final state against that run. A clean controller record remains REVIEW until physical stopping is independently established.
5. **Complete the remaining physical qualification.** Establish per-unit direction, zero, signed command/feedback scale, independent travel bounds, speed/current limits and repeatable stopping measurements. Validate bounded absolute and relative position, both velocity directions and reversal, continuous velocity and live speed changes, then PDO/SYNC and moving 500 Hz position under an approved calibrated fixture. Qualify physical fault-stop and restart inhibition in an isolated setup. These rows remain BLOCKED until the corresponding paths and evidence are available.

For subsequent units, run `python tools/run_regression.py --batch 1 --joint <1..6> --node <actual-node> --power-state cold --port COM3 --run` and enter the actual nameplate and measured supply. Use that same identity with Batches 2–4. Batch 2 state changes and Batch 4 motion require an independently reviewed unit profile. J2-specific deviations, calibrations and motion evidence do not qualify any other unit.

Each new campaign writes `report.md`, `report.csv` and `report.json` in its `regression-results` directory. JSON includes evidence file digests and build and serial artifacts. Raw UART bytes use `.serial` and text uses `.log`. Retain the original directories. Source fingerprints include tracked edits and untracked test sources, so a change after capture invalidates live checkpoint reuse. Batch 1 accepts `--resume-from <run-directory>` with the same joint, node, model, startup and source. Only independently revalidated read-only results can be reused. Batch 2 accepts reviewed configuration or watchdog phase directories and requires a fresh live checkpoint. Legacy logs remain useful for offline interpretation.

## Historical campaign notes

The earlier notes below document the bring-up procedures and source revisions applicable to their recorded evidence.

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

### J2 cold configuration result — 14 Dec 2026
Run J2_node2_20261214T003358Z: actual cold entry PASS; D04I and D04J VENDOR_SPECIFIC (as classified by runner, actual mode remains unverified); D04K PASS (eleven fields), 47/47 TX, zero TEC/REC/bus errors/RX drops, TX not blocked. Left PRE-OP, requested mode7, producer100ms, RPDO4 type1. Cold history applies to entry; subsequent OD/watchdog work requires the retained warm state, not a new motor power cycle. Full per-test logs remain on bench PC.

### Batch-level command and continuation candidate
Plain `--batch 2 --joint 2 --node 2 --port COM3 --build-dir D:\gp-dreg` coordinates 2A and 2B-full in order, prompts for actual cold checkpoints internally, validates terminal phase results and emits a combined inventory CSV. Nineteen of 37 Batch 2 cases are integrated; 18 remain blocked/not integrated. No claim of full qualification. A separate `--resume-from .\regression-results\J2_node2_20261214T003358Z` on that same batch command selects only the remaining six OD/watchdog cases, checks the original local configuration logs, and verifies a fresh 23-register warm PRE-OP baseline before continuation. No prior PASS copied into new campaign results. D03 abort and modes probes retain original criteria and add bounded receive-only quarantine before accepting exact J2 vendor-specific results. D04L/M/N retain original bodies; new result checks include conservative watchdog elapsed and heartbeat timing bounds, not physical safety proof. Actual motor power must remain unchanged for continuation, with continuous independent physical torque inhibition and original bench prerequisites. No automated motor power cycle or motion. `--check` runs offline runner tests without hardware access. New orchestration, warm-entry path and extended 2B image require local offline/build/hardware verification. Batches 3/4 remain inventoried, not automated.

### Overnight handoff — 14 Dec 2026
J2 run J2_node2_20261214T004013Z, campaign campaign_J2_batch2_20261214T003945Z_78d54824. D03-abort and D03-modes VENDOR_SPECIFIC; D03-recover, D04L, D04M and D04N PASS. D04N watchdog return observed, 64/64 completed TX, TEC/REC/bus errors/RX drops zero, TX unblocked. The completed warm continuation ended with deliberately retained watchdog alarm, no controller heartbeat restoration after terminal result and no motion authorization. Campaign reported 4 PASS, 2 VENDOR_SPECIFIC, 13 NOT RUN, 18 BLOCKED; earlier evidence is preserved separately, not overwritten by NOT RUN. All 19 previously integrated Batch 2 cases exercised across separate J2 runs. Revised uninterrupted full-batch path still untested. Operator plans safe overnight depower, so do not reuse any warm-state assumption after restart.

### Next cold checkpoint — candidate D05 profile and readiness
DREG2C exposes only original D05 read-only discovery, p and r paths. Cold checkpoint verifies original J2 baseline before any configuration writes; original p procedure retains all 20 samples, then r requires successful terminal alarm return from p, with no motor power cycle between them. Original NMT PRE-OP, bounded heartbeat and profile diagnostic writes only, no enable, position/velocity target, SYNC, save or motion. Continuous independent physical torque inhibition, rated supply, secured unloaded fixture, independent stop and sole controller required. Preserve both original pre/post-trace CAN counter checks; prior D05-p RX drops are a genuine regression failure if reproduced. The runner records the expected J2 protective speed reset, not an assumed formal manufacturer guarantee. No physical target neutrality, actual mode or motion authorization inferred.

```powershell
# After safe overnight shutdown, start from actual cold power-up only when the runner requests it.
git pull --ff-only
python tools/run_regression.py --batch 2 --joint 2 --node 2 --port COM3 --build-dir D:\gp-dreg --resume-from .\regression-results\J2_node2_20261214T004013Z
```

The same batch command now routes the reviewed 2B-tail checkpoint to 2C-profile. It validates prior logs and offline checks before prompting for cold entry. The candidate adds two original cases plus one read-only guard; 22/38 Batch 2 inventory cases integrated, 16 remain not integrated. All earlier logs retained; new campaign reports only its own results. No automatic motor power cycle, no automatic resume following unexpected result. D05 p/r code, host parser, and new orchestration not compiled/executed here; verify offline/build/hardware on J2 first. J1/J3 remain deferred.

### D05-p regression RX-drop recurrence — J2, 14 Dec 2026
Run J2_node2_20261214T162705Z, campaign campaign_J2_batch2_20261214T162644Z_d69de8e6: 2C-entry PASS, D05-p FAIL, D05-r NOT RUN. Post-trace snapshot: 361/361 completed TX, TEC/REC/bus errors zero, RX drops 6, TX unblocked, callback/error trace counters zero. The same six drops were recorded in the original D05-p on 12 Dec (5f13839, 20 samples, buffered trace837), and in Motor Testing sheet 04 Findings F06 (row7); original D05-r had zero drops before/after trace. Current excerpt lacks the pre-dump snapshot, profile sample rows and terminal summary, so active-test versus reporting-window origin is unconfirmed. Source review identifies unserviced receive queue during buffered console output as a strong hypothesis. Candidate 7b771f7 services RX during completed p/r reporting, accepts only node2 state04 heartbeat, no CAN TX or heartbeat restoration; retains original samples and trace. Parser ff9737b requires clean pre/post counters and terminal receive evidence, tests b58e5af added. Neither hardware retest nor new offline checks executed here. Original failure retained. Full cold p/r rerun requires separately verified safe cold mode1 entry; no automatic retries. No production module changes.

### D05 profile/reporting retest and next guarded controlword case — 14 Dec 2026
J2_node2_20261214T162705Z full log excerpt confirms active test 361/361 TX, RX drops0 before trace dump, six drops afterward, original 20-sample terminal summary COMPLETE; failure localized to reporting window. Retest J2_node2_20261214T163518Z, campaign campaign_J2_batch2_20261214T163503Z_a8f09af2: 2C-entry, D05-p and D05-r PASS with strict clean pre/post counters and reporting heartbeat checks; D05-r 113/113 TX, zero errors/drops. Correction verified for p/r on this J2 bench, not production-wide. Historical failure preserved. Next D05-t candidate is the original six-step register characterization (including potentially energizing logical controlword requests), with unchanged original test body and separate explicit T authorization, reviewed prior p/r raw evidence, fresh mode1 04/0020 read-only entry, strict reporting and terminal checks. Independently verified continuous physical torque inhibition across logical enable is mandatory; cutoff alone insufficient; do not run if unavailable. No motion authorization. Retain motor power and state from D05-r; do not blindly repower or restore heartbeat after failed guard. New batch-level resume selects only D05-t and preserves all other inventory rows. 23/38 cases integrated, 22 previously exercised; full campaign and new D05-t runner/build/hardware remain unverified.

```powershell
git pull --ff-only
python tools/run_regression.py --batch 2 --joint 2 --node 2 --port COM3 --build-dir D:\gp-dreg --resume-from .\regression-results\J2_node2_20261214T163518Z
```
