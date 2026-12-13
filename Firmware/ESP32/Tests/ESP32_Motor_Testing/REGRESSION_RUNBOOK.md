# Multi-actuator regression campaign

Source branch: `hardware/motor-regression`, based on `hardware/esp32-bringup`.
No production sources changed. Existing D01–D12 and D04B–N standalone targets, test bodies, repetition counts, hard guards and historical evidence retained. D06 adds only an entry point for its existing read-only capture; DREG dispatches D01, D02, D03, D04 and that capture. This first implementation is a **candidate**, not an executed build or hardware result.

## Four batches

The exhaustive path inventory for the inspected test menus is `tools/regression_inventory.json` (112 distinct entries, including system, legacy and blocked procedures). It is not a claim that all 112 checks passed or a one-to-one crosswalk to every historical tracker row. Existing tracker rows and audit findings remain authoritative.

| Batch | Inventory | Automated in this revision |
|---|---:|---:|
| 1 Discovery and communication | 24 | 22 candidate entries |
| 2 Configuration and commissioning | 34 | 0; original state-specific procedures retained |
| 3 Timing and fault containment | 38 | 0; profile/system qualification required |
| 4 Physical motion and integration | 16 | 0; existing locks/physical prerequisites retained |

## Start J3

Verify the actual nameplate, actual CAN node (not inferred from J3), correct model-rated supply and independently established continuous torque inhibition with CAN alive, secured unloaded stationary fixture, isolated 1 Mbit/s bus and independent cutoff. No assumption that J2 limits apply. Complete the original 2A reference capture before D02. Close other serial monitors. In ESP-IDF PowerShell from this directory:

```powershell
python tools/run_regression.py --batch 1 --joint 3 --port COM3
```

The runner asks for confirmed node, actual nameplate, measured rated supply and explicit INHIBITED authorization. It first runs offline runner tests. It builds/flashes DREG once using a short checkout-specific directory under the OS temporary directory (override with `--build-dir D:\gp-dreg` on Windows), then selects original read-only tests over serial. The D02 original 2A comparison remains a local operator checkpoint. No motor power cycle or configuration write is automated. Each original subtest executes at most once in a fresh ESP32 boot; only an explicit NEXT acknowledged by DREG causes a software reboot. A returned function is not PASS. Stop on unexpected reset, failed acquisition, nonzero transport counters or D04 latch; do not automatically retry or advance. Mapping discrepancies and calibration review are distinct from acquisition success.

D04 requires all three operator-approved timing arguments `--hb-timeout`, `--feedback-timeout`, `--observe-seconds`; no fabricated defaults. If not supplied its row is BLOCKED. D06 captures 16 samples; no calibrated angle asserted. D03 retains original strict optional timeout behavior; any failure stops the sequence. After reviewing the raw log and establishing a safe new read-only baseline, explicit `--start <ID>` starts a separate evidence run, not an inherited PASS or automatic retry.

Use `python tools/run_regression.py --batch 2 --plan` (or 3/4) to inspect the other batches. Those batches are not executable by the runner yet. J2 hard-coded tests remain blocked on J3 until raw M8010 evidence and reviewed per-joint guards are available. Existing J2 motion lock WL-PANIC-01 remains unchanged. No second-board tests with a motor connected.

Evidence: `regression-results/J<joint>_node<node>_<UTC>/metadata.json`, `session.log`, individual logs and `results.csv`. CSV is per-case evidence, not automatic tracker status mutation. Retain all FAIL/REVIEW/BLOCKED/NOT RUN rows; don't promote a capture to full physical PASS. Compare raw configuration with 2A and manufacturer manual.

## Validation limitations

Source inspection and inventory uniqueness/count check completed through repository tools. Added offline runner tests; not executed here. Network and bench ESP-IDF toolchain unavailable in this environment; actual CMake build, image RAM/flash fit, serial prompt matching and hardware run are pending. A failed build/host test aborts before any automated CAN traffic. Do not interpret this candidate as a tested four-batch implementation.

### J2 runner validation — 14 Dec 2026
14/14 offline runner tests passed on bench PC. Initial configuration failed on reserved CMake TEST token; corrected at 10d6cff. Next attempt configured and generated successfully, but Windows ESP-IDF mbedTLS compilation failed opening a dependency file with CMake warning about object path length. No flash or application CAN traffic occurred. Short external build directory correction introduced; retry pending. Neither failure constitutes a motor failure or completed Batch 1.
