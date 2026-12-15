# J6 regression offline checks — 2026-12-15

Related [optimized regression plan](J6_OPTIMIZED_REGRESSION_PLAN_2026-12-15.md). Intended Sara baseline 0a7918807e034129e9f0c3e9170582d4cfef2864 in separate local worktree. Actual local HEAD and source fingerprint not supplied with this output.

## Evidence
```text
python tools/run_regression.py --check
............................................................
----------------------------------------------------------------------
Ran 60 tests in 0.276s

OK
```
Offline host check PASS, 60/60. Batch 1 --plan printed 28 inventory rows: 4 production CAMPAIGN, 23 AUTO and 1 MANUAL. D05-d 23-register discovery listed AUTO. D03-cold, PDO mapping, individual OD probes and stationary capture available. No motor data or hardware PASS obtained from offline check. Two accidental invocations of a truncated compiler path caused PowerShell CouldNotAutoLoadModule; subsequent runner commands succeeded. No evidence of compiler defect from that error. The pasted DECC lines duplicate prior connected failure, not a new trial.

## Next bounded characterization
One attended D05-d only using existing normal DREG runner, separate short build directory C:\j6reg and actual power history; no ECC overlay or ACK bypass. Example after actual motor cold power-up: python tools/run_regression.py --batch 1 --only D05-d --joint 6 --node 6 --port COM3 --build-dir C:\j6reg --power-state cold --run. Use warm if retained motor state, not merely ESP32 reboot. Verify actual nameplate and measured model-rated supply, independent continuous torque inhibition, secured unloaded fixture, correct termination, sole controller and independent cutoff before local authorization. No state changes or motion. Stop at first unexpected transport fault, retain partial data and full report/log directory, no automatic retry. Normal transport remains unqualified; no multi-case continuation or J2 exceptions. Record actual run outcome before selecting next experiment.
