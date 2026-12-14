# Motor regression: common operator workflow

Run from the ESP-IDF PowerShell in this directory.

```powershell
git pull --ff-only
python tools/run_regression.py --check
python tools/run_regression.py --batch 1 --port COM3 --build-dir D:\gp-dreg
```

The runner asks for physical joint and actual cold/warm history. J2 has the reviewed node 2 default; another joint requires its actual CAN address. Joint number is not generally the CAN address. Explicit selection is also supported:
```powershell
python tools/run_regression.py --batch 1 --joint 2 --node 2 --power-state cold --port COM3 --build-dir D:\gp-dreg
```

Use batch 2, 3 or 4 with the same CLI. A cold start must be an actual safe motor power cycle, not a controller reset. A warm start preserves actual motor power/configuration. Do not enter cold/warm to force an incompatible guard. Physical torque inhibition, model-rated measured supply, safe fixture, independent stop and sole controller remain required. Batch 4 has separate physical motion consent; ordinary console stop is not a safety-rated stop.

## Current automation (candidate, not complete qualification)

| Batch | Integrated execution | Remaining scope |
|---|---|---|
| 1 | 23 read-only inventory cases, fresh same-drive reference correlation, measured producer-based diagnostic observation | Vendor UI evidence is external. Cold-only case is not applicable to warm entry. Known J2 quarantined optional OD timeouts retain original failure classification. |
| 2 | 23 original chained cases for J2, with initial cold or guarded warm selection | 14 original state-dependent cases not integrated, vendor persistence manual. Actual cold checkpoints remain where original state contracts require them. |
| 3 | 3 selected-node read-only campaign cases, 8 original no-CAN firmware cases, 4 native host scripts | 18 blocked, 1 legacy, 6 additional system-fixture cases, 1 manual. Native compiler required for host scripts. |
| 4 | Selected-node timed read-only preflight; J2 original K stationary active-mode stress and existing bounded 100 RPM trial with separate explicit local consent | 18 blocked and 1 manual, including position/live-speed/continuous-motion/stopping and system qualification. The prior active-mode heartbeat ACK fault remains unresolved. No automatic motion after any failed guard, and no automatic re-arm. |

DREG3O, DREG3R, DREG4P, DREG4K and DREG4W are internal firmware selections for the runner, not new operator commands. All hardware-dependent changes require J2 bench validation before reuse on other actuators. Generalized read-only profiles are candidates, not evidence of another motor's state-changing or motion behavior.

Use `--plan --batch N` for the complete inventory. Results and raw serial logs are under regression-results. A return marker, missing evidence, quarantined timeout, blocked fixture, synthetic result, or physical observation not performed must never be converted into a full-batch PASS. All original inventory rows remain visible. Re-run only after reviewing the actual motor state. No automatic power cycling or recovery after a hard failure.
