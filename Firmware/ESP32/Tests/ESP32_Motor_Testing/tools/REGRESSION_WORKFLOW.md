# Motor regression: common operator workflow

Use [the regression runbook](../REGRESSION_RUNBOOK.md) for the single CLI, bench checkpoints, evidence and physical validation. The runner collects the physical joint and the actual CAN node independently.

## Production requirement traceability

| Requirement | Production implementation | Qualification path and scope |
|---|---|---|
| Classic CAN backend, standard frames, RX buffering, error propagation | `CANComm/can_backend.h`, STM32 `fdcan_classic_backend.c` | D01/D02/DREG3R exercise the ESP32 TWAI backend. `test_can_backend` covers the interface. Production FDCAN hardware qualification remains open. |
| Correlated expedited SDO upload/download/abort and timeout isolation | `canopen_sdo.c`, `canopen_master_begin_read_identity`, `canopen_master_poll_receive_only` | PROD-identity/feedback plus D02, D03 OD probes, D03-abort/recover. `test_canopen_management` and `test_canopen_master` cover message and timeout contracts. |
| Identity, runtime configuration, stop on missing/mismatched profile | `avatar_m_startup_requirement`, `canopen_master_begin_read_startup_check`, commissioning port | PROD-startup, D03-cold/r/a/p, D04B–K, D05-p/r. BOOT and P04 host fixtures exercise the full six-node commissioning contract. Model/firmware-specific persistence remains physical. |
| NMT and heartbeat freshness/expiry, watchdog containment | `canopen_nmt.c`, `canopen_heartbeat.c`, `canopen_master_service_heartbeat`, `avatar_m_drive_process_heartbeat` | PROD-heartbeat, D04, D04D–H/L–N. J2 post-STOP silence and vendor alarm are distinct outcomes. Moving watchdog containment is pending isolated testing. |
| Mode requests, actual mode, controlword/statusword and alarm | `avatar_m_drive.c`, `cia402.c`, commissioning statusword/controlword helpers | D04I/J, D05-p/r/t, and PROD-feedback. Report an unavailable 6061 response or differing state explicitly. These paths establish register behavior only. |
| PDO/SYNC codecs, address, DLC, routing and feedback validity | `avatar_m_pdo.c`, `canopen_master_send_target_cycle`, TPDO processing, JointDrivePort | D03-r/a, isolated D05-offline-x/y, `test_avatar_m_canopen` and the production-master host fixture. Integrated six-node hardware delivery remains pending. |
| Bounded RX, 2 ms scheduler, throughput, stress and arbitration | `canopen_master_poll`, `CANOPEN_MASTER_MAX_RX_PER_POLL`, production Supervisor timing | DREG3R paired/stress and DREG4P/K measure bench transport. `test_canopen_bounded_rx` and P04 exercise production source. Arbitration injection is isolated; the host arbitration fixture is an ESP32-driver policy test. |
| Coordinated targets, fresh samples, scaling and tracking | `canopen_joint_drive_port_make`, `avatar_m_position.c`, production HOMING/APPROACH/EXECUTION states | Production master and Joint Drive state/host integration fixtures. Physical D06 and moving PDO/SYNC/500 Hz rows require independently calibrated travel and actuator-specific release. |
| Velocity, reversal, normal stop, fault response and permission revocation | AVATAR PDO/SDO plus production supervisor permission and readiness gates | DREG4W is one bounded velocity candidate with independent stop review. W/WV/WC/WL and inhibited cache experiments are historical. P04 and CAN master fixtures cover software permission/revocation. Physical reversal, continuous/live changes, fault-stop and restart inhibition remain open. |

The inventory records procedure-level acceptance. Production ESP32 coverage is identified by the implementation column. Host fixtures and ESP32 driver measurements have different timing and physical evidence.

## Current automation (candidate, not complete qualification)

| Batch | Integrated execution | Remaining scope |
|---|---|---|
| 1 | 23 read-only inventory cases, fresh same-drive reference correlation, measured producer-based diagnostic observation | Vendor UI evidence is external. Cold-only case is not applicable to warm entry. Known J2 quarantined optional OD timeouts retain original failure classification. |
| 2 | 23 original chained cases for J2, with initial cold or guarded warm selection | 14 original state-dependent cases not integrated, vendor persistence manual. Actual cold checkpoints remain where original state contracts require them. |
| 3 | 3 selected-node read-only campaign cases, 8 original no-CAN firmware cases, 4 native host scripts | 18 blocked, 1 legacy, 6 additional system-fixture cases, 1 manual. Native compiler required for host scripts. |
| 4 | Selected-node timed read-only preflight; J2 original K stationary active-mode stress and existing bounded 100 RPM trial with separate explicit local consent | 18 blocked and 1 manual, including position/live-speed/continuous-motion/stopping and system qualification. The prior active-mode heartbeat ACK fault remains unresolved. No automatic motion after any failed guard, and no automatic re-arm. |

DREG3O, DREG3R, DREG4P, DREG4K and DREG4W are internal firmware selections for the runner, not new operator commands. All hardware-dependent changes require J2 bench validation before reuse on other actuators. Generalized read-only profiles are candidates, not evidence of another motor's state-changing or motion behavior.

Use `--plan --batch N` for the complete inventory. Results and raw serial logs are under regression-results. A return marker, missing evidence, quarantined timeout, blocked fixture, synthetic result, or physical observation not performed must never be converted into a full-batch PASS. All original inventory rows remain visible. Re-run only after reviewing the actual motor state. No automatic power cycling or recovery after a hard failure.
