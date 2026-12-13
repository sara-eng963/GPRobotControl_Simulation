# Portable CAN and joint-drive release candidate

## Scope

Six-axis AVATAR M CANopen position-interpolation module, classic CAN,
1 Mbit/s, nominal 500 Hz command cadence. MCU selection and physical
commissioning are separate. This is a software release candidate, not
a claim of safe powered robot readiness.

| Source | Ownership |
| --- | --- |
| CANComm/CANopen | NMT, heartbeat, SDO and the one CANopen master |
| CANComm/can_backend.h | Platform transport and confirmed-cycle callbacks |
| ServoDrive/AvatarM | Object dictionary, PDO codecs, drive and position conversion |
| ServoDrive/CiA402 | Generic drive-state decoding |
| ServoDrive/JointDrive | Commissioning and six-axis application-facing ports |

The legacy CM7 master entry points forward to root sources. Compile only
one implementation. BOOT and Supervisor remain application-side consumers.
A replacement MCU must port their commissioning and authorization policy;
the master and ports do not implement independent hardware safety.

## Evidence and status

Source audit: [CAN_HARDWARE_AUDIT.md at experimental head 977f8fb](https://github.com/sara-eng963/GPRobotControl_Simulation/blob/977f8fbebd6acf051b41afcc1cfe85f2689bb496/Firmware/ESP32/Tests/ESP32_Motor_Testing/CAN_HARDWARE_AUDIT.md).

| Phase | Evidence / disposition |
| --- | --- |
| P01 PDO length and wire format | User reported 67/67 CTest on PDO revision |
| P02 startup profile | User reported 67/67 on 4189c69 |
| P03 neutral target preparation | Same regression; remote pending-cache clearance not proven |
| P04 requested vs active mode | Software regression passed; 6061 compatibility unresolved |
| P05 statusword containment | Software regression passed; vendor enable sequence unresolved |
| P06 confirmed-cycle master | Initial 65/67, corrected null backend, targeted 3/3 and later full 67/67 |
| P07 STM32 transport | Deferred for replacement MCU; retained unbound candidate |
| P08 fault containment | User reported targeted 11/11 on P08 workflow |
| P09 signed counts / conversion | User reported targeted 11/11 in 0.04 s on P09 workflow |
| P10 portable ownership | PASS: isolated 6/6, ABI PASS, 9/9 mutations rejected, full CTest 67/67 at 0457603 |

The logs for P08 and P09 do not reproduce the commit SHA in the submitted
excerpt. Do not treat them as independently authenticated revision records.

## Final native verification record

Operator Ubuntu/WSL transcript identifies exact HEAD
`045760329d272fe7d9499a429ac128d83bbf6abf` on
`release/can-production-finalization`.

- Standalone isolated CANComm/ServoDrive compilation: 6/6 executables passed.
- A02 adapter ABI and canonical header tracing: PASS. Both native layouts
  sizeof=448, align=8, SDO offset=376, permission=408, initialized=428,
  owner_check=432. These are native host offsets, not a target ABI.
- C2B executable negative mutations: 9/9 rejected.
- Existing CMake application build: successful.
- Complete registered CTest suite: 67/67 passed, 0 failed, 112.92 seconds.
- Nonfatal compiler warning in STM32 Common/Inc/reset_diagnostics.h:
  RESET_FLAG_LPWR2 enumerator exceeds ISO C int range before C2X.
  Outside the portable CAN scope; not corrected in this release.

Disposition: native-software-verified portable module baseline for further
integration, not a qualified powered controller. The open deployment gates
below remain unchanged. The verification record commit changes documentation
only; the tested code revision remains the SHA above.

## Integration contract

Use a single owner; bind before granting permission. For real hardware
set confirmed_cycle_required=true and implement all confirmed-cycle
callbacks. Queue-only mode is for simulation, not a hardware fallback.
Use one monotonic clock domain, actual TX completion or conservative upper
bound, actual RX timestamp or conservative lower bound. Respect absolute
deadlines and bound all waits, report overflow, bus errors and uncertain
completion; request TX cancellation/containment where possible. Do not
automatically restart or replay commands. The independent hardware interlock,
stop, and board authorization remain mandatory. Keep the controller
heartbeat active according to the reviewed safety policy.

Each strict cycle requires six valid matching RPDO4/TPDO4 pairs before SYNC.
It rejects stale, malformed, duplicate and wrong-node feedback and latches
the software veto on failure. A missing or failed SYNC confirmation does not
prove no target was applied. Feedback is collected before SYNC and is not
proof of post-SYNC motion. Poll-to-cycle 2 ms budget is not system WCET.

## Open deployment gates

- Verify actual operating-mode evidence for the specific actuator firmware:
  6060 readback is requested mode only; 6061 was unresponsive on J2.
- Resolve vendor controlword/statusword behavior, including 0007/0437,
  0414/0434 and the RPDO4-induced controlword transition before SYNC.
  Generic CiA-402 recognition is not a torque-state measurement.
- Review vendor 261C separately from 1403:02; verify actual SYNC and mapping
  behavior per installed drive. Do not infer semantics from register names.
- Verify remote pending-cache invalidation and independent stopping before
  restart; no automatic authorization or replay after communication recovery.
  Neutral raw equality is contingent on command/feedback equivalence.
- Calibrate 6064 and 607A separately per axis, direction, mechanical zero,
  motion limits and actual reduction. Electronic gear 32768/8192 is not the
  mechanical reducer ratio. No calibrated position tracking established.
- Qualify replacement MCU transport, fault handling, timestamps, actual
  six-axis 500 Hz timing and physical stop under appropriate safeguards.

## Verification commands

```bash
bash CANComm/Tests/run_portable_can_tests.sh
python3 Firmware/Tests/run_a02_1_canopen_adapter_abi.py
python3 Firmware/Tests/run_c2b_canopen_master_tests.py
cmake --build build -j$(nproc)
ctest --test-dir build --output-on-failure
```

Record exact HEAD, build and test output. The isolated script tests only
software using fake backends. Do not merge this candidate as a physically
qualified drive controller based on host regressions.
