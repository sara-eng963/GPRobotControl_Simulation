# Velocity communication design review — V05.3

Scope: AVATAR M mode-3 cyclic command transport, not safety certification.

## Reference basis
- AVATAR M CANopen manual v1.6, pp. 14–15, 24–25, 28–30: mode 3, target speed, RPDO3/TPDO3 examples, heartbeat consumer. The TPDO3 width and scaling are contradictory; the current six-byte decoder is provisional. The manual does not establish a guaranteed quick-stop ramp or active-mode display compatibility.
- CiA NMT: https://can-cia.org/can-knowledge/network-management — configuration via SDO in pre-operational, PDO communication in operational.
- CiA 402: https://www.can-cia.org/can-knowledge/cia-402-series-canopen-device-profile-for-drives-and-motion-control — separate drive profile and safety functionality.
- CANopenNode: https://canopennode.github.io/CANopenNode/group__CO__HBconsumer.html and https://canopennode.github.io/CANopenNode/group__CO__PDO.html — heartbeat timeout reporting and PDO separation.
- ROS-Industrial: https://ros-industrial.github.io/ros2_canopen/manual/humble/user-guide/cia402-driver.html — separate mode, state and target interfaces.
- Lely: https://opensource.lely.com/canopen/docs/cmd-tutorial/ — event-driven versus synchronous PDOs.
- python-canopen: https://canopen.readthedocs.io/en/stable/_modules/canopen/profiles/p402.html — reference CiA-402 controlword/state transitions.
- Kollmorgen: https://webhelp.kollmorgen.com/akd2g/english/Content/AKD2G%20CANopen/CANopen%20Profile%20Velocity%20Mode.htm — enable state and configurable quick-stop behavior; not evidence of AVATAR implementation.

## Application-specific decisions
Reuse one production coordinator and bounded RX loop. Zero-only priming solves the request/reply startup dependency; verify fresh enabled position first. Fix per-session position/velocity ages and command gap at prime, with owner polling even when no new target is supplied. Prebuild every RPDO3, no SYNC, no legacy fallback in a selected velocity session. RX handlers latch; owner operation boundaries send stop requests. Keep unresolved axis bits until explicitly retried or runtime reset. Do not send mode-bearing stop PDOs to nodes of unknown mode. Backend acceptance is not bus acknowledgement or measured stopping. Runtime reset is reserved for explicit supervisor recovery, not automatic retry.

## Open validation gates
Verify the EDS/physical drive mapping, mode display 0x6061 support, raw scaling, ramp/stop behavior (including manufacturer bit 8), heartbeat consumer and restart behavior. Independent hardware stop/brake safety is required. The master cannot detect loss of its own scheduling if it is not polled; verify a drive-side watchdog and supervisor deadline handling. RX timestamps are observation times; queued frames can appear fresh. No certified safety or hard real-time claim. At 1 Mbit/s, conservative bus utilization estimate (standard 11-bit classical CAN with worst-case stuffing and intermission): six 7-byte RPDO3 and six 6-byte TPDO3 at 500 Hz ~72%; add six TPDO1 at 100 Hz ~6.9%, excluding management, retransmissions and arbitration margin. At 250 Hz with 100 Hz TPDO1 ~42.9%. Measure actual traffic, latency and jitter before selecting hardware rates. These estimates are not measured benchmarks. No extra CANopen stack is introduced. SIL Kit integration and hardware tests remain required.
