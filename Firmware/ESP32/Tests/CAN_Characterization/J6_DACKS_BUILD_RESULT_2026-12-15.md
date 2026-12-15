# J6 DACKS build result — 2026-12-15

Related: [DACKN hardware result](J6_DACKN_HARDWARE_RESULT_2026-12-15.md), [DACKS source](diagnostics/DACKS.c) at b6559a8ad4a571ecc4c6ee78da8219caa4df18e5. Separate Sara worktree; local main selector added and component ACK_PROBE condition extended to DACKS only. Supplied component diff preserves loopback only for DACKL. Main selector diff truncated but selected build succeeded. No production configuration change requested.

## Build evidence
```text
[1044/1044] .../build_ack_self_j6/ESP32_Motor_Testing.bin
ESP32_Motor_Testing.bin binary size 0x2b980 bytes. Smallest app partition is 0x100000 bytes. 0xd4680 bytes (83%) free.
Project build complete.
```
Build PASS. App size 178560 bytes (174.375 KiB). Intended TEST=DACKS TEST_JOINT=6 TEST_NODE=6 TWAI_DIAG_SAMPLE_PERMILL=0 TWAI_DIAG_TX_FENCE=OFF D2D_TX_IDLE_FENCE=OFF. Full compile log, actual cache, local source hashes and ELF SHA256 not supplied; do not claim warning-free build or complete provenance. No hardware execution yet.

## Next controlled diagnostic
Maintain same J6-only bus, supply, power history and termination where safely possible. Independent continuous physical torque inhibition, secured unloaded fixture, sole controller and independent cutoff mandatory. No rewiring energized. Flash build_ack_self_j6 only, verify DACKS J6/node6 banner and authorize uppercase R once after physical checks. Backend must report TWAI_ACK_PROBE,self_test=1,loopback=0,normal_ack_qualification=0 and default sample/fence/retry0. Unexpected configuration: stop independently. DACKS starts CAN only after authorization, so inspect backend banner as it starts; no additional confirmation is built in. At most222 fixed read-only 6064 uploads, 100ms minimum spacing, 50ms observation after send returns, no application retry. Matching actual motor response necessary for each acquisition; TX success in self-test mode alone insufficient. Stop on first unexpected result; no further writes, NMT, heartbeat restoration, PDO/SYNC or motion. Preserve full log. Compare to DACKN 4/222 with pure ACK fault and no reply in 50ms. Self-test result cannot qualify normal ACK or justify bypass in production. Hardware NOT RUN at this commit.
