# J6 DACKN build result — 2026-12-15

Related: [DACKN plan](J6_DACKN_PLAN_2026-12-15.md), [candidate source](diagnostics/DACKN.c) at 3060a31. Operator added the DACKN selector to main/CMakeLists.txt in the separate Sara_Motor_Regression worktree, preserving DACK/DACKL selectors. Initial accidental joined line was corrected before build. Pasted corrected CMake section reviewed. No changes to shared backend requested.

## Evidence
Operator terminal excerpt:
```text
ESP32_Motor_Testing.bin binary size 0x2b8d0 bytes. Smallest app partition is 0x100000 bytes. 0xd4730 bytes (83%) free.
Project build complete.
```
Output build_ack_normal_j6/ESP32_Motor_Testing.bin; 178384 bytes (174.203 KiB), 1 MiB partition, 870192 bytes free. Build PASS; no claim of warning-free full build. Flash and hardware NOT RUN. Intended command TEST=DACKN TEST_JOINT=6 TEST_NODE=6 TWAI_DIAG_SAMPLE_PERMILL=0 TWAI_DIAG_TX_FENCE=OFF D2D_TX_IDLE_FENCE=OFF; actual local cache, SHA/dirty-state and full ELF SHA256 not supplied in excerpt. Verify before flash.

## Next authorized scope
One controlled J6-only normal ACK read-only diagnostic. Verify selected build, source identity and independent continuous torque inhibition (not inferred from heartbeat or register values), secured unloaded fixture, rated supply, correct termination, sole active controller and independent cutoff. Deenergize before reconnecting motor CAN; J4/J5 remain disconnected. Flash only build_ack_normal_j6; confirm DACKN J6/node6 and normal default timing, retry0, no ACK-bypass banner. Uppercase R + Enter once. Firmware waits for three stable selected-node heartbeats and a clean baseline; up to222 position uploads, >=100ms start spacing, 50ms bounded receive observation after send returns, no retries or further TX after fault. No writes, NMT, heartbeat restoration, PDO/SYNC or motion. Entry heartbeat guard does not verify physical inhibition. Preserve full terminal output including raw replies and final backend diagnostic lines. A matching reply following positively correlated ACK failure supports request processing at that instant, not reliable normal transport; ambiguous or stale replies cannot establish causal attribution. No reply is inconclusive. Any error is strict FAIL, entry failure blocks dependent workload. No automatic rerun. CH14P and motion remain blocked.
