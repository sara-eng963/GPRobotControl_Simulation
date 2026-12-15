# CH15 build result — 2026-12-15

Related [plan](J6_CH15_READ_ONLY_PLAN_2026-12-15.md) and [local preparation](J6_CH15_LOCAL_PREPARATION_2026-12-15.md).

Operator console from C:\j6params reports `0xd37a0 bytes (83%) free` and `Project build complete`, image build/CAN_Characterization.bin, ESP32 flash header 2MB. Build completion PASS as reported; actual CH15 source hash, local transport revision and retry guard outputs, ELF/binary hash and full build log not supplied. Therefore image identity verification pending; no flash or CAN acquisition reported. Expected CH15 source SHA256 dcff52e087fb95780151bc1f0d4ecf3f6a2cc402b064a4482975f210db5ef28f and CH15_RESULT marker. Verify these and recovery policy before flash.

Operator clarified motor supply retained while CAN disconnected to preserve configuration; intended next test warm, not cold. No configuration persistence or current drive state inferred. Keep independent physical torque inhibition and cutoff. Do not hot-plug unless hardware expressly supports it; otherwise deenergize for reconnection and document actual new power history. Flash with actuator isolated; verify CH15 banner. No test authorization in this build record; no state changes or motion. Normal ACK qualification remains FAIL/open. Preserve partial data and terminal fault stops.
