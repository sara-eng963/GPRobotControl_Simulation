# J6 RREG D03-r result — 2026-12-15

Source: operator Pasted text(20261215-100837).txt, 170 lines. Lines 1–55 duplicate previous D03-s and D03-r blocked handshake (not new experiments). Lines56–170 new D03-r run, reported warm 24V, INHIBITED confirmation, RREG_READY version1 joint6 node6. Evidence C:\j6rreg\regression-results\J6_node6_RREG_20261215T100819965939Z. Actual motor power history and physical inhibition independently unverified. No rebuild or reflash shown.

|Object|Width bytes|Raw hex|
|---|---:|---|
|6041:00|2|0414|
|260E:00|2|0000|
|1603:00|1|01|
|1603:01|4|607A0020|
|1403:01|4|00000506|
|1403:02|1|FF|
|1A03:00|1|02|
|1A03:01|4|60640020|
|1A03:02|4|60410010|
|1803:01|4|00000486|
|1803:02|1|FF|

RPDO4 COB506 target position32, type255; TPDO4 COB486 position32/status16, type255. CH expected RPDO4 type1, TPDO4 type255, hence RPDO4 RECONCILE_WITH_2A, TPDO4 MATCH and map_check MISMATCH. This is a configuration-reference mismatch, not corrupted acquisition. Type255 matches Sara's recorded J2 startup type, whereas earlier J6 Dec13 type1 documented. Cause, persistence and physical response to RPDO/SYNC not established. Do not change configuration or assume synchronous semantics. Preserve both time-specific observations.

CH_SUMMARY logical11 attempts11 tx_success11 valid11 optional_aborts0 first11 recovered0 ack_errors0 other_failures0 max_us60017 reasonNONE. Final state0 TEC0 REC0 bus0 events0 all drops0 tx_free1. CH_EXTENDED bit_errors0 bit_recovered0 expected_timeouts0. RREG_RESULT acquisitionCOMPLETE strict_transportNO_TX_ERRORS_OBSERVED motionBLOCKED. Host valid11 advanceTrue. No claim of production qualification or rate reliability.

RREG cumulative unique executed cases D03-v9, extra8, p14, s29/35 (30 attempts incl response timeout), r11: 71 validated readbacks, 73 physical attempts (72 TX success, one ACK recovered and one acknowledged request without reply), 70 first-attempt valid. Five distinct cases, four complete, one partial. Handshake attempts excluded. All eight PDO mappings historically acquired; D03-a current-state rerun not necessary unless investigating changed configuration. D03-s numerical coverage34/35 across captures, 2620 unresolved. Separate read-only OD timers and actual-mode probe and D05 discovery / passive capture are future integration targets. Host reset checkpoint and partial-count reporting defects remain open. No further powered experiment required before the runner update; no writes, heartbeat restoration, NMT/SYNC, motion or automatic recovery of terminal SDO timeout. Original Sara branches unchanged.
