# J6 RREG first campaign — 2026-12-15

Related [RREG v1 plan](J6_RECOVERY_REGRESSION_V1_2026-12-15.md), [build](J6_RREG_BUILD_RESULT_2026-12-15.md), [CH15](J6_CH15_FULL_EVIDENCE_2026-12-15.md). Source: operator uploaded Pasted text(20261215-094323).txt (699 lines). Build 1041/1041, app 0x2da00 (186880 bytes), free 0xd2600 (82%); flash COM3 verified bootloader and application written data; partition table unchanged. Runtime ELF prefix 63930eae5, ESP-IDF6.1.1. Runner invocation J6/node6, M6030G9, supplied measured24V, warm power history, INHIBITED confirmation. Actual physical inhibition and retained power independently unverified. Evidence C:\j6rreg\regression-results\J6_node6_RREG_20261215T094233671876Z. Full local JSON/raw serial files not supplied, preserve them.

| Case | Logical | Attempts | Valid | First | Recovered | ACK | Max us | Acquisition | Strict |
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
|D03-v|9|9|9|9|0|0|60018|COMPLETE|NO_TX_ERRORS_OBSERVED|
|D03-extra|8|8|8|8|0|0|60021|COMPLETE|NO_TX_ERRORS_OBSERVED|
|D03-p|14|15|14|13|1|1|140011|COMPLETE|FAIL|
|Total|31|32|31|30|1|1|140011|COMPLETE|FAIL|

All terminal summaries reason NONE, no optional aborts, bit/other errors, expected timeouts or drops; final TEC/REC0 each; D03-p bus/events1. Explicit next and SW_CPU_RESET observed between cases; no reflashing. Host advance True all three. This verifies multi-case acquisition workflow and recovery, not production transport. 30/31 first-attempt logical success, 31/32 successful physical attempts; finite sample, no extrapolation to 500Hz. Max elapsed includes guard/response observation and software timing.

## All object evidence (hex, widths in bytes)
| Case | Object | Width | Raw |
|---|---|---:|---|
|v|6041|2|0414|
|v|260E|2|0000|
|v|606C|2|FFFF|
|v|6078|2|0010|
|v|6079|2|1F59|
|v|2612|2|000F|
|v|2613|2|FF77|
|v|607A|4|00000000|
|v|60FF|4|00000000|
|extra|6041|2|0414|
|extra|260E|2|0000|
|extra|6064|4|001A294E|
|extra|2609|2|0001|
|extra|2614|2|0000|
|extra|60FD|2|0000|
|extra|6098|1|00|
|extra|6063|4|001A294D|
|p|2615|2|0006|
|p|6040|2|0002|
|p|6041|2|0414|
|p|260E|2|0000|
|p|6060|1|01|
|p|6064|4|001A294F|
|p|607A|4|00000000|
|p|606C|2|FFFF|
|p|6078|2|0010|
|p|6079|2|1F59|
|p|6081|4|000005DC|
|p|6083|4|00004E20|
|p|1017|2|03E8|
|p|1016:01|4|007F03E8|

All subindices 00 except noted. Signed INT16 interpretations FFFF=-1, FF77=-137 (signedness and physical units uncalibrated); 1F59=8025, temp15, current16. 6063/6064 sequential samples differ by one count, not proof of equivalence. Previous historical provisional values are superseded for this session, not evidence of identical past captures. All 23 D05-d object IDs now have directly inspected historical evidence across separate sessions including earlier PDO mapping, NOT a complete live D05-d pass or coherent simultaneous snapshot. D03-p actual 1714511 vs target0, equal0; requested mode1 not actual-mode readback. Do not enable, write a neutral target, restore heartbeat or modify configuration from this evidence.

## Recovery trace
D03-p logical2 6040: TX5503342, matching failure5503517, ACK flag10 at5503509, TEC8 REC0 drops0 bus/events1; 70ms guard allowed. Retry TX5584810 (81293us after failed callback), success5584969, response5585097, width2 value0002, elapsed140011us. Subsequent successful frames decrement TEC to0. Same object as CH15 error, not enough evidence to establish object-specific fault.

## Next
Remaining D03-s snapshot values e.g. communication enable, drive enable, speed/position gains, special mode, current and position limits still missing. Reuse RREG --only D03-s, explicit fresh ESP32 boot only after review and independently verified physical inhibition; no motor repower required. Do not reflash or rerun successful default campaign. RREG terminal idle requires a fresh ESP32 reset before separate invocation; no automatic rearm. Keep all strict failures visible. Motion, writes, commissioning and timing qualification remain blocked. No firmware changes in this record.
