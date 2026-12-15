# J6 RREG D03-s result — 2026-12-15

Source: operator Pasted text(20261215-095048).txt (414 lines). Lines 1–142 duplicate prior D03-p result (same timestamps and evidence directory); do not count twice. Lines 143–156 confirm two pre-dispatch handshake timeouts in folders J6_node6_RREG_20261215T094542973850Z and J6_node6_RREG_20261215T094647280923Z. Both BLOCKED; no D03-s TX shown. Third invocation lines157–414 exact ready identity and explicit run, reported warm 24V, INHIBITED. Evidence C:\j6rreg\regression-results\J6_node6_RREG_20261215T095029087810Z. Actual power continuity/physical inhibition independently unverified. No new build or flash shown.

## Readbacks in order
All subindices 00 unless noted. Width bytes; hex raw.
|Object|Name|Width|Value|
|---|---|---:|---|
|6041|statusword|2|0414|
|260E|alarm_code|2|0000|
|6064|position|4|001A294F|
|6040|controlword|2|0002|
|6060|requested mode|1|01|
|1000|device type|4|00020192|
|1018:01|vendor|4|00000331|
|1018:02|product|4|00000001|
|1018:03|revision|4|00000100|
|1018:04|serial|4|00000237|
|1005|sync COB-ID|4|00000080|
|1017|HB producer|2|03E8|
|1016:00|HB consumer count|1|01|
|1016:01|HB consumer|4|007F03E8|
|2600|communication enable|2|0000|
|2601|drive enable setting|2|0007|
|260A|gear numerator|2|8000|
|260B|gear denominator|2|2000|
|6081|profile speed|4|000005DC|
|6083|profile acceleration|4|00004E20|
|60F9:01|speed Kp|2|0BB8|
|60F9:02|speed integration time|2|000A|
|60FB:01|position Kp|2|0BB8|
|60FB:02|feedforward|2|0BB8|
|2615|node address|2|0006|
|2619|special mode|2|0000|
|261C|sync setting|2|0000|
|261D|current limit|2|1B5B|
|261F|min position|4|FFFFFFFF|
|2620|max position|—|TIMEOUT|

Gain raw3000, integration time raw10, current limit raw7003; not physical gains/amps. FFFFFFFF signed -1 or vendor sentinel, not a validated travel bound. 2601 raw7 does not prove enabled torque; status0414/CW2 and independent inhibition remain relevant. 6060 requested mode not actual.

## Transport/termination
Read30 TX606#4020260000000000 at21363294us; matched successful callback21363453, AFTER_TX TEC0 REC0 bus0 events0 drops0. No matching SDO within observation window, CH_STOP,SDO_RESPONSE_TIMEOUT. No retry. Final counters clean. CH_SUMMARY logical30 attempts30 tx_success30 valid29 first29 recovered0 ack_errors0 other_failures0 max_us60022 reasonSDO_RESPONSE_TIMEOUT. RREG_RESULT acquisitionINCOMPLETE strict_transportNOT_QUALIFIED motionBLOCKED. Scope 35 objects; last five 606C/6078/6079/2612/2613 not attempted in this run, already acquired by previous D03-v (separate session). Across evidence 34/35 D03-s values obtained; 2620 unresolved. Clean TX callback is not proof of application reply; no claim object unsupported without explicit abort. Never convert timeout into PASS or retry it automatically.

## Host reporting defect
Host row valid=0 despite firmware valid29. Source assess() raises on CH_STOP before parsing summary. Keep original reports unchanged, use this addendum and raw log as partial evidence; correct host reporting separately without changing advance=False or firmware safety behavior. D03-s not a complete pass. Do not repeat the full 35-object sweep.

## Next
Current warm RPDO4 transmission type is historically variable; verify only production PDO4 map via already flashed RREG --only D03-r, distinct read-only case, after explicit review of this terminal stop, new ESP32 boot, confirmed safe entry and physical inhibition. Not a retry of 2620. Historical map evidence retained, new current-state readback useful before later planning. No new power cycle, writes, motion, SYNC, heartbeat restoration. Stop on any noneligible fault. Further RREG integration needed for OD timers, actual-mode and max-limit isolated probes, D05 discovery and other read-only cases; no claim of readiness or commissioning. Preserve actual power history and raw evidence.
