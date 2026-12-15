# J6 parameter evidence matrix — 2026-12-15

Scope J6/node6 only, M6030G9 braking family, operator reported model M6030G9 and measured 24V in latest D05-d. No new hardware test, no source changes. This is an offline historical synthesis, NOT a current cold snapshot or communication/motion qualification. [Latest D05-d](J6_D05D_REGRESSION_RESULT_2026-12-15.md), [transport investigation](J6_TRANSPORT_INVESTIGATION_2026-12-15.md), [timed workload](J6_DREG4P_HARDWARE_RESULT_2026-12-15.md), [ECC](J6_DECC_R_CONNECTED_RESULT_2026-12-15.md).

## Evidence sources
Recovered operator-pasted logs from Dec13 (filenames in chat library; not claimed to be archived in repo): A=Pasted text(20261213-090056).txt CH03 cold-labelled counterpart, 17/17 valid, 19 attempts, two recovered ACK errors, strict transport fail. B=Pasted text(20261213-091208).txt D03 all mapping, node6, 43 valid, errors0. C=Pasted text(20261213-114444).txt CH05, 7/7 reads, 15 HB and zero feedback, latch02, no communication qualification. D=Pasted text(20261213-094813).txt CH08 isolation, vendor/mode/alarm readbacks; 10 valid, one recovered ACK, original incomplete. E=Pasted text(20261213-090821).txt PDO4 11 valid errors0. F=latest D05-d Dec15, 3/23 valid, fourth TX ACK failure. G=previous Dec13 operator feedback values recovered from conversation summary; exact original raw lines not retrieved, lower provenance than A–F. H=Dec15 DECC-R raw position replies. No other unit's values inherited.

## D05-d 23 objects
| OD | Value | Evidence |
|---|---|---|
|2615:00|6|A/F|
|6040:00|0002|A/D/F|
|6041:00|0414|A/B/D/E/F|
|260E:00|0 historical|A/B/D/E; F failed before reply|
|6060:00|1 requested position mode|A/D; actual mode 6061 not established|
|1017:00|100 and 1000 ms in separate sessions|A/C|
|1016:00|1|A/C|
|1016:01|007F07D0 and 007F03E8 (127/2000 and 127/1000 ms)|A/C|
|6064:00|variable raw position e.g. 001A2959–001A295B|H; no joint angle calibration|
|607A:00|0 historical reported|G|
|606C:00|FFFF signed -1 historical reported|G; 16-bit SDO vs 32-bit PDO mapping|
|6078:00|0010 raw historical reported|G; supported acquisition in DREG4P, no value logged there|
|6079:00|1F66 raw historical reported|G; supported acquisition in DREG4P, no value logged there|
|6081:00|unknown|no raw value retrieved|
|6083:00|unknown|no raw value retrieved|
|60FF:00|0 historical reported|G|
|260A:00|unknown|no raw value retrieved|
|260B:00|unknown|no raw value retrieved|
|261C:00|unknown|no raw value retrieved|
|1403:01|506|A/B/E|
|1403:02|1|A/B/E; prior conversation reports 255 in another session but raw excerpt not retrieved; persistence/current type unknown|
|1803:01|486|A/B/C/E|
|1803:02|255|A/B/E|

13/23 backed by directly inspected value logs, five more historical reported values pending original raw evidence, five unknown; not a 23-object simultaneous snapshot. Additional G reports 2612=13, 2613=008E (142), not independently calibrated or raw-line verified. Manual-derived nominal current raw/2000 and voltage raw/327 imply 0.008 A and 24.58 V for G samples; not independent physical measurement, phase/current interpretation unknown, speed scaling/width unresolved. Vendor 1018:01=331 (D); other identity subindices not confirmed for J6.

## All PDO mapping observed B (43/43, errors0)
|PDO|COB-ID|type|mapped fields in order|
|---|---|---|---|
|RPDO1|206|255|6040:00 16,6060:00 8,607A:00 32|
|RPDO2|306|255|607A:00 32,6081:00 32|
|RPDO3|406|255|6040:00 16,6060:00 8,60FF:00 32|
|RPDO4|506|1|607A:00 32|
|TPDO1|186|255|6064:00 32,6041:00 16|
|TPDO2|286|255|6064:00 32,6041:00 16|
|TPDO3|386|255|6064:00 32,606C:00 32|
|TPDO4|486|255|6064:00 32,6041:00 16|

All IDs hex. These are mapping readbacks, not proof of command execution, timing, SYNC semantics or mode behavior. TPDO3 actual map differs from earlier manual summary speed/status. Earlier passive observation 10 HB + 200 PDO in 10s (1s heartbeat and ~100ms TPDO1/3). CH05 observed no TPDO4 in its window and feedback-loss latch02. No 500Hz qualification. DREG4P observed max347us read, max2814us group over two completed groups, stopped after22/16000 reads; not worst-case bound or 2ms group proof.

## Remaining work and gating
Retrieve original G logs and latest full regression-results folder offline, then compare historical vs current power provenance. Prioritize missing 6081,6083,260A,260B,261C, identity, actual mode/support, limits and timing only after transport gate addressed; don't repeat complete D03 mapping merely to obtain data already available. Confirm live configuration before any future commissioning. Mechanical encoder zero/sign and command/feedback scaling, actual gear reduction, torque/speed/current limits and braking/stop behavior require independent measurements or verified vendor data; no assumption raw counts are angle, no inference of BLDC phase R/L/Ke/Kt or physical dynamics from stationary readback. No motion, writes, NMT or heartbeat restoration; no bypass of normal ACK. Current communication qualification FAIL; root cause open. Full raw log archive and source fingerprint incomplete; no physical test performed in this consolidation.
