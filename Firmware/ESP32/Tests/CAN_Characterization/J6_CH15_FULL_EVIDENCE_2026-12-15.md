# CH15 full evidence addendum — 2026-12-15

Supersedes missing numerical values in [CH15 hardware result](J6_CH15_HARDWARE_RESULT_2026-12-15.md). Operator uploaded Pasted text(20261215-092842).txt, 620 lines. Lines 402–461 flash COM3, esptool verified written bootloader and application data, partition table unchanged; lines 507–512 ELF prefix 7583b490b, ESP-IDF6.1.1. Full ELF hash and transport source fingerprint not supplied. Lines 528–620 CH15 banner, complete acquisition. Intended warm power history per operator, actual power continuity not independently verified.

| Object | Width | Raw reply (8 bytes) | Value |
|---|---:|---|---|
|2615:00|2|4B15260006000000|6|
|6040:00|2|4B40600002000000|2|
|6041:00|2|4B41600014040000|0x0414|
|260E:00|2|4B0E260000000000|0|
|6060:00|1|4F60600001000000|1|
|260A:00|2|4B0A26000080FFFF|32768 (0x8000)|
|260B:00|2|4B0B260000200000|8192 (0x2000)|
|6081:00|4|43816000DC050000|1500 (0x05DC)|
|6083:00|4|43836000204E0000|20000 (0x4E20)|
|261C:00|2|4B1C260000000000|0|

Expedited width2 260A uses only first two value bytes, not trailing FFFF padding. Electronic numerator/denominator quotient4, not mechanical reduction or validated angle scaling. Profile speed/acceleration physical units and synchronization setting semantics not inferred. All five targets first-attempt success.

## Recovery
Read2 6040: TX25543330us, ACK flag10 at25543514, matched failed callback25543526, TEC0->8 REC0 bus/events1, no drops. CH_RETRY_ALLOWED guard70000us. Retry TX25624830 (81304us after failed callback), success25624985, response25625116; value2 width2, elapsed140006us, TEC7. Subsequent reads decrement TEC to0. No bit, timeout or other failure. CH_SUMMARY logical10 attempts11 tx_success10 valid10 first9 recovered1 ack_errors1 other_failures0 max_us140006 reasonNONE. CH15_RESULT entry5/5 parameters5/5 acquisitionCOMPLETE strict_transportFAIL motionBLOCKED. No reset or retry of session. Finite acquisition pass not transport qualification, no production 500Hz inference.

## Next
Original parameter matrix now 18/23 directly inspected historical D05-d values, remaining five provisional historical feedback values 607A/606C/6078/6079/60FF require raw evidence. No repeat CH15. Continue stationary read-only supplemental sequence equivalent to CH06-V: status/alarm plus 606C,6078,6079,2612,2613,607A,60FF, using same normal ACK bounded recovery. Do not fabricate an original D03-v matched result; unpaired acquisition acceptable as separate diagnostic. Exact widths recorded, explicit optional unsupported abort distinguished from valid value. No writes, heartbeat restoration, NMT, SYNC, motion. Independent physical inhibition and stop, sole controller, correct termination and rated supply mandatory. No hot plug unless hardware supports. Keep actual power history. Stop on noneligible errors or budget, preserve results.