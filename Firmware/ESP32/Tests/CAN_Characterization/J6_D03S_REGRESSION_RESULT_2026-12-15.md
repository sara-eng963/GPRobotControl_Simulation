# J6 D03-s regression result — 2026-12-15

Related [common reference](J6_COMMON_REGRESSION_REFERENCE_2026-12-15.md), [parameter evidence matrix](J6_PARAMETER_EVIDENCE_MATRIX_2026-12-15.md), [D05-d](J6_D05D_REGRESSION_RESULT_2026-12-15.md). One separate bounded read-only attempt under operator request. Intended cold session, actual power history and physical safeguards not independently verified; boot/authorization/build metadata not supplied in excerpt. Runtime REG_READY joint6/node6, normal backend intended, 1Mbps GPIO21/22 sample0 fence0 retry0. No writes or automatic recovery reported.

## Acquired values
All subindices 00 unless specified, widths in bytes. All 14 reported OBJECT rows OK with abort0. 
| Object | Width | Raw hex | Interpretation |
|---|---:|---|---|
|6041|2|00000414|status|
|260E|2|00000000|alarm0|
|6064|4|001A2951|1714513 raw counts|
|6040|2|00000002|controlword|
|6060|1|00000001|requested mode1, not actual mode display|
|1000|4|00020192|device type|
|1018:01|4|00000331|vendor817|
|1018:02|4|00000001|product1|
|1018:03|4|00000100|revision256, not proven firmware version|
|1018:04|4|00000237|reported serial567|
|1005|4|00000080|SYNC COB-ID|
|1017|2|000003E8|1000ms heartbeat producer|
|1016:00|1|00000001|one consumer|
|1016:01|4|007F03E8|consumer node127 timeout1000ms|

Compared with pinned Sara J2 motor_profiles.py reference tuple (331,1,100,237), all four identity values match including serial; do not assume 1018:04 uniquely identifies physical motors. This session reconfirms historical heartbeat configuration B, not permanent default/persistence. Sara J2 reviewed cold reference consumer127/2000ms differs; do not alter J6 to match. Actual mode, other limits, PDO live configuration remain unconfirmed for this session. No physical torque inhibition inferred.

## Terminal evidence
```text
OBJECT,15,6,0x2600,0,communication_enable,BACKEND_ERROR,0,,,,,raw,0x00000000
State: 0
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=15,successes=14,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=606,dlc=8,data=4000260000000000,submit_rc=ESP_OK(0x0),submit_us=1683209,submit_return_us=1683236,callback_received=1,callback_success=0,frame_matches=1,callback_us=1683395,wait_return_us=1683446
TWAI_BUS_ERROR,t_us=1683367,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
SUMMARY,valid=14,optional_unsupported=0,errors=1,tpdo_seen=32,tpdo_logged=32,other=2
D03 ACQUISITION: FAIL/STOPPED
D03 DEFAULT MAP CHECK: NOT RUN
D03 SCOPE: SNAPSHOT; PDO timers and functional behavior not qualified.
D03 LAB ACCEPTANCE: BLOCKED
REG_RETURNED,D03
REG_RESULT,D03-s,FAIL,Nonzero or missing CAN counter: TEC
Stopped: failure not isolated or state/transport prerequisites unverified. No automatic retry or recovery.
```
Reported evidence dir regression-results/J6_node6_20261215T091507Z; full raw logs not provided. Remaining 27 inventory rows BLOCKED, not executed failures.

## Assessment and decision
14/35 full snapshot values acquired, 14/15 successful attempted TX. Failed 2600:00 request ACK at submit+158us, matching callback+186us. This is a transport fault, not proof of unsupported object. The five missing D05-d objects 260A/260B/6081/6083/261C were not reached. Updated directly inspected D05-d coverage remains 13/23 (same object set, fresher evidence), additional identity four-field and device/SYNC values now verified. No motor configuration was changed. Stop unchanged powered trials per agreed gate. No state changes, heartbeat restoration, motion, or production qualification. Meaningful next discriminator: independent normal ACK peer or scope, or separately reviewed reference motor comparison with separate fixtures and records if operator agrees; no simultaneous motors needed. Offline minimal D03 selector can be prepared but not a cure for ACK failure. Preserve raw directory. No source edits in this commit.
