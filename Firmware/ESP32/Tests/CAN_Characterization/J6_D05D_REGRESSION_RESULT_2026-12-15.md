# J6 D05-d regression result — 2026-12-15

Related [optimized plan](J6_OPTIMIZED_REGRESSION_PLAN_2026-12-15.md), [offline check](J6_REGRESSION_OFFLINE_CHECK_2026-12-15.md), [cancelled attempt](J6_D05D_AUTHORIZATION_CANCELLED_2026-12-15.md), [DECC-R](J6_DECC_R_CONNECTED_RESULT_2026-12-15.md).

Operator reported M6030G9, measured supply 24 V, cold authorization, joint6/node6, COM3, C:\j6reg. Cold power cycle and independent safety conditions are operator-attested, not independently measured. Runner built/flashed DREG and dispatched D05D. No full build log, source fingerprint or ELF hash supplied. Normal backend intended (separate build without overlay), runtime sample0/fence0/retry0. CRLF warning, garbled UART startup fragment, BOYA generic flash and 4MB detected versus 2MB image header warnings retained; no demonstrated causal link to fault.

## Raw evidence
```text
REG_READY,version=1,joint=6,node=6
REG_BEGIN,D05D
TWAI BACKEND READY
Bitrate: 1000000 bit/s
TX=21 RX=22
TWAI_DIAG_CONFIG,sample_requested_permill=0,tx_fence=0,retry=0
DISCOVERY,6,0x2615,0,2,0x00000006
DISCOVERY,6,0x6040,0,2,0x00000002
DISCOVERY,6,0x6041,0,2,0x00000414
D05_DISCOVERY,STOPPED,node=6,state=05,valid=3,total=23,reason=ENTRY_READ_TX
State: 0
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=4,successes=3,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=606,dlc=8,data=400E260000000000,submit_rc=ESP_OK(0x0),submit_us=3607580,submit_return_us=3607596,callback_received=1,callback_success=0,frame_matches=1,callback_us=3607750,wait_return_us=3607789
TWAI_BUS_ERROR,t_us=3607730,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
Read-only discovery. No writes or heartbeat restoration.
REG_RETURNED,D05D
REG_RESULT,D05-d,FAIL,Nonzero or missing CAN counter: TEC
Stopped: failure not isolated or state/transport prerequisites unverified. No automatic retry or recovery.
```

Evidence directory reported: regression-results/J6_node6_20261215T090440Z. Remaining 27 inventory rows BLOCKED in this run; not 27 executed failures. Full local logs/reports not provided or independently inspected. Preserve the complete folder.

## Interpretation
D05-d FAIL, 3/23 acquired, 3/4 confirmed TX; fourth request 260E:00 failed at TX, ACK flag 0x10, matching failed callback; error +150us from submit, callback +170us. No SDO abort evidence or evidence that alarm object is unsupported; alarm value unknown in this run. Raw node=6, CW0002, SW0414, NMT05 match previously observed inhibited-entry communication values, not independent physical torque inhibition. No successful read of alarm, mode, heartbeat config, current, voltage, gearing or remaining discovery rows. Software runner build/dispatch/report and first-fault stop observed working for this path. No automatic retry/recovery observed; not physical stop qualification. Same class as earlier ACK failures without diagnostic overlay intended; physical cause open. Do not infer failure probability from first-fault-limited runs.

## Decision
Stop powered automated regression now; no repeat D05-d or bypass guards. Before additional tests consolidate raw earlier J6 records and current regression directory offline; identify genuinely missing values, distinguish historical evidence from cold snapshot, and retain unknowns. Review prior captures for register data, then decide whether separate normal-ACK peer/physical diagnostics can close transport gate. Do not start state-changing or motion phases. No J2 exceptions or cross-joint qualification. No code modifications in this commit.
