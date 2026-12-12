# D03 post-configuration cold readback

D03 corrected setup cold-menu post-configuration acquisition PASS, 2026-12-12. Uploaded log includes previous D05 preflight failure verbatim (same timestamps, not new trial); only final cold session counted here. ELF26cc104fa, ESP-IDF6.1.1 COM3, flash hash verified. 25 baseline heartbeat05; 17/17 valid SDO, node4 CW2 SW0414 alarm0 requested mode1, producer100ms, consumer count1 node127 timeout2000ms (007F07D0), RPDO4 count1 mapping607A0020 COB504 type1, TPDO4 count2 mappings60640020/60410010 COB484 type255. Both PDO4 default checks MATCH. TEC/REC/bus errors/RX drops/callback drops/error trace drops0, TX blocked NO. Summary tpdo_seen108 logged32 other53 (logging bounded, not RX loss). All three live configuration changes independently verified by SDO readback. Acquisition and PDO4 metadata PASS only; lab acceptance pending 2A comparison, no functional PDO/SYNC or persistence qualification, no motion authorized. Previous post-config preflight ACK failure remains valid; no claim reliability fixed. Current shared tip fd29029924090bcb2dde024d9f9e55c07acd9b27, D02 blob669674baf91aa83f78f8578e9460735519054b7a, backend66042cdeefe2a35d018ab251c0a3dca652cee07f unchanged. Exact tested hashes absent. Next matched D02 read-only run with current 2A comparison and independently inhibited motor; no power-cycle/save or changes.

Selected console excerpt:
```text
NMT_OBSERVED,hb_count=25,last_state=0x05
OBJECT,6,4,0x1017,0,heartbeat_producer,OK,2,4B17100064000000,0x00000064,100,100,ms,0x00000000
OBJECT,8,4,0x1016,1,heartbeat_consumer,OK,4,43161001D0077F00,0x007F07D0,8325072,8325072,packed,0x00000000
OBJECT,12,4,0x1403,2,transmission_type,OK,1,4F03140201000000,0x00000001,1,1,code,0x00000000
PDO,RPDO4,0x00000504,1,32
DEFAULT_CHECK,RPDO4,MATCH
PDO,TPDO4,0x00000484,255,48
DEFAULT_CHECK,TPDO4,MATCH
State: 0
TEC: 0
REC: 0
Bus errors: 0
RX drops: 0
TX blocked: NO
TWAI_DIAG,attempts=17,successes=17,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=4
SUMMARY,valid=17,optional_unsupported=0,errors=0,tpdo_seen=108,tpdo_logged=32,other=53
D03 ACQUISITION: PASS
D03 DEFAULT MAP CHECK: PDO4 MATCH (other PDOs require manual comparison)
D03 SCOPE: COLD START READBACK; PDO timers and functional behavior not qualified.
D03 LAB ACCEPTANCE: PENDING 2A COMPARISON - NO MOTION AUTHORIZED
```
