# D03 partial all PDO acquisition

D03 all PDO mapping acquisition partial FAIL/STOPPED. J4 node4, 1Mbit/s, COM3, ESP-IDF6.1.1, ELF26cc104fa. Earlier menu BLOCKED before CAN init (not transport failure). Current run valid12/13. Status0414, alarm0000, heartbeat05. RPDO4: 1603:00=1, 1603:01=607A0020, 1403:01=504, 1403:02=FF (255), differs from production type1; no write. TPDO4: 1A03:00=2, entries60640020/60410010, 1803:01=484, 1803:02=FF; expected mapping match only, no functional qualification. RPDO1 count3, first entry read1600:01 failed at seq13, TX_CALLBACK_FAILED, submit ESP_OK, matching callback received unsuccessful, ACK flag0x10, TEC8 REC0 bus errors1 RX drops0 TX blocked YES, no trace/callback drops. No SDO reply for failed request; no unsupported object inferred. Remaining PDOs, configuration snapshot and persistence NOT RUN. Authoritative tip checked 85764b16e9c7be20288c62ac827f79d37e659ffe, current D03 blob 46aa7b72bf52d3a012a16c2bfb2d71a92ea4af9c, backend 66042cdeefe2a35d018ab251c0a3dca652cee07f; exact tested local/shared hashes absent. Prefer vendor adapter to acquire complete baseline before power cycle because recurring ESP32 failures prevent reliable snapshot; no writes or saves, preserve independent physical inhibition. D02 remains FAIL.

Selected abbreviated console fields:
```text
OBJECT,1,4,0x6041,0,statusword,OK,2,4B41600014040000,0x00000414
OBJECT,2,4,0x260E,0,alarm_code,OK,2,4B0E260000000000,0x00000000
OBJECT,3,4,0x1603,0,mapping_count,OK,1,4F03160001000000,0x00000001
OBJECT,4,4,0x1603,1,mapping_entry,OK,4,4303160120007A60,0x607A0020
OBJECT,5,4,0x1403,1,pdo_cob_id,OK,4,4303140104050000,0x00000504
OBJECT,6,4,0x1403,2,transmission_type,OK,1,4F031402FF000000,0x000000FF
OBJECT,7,4,0x1A03,0,mapping_count,OK,1,4F031A0002000000,0x00000002
OBJECT,8,4,0x1A03,1,mapping_entry,OK,4,43031A0120006460,0x60640020
OBJECT,9,4,0x1A03,2,mapping_entry,OK,4,43031A0210004160,0x60410010
OBJECT,10,4,0x1803,1,pdo_cob_id,OK,4,4303180184040000,0x00000484
OBJECT,11,4,0x1803,2,transmission_type,OK,1,4F031802FF000000,0x000000FF
OBJECT,12,4,0x1600,0,mapping_count,OK,1,4F00160003000000,0x00000003
FRAME,13,7603038,TX_REQUEST,0x604,8,4000160100000000
OBJECT,13,4,0x1600,1,mapping_entry,BACKEND_ERROR,0,,,,,packed,0x00000000
TWAI_DIAG,attempts=13,successes=12,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=4000160100000000,submit_rc=ESP_OK(0x0),submit_us=7603040,submit_return_us=7603060,callback_received=1,callback_success=0,frame_matches=1,callback_us=7603219,wait_return_us=7603250
TWAI_BUS_ERROR,t_us=7603208,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
D03 ACQUISITION: FAIL/STOPPED
```
