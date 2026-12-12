# D03 configuration snapshot partial

D03 snapshot partial FAIL/STOPPED, ELF26cc104fa, ESP-IDF6.1.1, J4/node4 at 1Mbit/s. Prior menu invalid node blocked before CAN initialization, not transport failure. 15/16 valid uploads: 6041=0414, 260E=0, 6064=2551955, 6040=2, 6060=1 requested, 1000=00020192, 1018:01–04=331/1/100/237 hex, 1005=80, 1017=1000ms, 1016:00=1, 1016:01=007F03E8 (node127 timeout1000ms), 2600=0. J2 audit reports same 1018 values (serial not verified unique) and 2600=0, vendor label Modbus enable; do not infer CAN communication disabled or write 1. Genuine difference: J4 consumer timeout1000 vs J2 reviewed2000ms, not proof of transport cause. Seq16 read2601 failed before confirmed TX completion, ESP_OK submit, matching unsuccessful callback, ACK flag0x10, TEC8 REC0 bus errors1 RX drops0 TX blocked YES, no callback/trace drops. Remaining snapshot including gear and acceleration not acquired; historical UI values not current confirmation. Prior RPDO4 type255 is original configuration per teammate; target type1 for synchronous architecture, not fault evidence. D04K requires verified inhibited pre-op mode7 and consumer2000; not eligible. No writes, saves or power cycle; recommend vendor adapter complete baseline and independent communication comparison. Authoritative tip checked 6445c7ea1f1f887604a636c992484af91382178d; exact tested Git hashes absent. D02 remains FAIL.

Selected console excerpt:
```text
OBJECT,12,4,0x1017,0,heartbeat_producer,OK,2,4B171000E8030000,0x000003E8,1000,1000,ms,0x00000000
OBJECT,13,4,0x1016,0,heartbeat_consumer_count,OK,1,4F16100001000000,0x00000001,1,1,count,0x00000000
OBJECT,14,4,0x1016,1,heartbeat_consumer,OK,4,43161001E8037F00,0x007F03E8,8324072,8324072,packed,0x00000000
OBJECT,15,4,0x2600,0,communication_enable,OK,2,4B00260000000000,0x00000000,0,0,raw,0x00000000
OBJECT,16,4,0x2601,0,drive_enable,BACKEND_ERROR,0,,,,,raw,0x00000000
TWAI_DIAG,attempts=16,successes=15,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=604,dlc=8,data=4001260000000000,submit_rc=ESP_OK(0x0),submit_us=4613041,submit_return_us=4613060,callback_received=1,callback_success=0,frame_matches=1,callback_us=4613202,wait_return_us=4613233
TWAI_BUS_ERROR,t_us=4613191,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
D03 ACQUISITION: FAIL/STOPPED
```
