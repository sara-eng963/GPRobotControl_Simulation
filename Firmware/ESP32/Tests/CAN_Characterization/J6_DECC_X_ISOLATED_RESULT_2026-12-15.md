# J6 DECC-X isolated negative-control result — 2026-12-15

Related [build](J6_DECC_BUILD_RESULT_2026-12-15.md), [preparation and HAL hashes](J6_DECC_PREPARATION_RESULT_2026-12-15.md), [implementation plan](J6_DECC_IMPLEMENTATION_PLAN_2026-12-15.md). Operator ran X mode following isolated-bus instructions. Actual termination and physical disconnection not independently measured by assistant. Runtime ELF prefix 692c60473, ESP-IDF6.1.1, ESP32 rev3.1, CPU160MHz, compile 10:53:15; bootloader 10:53:50. Generic BOYA flash and configured2MB versus detected4MB warnings nonfatal in supplied run. No full ELF digest supplied.

## Raw evidence
```text
TWAI BACKEND READY
Bitrate: 1000000 bit/s
TX=21 RX=22
TWAI_DIAG_CONFIG,sample_requested_permill=0,tx_fence=0,retry=0
DECC_X_END,tx_ok=0,expected_missing_ack=1
State: 0
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=1,successes=0,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=606,dlc=8,data=4064600000000000,submit_rc=ESP_OK(0x0),submit_us=6435095,submit_return_us=6435298,callback_received=1,callback_success=0,frame_matches=1,callback_us=6435581,wait_return_us=6435662
TWAI_BUS_ERROR,t_us=6435521,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
DECC_CAPTURE,total=1,stored=1,overflow=0
DECC_EVENT,seq=1,ecc_valid=1,ecc=0xD9,type=3,dir=0,seg=25,reset_requested=0,arb=0
No further application TX. Isolated negative control only.
I (6777) main_task: Returned from app_main()
```

## Assessment
Diagnostic negative control PASS: deliberately unacknowledged single-shot transmission failed with matching callback and one pure ACK event, TEC8 REC0; reconstructed ECC 0xD9 = OTHER(3), TX(0), ACK_SLOT(25), no reset requested/arbitration/overflow. Capture and backend event counts agree for this trial. Error callback timing relative to submit cannot locate exact wire bit or support direct timing comparison with earlier application-start timestamps. No retry, no further application TX, no motor writes. This validates capture path for one known ACK case, not all segment classes, production transport or electrical root cause. Instrumentation may affect ISR timing; no independent disassembly/IRAM audit or long-run qualification.

## Next reviewed scope
Connected DECC-R single J6 trial now eligible subject to verified independent continuous physical torque inhibition, secured unloaded fixture, rated supply, correct termination, sole controller and independent cutoff. All power off before reconnecting CAN, other joints disconnected. Reset ESP32 after isolated test so fresh firmware session clears latched TX block and capture counters; no automatic retry/rearm. Same DECC build, normal ACK, 1Mbps, default timing, retry0. After verifying banner and hardware, uppercase R once; wait for 3 stable selected-node heartbeats and clean baseline, up to222 position SDO uploads only; stops on first fault and retains ECC records. No configuration writes, NMT, heartbeat restoration, SYNC, PDO commands or motion. Save full terminal log including DECC_END, TWAI_LAST_TX, TWAI_BUS_ERROR, DECC_CAPTURE and DECC_EVENT. If multiple unmatched events or overflow, do not assign ECC uniquely to a request. Reset-requested bit is not proof reset completed. If no error observed, limited clean instrumented trial only; no proof transport repaired. Do not automatically repeat; document result and decide next discriminator. Production normal ACK qualification remains open/failed. CH14P and motion blocked.
