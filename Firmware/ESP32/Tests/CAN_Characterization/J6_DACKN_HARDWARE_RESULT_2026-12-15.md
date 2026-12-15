# J6 DACKN hardware result and matched DACKS proposal — 2026-12-15

Related [plan](J6_DACKN_PLAN_2026-12-15.md), [build](J6_DACKN_BUILD_RESULT_2026-12-15.md), [D08-Y](J6_D08Y_ISOLATED_RESULT_2026-12-15.md). J6 only; J4/J5 remain separate. Intended Sara worktree 0a7918807e034129e9f0c3e9170582d4cfef2864 plus DACKN source 3060a31 and local selector. Actual full local Git/ELF hash not supplied; ELF prefix 429dc4dc4, ESP-IDF6.1.1, COM3, CPU160MHz, chip rev3.1. Runtime confirms 1Mbps TX21 RX22 default sample, fence0 retry0; no ACK bypass banner. Generic BOYA and flash size warnings nonfatal. Motor reconnected for normal mode test; no independent electrical/safety measurements supplied. No motion or configuration writes.

## Operator terminal evidence
```text
DACKN_ENTRY,PASS,hb_state=05,hb_count=3
DACKN_MATCHED_REPLY,seq=1,dequeue_us=8173692,id=586,dlc=8,data=4364600052291A00
DACKN_READ,seq=1,start_us=8173167,return_us=8173610,tx_ok=1,matched=1,other_sdo=0,rx_error=0,unexpected=0
DACKN_MATCHED_REPLY,seq=2,dequeue_us=8303144,id=586,dlc=8,data=4364600052291A00
DACKN_READ,seq=2,start_us=8293139,return_us=8293313,tx_ok=1,matched=1,other_sdo=0,rx_error=0,unexpected=0
DACKN_MATCHED_REPLY,seq=3,dequeue_us=8413140,id=586,dlc=8,data=4364600051291A00
DACKN_READ,seq=3,start_us=8403139,return_us=8403313,tx_ok=1,matched=1,other_sdo=0,rx_error=0,unexpected=0
DACKN_MATCHED_REPLY,seq=4,dequeue_us=8533140,id=586,dlc=8,data=4364600051291A00
DACKN_READ,seq=4,start_us=8523139,return_us=8523313,tx_ok=1,matched=1,other_sdo=0,rx_error=0,unexpected=0
DACKN_READ,seq=5,start_us=8643139,return_us=8643332,tx_ok=0,matched=0,other_sdo=0,rx_error=0,unexpected=0
DACKN_END,attempted=5,valid=4,failed_tx=1,reply_after_failed=0,reason=TX_FAILED_OBSERVATION_COMPLETE
State: 0
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=5,successes=4,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=606,dlc=8,data=4064600000000000,submit_rc=ESP_OK(0x0),submit_us=8643142,submit_return_us=8643158,callback_received=1,callback_success=0,frame_matches=1,callback_us=8643304,wait_return_us=8643331
TWAI_BUS_ERROR,t_us=8643288,flags=0x00000010,arb_lost=0,bit_err=0,form_err=0,stuff_err=0,ack_err=1
No further application TX. Diagnostic only; no motion release.
I (8996) main_task: Returned from app_main()
```

Entry PASS. Workload incomplete 4/222; strict transport FAIL. Fifth fixed 6064 upload accepted by SDK, pure ACK error at start+149us, matching unsuccessful callback+165us, send returned+193us. No matching or unexpected SDO in 50ms observation after return, no reported RX loss. No retry. Position payloads 0x001A2952 and 0x001A2951 (1714514,1714513), no calibrated motion inference. Valid application replies before fault. No evidence here that a motor reply follows a normal ACK failure; absence of observed reply does not prove the motor saw no request bits, did not receive a frame, or that the ESP32 ACK detection is correct. CAN frame error handling can invalidate an otherwise partly received request. Queue dequeue timestamps not wire times. Single first-fault-stopped trial, no error probability estimate.

## Matched comparison: DACKS
Source [diagnostics/DACKS.c](diagnostics/DACKS.c) commit b6559a8ad4a571ecc4c6ee78da8219caa4df18e5. Same code as DACKN with diagnostic labels and banner changed only; J6/node6 lock, 222 maximum fixed 6064 uploads, minimum100ms pacing, 50ms observation, same heartbeat/clean transport/response/idle guards. Use existing Sara standalone self-test mechanism (TWAI_DIAG_ACK_PROBE), no self-echo. Requires local CMake main selector DACKS -> DACKS.c, and explicit DACKS-only addition to ACK_PROBE condition in components/can_protocol/CMakeLists.txt, not loopback condition. Preserve DACKN and all normal/production images. Dedicated build directory build_ack_self_j6; same sample/fence/retry settings. Build-only next, not yet compiled or flashed. Runtime must confirm self_test=1 loopback=0 normal_ack_qualification=0. No configuration writes, controller heartbeat, NMT, SYNC or motion. No automatic retries. All independent inhibition and fixture requirements unchanged. Keep J6 topology, power history and supply unchanged where safely possible; no physical rewiring required. Self-test mode alters error handling/ACK requirement; compare scoped outcomes, not electrical causation.
- 222 matching motor replies with clean recorded counters supports ACK-mode dependence of observed failure, does not establish whether peer ACK emission or ESP detection is faulty; repeatability required for stronger conclusion.
- Missing/invalid response, any recorded error or entry failure stops; may indicate connected-bus faults beyond missing ACK or unresolved receiver behavior.
- Self-test TX success alone does not count as acquisition success. Normal ACK qualification remains FAIL/OPEN regardless of this result.
- No indefinite retries, no bypass of ACK in production. If comparison inconclusive, prioritize offline shared regression work or reviewed cross-actuator comparison only if needed; timestamp-correlated RX diagnostic remains alternative. CH14P and all state changes/motion remain blocked. Full raw logs and actual local source digest should be retained separately.
