# J6 DACKS hardware result — 2026-12-15

Related [build](J6_DACKS_BUILD_RESULT_2026-12-15.md), [normal ACK comparison](J6_DACKN_HARDWARE_RESULT_2026-12-15.md), [isolated Y](J6_D08Y_ISOLATED_RESULT_2026-12-15.md). Intended DACKS source b6559a8, Sara baseline 0a79188 and local two-selector patch; full actual local SHA/ELF digest not supplied. Runtime confirms J6/node6 1Mbps TX21 RX22, default sample, fence0 retry0, self_test1 loopback0 normal_ack_qualification0. No independent electrical measurements, exact power history or fixture evidence supplied. J4/J5 remain separate.

## Raw terminal evidence
```text
DACKS_ENTRY,PASS,hb_state=05,hb_count=3
DACKS_MATCHED_REPLY,seq=1,dequeue_us=7493133,id=586,dlc=8,data=4364600060291A00
DACKS_READ,seq=1,start_us=7483113,return_us=7483557,tx_ok=1,matched=1,other_sdo=0,rx_error=0,unexpected=0
DACKS_READ,seq=2,start_us=7603085,return_us=7603277,tx_ok=0,matched=0,other_sdo=0,rx_error=0,unexpected=0
DACKS_END,attempted=2,valid=1,failed_tx=1,reply_after_failed=0,reason=TX_FAILED_OBSERVATION_COMPLETE
State: 0
TEC: 8
REC: 0
Bus errors: 1
RX drops: 0
TX blocked: YES
TWAI_DIAG,attempts=2,successes=1,failure=TX_CALLBACK_FAILED,callback_drops=0,error_events=1,error_trace_drops=0,tx_queue_free=4
TWAI_LAST_TX,id=606,dlc=8,data=4064600000000000,submit_rc=ESP_OK(0x0),submit_us=7603088,submit_return_us=7603099,callback_received=1,callback_success=0,frame_matches=1,callback_us=7603253,wait_return_us=7603276
TWAI_BUS_ERROR,t_us=7603237,flags=0x00000002,arb_lost=0,bit_err=1,form_err=0,stuff_err=0,ack_err=0
No further application TX. ACK-independent diagnostic only; no normal ACK qualification or motion release.
I (7967) main_task: Returned from app_main()
```

Entry PASS, 1/222 workload incomplete, strict FAIL. Second request submit accepted, bit error 152us after application start, matching failed callback168us after start, return192us. No matching response observed in 50ms, no RX or callback loss reported. First position payload 0x001A2960 =1714528, not calibrated position or motion proof. No application retry. DACKN ACK event149us after start; similar software times do not identify frame segment, bit or origin. D08-Y 12000/12000 isolated self reception clean. DACKS failure with ACK not required refutes ACK bypass as sufficient workaround, not proof of two different root causes or motor defect. Bit monitoring can detect mismatch or error signaling; event class alone cannot distinguish signal integrity, peer error flag, timing, driver/peripheral or transceiver. No observed normal ACK or self-test replies after failed TX in either single trial. No fault rate estimate from first-fault stopped trials.

## Decision and proposed next discriminator
No more unchanged ACK-mode retries or bypass expansion. Before another physical run, inspect exact installed ESP-IDF6.1.1 TWAI LL/HAL/driver sources for Error Code Capture (ECC) handling. ESP32 hardware records error type, direction and frame segment; public SDK flags currently logged are coarser. See [Espressif TWAI guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/twai.html) and [ESP32 TRM](https://documentation.espressif.com/esp32_technical_reference_manual_en.pdf), ECC chapter; [upstream twai_ll.h](https://github.com/espressif/esp-idf/blob/master/components/esp_hal_twai/esp32/include/hal/twai_ll.h) is not evidence of installed exact revision. Read-only local Select-String search in components/esp_hal_twai and esp_driver_twai for error_code_capture, get_err_reason, ECC, error flags, callback; inspect paths/context. Do not independently read capture register from application callback before verifying read/clear and ISR ownership semantics; avoid modifying installed SDK or production backend blindly. If possible, plan isolated diagnostic-only instrumented SDK build capturing existing raw ECC value once in driver, with no extra ISR UART printing; validate first on isolated known no-ACK D08-X then review connected test. Not implemented or authorized yet. Alternative: timestamp-correlated RX diagnostic and concrete transceiver identification, power-off connector/reference/termination check; cross-motor comparison only with operator agreement if no further discriminating evidence available. D08-O blocked by second ESP32 unavailable. Continue offline per-joint regression adaptation in parallel as appropriate; no powered regression continuation through unresolved transport fault, no state writes, heartbeat restoration, CH14P or motion. No extra hardware assumed.
