# D01A-P corrected setup post-configuration

D01A-P post-configuration corrected setup repeat PASS within receive-only scope, 2026-12-12. Vendor disconnected, ESP32 reconnected per operator correction; same ELF acc7a6076, ESP-IDF6.1.1. Final completed 5s capture (earlier aborted boot/menu output excluded): 150 frames total, 704 heartbeat05 x50, gap99996–100000us; 384 x50 DLC8, 184 x50 DLC6, last status bytes1404 consistent0414. Zero TEC/REC/bus errors/RX drops/callback drops/error trace drops, TX not blocked, zero application TX. Heartbeat measured approximately100ms independently confirms live producer interval behavior; consumer timeout/RPDO4 independent readback pending, raw vendor write ACK and persistence unverified. Active controller still ACKs received traffic; outgoing application TX reliability not tested. Prior invalid setup results retained as invalid. Authoritative remote tip 891538bf6f6da3e8d0c246e3ff18e2448ec91613, D03 blob 46aa7b72bf52d3a012a16c2bfb2d71a92ea4af9c, D02 blob 669674baf91aa83f78f8578e9460735519054b7a, backend 66042cdeefe2a35d018ab251c0a3dca652cee07f. Exact locally tested Git revisions not supplied. Next D03 cold read-only subset, no power cycle, then D02 only after clean readback and baseline review. No firmware modifications.

```text
TRAFFIC,id,count,dlc_mask,first_us,last_us,min_gap_us,max_gap_us,last_data
TRAFFIC,704,50,002,6613098,11513094,99996,100000,05
TRAFFIC,384,50,100,6643094,11533094,90001,100000,95F0260000000000
TRAFFIC,184,50,040,6643100,11543094,99994,100000,94F026001404
State: 0
TEC: 0
REC: 0
Bus errors: 0
RX drops: 0
TX blocked: NO
TWAI_DIAG,attempts=0,successes=0,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=4
D01A P: CAPTURE COMPLETE; inspect counters; no application TX
```
