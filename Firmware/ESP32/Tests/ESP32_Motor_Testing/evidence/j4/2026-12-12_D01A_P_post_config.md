# D01A-P post-configuration repeat

D01A-P post-configuration repeat: capture completed but motor traffic acceptance FAIL. Same ELF acc7a6076 as initial P, ESP-IDF6.1.1 COM3, flash hash verified. Five seconds zero frames (empty TRAFFIC table), TEC0 REC0 bus errors0 RX drops0 TX blocked NO, zero application TX attempts, no callback/error trace drops. Prior P 105 frames/5s (184=50,384=50,704=5). Confirms observed silence after vendor adapter exchange; no evidence of physical bus activity, configuration retention or root cause. Watchdog/state change possible but not proven; check motor supply, connection, transceiver reference and termination with bus deenergized as appropriate, then independent vendor readback using approved inhibited bench procedure. No further active ESP32 requests until traffic restored; no writes/save. Latest shared remote tip9eaf6d87741926f04d9ca9cb438118255ee68ff8, exact tested Git hashes absent. D02 post-config not run.

```text
TRAFFIC,id,count,dlc_mask,first_us,last_us,min_gap_us,max_gap_us,last_data
State: 0
TEC: 0
REC: 0
Bus errors: 0
RX drops: 0
TX blocked: NO
TWAI_DIAG,attempts=0,successes=0,failure=NONE,callback_drops=0,error_events=0,error_trace_drops=0,tx_queue_free=4
D01A P: CAPTURE COMPLETE; inspect counters; no application TX
```
