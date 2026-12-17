# CAN physical analyzer (second ESP32)

Independent input-only RMT pulse acquisition. Flash ONLY the second classic ESP32. GPIO32 observes the first ESP32 GPIO21/TXD, GPIO33 observes GPIO22/RXD, common logic ground. Make connections deenergized. 3.3 V logic only; never connect CANH/CANL/5 V directly to GPIO. No transceiver or CAN transmitter on analyzer. Keep motor independently torque inhibited, rated supply, cutoff, sole active ESP32 CAN controller and USB-CAN adapter disconnected.

Two independent 40 MHz RMT channels (nominal 25 ns ticks), 192 symbols per channel, 50 ns glitch threshold, 12 us idle termination. No DMA or continuous capture guarantee on original ESP32. RMT ISR re-arms each input independently; gaps, truncation (including hardware overflow not fully exposed by the SDK), end-marker omissions and interrupt timestamp uncertainty are possible. Not an oscilloscope; no analog waveform or proof of sample point. Do not use on saturated vendor polling yet. Validate with successful and failed slow normal-ACK SDO reads.

From this directory in ESP-IDF PowerShell, substitute the VERIFIED analyzer COM port (not the primary controller):

```powershell
idf.py -B D:/b/can_phys -p COMX build flash
```

Then in terminal A, Python with pyserial available:

```powershell
python capture.py COMX --seconds 75 --out j6_rmt_01.log
```

After CAPTURING, run the already-built primary modern comparison in terminal B and enter r once. Do not flash the analyzer with the comparison image. Capture stops after selected interval; raw file is created only at explicit --out path, refuses overwrite. Upload raw log and primary END/STATUS. If no pulse records, check board/port and firmware stats before continuing.

```powershell
python decode.py --selftest
python decode.py j6_rmt_01.log
```

Decoder screens CRC-valid standard CAN frames for target ID 606. Independently reconstructed channels, no sequence-based alignment or inferred missing tail bits. A recessive RXD ACK slot is evidence only for an intact, correctly correlated frame. Compare counts with primary transmitted attempts, include first failed request and successful controls; if missing or ambiguous, do not claim a cause. No SDK or Studio changes. Build and hardware validation pending.

Compatibility: the installed v6.1 SDK does not expose rmt_get_channel_resolution. The analyzer banner reports requested resolution, not independently measured effective clock. Validate pulse timing against known CAN traffic.
