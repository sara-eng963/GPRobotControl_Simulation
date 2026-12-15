# J6 DECC build result — 2026-12-15

Related [preparation](J6_DECC_PREPARATION_RESULT_2026-12-15.md), [implementation plan](J6_DECC_IMPLEMENTATION_PLAN_2026-12-15.md). Operator supplied full final build excerpt and compile database verification.

## Evidence
```text
[1044/1044] ...build_ecc_j6_offline/ESP32_Motor_Testing.bin
ESP32_Motor_Testing.bin binary size 0x2bbf0 bytes. Smallest app partition is 0x100000 bytes. 0xd4410 bytes (83%) free.
Project build complete.
C:\GradProject\Motor Testing\Firmware\Sara_Motor_Regression\Firmware\ESP32\Tests\ESP32_Motor_Testing\ecc_sdk_overlay\esp_hal_twai\twai_hal_v1.c
ESP32_Motor_Testing.bin 179184 12/15/2026 10:54:07 AM
```

Build/link PASS and selected copied HAL verified using foreach over ConvertFrom-Json result. Earlier Select-Object ExpandProperty failed due to array handling, not compiler failure. Bootloader 0x6530 bytes, 10% free. Windows object-path warning and Kconfig notifications present but build completed. No warning-free claim. Actual full ELF SHA256 and disassembly/IRAM verification not supplied; no hardware validation yet. Installed SDK untouched per preparation design; no independent post-copy SDK hash check. 

## Next gate: isolated negative control only
All actuators powered OFF and CAN physically disconnected, sole ESP32/transceiver on correctly terminated isolated bus. Flash dedicated build_ecc_j6_offline on COM3, check DECC normal ACK banner; authorize X + Enter once only under isolated conditions. Expected single failed request, matching TX callback and ACK error flag 0x10, TEC8, ECC valid 0xD9 (OTHER=3, TX=0, ACK_SLOT=25), reset_requested=0, arb=0; one captured event and no overflow expected. Actual log determines outcome; unexpected or ambiguous result blocks connected R. No automatic rerun, no writes, no motion, no motor reattachment until review. Record full terminal evidence. Diagnostic instrumentation may alter ISR timing and is not production-qualified. Capture snapshot and backend summary may differ if new events occur between prints; review correlation. No claim of unique physical root cause.
