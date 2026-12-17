# Tiva C — J6 CAN characterization V2

Standalone native CAN0 diagnostic for TM4C123GH6PM with SN65HVD230. No Studio changes. No writes to the motor, NMT, SYNC, enable or motion.

## Run

Close the existing serial monitor. Pull the current branch, run build.ps1 and flash.ps1 (GUI helper copies the new binary path). Program j6_can.bin at offset 0 with verify/reset. Launch with Windows PowerShell:

    powershell -NoProfile -STA -ExecutionPolicy Bypass -File .\gui.ps1

No Python or additional packages. Select COM5, Connect; expect READY,V=2,CAN_DISABLED (reset Tiva if necessary). Verify independent physical torque inhibition, independent cutoff, sole active CAN controller and wiring, then check the confirmation and Run all or Run selected. Default 100 repeated reads per configuration, adjustable 1–222. Copy report copies summary and trace together. Stop sends !. No automatic start on connect/reset. Disconnect after the firmware reports CAN disabled. If serial fails, maintain physical inhibition; firmware tests are bounded and no further trials are issued.

## Wiring

Existing PB5 CAN0TX -> TXD, PB4 CAN0RX <- RXD, 3.3 V and common GND, CANH/L to matching motor terminals. Do not change live wiring. Preserve two end terminations (~60 ohms measured deenergized). Other controllers disconnected.

## Profiles

All at 1 Mbps (16 MHz, 16 tq, prescaler 1). Baseline 81.25%, SJW1, 8-byte upload, 100 ms minimum start-to-start spacing, single-shot. Compare 62.5/68.75/75/87.5% sample point, SJW2/3 at 81.25%, SJW4 at 75% (compare profile 3), 20/5 ms gap, bounded automatic retry, and experimental 4-byte SDO upload. The last format is not assumed standards-compliant or supported by the motor. No changes to motor heartbeat settings.

Each profile resets only local CAN0 peripheral, checks timing readback and waits for heartbeat 5/127, then reads 6041:00 followed by N reads of 1016:01. Strict SDO matching; 50 ms response timeout, one outstanding request. Hardware retry profile stops on 3 observed ACK events in a request, TEC >=24, or no TXOK within 5 ms; polling cannot count every physical transmission and retransmission is not an exact attempt cap. All other profiles stop on first detected CAN error. An isolated transmitter bit error (LEC 4/5, peak and final TEC 8, REC 0) is an allowed failed profile; other non-ACK errors, invalid responses, heartbeat faults and operator cancellation stop the GUI queue. A failed trial is not a fix; compare actual exposure and repeat promising profiles. The GUI continues after a planned ACK/timeout/retry-limit or isolated transmitter bit-error result only after CAN_DISABLED and a new controller initialization.

Observed ACK events and recovered transactions are lower-bound indicators, not exact wire attempt counts. Read timing includes software polling and UART trace overhead; min/max actual request gaps are printed. A PASS with ACK events is not error-free. No motion qualification. Build and bench verification of V2 pending. Prior V1 run failed at seq22, documented in the existing investigation log.

## V3 embedded tests

Run all now executes profiles 12 (silent loopback with message RAM), 13 (silent loopback Basic Mode direct IF1/IF2), 0 (16 MHz external baseline), 14 (80 MHz PLL external baseline, prescaler 5, same nominal bit timing), 11 (DLC4 vendor-style). Each can be selected separately. V3 READY required. Both loopbacks check exact alternating read-only SDO payloads with TX held recessive by hardware; they do not verify external CAN ACK or motor. Basic Mode is restricted to silent loopback until its direct-buffer behavior is verified on this silicon; no live Basic Mode or vendor monitoring in this revision. Clock report is register-derived, not independently measured. Timer and UART scale with system clock. Raw first observed error/counter change captured before software status clearing; sequential register reads not atomic, IF1 staging registers not wire evidence. No claim of lossless error capture. Prior timing profiles remain available. Run all stops on unexpected faults including self-test failure. No motion. TI datasheet chapter 17 sections 17.3.13.3/4, CANSTS, CANIF1/2; https://www.ti.com/lit/ds/symlink/tm4c123gh6pm.pdf . V3 build and bench results pending.
