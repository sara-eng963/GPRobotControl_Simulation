# CAN Characterization — independent diagnostic candidate

Baseline inspected: hardware/esp32-bringup cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c. This standalone project does not compile or edit the shared motor testing project. CH01 is initially locked to J6/node 6, 1 Mbit/s, GPIO21/22, ESP-IDF 6.1.1.

**Status: source candidate only; ESP-IDF build, driver recovery behavior, and hardware validation pending. Review before execution. No motion authorization.**

Only two expedited upload requests are generated: 6064:00 and 6041:00. No writes, PDO commands, NMT, SYNC, controller heartbeat, or automatic bus-off recovery. The expected stationary statusword is 0414 and heartbeat state 05. Other states stop. Independent physical torque inhibition, independently verified stop, correct supply, secured unloaded fixture, isolated motor, unique node and correct termination are mandatory; an operator key does not prove these conditions.

Single-shot TX, one outstanding frame, up to three attempts. Only positively identified isolated ACK errors are eligible: matching failed completion, exactly one new error and raw bus count, TEC +8, zero REC and drops, active state and empty TX queue. Stop on the fifth ACK error in a run, TEC >24, any other fault, invalid SDO, alarm/status change, stale heartbeat or ambiguous callback. Do not reset counters or reinitialize transport to continue. After failed TX, observe a 70 ms quiet SDO window (50 ms nominal response window plus 20 ms guard). Any SDO observed in that window stops the run. CANopen expedited SDO has no transaction sequence number: an exceptionally delayed identical reply beyond the guard cannot be distinguished. The guard is a diagnostic assumption, not proof of freshness. Do not reuse values for production control. No retries on reply timeout. Log all attempts and separate strict reliability from data acquisition.

Initial run is 20 alternating reads. Extended runs and other objects intentionally not enabled until the initial trial and recovery policy are reviewed. A successful read is committed only after the response window passes without duplicate/unexpected SDO. A nominal 100 ms interval is measured after each completed logical read; therefore it is slower than D02 and not a rate-matched comparison. Software-observed times are not wire timestamps. On exit no further application TX occurs, but the enabled controller may still acknowledge incoming traffic. Do not use reset as automatic recovery.

## Build (ESP-IDF PowerShell from repository root)
```powershell
cd Firmware/ESP32/Tests/CAN_Characterization
idf.py set-target esp32
idf.py build
```
Review build output and independent prerequisites before `idf.py -p COM3 flash monitor`. Enter r once after confirming safeguards. Capture full output including CH_READY, CH_ATTEMPT, CH_ERROR, CH_HEALTH, CH_READ, CH_SUMMARY and all stop messages. Stop and review after any outcome.

## Host policy checks
```sh
cc -std=c11 -Wall -Wextra -Werror tests/test_policy.c -o /tmp/ch_policy_test
/tmp/ch_policy_test
```
These check pure policy predicates only; they do not test ISR timing, queue races, driver semantics, real ACK recovery or stale response handling on hardware.

## Paired workbench update
See [PAIRED_TESTS.md](PAIRED_TESTS.md) for current menu and runbook; it supersedes the original single CH01 menu and pacing. The old hardware-tested CH01 source is preserved at d028cc57a2a71e0ae840ca5cb648345ca4c07adb. The generalized candidate is not yet ESP-IDF compiled or hardware validated.
