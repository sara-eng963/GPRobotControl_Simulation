# CAN communication investigation — 15 December 2026

**Finding: the intermittent fault is real, but the available evidence does not establish one root cause.** The strongest remaining explanations concern the external CAN signal path and its timing interaction with the ESP32/motor interfaces. ESP32 driver lifecycle defects are a separate credible concern. There is not enough evidence to declare the motor defective, the ESP32 defective, or a permanent correction validated.

The disconnected CAN link explains the period of silence. Reconnecting it restored reception; it did **not** eliminate subsequent active ACK and bit failures. This distinction is essential when choosing the next investigation.

## Read this package

| File | Purpose |
|---|---|
| [experiment_matrix.csv](experiment_matrix.csv) | Historical observations, setup/unknowns, request/error/counter fields, source passages and immutable repository references. Includes blocked attempts and grouped campaigns; row count is not a physical-run count. |
| [source_comparison.md](source_comparison.md) | Actual successful/failed execution paths, SDK findings, timing calculation, timestamp limits and 500 Hz budget. |
| [hypotheses_and_next_steps.md](hypotheses_and_next_steps.md) | Ranked explanations, discriminating measurements, minimum conditional sequence, proposed corrections and qualification gates. |
| [regression_coverage.md](regression_coverage.md) | All 132 entries in Sara's four batches, assessed separately for J6. |
| [regression_coverage.csv](regression_coverage.csv) | Original inventory fields preserved alongside assessment, references and next gate. |
| [evidence_access.md](evidence_access.md) | Accessible sources, saved terminal cross-checks, duplicate treatment and missing Windows artifacts. |
| [evidence_catalog.json](evidence_catalog.json) | Hashes of repository evidence copies at the inspected revisions. These are not hashes of missing original serial files. |
| [validation.md](validation.md) | What was checked during this investigation and what was not executed. |

## What the strongest results actually show

| J6 observation | Verified result | What it narrows / what remains open |
|---|---|---|
| Repaired-link D04E | 2,522 frames/120 s: 120 heartbeats, 2,402 PDOs, zero reported errors | Receive path operated in that window. This normal-mode application-RX-only test can still send hardware ACKs. It does not prove the motor reliably acknowledges ESP requests. |
| Postrepair D02 | Unfenced 4/5; fenced 32/33; requested 750 fenced 24/25, all ending in ACK failure | Repair, fence and those timing settings did not eliminate intermittent failure. Different run lengths do not establish an improvement. |
| Postrepair status-only | 7/8, ending in bit error | Alternating requests and position reads are unnecessary for a transmit fault. Not evidence that status-only ACK errors were observed in this particular run. |
| DECC connected | 41/42, ECC D9: TX / ACK_SLOT, reset_requested 0 | ESP hardware did not detect ACK at its expected slot. This does not reveal the voltage on the bus or the motor's receive decision. |
| DECC isolated | Deliberate no-peer failure, same D9, TEC8 | Validates that the diagnostic classifies one expected no-ACK event. Identical classifications do not prove identical electrical causes. |
| ACK bypass DACKS | 1/2, bit error despite ACK requirement disabled | ACK bypass is insufficient and must not become a production workaround. |
| Isolated self-reception | 12,000/12,000, no errors | Exercises local self-test TX/RX. It removes external ACK dependence, motor interface and external incoming traffic together, so it cannot distinguish those variables. |
| PRE-OP restoration | 36/36 first-attempt reads plus one separately acknowledged write/readback, zero errors | A real successful configuration operation, directly corroborated by the saved terminal capture. No proof of sustained reliability. |
| DPROD | 17/17 clean; startup 10/11, heartbeat 1000ms instead of 100ms | Same low-level backend as D02, different request/polling path. A short clean sample is not a driver fix. The startup mismatch is configuration, not an explanation for ACK_SLOT faults. |
| D06-c and final D04 | 1/2 and 4/5 respectively, ACK failures during setup | The original strict runs collected no stationary reference samples and no final freshness observation. A separate late recovery attempt is described below. Failed reads were controlword 6040 and map count 1A03, further weakening object-specific explanations. |
| Offline host / ESP32 | Four host scripts; eight firmware cases /144 internal criteria reported PASS | Software-only scope. These do not qualify the physical CAN link or motion. |

Sources: dedicated result records in the parent directory, individually linked in the CSV. DPROD's clean-transport, mapping and full-assessment documents describe **one** run; restoration evidence is likewise counted once.

## New findings from source analysis

1. **“Default” versus 75% was not necessarily a timing change.** The official ESP-IDF6.1.1 helper chooses 750 permill at 1Mbit/s. A host calculation using that exact helper and the ESP32's 80MHz source assumption gives identical timing for requests 0 and 750. The historical installed timing-helper bytes and actual controller registers remain unverified. See the conditional calculation below and [source comparison](source_comparison.md).
2. **Requested 87.5% can become 85%, while SJW also changes.** Under the same calculation,800 realizes 80%,875 realizes 85%; SJW changes from 2 to 1 time quantum. Historical sample-point banners record a request, not a measurement. The earlier sweep also changed synchronization tolerance.
3. **The inspected local SDK export and official driver both call the TX callback before clearing their current-frame pointer.** That is relevant to ownership/race analysis, but not proof that it caused a captured ACK fault. A frame pointer matching a static descriptor is not a unique transaction token.
4. **An upstream TX/ISR handoff race remains a production investigation item.** Issue 19068 describes a stuck pipeline without bus-error counters, unlike J6's ACK/TEC8 traces. Related PR19375 was open when checked; its hardware validation was not established. Applying it blindly would not constitute a justified ACK correction. [Espressif issue 19068](https://github.com/espressif/esp-idf/issues/19068), [PR19375](https://github.com/espressif/esp-idf/pull/19375).
5. **The local HAL provenance is stronger than only a version banner.** Official 6.1.1 `twai_hal_v1.c` SHA256 is exactly `229465dec2a2c8e9a38dc8c6ffd9bed1f588ce6598df46d3d71a34d767f03c86`, matching the recorded original HAL hash used for the diagnostic overlay. This verifies that one recorded component matches the release, not the whole installed SDK or each tested ELF.

## Most useful next decision

First complete the missing evidence/physical-design record without sending motor commands. The operator has now confirmed **SN65HVD230 module,3.3V, disconnected CAN link reconnected**. The Rs wiring, actual termination layout, cable/stubs, isolated motor-side reference and measured voltages still need an auditable record.

If that exposes a concrete defect, correct it deenergized and validate that exact change under a separately authorized inhibited diagnostic. If the documented checks are sound, the next powered test should add **independent observation of a failed frame**, not another unchanged D02 trial. A borrowed scope measuring bus and localTX/RX can distinguish causes that existing ECC and serial counters cannot. A second normal-mode peer is a useful conditional alternative, with narrower conclusions. Equipment and acceptance criteria are in [the diagnostic sequence](hypotheses_and_next_steps.md).

## What is still needed for production

The ACK investigation is **not the only remaining work**. J6 still lacks complete original commissioning/watchdog acceptance, a normal external-peer transport disposition, calibrated direction/zero/scales/limits, instrumented stopping/restart evidence, single-axis moving 2ms position qualification and physical six-axis qualification. The 132-row coverage matrix makes those gaps explicit.

The six-axis PDO schedule appears physically possible at 1Mbit/s under its assumed frame set; that is a feasibility calculation, not acceptance. Slow SDO acquisition, diagnostic recovery guards, synthetic scheduling and nominal J2 stress results cannot substitute for it.

## Boundaries

Inspected `testing/j4` at `e42e71268bf3dff6aadf4b08d874a450755216ce`; Sara inventory/source pinned to `0a7918807e034129e9f0c3e9170582d4cfef2864`, irrespective of later branch changes. Only new documentation/data files were created here. No firmware, original results, motor parameter, installed SDK, Sara branch or main change; no flash, serial connection, NMT, heartbeat, target, SYNC or motor experiment was performed.

Some original Windows directories and full session/binary metadata are unavailable in this cloud workspace. Saved terminal uploads partially close that gap; they do not replace those directories or independent electrical/physical measurements. Exact limits are recorded in [evidence_access.md](evidence_access.md).

Before saving, the two later stationary-recovery candidate/build records at1b24c41 were reviewed and preserved. They contain no new physical acquisition result. See evidence_access.md.

## Late stationary-recovery evidence

The separate result recorded atbb9bdd2 collected7/16 complete stationary samples (45 valid uploads,46 logical requests,50 TX attempts, three recovered reads), then stopped on the fifth ACK error; TEC16/REC0, no drops. Visible sample spacing was about550 ms. This is useful partial raw-position evidence, not a completed original D06-c, calibration, root-cause correction or500 Hz qualification. No such test was initiated by this investigation. The original strictFAIL is retained, and the new result is a separate matrix row.
