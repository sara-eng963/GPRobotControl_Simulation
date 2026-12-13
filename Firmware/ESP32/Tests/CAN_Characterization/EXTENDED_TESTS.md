# Extended J6 diagnostics — candidate, not production firmware

Baseline ACK-only source retained in commit 461aa868fc7b80cd9554886821c9f2a0893f1378; menu 1–9 retain ACK-only policy. New choices b/t/d/s/v are one per boot. Shared branch cbe733b164a70cb8f66f78c61a1e0d7a276f5b6c unchanged. All TX remains allowlisted SDO uploads only; no writes, RPDO, SYNC, NMT or controller heartbeat. Isolated node6, 1 Mbit/s, verified supply/termination, independently verified physical torque inhibition and independent stop, vendor adapter disconnected. Revalidate after power cycle. No motion authorization.

| Input | Experiment | Expected scope |
|---|---|---|
| b | CH07 | 20 alternating reads; one eligible pure bit-error recovery per run |
| t | CH08 | 5 exact baseline reads, one fixed invalid identity subindex probe, 5 matching reads |
| d | CH09 | 222 reads, same D02 confirmation gate |
| s | CH10-S | original snapshot with bit candidate; stops at silent register |
| v | CH10-V | original feedback sweep with bit candidate |

CH07/09/10: one pure 0x02 bit error only, first attempt, TEC 0→8, REC0, error-active, exactly one matching failure callback/event and bus counter increment, no drops, free queue, aggregate error budget unchanged. Same 70ms guard rejects any orphan reply, same logical deadline; no further retry after bit retry failure. Strict transport FAIL even if recovered. No claim of physical cause or 2ms applicability. CH08 deliberately retains ACK-only baseline for normal reads; fixed 1018:05 probe has no retry, 250ms response window and 250ms quarantine with continuing operational heartbeat. Exact mode1, CW2, SW0414, alarm0, vendor331 before/after. Any unexpected reply (including valid abort) stops and is not classified as silence. Late replies beyond quarantine remain a limitation. Required or other optional register timeouts still stop; no silent object treated as supported/unsupported. Unlike J2 original recovery mode7 PRE-OP, J6 current observed baseline mode1 operational. This adaptation is not a matched state comparison.

Build locally before flash. Run b first with evidence label J6-CH01-A, result PASS (acquisition only; strict FAIL recorded), then stop and review. CH08 is separate and must not be run without review. New policy tests in tests/test_extended_policy.c. ESP-IDF compilation and physical verification pending; no runtime claims.

## CH11-P — paired D03 preflight

Original J6-D03-P failed at current read 6078 after 8/14 valid; actual position 1714505, target0. Select `p`, evidence `J6-D03-P`, result `FAIL`, then `r` only after the same independent physical torque inhibition and stop checks. Fixed original 14-read order, 3.5s total initial passive window, original raw width expectations. ACK-only existing policy (no bit candidate), unchanged error budget and stop-on-timeout. Existing operational heartbeat/CW/SW/alarm/node guards and observation timing differ from original. CH11_PREFLIGHT emits observed actual/target raw values even if later read fails. Equal or unequal does not grant motion authorization. No D05 execution, downloads, NMT, RPDO, SYNC or enable. Source review only, ESP-IDF build and hardware verification pending. Original audit recorded at a48b257191c7191dc376bf98dc24698d0de9ebb3.
