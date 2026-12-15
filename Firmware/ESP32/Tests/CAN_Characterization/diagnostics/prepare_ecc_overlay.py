"""Prepare a separate, diagnostic-only ESP32 HAL overlay. No installed SDK edits."""
import argparse
import hashlib
import shutil
from pathlib import Path

def replace_once(text, old, new):
    if text.count(old) != 1:
        raise SystemExit("Unexpected source layout; no patch applied: " + old)
    return text.replace(old, new, 1)

p = argparse.ArgumentParser()
p.add_argument("--sdk", required=True, type=Path)
p.add_argument("--project", required=True, type=Path)
a = p.parse_args()
source = a.sdk / "components" / "esp_hal_twai"
original = source / "twai_hal_v1.c"
target = a.project / "ecc_sdk_overlay" / "esp_hal_twai"
main = a.project / "main" / "CMakeLists.txt"
if target.exists():
    raise SystemExit("Overlay already exists; preserve it for review.")
if not (a.project / "main" / "DECC.c").is_file():
    raise SystemExit("DECC.c missing.")
data = original.read_bytes()
text = data.decode("utf-8").replace("\r\n", "\n")
text = replace_once(text,
    "uint32_t twai_hal_get_events(twai_hal_context_t *hal_ctx)\n{",
    """/* Diagnostic only: one ESP32 controller, single ISR producer.
 * First 32 events immutable after release publication. No ISR logging. */
static uint32_t ecc_diag_records[32];
static uint32_t ecc_diag_total;
uint32_t twai_ecc_diag_snapshot(uint32_t *out, uint32_t capacity)
{
    uint32_t n = __atomic_load_n(&ecc_diag_total, __ATOMIC_ACQUIRE);
    uint32_t k = n < 32U ? n : 32U;
    if (k > capacity) k = capacity;
    for (uint32_t i = 0; i < k; ++i) out[i] = ecc_diag_records[i];
    return n;
}

uint32_t twai_hal_get_events(twai_hal_context_t *hal_ctx)
{
    uint32_t diag = 0;""")
text = replace_once(text,
    "twai_ll_parse_err_code_cap(hal_ctx->dev, &type, &dir, &seg);    //Decode error interrupt",
    """twai_ll_parse_err_code_cap(hal_ctx->dev, &type, &dir, &seg);    //Decode error interrupt
        diag = (1U << 8) | (((uint32_t)type & 3U) << 6) |
               (((uint32_t)dir & 1U) << 5) | ((uint32_t)seg & 31U);""")
text = replace_once(text,
    "    return events;\n}\n\n#if TWAI_LL_HAS_RX_FRAME_ISSUE || TWAI_LL_HAS_RX_FIFO_ISSUE\nbool twai_hal_is_hw_busy",
    """    if (events & TWAI_HAL_EVENT_NEED_PERIPH_RESET) diag |= 1U << 9;
    if (events & TWAI_HAL_EVENT_ARB_LOST) diag |= 1U << 10;
    if (diag) {
        uint32_t i = __atomic_load_n(&ecc_diag_total, __ATOMIC_RELAXED);
        if (i < 32U) ecc_diag_records[i] = diag;
        __atomic_store_n(&ecc_diag_total, i + 1U, __ATOMIC_RELEASE);
    }
    return events;
}

#if TWAI_LL_HAS_RX_FRAME_ISSUE || TWAI_LL_HAS_RX_FIFO_ISSUE
bool twai_hal_is_hw_busy""")
cmake = main.read_text(encoding="utf-8")
if 'STREQUAL "DECC"' in cmake:
    raise SystemExit("DECC selector already exists; review before proceeding.")
cmake = replace_once(cmake,
    'elseif("${TEST}" STREQUAL "DACKN")',
    'elseif("${TEST}" STREQUAL "DECC")\n    set(TEST_SRCS "DECC.c")\nelseif("${TEST}" STREQUAL "DACKN")')
shutil.copytree(source, target)
patched = target / original.name
patched.write_text(text, encoding="utf-8", newline="\n")
main.write_text(cmake, encoding="utf-8", newline="\n")
print("Original HAL SHA256:", hashlib.sha256(data).hexdigest())
print("Patched HAL SHA256:", hashlib.sha256(patched.read_bytes()).hexdigest())
print("Overlay:", target)
print("Installed SDK unchanged. Build only; verify selected component source in compile_commands.json.")
