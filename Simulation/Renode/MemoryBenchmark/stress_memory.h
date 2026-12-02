#ifndef MEMBENCH_STRESS_MEMORY_H
#define MEMBENCH_STRESS_MEMORY_H
#include <stdint.h>
#ifndef MEMBENCH_REPETITIONS
#define MEMBENCH_REPETITIONS 2U
#endif
#ifndef MEMBENCH_STORAGE_SAMPLES
#define MEMBENCH_STORAGE_SAMPLES 10000U
#endif
#ifndef MEMBENCH_FAULT_MODE
#define MEMBENCH_FAULT_MODE 0U
#endif
/* Wire v1: 20 header words, 32 cycle records of 16 counters + 32 lifetime
 * HWM words, ten 16-word co-observed tuples, six independent maxima, guard.
 * All storage is benchmark-only; unused cycle/phase records are not evidence. */
#define MB_STRESS_CYCLES 32U
#define MB_STRESS_WORDS (20U + MB_STRESS_CYCLES*48U + 10U*16U + 6U + 1U)
#define MB_STRESS_GUARD UINT32_C(0xC01DF00D)
enum { MS_MAGIC, MS_VERSION, MS_REQUESTED, MS_COMPLETED, MS_STORAGE_CAP,
    MS_DRIVER_CAP, MS_SAMPLE_BYTES, MS_SLOT_BYTES, MS_FAULT_MODE,
    MS_INJECT_TICK, MS_OBSERVE_TICK, MS_STATE, MS_FAULT, MS_CHECKS,
    MS_OBSERVATIONS, MS_GUARD, MS_GENERATED, MS_FT_TIMEOUTS, MS_HEARTBEAT_DROPS, MS_FEEDBACK_DROPS };
enum { MF_NONE, MF_HEARTBEAT, MF_FEEDBACK, MF_FT_TIMEOUT, MF_STORAGE_WRITE, MF_IPC };
extern volatile uint32_t membench_stress[MB_STRESS_WORDS];
extern volatile int32_t mb_c_heap_current;
void mb_stress_cycle_begin(unsigned cycle);
void mb_stress_cycle_end(unsigned cycle, uint32_t samples);
void mb_stress_observe(void);
void mb_stress_guards(void);
void mb_arm_fault(unsigned mode);
void mb_fault_finish(uint32_t state, uint32_t code);
#endif
