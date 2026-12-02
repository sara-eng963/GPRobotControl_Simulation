/* Benchmark-only bounded per-cycle evidence; no production allocation changes. */
#include "application.h"
#include <limits.h>
volatile uint32_t membench_stress[MB_STRESS_WORDS] = {
    [MS_MAGIC]=0x5354524D, [MS_VERSION]=1, [MS_REQUESTED]=MEMBENCH_REPETITIONS,
    [MS_STORAGE_CAP]=MEMBENCH_STORAGE_SAMPLES, [MS_FAULT_MODE]=MEMBENCH_FAULT_MODE,
    [MS_GUARD]=MB_STRESS_GUARD, [MB_STRESS_WORDS-1]=MB_STRESS_GUARD
};
extern volatile uint32_t membench_phases[404];
_Static_assert(MEMBENCH_REPETITIONS>=2 && MEMBENCH_REPETITIONS<=MB_STRESS_CYCLES,"cycle evidence bounds");
static const unsigned counters[6]={MB_VALIDATIONS,MB_STORAGE_WRITES,MB_STORAGE_COMMITS,
                                  MB_PLAYBACKS,MB_PLAYBACK_SAMPLES,MB_SKIPPED_PLAYBACK_SAMPLES};
void mb_stress_cycle_begin(unsigned cycle)
{
    MB_ASSERT(cycle<MB_STRESS_CYCLES);
    volatile uint32_t *r=&membench_stress[20+cycle*48];
    r[0]=xTaskGetTickCount(); r[2]=xPortGetFreeHeapSize();
    r[11]=membench_stress[MS_GENERATED];
    r[12]=(uint32_t)mb_c_heap_current;
    for(unsigned i=0;i<6;i++) r[5+i]=membench_application[counters[i]];
    mb_stress_guards();
}
void mb_stress_cycle_end(unsigned cycle,uint32_t samples)
{
    MB_ASSERT(cycle==membench_stress[MS_COMPLETED] && cycle<MB_STRESS_CYCLES);
    membench_checkpoint(MP_PAUSE);
    volatile uint32_t *r=&membench_stress[20+cycle*48];
    r[1]=xTaskGetTickCount(); r[3]=xPortGetFreeHeapSize();
    r[4]=xPortGetMinimumEverFreeHeapSize();
    for(unsigned i=0;i<6;i++) r[5+i]=membench_application[counters[i]]-r[5+i];
    r[11]=membench_stress[MS_GENERATED]-r[11];
    MB_ASSERT(r[11]==samples && r[6]==samples && r[5]==1 && r[7]==1);
    r[13]=(uint32_t)mb_c_heap_current;
    r[14]=membench_phases[4+MP_PAUSE*40+6];
    r[15]=membench_phases[4+MP_PAUSE*40+7];
    for(unsigned i=0;i<32;i++) r[16+i]=membench_phases[4+MP_PAUSE*40+8+i];
    MB_ASSERT(r[2]==r[3] && r[3]==membench_application[MB_HEAP_AT_START]);
    MB_ASSERT(r[12]==r[13] && r[14]==0 && r[15]==0);
    mb_stress_guards();
    membench_stress[MS_COMPLETED]=cycle+1;
}
void mb_fault_finish(uint32_t state,uint32_t code)
{
    mb_stress_guards();
    membench_checkpoint(MP_FAULT);
    membench_stress[MS_OBSERVE_TICK]=xTaskGetTickCount();
    membench_stress[MS_STATE]=state; membench_stress[MS_FAULT]=code;
    membench_stress[MS_CHECKS]=1; /* only after scenario's production behavior assertions */
    membench_application[MB_STATUS]=1;
    for(;;) vTaskDelay(100);
}
