#ifndef MB_PHASE_MEMORY_H
#define MB_PHASE_MEMORY_H
/* Lifetime fill patterns are never reset. All stack values are cumulative. */
enum { MP_STARTUP, MP_IDLE, MP_TEACH, MP_IK, MP_VALIDATE, MP_STORAGE,
       MP_PLAYBACK, MP_PAUSE, MP_CAPACITY, MP_FAULT, MP_COUNT };
void membench_checkpoint(unsigned phase);
#endif
