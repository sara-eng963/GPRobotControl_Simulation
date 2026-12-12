#ifndef D2D_STREAM_H
#define D2D_STREAM_H
#include <stdbool.h>
void d2d_run(unsigned test);
void d2d_simulate(void);
void d2d_simulate_heartbeat(void);
void d2d_simulate_trajectory(void);
void d2d_realtime_dryrun(void);
void d2d_hil_controller(bool fault);
void d2d_hil_peer(void);
#endif
