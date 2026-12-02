#include "HMI/hmi_app.h"

#include <sys/resource.h>

int main(void)
{
    /*
     * The HMI is soft real-time only. Give the FreeRTOS control runtime and
     * CAN simulation priority over GUI redraw work when running in WSL.
     * Raising the nice value is permitted for an unprivileged process.
     */
    (void)setpriority(PRIO_PROCESS, 0, 15);

    return hmi_app_run();
}
