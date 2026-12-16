#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "esp32_platform.h"
#include "motor_service.h"
#include "studio_protocol.h"

#define COMMAND_QUEUE_DEPTH 4
/* Same core/priority allocation as the original DMODE7 regression.
 * Initialize TWAI and the timer from the actual CAN owner task. */
#define STUDIO_CAN_CORE 1
#define STUDIO_CAN_PRIORITY 18
#define STUDIO_UART_CORE 0
#define STUDIO_UART_PRIORITY 5
typedef struct { char text[64]; } StudioCommand;
static QueueHandle_t command_queue;
static atomic_bool queue_fault;
typedef struct { char text[160]; } StudioReply;
static QueueHandle_t reply_queue;
static bool enqueue_reply(const char *line)
{
    StudioReply r={0};
    size_t n=strlen(line);
    if(n>=sizeof r.text) return false;
    memcpy(r.text,line,n+1);
    if(xQueueSend(reply_queue,&r,0)==pdTRUE) return true;
    atomic_store(&queue_fault,true);
    return false;
}
static void serial_tx_task(void *unused)
{
    (void)unused;
    StudioReply r;
    for(;;) {
        if(xQueueReceive(reply_queue,&r,portMAX_DELAY)==pdTRUE) {
            puts(r.text);
            fflush(stdout);
        }
    }
}

/* UART input has one owner. It never touches CAN, motor state or stdout.
 * Queue entries own their bytes; no cross-task pointers into a line buffer. */
static void serial_rx_task(void *unused)
{
    (void)unused;
    setvbuf(stdin, NULL, _IONBF, 0);
    StudioCommand command = {0};
    size_t length = 0;
    bool overflow = false;
    for (;;) {
        for (unsigned i = 0; i < 64; ++i) {
            int c = getchar();
            if (c == EOF) {
                clearerr(stdin);
                break;
            }
            if (c == '\r' || c == '\n') {
                if (length && !overflow && !atomic_load(&queue_fault)) {
                    command.text[length] = '\0';
                    if (!strncmp(command.text,"MODE_STOP,",10)) motor_service_signal_stop();
                    if (xQueueSend(command_queue, &command, 0) != pdTRUE)
                        atomic_store(&queue_fault, true);
                }
                length = 0;
                overflow = false;
            } else if (length + 1 < sizeof command.text &&
                       !overflow && c >= 32 && c <= 126) {
                command.text[length++] = (char)c;
            } else {
                overflow = true;
            }
        }
        vTaskDelay(1);
    }
}

static void can_owner_task(void *unused)
{
    (void)unused;
    MotorServicePlatform platform = esp32_platform_init();
    if (!motor_service_init(&platform)) {
        puts("STUDIO_INIT_ERROR");
        fflush(stdout);
        vTaskSuspend(NULL);
        return;
    }
    studio_set_realtime_output(enqueue_reply);
    printf("STUDIO_RT_CORES,can_core=%d,can_priority=%u,uart_core=%d,uart_priority=%u\n",
        (int)xPortGetCoreID(),(unsigned)uxTaskPriorityGet(NULL),
        STUDIO_UART_CORE,(unsigned)STUDIO_UART_PRIORITY);
    puts("STUDIO_BOOT,3");
    fflush(stdout);
    bool fault_reported = false;
    for (;;) {
        // This task owns all CAN operations and command responses, as before.
        // The receiver can keep accepting bytes while a command is executing.
        if (atomic_load(&queue_fault)) {
            if(motor_service_realtime()) motor_service_signal_stop();
            (void)motor_service_mode_end();
            motor_service_idle();
        }
        if (atomic_load(&queue_fault)) {
            if (!fault_reported) {
                puts("STUDIO_LINK_FAULT,COMMAND_QUEUE_OVERFLOW");
                fflush(stdout);
                fault_reported = true;
            }
            // Never execute a delayed command after a queue overrun.
            StudioCommand discarded;
            while (xQueueReceive(command_queue, &discarded, 0) == pdTRUE) {}
        } else {
            StudioCommand command;
            if (xQueueReceive(command_queue, &command, 0) == pdTRUE &&
                !atomic_load(&queue_fault)) {
                bool realtime=motor_service_realtime();
                int64_t started=realtime?platform.now_us():0;
                studio_dispatch(command.text);
                if(realtime) motor_service_note_dispatch(platform.now_us()-started);
            }
        }
        motor_service_idle();
        if(!motor_service_realtime()) platform.wait();
    }
}

void app_main(void)
{
#if CONFIG_FREERTOS_UNICORE
    puts("STUDIO_INIT_ERROR,DUAL_CORE_REQUIRED");
    fflush(stdout);
#else
    command_queue=xQueueCreate(COMMAND_QUEUE_DEPTH,sizeof(StudioCommand));
    reply_queue=xQueueCreate(COMMAND_QUEUE_DEPTH,sizeof(StudioReply));
    if(!command_queue || !reply_queue ||
        xTaskCreatePinnedToCore(serial_tx_task,"studio_uart_tx",3072,NULL,
            STUDIO_UART_PRIORITY,NULL,STUDIO_UART_CORE)!=pdPASS ||
        xTaskCreatePinnedToCore(serial_rx_task,"studio_uart_rx",3072,NULL,
            STUDIO_UART_PRIORITY,NULL,STUDIO_UART_CORE)!=pdPASS ||
        xTaskCreatePinnedToCore(can_owner_task,"studio_can",8192,NULL,
            STUDIO_CAN_PRIORITY,NULL,STUDIO_CAN_CORE)!=pdPASS) {
        puts("STUDIO_INIT_ERROR,TASK_CREATE");
        fflush(stdout);
    }
#endif
}
