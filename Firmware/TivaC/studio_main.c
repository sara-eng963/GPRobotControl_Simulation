/* Tiva C entry point for GP Robot Studio using shared Studio protocol & motor_service. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "tiva_platform.h"
#include "motor_service.h"
#include "studio_protocol.h"

#define COMMAND_QUEUE_DEPTH 4U

typedef struct {
    char text[64];
} StudioCommand;

static StudioCommand cmd_queue[COMMAND_QUEUE_DEPTH];
static unsigned cmd_head, cmd_tail, cmd_count;
static bool queue_fault;

static char rx_line[64];
static unsigned rx_len;
static bool rx_overflow;

static void poll_uart_rx(void)
{
    int c = 0;
    for (unsigned i = 0; i < 64U && tiva_uart_getc(&c); ++i) {
        if (c == '\r' || c == '\n') {
            if (rx_len && !rx_overflow && !queue_fault) {
                rx_line[rx_len] = '\0';
                if (!strncmp(rx_line, "MODE_STOP,", 10)) motor_service_signal_stop();
                if (cmd_count >= COMMAND_QUEUE_DEPTH) {
                    queue_fault = true;
                } else {
                    memcpy(cmd_queue[cmd_head].text, rx_line, rx_len + 1U);
                    cmd_head = (cmd_head + 1U) % COMMAND_QUEUE_DEPTH;
                    cmd_count++;
                }
            }
            rx_len = 0U;
            rx_overflow = false;
        } else if (rx_len + 1U < sizeof(rx_line) && !rx_overflow && c >= 32 && c <= 126) {
            rx_line[rx_len++] = (char)c;
        } else {
            rx_overflow = true;
        }
    }
    /* RX (including Stop) stays first; TX work is bounded and never waits. */
    tiva_uart_tx_poll();
}

static bool realtime_output(const char *line)
{
    if (tiva_uart_tx_enqueue_line(line)) return true;
    /* The protocol also signals Stop on a rejected reply. Reuse the existing
     * link-overflow containment path; never truncate a response or rearm. */
    queue_fault = true;
    return false;
}

int main(void)
{
    MotorServicePlatform platform = tiva_platform_init();
    tiva_set_uart_poll(poll_uart_rx);
    if (!motor_service_init(&platform)) {
        puts("STUDIO_INIT_ERROR");
        fflush(stdout);
        for (;;) {}
    }
    studio_set_realtime_output(realtime_output);
    puts("STUDIO_BOOT,3");
    fflush(stdout);

    for (;;) {
        poll_uart_rx();
        if (queue_fault) {
            if (motor_service_realtime()) motor_service_signal_stop();
            (void)motor_service_mode_end();
            motor_service_idle();
            // Never execute delayed commands. Report once per overflow and recover
            // so a fresh host handshake can reconnect without resetting the MCU.
            puts("STUDIO_LINK_FAULT,COMMAND_QUEUE_OVERFLOW");
            fflush(stdout);
            cmd_head = cmd_tail = cmd_count = 0U;
            rx_len = 0U;
            rx_overflow = false;
            queue_fault = false;
        } else if (cmd_count) {
            StudioCommand cmd = cmd_queue[cmd_tail];
            cmd_tail = (cmd_tail + 1U) % COMMAND_QUEUE_DEPTH;
            cmd_count--;
            bool realtime = motor_service_realtime();
            int64_t started = realtime ? platform.now_us() : 0;
            studio_dispatch(cmd.text);
            if (realtime) motor_service_note_dispatch(platform.now_us() - started);
        }
        motor_service_idle();
        if (!motor_service_realtime()) platform.wait();
    }
}
