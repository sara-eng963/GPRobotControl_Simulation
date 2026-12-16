#pragma once
#include <stdint.h>
#include "can_backend.h"
#include "motor_initialization.h"
#include "motor_settling.h"
#include "motion_profile.h"

/* Single-owner diagnostic platform. CAN operations must be bounded,
 * health must report actual transport faults, time is monotonic in us,
 * and wait() must permit time and receive processing to advance. */
typedef struct {
    CanBackend can;
    /* Begin a read-only detection epoch; NULL on qualified transport. */
    const char *(*prepare_detection)(void);
    bool (*transport_clean)(void);
    void (*report_transport)(void);
    const char *(*recover_transport)(void);
    int64_t (*now_us)(void);
    void (*wait)(void);
    bool (*wait_until)(int64_t);
    CanBackendResult (*send_deadline)(const CanFrame *, int64_t, int64_t *);
    CanBackendResult (*receive_timed)(CanFrame *, int64_t *);
    const char *(*recover_isolated_sdo)(const CanFrame *);
    bool (*motion_transport_qualified)(void);
    const char *(*recover_idle_heartbeat)(void);
} MotorServicePlatform;

typedef struct {
    uint8_t node, nmt, mode, save_flag, phase;
    uint16_t configured_node, controlword, statusword;
} MotorDetection;

/* Copies dependencies once; no reinitialization or lock reset. */
bool motor_service_init(const MotorServicePlatform *dependencies);
void motor_service_idle(void);
/* Report backend state; recovery is explicit and does not clear SDO locks. */
void motor_service_report_transport(void);
const char *motor_service_recover_transport(void);
/* Explicit terminal-only watchdog disable; no restart authorization. */
const char *motor_service_fault_disable(uint8_t expected, MotorInitReport *result);
// Returns NULL on success, otherwise an error token. Never writes motor state.
const char *motor_service_detect(MotorDetection *result);

/* Single isolated actuator; no drive-control or reset commands. */
const char *motor_service_apply_node(uint8_t expected, uint8_t target, MotorDetection *result);
const char *motor_service_save_node(uint8_t expected, MotorDetection *result);

/* Isolated initialization and temporary common parameter configuration. */
const char *motor_service_initialize(uint8_t expected, const MotorInitSettings *settings,
                                     MotorInitReport *result);

/* Live initialized session; single CAN owner. */
typedef struct {
    uint8_t state, mode;
    unsigned step, total;
    uint32_t position, velocity, statusword;
    const char *reason;
} MotorModeStatus;
const char *motor_service_mode_prepare(uint8_t mode, const MotorSettling *settling);
const char *motor_service_mode_start(void);
const char *motor_service_mode_stop(void);
const char *motor_service_mode_end(void);
void motor_service_mode_status(MotorModeStatus *result);
/* Thread-safe notification only: UART ingress never touches CAN. */
void motor_service_signal_stop(void);
/* True only between live 2 ms interpolation cycles; single CAN owner. */
bool motor_service_realtime(void);
/* Single-owner diagnostic; called after dispatch, never from UART tasks. */
void motor_service_note_dispatch(int64_t elapsed_us);

