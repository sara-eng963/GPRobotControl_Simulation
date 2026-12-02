#ifndef AVATAR_M_DRIVE_H
#define AVATAR_M_DRIVE_H

#include "avatar_m_pdo.h"
#include "../../CANComm/CANopen/canopen_nmt.h"

#include <stdbool.h>
#include <stdint.h>

/*
 * ============================================================================
 *  AVATAR M DRIVE INTERFACE
 * ============================================================================
 *
 * Device-specific layer for the AVATAR M-Series actuator.
 *
 * Responsibilities:
 *   - select AVATAR-documented object-dictionary entries
 *   - build the drive-specific SDO/NMT requests used by the controller
 *   - build the AVATAR interpolation RPDO4 command
 *   - decode AVATAR TPDO4 feedback
 *   - build mode-3 requests and retain independent TPDO1/TPDO3 feedback
 *   - interpret the AVATAR vendor heartbeat meaning
 *
 * This module deliberately does NOT know about SIL Kit, STM32 FDCAN, sockets,
 * or any other CAN transport backend. Generic CANopen framing remains under
 * CANComm/CANopen/, while generic CiA-402 state decoding remains under
 * ServoDrive/CiA402/.
 *
 * Values stay in AVATAR raw units. The joint-drive adapter performs SI
 * conversion using explicit installation calibration. This layer neither
 * transmits frames nor authorizes motion.
 * ============================================================================
 */

typedef enum
{
    AVATAR_M_HEARTBEAT_STATE_UNKNOWN = 0,
    AVATAR_M_HEARTBEAT_STATE_BOOTUP,
    AVATAR_M_HEARTBEAT_STATE_OPERATIONAL,
    AVATAR_M_HEARTBEAT_STATE_PRE_OPERATIONAL,
    AVATAR_M_HEARTBEAT_STATE_ALARM
} AvatarMHeartbeatState;

typedef struct
{
    uint8_t node_id;

    AvatarMFeedback feedback;
    bool feedback_valid;

    /* Result of generic CiA-402 decoding of feedback.statusword. */
    uint16_t cia402_state;

    /* Last AVATAR heartbeat received for this node. */
    bool heartbeat_seen;
    uint8_t heartbeat_raw;
    AvatarMHeartbeatState heartbeat_state;

    /* Separate received samples for mode 3. Valid means decoded, not
     * fresh or authorized. Master owns timestamps, sequence counters,
     * mode readback, commissioning and motion permission. Neither sample
     * can update the legacy TPDO4 feedback or its CiA-402 state. */
    AvatarMFeedback velocity_mode_position;
    bool velocity_mode_position_valid;
    AvatarMVelocityFeedback velocity_feedback;
    bool velocity_feedback_valid;
} AvatarMDrive;

bool avatar_m_drive_init(
    AvatarMDrive *drive,
    uint8_t node_id
);

/* Build an NMT command addressed to this drive only. */
bool avatar_m_drive_build_nmt(
    const AvatarMDrive *drive,
    CanopenNmtCommand command,
    CanFrame *frame
);

/* 0x6060:00 = 7, AVATAR CANopen interpolation mode. */
bool avatar_m_drive_build_set_interpolation_mode(
    const AvatarMDrive *drive,
    CanFrame *frame
);

/* Mode-3 commissioning requests. These builders never transmit and
 * never assume that a write was accepted or the active mode changed. */
bool avatar_m_drive_build_set_speed_mode(const AvatarMDrive *drive, CanFrame *frame);
bool avatar_m_drive_build_zero_target_speed(const AvatarMDrive *drive, CanFrame *frame);
bool avatar_m_drive_build_read_actual_speed(const AvatarMDrive *drive, CanFrame *frame);

/* Manual v1.6 p.25 TPDO1 event timer 0x1800:05: 0 disables periodic
 * transmission; 1..1000 ms enables it. Verify on physical hardware. */
bool avatar_m_drive_build_set_position_event_timer(const AvatarMDrive *drive,
    uint16_t period_ms, CanFrame *frame);
bool avatar_m_drive_build_read_position_event_timer(const AvatarMDrive *drive,
    CanFrame *frame);

/* Caller supplies raw speed and controlword. No authorization or mode
 * confirmation is implied by a successful frame build. */
bool avatar_m_drive_build_rpdo3_target(const AvatarMDrive *drive,
    uint16_t controlword, int32_t target_speed, CanFrame *frame);
bool avatar_m_drive_process_tpdo1(AvatarMDrive *drive, const CanFrame *frame);
bool avatar_m_drive_process_tpdo3(AvatarMDrive *drive, const CanFrame *frame);

/* Clear both mode-3 feedback channels on session/mode change or loss.
 * Also invoked on accepted non-operational heartbeats. */
void avatar_m_drive_invalidate_velocity_feedback(AvatarMDrive *drive);

/* Read back 0x6060:00 (requested work/mode selection object). */
bool avatar_m_drive_build_read_work_mode(
    const AvatarMDrive *drive,
    CanFrame *frame
);

/* Read 0x6061:00, the CiA-402 active Modes of Operation Display. */
bool avatar_m_drive_build_read_mode_display(
    const AvatarMDrive *drive,
    CanFrame *frame
);

/* 0x1017:00 producer heartbeat time, in milliseconds. */
bool avatar_m_drive_build_set_heartbeat_period(
    const AvatarMDrive *drive,
    uint16_t heartbeat_period_ms,
    CanFrame *frame
);

/*
 * 0x1016:01 UINT32: bits 23..16 monitored heartbeat producer Node-ID,
 * bits 15..0 consumer timeout in ms; bits 31..24 reserved/zero.
 */
bool avatar_m_drive_build_set_heartbeat_consumer(
    const AvatarMDrive *drive,
    uint8_t controller_node_id,
    uint16_t consumer_timeout_ms,
    CanFrame *frame
);

bool avatar_m_drive_build_read_heartbeat_consumer(
    const AvatarMDrive *drive,
    CanFrame *frame
);

/* Write the AVATAR/CiA-402 controlword object 0x6040:00. */
bool avatar_m_drive_build_write_controlword(
    const AvatarMDrive *drive,
    uint16_t controlword,
    CanFrame *frame
);

bool avatar_m_drive_build_read_statusword(
    const AvatarMDrive *drive,
    CanFrame *frame
);

bool avatar_m_drive_build_read_actual_position(
    const AvatarMDrive *drive,
    CanFrame *frame
);

/* AVATAR vendor alarm object 0x260E:00. */
bool avatar_m_drive_build_read_alarm(
    const AvatarMDrive *drive,
    CanFrame *frame
);

/* Build node-specific RPDO4 target-position command. */
bool avatar_m_drive_build_rpdo4_target(
    const AvatarMDrive *drive,
    int32_t target_position,
    CanFrame *frame
);

/* Decode TPDO4 and update raw position, Statusword and CiA-402 state. */
bool avatar_m_drive_process_tpdo4(
    AvatarMDrive *drive,
    const CanFrame *frame
);

/*
 * Parse a heartbeat for this node and apply AVATAR vendor semantics:
 *   0x00 = boot-up
 *   0x05 = operational
 *   0x7F = pre-operational
 *   0x04 = alarm (AVATAR manual)
 *
 * The AVATAR NMT table says heartbeat is not produced while stopped, so this
 * device layer intentionally treats received 0x04 as the documented alarm
 * indication rather than generic CANopen "stopped" semantics.
 */
bool avatar_m_drive_process_heartbeat(
    AvatarMDrive *drive,
    const CanFrame *frame
);

bool avatar_m_drive_heartbeat_is_alarm(
    const AvatarMDrive *drive
);

#endif /* AVATAR_M_DRIVE_H */
