#ifndef CANOPEN_MASTER_TYPES_H
#define CANOPEN_MASTER_TYPES_H

/*
 * Canonical CANopen master type contract for both STM32 CM7 and desktop.
 * This header owns all CanopenMaster-related enum/struct/callback types.
 * All consumers, including the production master and the real drive ports,
 * must compile this single declaration; platform behavior remains in .c.
 *
 * Both host and STM32 builds use the authoritative production coordinator
 * and its owner/permission checks.
 */
#include "../can_backend.h"
#include "canopen_sdo.h"
#include "../../ServoDrive/AvatarM/avatar_m_drive.h"
#include "../../ServoDrive/JointDrive/joint_drive_port.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum
{
    CANOPEN_MASTER_SDO_IDLE = 0,
    CANOPEN_MASTER_SDO_PENDING,
    CANOPEN_MASTER_SDO_COMPLETE,
    CANOPEN_MASTER_SDO_ABORT,
    CANOPEN_MASTER_SDO_TIMEOUT,
    CANOPEN_MASTER_SDO_TRANSPORT_ERROR
} CanopenMasterSdoState;

typedef struct
{
    CanBackend *backend;

    uint8_t node_ids[JOINT_DRIVE_AXES];
    uint8_t node_count;

    /*
     * Heartbeat age limit used by canopen_master_healthy().
     * Set to zero to require the state but disable age checking.
     */
    uint32_t heartbeat_timeout_ms;

    /* One boot/configuration SDO transaction is outstanding at a time. */
    uint32_t sdo_timeout_ms;

} CanopenMasterConfig;

/* Progress of one axis's stopped, pre-operational configuration.
 * These are observations of acknowledged writes / matching readbacks,
 * not proof of physical commissioning or permission to move. */
typedef enum {
    CANOPEN_VELOCITY_CONFIG_IDLE=0,
    CANOPEN_VELOCITY_CONFIG_ZERO_WRITTEN,
    CANOPEN_VELOCITY_CONFIG_MODE_WRITTEN,
    CANOPEN_VELOCITY_CONFIG_MODE_VERIFIED,
    CANOPEN_VELOCITY_CONFIG_ZERO_VERIFIED,
    CANOPEN_VELOCITY_CONFIG_TIMER_WRITTEN,
    CANOPEN_VELOCITY_CONFIG_VERIFIED,
    CANOPEN_VELOCITY_CONFIG_FAILED
} CanopenVelocityConfigState;

typedef struct {
    CanopenVelocityConfigState state;
    uint16_t position_period_ms;
} CanopenVelocityConfigProgress;

typedef struct
{
    CanopenMasterSdoState state;

    uint8_t node_index;
    uint16_t index;
    uint8_t subindex;

    bool expects_read;
    bool velocity_configuration_step;

    uint32_t started_ms;

    CanopenSdoResponse response;

} CanopenMasterSdoTransaction;

/* RTOS-independent callback: runtime access must originate from its one owner. */
typedef bool (*CanopenMasterOwnerCheck)(void *context);

typedef struct {
    int32_t value;
    uint64_t timestamp_us;
    bool valid;
} CanopenTpdoLatest;

/* Receive observation time, not drive acquisition time. uint32_t age
 * arithmetic follows the same wrap-safe millisecond clock as heartbeat. */
typedef struct {
    uint32_t timestamp_ms;
    uint32_t sequence;
} CanopenVelocityRx;

typedef struct {
    int32_t value;
    uint16_t statusword;
    uint32_t timestamp_ms;
    uint32_t sequence;
    bool valid;
    bool fresh;
} CanopenVelocityChannel;

typedef struct {
    CanopenVelocityChannel position;
    CanopenVelocityChannel velocity;
} CanopenVelocityAxisFeedback;

typedef struct
{
    CanBackend *backend;

    AvatarMDrive drives[JOINT_DRIVE_AXES];
    uint8_t node_count;

    uint32_t heartbeat_timeout_ms;
    uint32_t sdo_timeout_ms;

    /* Host-produced heartbeat is independent of any one motion state. */
    uint32_t last_controller_heartbeat_ms;
    bool controller_heartbeat_sent;

    uint32_t last_heartbeat_ms[JOINT_DRIVE_AXES];
    bool heartbeat_timestamp_valid[JOINT_DRIVE_AXES];

    /* Monotonic per-node TPDO4 receive counters for cyclic freshness checks. */
    uint32_t tpdo_rx_count[JOINT_DRIVE_AXES];
    CanopenTpdoLatest latest_tpdo[JOINT_DRIVE_AXES];

    /* Raw sample values/statuswords live in AvatarMDrive; only the
     * independent receive metadata is stored here. */
    CanopenVelocityRx position_rx[JOINT_DRIVE_AXES];
    CanopenVelocityRx velocity_rx[JOINT_DRIVE_AXES];

    CanopenVelocityConfigProgress velocity_config[JOINT_DRIVE_AXES];
    CanopenMasterSdoTransaction sdo;

    /* A selected velocity session cannot fall back to RPDO4/SYNC.
     * Failed cyclic motion is latched until explicit runtime reset. */
    bool velocity_session_selected;
    bool velocity_cycle_started;
    bool velocity_fault_latched;
    /* Fixed per-session timing contract, selected by the owner at prime.
     * Stop mask denotes unaccepted/unattempted requests, NOT measured stop. */
    uint32_t velocity_position_max_age_ms;
    uint32_t velocity_feedback_max_age_ms;
    uint32_t velocity_command_max_gap_ms;
    uint32_t velocity_last_command_ms;
    uint32_t velocity_stop_pending_mask;

    /* Software veto only. Cleared at init and every new NMT reset cycle. */
    bool drive_command_permission;

    bool initialized;

    /* Bound once by the controller task after initialization and before use. */
    CanopenMasterOwnerCheck owner_check;
    void *owner_check_context;

} CanopenMaster;

#endif /* CANOPEN_MASTER_TYPES_H */
