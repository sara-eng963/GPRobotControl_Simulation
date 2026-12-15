#ifndef STATE_BOOT_H
#define STATE_BOOT_H

#include "../state_machine_types.h"
#include "../../ServoDrive/JointDrive/drive_commissioning_port.h"
#include "../../../../../../ServoDrive/AvatarM/avatar_m_observed_contract.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BOOT_PHASE_INIT = 0,
    BOOT_PHASE_RESET_COMMUNICATION,
    BOOT_PHASE_WAIT_BOOTUP,
    BOOT_PHASE_VERIFY_IDENTITIES,
    BOOT_PHASE_CONFIGURE_HEARTBEAT,
    BOOT_PHASE_CONFIGURE_HEARTBEAT_CONSUMER,
    BOOT_PHASE_VERIFY_HEARTBEAT_CONSUMER,
    BOOT_PHASE_CONFIGURE_INTERPOLATION_MODE,
    BOOT_PHASE_VERIFY_INTERPOLATION_MODE,
    BOOT_PHASE_REQUEST_OPERATIONAL,
    BOOT_PHASE_WAIT_OPERATIONAL_HEARTBEAT,
    BOOT_PHASE_PRE_ENABLE_STATUS,
    BOOT_PHASE_WAIT_AUTHORIZATION,
    BOOT_PHASE_ENABLE_DRIVES,
    BOOT_PHASE_READ_POSITION_FEEDBACK,
    BOOT_PHASE_INITIAL_PDO_EXCHANGE,
    BOOT_PHASE_VERIFY_CYCLIC_COMMUNICATION,
    BOOT_PHASE_VERIFY_SAFETY,
    BOOT_PHASE_COMPLETE,
    BOOT_PHASE_FAILED,
    BOOT_PHASE_CONFIGURE_RPDO4,
    BOOT_PHASE_VERIFY_STARTUP_CONFIGURATION,
    BOOT_PHASE_PREPARE_NEUTRAL_TARGETS,
    BOOT_PHASE_VERIFY_REQUESTED_MODE,
    BOOT_PHASE_WAIT_AVATAR_PREOP,
    BOOT_PHASE_OBSERVE_AVATAR_REFERENCE
} BootPhase;

typedef enum
{
    BOOT_ERROR_NONE = 0,
    BOOT_ERROR_MASTER_INIT,
    BOOT_ERROR_NODE_COUNT,
    BOOT_ERROR_RESET_COMMUNICATION,
    BOOT_ERROR_BOOTUP_TIMEOUT,
    BOOT_ERROR_NODE_IDENTITY,
    BOOT_ERROR_SDO,
    BOOT_ERROR_HEARTBEAT_CONFIGURATION,
    BOOT_ERROR_MODE_CONFIGURATION,
    BOOT_ERROR_MODE_VERIFICATION,
    BOOT_ERROR_OPERATIONAL,
    BOOT_ERROR_HEARTBEAT_TIMEOUT,
    BOOT_ERROR_DRIVE_FAULT,
    BOOT_ERROR_DRIVE_QUICK_STOP,
    BOOT_ERROR_DRIVE_STATE,
    BOOT_ERROR_DRIVE_ENABLE,
    BOOT_ERROR_POSITION_FEEDBACK,
    BOOT_ERROR_CYCLIC_COMMUNICATION,
    BOOT_ERROR_SAFETY,
    BOOT_ERROR_STARTUP_CONFIGURATION,
    BOOT_ERROR_NEUTRAL_TARGET,
    BOOT_ERROR_REQUESTED_MODE,
    BOOT_ERROR_COMMISSIONING_HOLD
} BootError;

typedef enum
{
    BOOT_ENABLE_READ_STATUS = 0,
    BOOT_ENABLE_WRITE_CONTROLWORD,
    BOOT_ENABLE_VERIFY_NEUTRAL_POSITION
} BootEnableStage;

typedef struct
{
    BootPhase phase;
    BootError error;
    int failed_axis;

    uint8_t axis_index;
    uint8_t identity_subindex;
    uint8_t startup_check_index;
    bool transaction_started;

    BootEnableStage enable_stage;
    uint16_t pending_controlword;
    uint32_t drive_enable_attempts;
    bool preenable_status_checked;
    bool drive_enable_authorized;
    bool neutral_targets_verified;
    uint8_t neutral_stage;
    uint8_t observation_field;
    uint8_t observed_reference_mask;
    uint32_t observed_reference_raw[JOINT_DRIVE_AXES]; /* candidates only */
    AvatarMObservedSnapshot observation;
    AvatarMReferenceObservation reference_observation;

    int32_t hold_position[JOINT_DRIVE_AXES];

    uint32_t stable_cycles;
    uint32_t last_tpdo_count[JOINT_DRIVE_AXES];

    uint32_t phase_started_ms;
    uint32_t cycle_started_ms;
} BootState;

void state_boot_enter(
    BootState *boot
);

/*
 * Execute one nonblocking commissioning / readiness step.
 * DriveCommissioningPort handles NMT/SDO-style network setup;
 * JointDrivePort handles cyclic commands and feedback.
 * Neither interface is an inter-core IPC ABI.
 */
StateStepResult state_boot_step(
    BootState *boot,
    const DriveCommissioningPort *commissioning,
    const JointDrivePort *drive_port,
    uint32_t now_ms
);

#endif /* STATE_BOOT_H */
