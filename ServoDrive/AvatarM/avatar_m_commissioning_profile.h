#ifndef AVATAR_M_COMMISSIONING_PROFILE_H
#define AVATAR_M_COMMISSIONING_PROFILE_H

#include "avatar_m_registers.h"
#include "../../CANComm/CANopen/canopen_ids.h"

/* Required runtime configuration, NOT factory defaults. D03G established
 * that 1017 and RPDO4 type revert on cold start. Keep the PDO contract in
 * this profile, separate from the generic commissioning state machine. */
#define AVATAR_M_REQUIRED_HEARTBEAT_MS 100U
#define AVATAR_M_REQUIRED_RPDO4_TYPE 1U
#define AVATAR_M_REQUIRED_TPDO4_TYPE 255U
/* J1/J2 bench evidence: 6061 is nonresponsive, including healthy
 * Operational/disabled mode7. Manual v1.6 lists 6060, not 6061.
 * This capability exception is scoped to the installed hardware profile;
 * it is NOT a claim of mode activation or all AVATAR firmware variants. */
#define AVATAR_M_TESTED_MODE_DISPLAY_UNAVAILABLE 1

typedef struct {
    uint16_t index;
    uint8_t subindex;
    uint8_t width;
    uint32_t expected;
} AvatarMStartupRequirement;

enum {
    AVATAR_M_STARTUP_HEARTBEAT = 0,
    AVATAR_M_STARTUP_SYNC,
    AVATAR_M_STARTUP_RPDO4_COB_ID,
    AVATAR_M_STARTUP_RPDO4_TYPE,
    AVATAR_M_STARTUP_RPDO4_COUNT,
    AVATAR_M_STARTUP_RPDO4_TARGET,
    AVATAR_M_STARTUP_TPDO4_COB_ID,
    AVATAR_M_STARTUP_TPDO4_TYPE,
    AVATAR_M_STARTUP_TPDO4_COUNT,
    AVATAR_M_STARTUP_TPDO4_POSITION,
    AVATAR_M_STARTUP_TPDO4_STATUS,
    AVATAR_M_STARTUP_VENDOR_ALARM,
    AVATAR_M_STARTUP_SYNC_CONTROL,
    AVATAR_M_STARTUP_CHECK_COUNT
};

/* A single bounded description is used by the adapter and the SDO builder.
 * COB-IDs are checked as full 32-bit values, including control flag bits.
 * Mapping values pack index, subindex and bit length, respectively. */
static inline bool avatar_m_startup_requirement(uint8_t node, unsigned check,
                                                 AvatarMStartupRequirement *out)
{
    if (!out || !canopen_node_id_valid(node) ||
        check >= AVATAR_M_STARTUP_CHECK_COUNT)
        return false;
    const AvatarMStartupRequirement checks[] = {
        {CANOPEN_OD_HEARTBEAT_PRODUCER_TIME, 0U, 2U, AVATAR_M_REQUIRED_HEARTBEAT_MS},
        {CANOPEN_OD_SYNC_COB_ID, 0U, 4U, CANOPEN_COBID_SYNC},
        {CANOPEN_OD_RPDO4_COMMUNICATION, CANOPEN_PDO_SUBINDEX_COB_ID, 4U, canopen_rpdo4_id(node)},
        {CANOPEN_OD_RPDO4_COMMUNICATION, CANOPEN_PDO_SUBINDEX_TRANSMISSION_TYPE, 1U, AVATAR_M_REQUIRED_RPDO4_TYPE},
        {CANOPEN_OD_RPDO4_MAPPING, 0U, 1U, 1U},
        {CANOPEN_OD_RPDO4_MAPPING, 1U, 4U, ((uint32_t)AVATAR_M_OD_TARGET_POSITION << 16) | 32U},
        {CANOPEN_OD_TPDO4_COMMUNICATION, CANOPEN_PDO_SUBINDEX_COB_ID, 4U, canopen_tpdo4_id(node)},
        {CANOPEN_OD_TPDO4_COMMUNICATION, CANOPEN_PDO_SUBINDEX_TRANSMISSION_TYPE, 1U, AVATAR_M_REQUIRED_TPDO4_TYPE},
        {CANOPEN_OD_TPDO4_MAPPING, 0U, 1U, 2U},
        {CANOPEN_OD_TPDO4_MAPPING, 1U, 4U, ((uint32_t)AVATAR_M_OD_POSITION_ACTUAL_VALUE << 16) | 32U},
        {CANOPEN_OD_TPDO4_MAPPING, 2U, 4U, ((uint32_t)AVATAR_M_OD_STATUSWORD << 16) | 16U},
        /* Separate vendor alarm from generic statusword. Zero 261C is the
         * observed pre-SYNC baseline, not a proven mandatory vendor setting.
         * Reject other retained values pending a reviewed initialization
         * contract; never write 261C implicitly or use it as active-mode proof. */
        {AVATAR_M_OD_ALARM, 0U, 2U, 0U},
        {AVATAR_M_OD_SYNC_CONTROL, 0U, 2U, 0U}
    };
    *out = checks[check];
    return true;
}
#endif
