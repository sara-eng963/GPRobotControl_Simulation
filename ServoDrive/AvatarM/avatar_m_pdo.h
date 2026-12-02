#ifndef AVATAR_M_PDO_H
#define AVATAR_M_PDO_H

#include "../../CANComm/can_types.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    int32_t actual_position;
    uint16_t statusword;

} AvatarMFeedback;

/* Manual v1.6, pp. 14, 24, 28. Raw wire values, NOT joint rad/s.
 * RPDO3 mode 3 applies asynchronously; this codec sends nothing itself.
 * Controlword is supplied explicitly by the authorized drive-state owner. */
#define AVATAR_M_TARGET_SPEED_MIN (-3000)
#define AVATAR_M_TARGET_SPEED_MAX 3000

typedef struct
{
    uint16_t controlword;
    int32_t target_speed;
} AvatarMVelocityCommand;

typedef struct
{
    int32_t actual_speed;
    uint16_t statusword;
} AvatarMVelocityFeedback;

bool avatar_m_build_rpdo3(uint8_t node_id, uint16_t controlword,
                          int32_t target_speed, CanFrame *frame);
bool avatar_m_parse_rpdo3(uint8_t node_id, const CanFrame *frame,
                          AvatarMVelocityCommand *command);

/* PROVISIONAL: use the manual p.28 six-byte example layout (signed 32-bit
 * speed plus 16-bit statusword). The p.24 mapping lists 606C0010 instead.
 * Do not auto-detect another layout or infer speed units from frame length.
 * Physical mapping and units must be confirmed before enabling motion. */
bool avatar_m_build_tpdo3(uint8_t node_id, int32_t actual_speed,
                          uint16_t statusword, CanFrame *frame);
bool avatar_m_parse_tpdo3(uint8_t node_id, const CanFrame *frame,
                          AvatarMVelocityFeedback *feedback);

/* Position feedback independent of speed feedback. Periodic TPDO1
 * configuration and timestamp/freshness handling belong to the master. */
bool avatar_m_build_tpdo1(uint8_t node_id, int32_t actual_position,
                          uint16_t statusword, CanFrame *frame);
bool avatar_m_parse_tpdo1(uint8_t node_id, const CanFrame *frame,
                          AvatarMFeedback *feedback);

bool avatar_m_build_rpdo4(
    uint8_t node_id,
    int32_t target_position,
    CanFrame *frame
);

bool avatar_m_parse_rpdo4(
    uint8_t node_id,
    const CanFrame *frame,
    int32_t *target_position
);

bool avatar_m_build_tpdo4(
    uint8_t node_id,
    int32_t actual_position,
    uint16_t statusword,
    CanFrame *frame
);

bool avatar_m_parse_tpdo4(
    uint8_t node_id,
    const CanFrame *frame,
    AvatarMFeedback *feedback
);

void avatar_m_build_sync(
    CanFrame *frame
);

#ifdef __cplusplus
}
#endif

#endif /* AVATAR_M_PDO_H */
