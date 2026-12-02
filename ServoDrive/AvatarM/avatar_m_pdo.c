#include "avatar_m_pdo.h"
#include "avatar_m_registers.h"

#include "../../CANComm/CANopen/canopen_ids.h"

#include <stddef.h>
#include <string.h>


static void write_u32_le(
    uint8_t *data,
    uint32_t value
)
{
    data[0] = (uint8_t)(value);
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}


static void write_u16_le(
    uint8_t *data,
    uint16_t value
)
{
    data[0] = (uint8_t)(value);
    data[1] = (uint8_t)(value >> 8);
}


static uint32_t read_u32_le(
    const uint8_t *data
)
{
    return
        ((uint32_t)data[0]) |
        ((uint32_t)data[1] << 8) |
        ((uint32_t)data[2] << 16) |
        ((uint32_t)data[3] << 24);
}


static uint16_t read_u16_le(
    const uint8_t *data
)
{
    return
        (uint16_t)(
            ((uint16_t)data[0]) |
            ((uint16_t)data[1] << 8)
        );
}


/* Decode the signed two's-complement wire value without relying on an
 * implementation-defined conversion of out-of-range unsigned integers. */
static int32_t read_i32_le(const uint8_t *data)
{
    uint32_t u=read_u32_le(data);
    if (u<=INT32_MAX) return (int32_t)u;
    return -1-(int32_t)(UINT32_MAX-u);
}

bool avatar_m_build_rpdo3(uint8_t node_id, uint16_t controlword,
                          int32_t target_speed, CanFrame *frame)
{
    if (!frame || !canopen_node_id_valid(node_id) ||
        target_speed<AVATAR_M_TARGET_SPEED_MIN ||
        target_speed>AVATAR_M_TARGET_SPEED_MAX) return false;
    CanFrame f={0};
    f.id=canopen_rpdo3_id(node_id);
    f.dlc=7U;
    write_u16_le(f.data,controlword);
    f.data[2]=(uint8_t)AVATAR_M_MODE_SPEED;
    write_u32_le(&f.data[3],(uint32_t)target_speed);
    *frame=f;
    return true;
}

bool avatar_m_parse_rpdo3(uint8_t node_id, const CanFrame *frame,
                          AvatarMVelocityCommand *command)
{
    if (!frame || !command || !canopen_node_id_valid(node_id) ||
        frame->id!=canopen_rpdo3_id(node_id) || frame->dlc!=7U ||
        frame->data[2]!=(uint8_t)AVATAR_M_MODE_SPEED) return false;
    int32_t speed=read_i32_le(&frame->data[3]);
    if (speed<AVATAR_M_TARGET_SPEED_MIN || speed>AVATAR_M_TARGET_SPEED_MAX)
        return false;
    *command=(AvatarMVelocityCommand){read_u16_le(frame->data),speed};
    return true;
}

static bool build_feedback(uint8_t node_id, uint16_t cob_id, int32_t value,
                           uint16_t statusword, CanFrame *frame)
{
    if (!frame || !canopen_node_id_valid(node_id)) return false;
    CanFrame f={0};
    f.id=cob_id;
    f.dlc=6U;
    write_u32_le(f.data,(uint32_t)value);
    write_u16_le(&f.data[4],statusword);
    *frame=f;
    return true;
}

bool avatar_m_build_tpdo3(uint8_t node_id, int32_t actual_speed,
                          uint16_t statusword, CanFrame *frame)
{
    return build_feedback(node_id,canopen_tpdo3_id(node_id),actual_speed,
                          statusword,frame);
}

bool avatar_m_parse_tpdo3(uint8_t node_id, const CanFrame *frame,
                          AvatarMVelocityFeedback *feedback)
{
    if (!frame || !feedback || !canopen_node_id_valid(node_id) ||
        frame->id!=canopen_tpdo3_id(node_id) || frame->dlc!=6U) return false;
    *feedback=(AvatarMVelocityFeedback){read_i32_le(frame->data),
                                      read_u16_le(&frame->data[4])};
    return true;
}

bool avatar_m_build_tpdo1(uint8_t node_id, int32_t actual_position,
                          uint16_t statusword, CanFrame *frame)
{
    return build_feedback(node_id,canopen_tpdo1_id(node_id),actual_position,
                          statusword,frame);
}

bool avatar_m_parse_tpdo1(uint8_t node_id, const CanFrame *frame,
                          AvatarMFeedback *feedback)
{
    if (!frame || !feedback || !canopen_node_id_valid(node_id) ||
        frame->id!=canopen_tpdo1_id(node_id) || frame->dlc!=6U) return false;
    *feedback=(AvatarMFeedback){read_i32_le(frame->data),
                               read_u16_le(&frame->data[4])};
    return true;
}

bool avatar_m_build_rpdo4(
    uint8_t node_id,
    int32_t target_position,
    CanFrame *frame
)
{
    if (
        frame == NULL ||
        !canopen_node_id_valid(node_id)
    )
    {
        return false;
    }

    memset(frame, 0, sizeof(*frame));

    frame->id =
        canopen_rpdo4_id(node_id);

    frame->dlc = 4U;

    write_u32_le(
        frame->data,
        (uint32_t)target_position
    );

    return true;
}


bool avatar_m_parse_rpdo4(
    uint8_t node_id,
    const CanFrame *frame,
    int32_t *target_position
)
{
    if (
        frame == NULL ||
        target_position == NULL ||
        !canopen_node_id_valid(node_id)
    )
    {
        return false;
    }

    if (
        frame->id != canopen_rpdo4_id(node_id) ||
        frame->dlc != 4U
    )
    {
        return false;
    }

    uint32_t raw_position =
        read_u32_le(frame->data);

    memcpy(
        target_position,
        &raw_position,
        sizeof(raw_position)
    );

    return true;
}


bool avatar_m_build_tpdo4(
    uint8_t node_id,
    int32_t actual_position,
    uint16_t statusword,
    CanFrame *frame
)
{
    if (
        frame == NULL ||
        !canopen_node_id_valid(node_id)
    )
    {
        return false;
    }

    memset(frame, 0, sizeof(*frame));

    frame->id =
        canopen_tpdo4_id(node_id);

    frame->dlc = 6U;

    write_u32_le(
        frame->data,
        (uint32_t)actual_position
    );

    write_u16_le(
        &frame->data[4],
        statusword
    );

    return true;
}


bool avatar_m_parse_tpdo4(
    uint8_t node_id,
    const CanFrame *frame,
    AvatarMFeedback *feedback
)
{
    if (
        frame == NULL ||
        feedback == NULL ||
        !canopen_node_id_valid(node_id)
    )
    {
        return false;
    }

    if (
        frame->id != canopen_tpdo4_id(node_id) ||
        frame->dlc < 6U
    )
    {
        return false;
    }

    uint32_t raw_position =
        read_u32_le(frame->data);

    memcpy(
        &feedback->actual_position,
        &raw_position,
        sizeof(raw_position)
    );

    feedback->statusword =
        read_u16_le(&frame->data[4]);

    return true;
}


void avatar_m_build_sync(
    CanFrame *frame
)
{
    if (frame == NULL)
    {
        return;
    }

    memset(frame, 0, sizeof(*frame));

    frame->id = CANOPEN_COBID_SYNC;
    frame->dlc = 0U;
}
