#ifndef AVATAR_M_NODE_SIM_H
#define AVATAR_M_NODE_SIM_H

#include "../../../CANComm/can_types.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Protocol-level simulation of one AVATAR M-Series CANopen node.
 *
 * Position mode retains its existing protocol-only semantics. Mode 3
 * optionally models ideal constant speed over elapsed time, with explicit
 * simulation-only scaling. No measured torque, lag or brake model is implied.
 */

typedef enum
{
    AVATAR_M_NMT_STOPPED = 0,
    AVATAR_M_NMT_PRE_OPERATIONAL,
    AVATAR_M_NMT_OPERATIONAL
} AvatarMNmtState;

typedef struct
{
    uint8_t node_id;
    AvatarMNmtState nmt_state;

    /* CANopen object 0x6060. Manual values include 1, 3, 6 and 7. */
    uint8_t work_mode;

    /* Values reported through TPDO4 (0x6064 + 0x6041). */
    int32_t actual_position;
    uint16_t statusword;

    /* RPDO4 writes 0x607A into a cache and waits for SYNC. */
    int32_t cached_target_position;
    bool cached_target_valid;

    /* Target released for execution after SYNC. No physical motion is implied. */
    int32_t active_target_position;
    bool active_target_valid;

    /* Object 0x1017. Vendor manual default: 1000 ms. */
    uint32_t heartbeat_period_ms;
    uint32_t heartbeat_consumer_value;
    uint32_t consumer_elapsed_ms;
    bool consumer_heartbeat_seen;
    bool communication_drop_alarm;
    uint32_t heartbeat_elapsed_ms;

    /* Ideal speed model: raw command -> encoder counts/s and raw feedback.
     * Explicitly configured; no physical calibration defaults. */
    bool speed_model_configured;
    double counts_per_second_per_target_unit;
    double feedback_units_per_target_unit;
    double fractional_position;
    int32_t active_target_speed;
    int32_t actual_speed;
    uint16_t position_event_period_ms;
    uint32_t position_event_elapsed_ms;
    bool position_event_pending;
} AvatarMNodeSim;

typedef enum
{
    AVATAR_M_NODE_NO_RESPONSE = 0,
    AVATAR_M_NODE_RESPONSE,
    AVATAR_M_NODE_INVALID_FRAME
} AvatarMNodeResult;

bool avatar_m_node_init(
    AvatarMNodeSim *node,
    uint8_t node_id
);

AvatarMNodeResult avatar_m_node_process_frame(
    AvatarMNodeSim *node,
    const CanFrame *input,
    CanFrame *response
);

bool avatar_m_node_tick_ms(
    AvatarMNodeSim *node,
    uint32_t elapsed_ms,
    CanFrame *heartbeat
);

/* Configure ideal mode-3 model while not operational. */
bool avatar_m_node_configure_speed_model(AvatarMNodeSim *node,
    double counts_per_second_per_target_unit, double feedback_units_per_target_unit);

/* After tick_ms, consume at most one pending periodic TPDO1 frame.
 * Missed periods coalesce, rather than creating a burst of stale samples. */
bool avatar_m_node_take_position_event(AvatarMNodeSim *node, CanFrame *frame);

void avatar_m_node_set_actual_position(
    AvatarMNodeSim *node,
    int32_t actual_position
);

void avatar_m_node_set_statusword(
    AvatarMNodeSim *node,
    uint16_t statusword
);

void avatar_m_node_set_work_mode(
    AvatarMNodeSim *node,
    uint8_t work_mode
);

#ifdef __cplusplus
}
#endif

#endif /* AVATAR_M_NODE_SIM_H */
