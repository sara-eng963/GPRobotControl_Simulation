#include "canopen_master.h"
#if defined(HOST_TIMING)
#include "../../Simulation/Timing/host_timing_trace.h"
#define TRACE_CAN_BEGIN() timing_begin(TIMING_CAN_TARGET)
#define TRACE_CAN_END(ok) timing_end(TIMING_CAN_TARGET, ok)
#else
#define TRACE_CAN_BEGIN() ((void)0)
#define TRACE_CAN_END(ok) ((void)0)
#endif

#include "canopen_heartbeat.h"
#include "canopen_ids.h"
#include "canopen_objects.h"
#include "../../ServoDrive/CiA402/cia402.h"

#include <stddef.h>
#include <string.h>

static bool owner_access_allowed(const CanopenMaster *master)
{
    return master == NULL || master->owner_check == NULL ||
           master->owner_check(master->owner_check_context);
}

bool canopen_master_bind_runtime_owner(CanopenMaster *master,
                                       CanopenMasterOwnerCheck check,
                                       void *context)
{
    if (master == NULL || !master->initialized || check == NULL ||
        master->owner_check != NULL || !check(context)) return false;
    master->owner_check_context = context;
    master->owner_check = check;
    return true;
}

static bool node_ids_valid_and_unique(
    const CanopenMasterConfig *config
)
{
    if (
        config->node_count == 0U ||
        config->node_count > JOINT_DRIVE_AXES
    )
    {
        return false;
    }

    for (uint8_t i = 0U; i < config->node_count; ++i)
    {
        if (!canopen_node_id_valid(config->node_ids[i]) ||
            config->node_ids[i] == CANOPEN_CONTROLLER_NODE_ID)
        {
            return false;
        }

        for (uint8_t j = 0U; j < i; ++j)
        {
            if (config->node_ids[i] == config->node_ids[j])
            {
                return false;
            }
        }
    }

    return true;
}

static int find_node_index(
    const CanopenMaster *master,
    uint8_t node_id
)
{
    if (master == NULL)
    {
        return -1;
    }

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        if (master->drives[i].node_id == node_id)
        {
            return (int)i;
        }
    }

    return -1;
}

static bool send_frame(
    CanopenMaster *master,
    const CanFrame *frame
)
{
    return
        master != NULL &&
        master->initialized &&
        can_backend_send(
            master->backend,
            frame
        ) == CAN_BACKEND_OK;
}

bool canopen_master_init(
    CanopenMaster *master,
    const CanopenMasterConfig *config
)
{
    if (
        master == NULL ||
        config == NULL ||
        !can_backend_valid(config->backend) ||
        !node_ids_valid_and_unique(config)
    )
    {
        return false;
    }

    memset(
        master,
        0,
        sizeof(*master)
    );

    master->backend =
        config->backend;

    master->node_count =
        config->node_count;

    master->heartbeat_timeout_ms =
        config->heartbeat_timeout_ms;

    master->sdo_timeout_ms =
        config->sdo_timeout_ms;

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        if (!avatar_m_drive_init(
                &master->drives[i],
                config->node_ids[i]))
        {
            memset(master, 0, sizeof(*master));
            return false;
        }
    }

    master->sdo.state =
        CANOPEN_MASTER_SDO_IDLE;

    master->initialized =
        true;

    return true;
}

void canopen_master_close(
    CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return;
    if (master == NULL)
    {
        return;
    }

    if (master->backend != NULL)
    {
        can_backend_close(
            master->backend
        );
    }

    memset(
        master,
        0,
        sizeof(*master)
    );
}

static void invalidate_velocity_axis(CanopenMaster *master, size_t index)
{
    avatar_m_drive_invalidate_velocity_feedback(&master->drives[index]);
    master->position_rx[index].timestamp_ms=0U;
    master->velocity_rx[index].timestamp_ms=0U;
}

void canopen_master_invalidate_velocity_feedback(CanopenMaster *master)
{
    if (!master || !master->initialized || !owner_access_allowed(master)) return;
    for (size_t i=0;i<master->node_count;++i) invalidate_velocity_axis(master,i);
}

static bool axis_heartbeat_fresh(const CanopenMaster *master, size_t i,
                                 uint32_t now_ms)
{
    return master->heartbeat_timestamp_valid[i] &&
        master->drives[i].heartbeat_seen &&
        master->drives[i].heartbeat_state==AVATAR_M_HEARTBEAT_STATE_OPERATIONAL &&
        (master->heartbeat_timeout_ms==0U ||
         (uint32_t)(now_ms-master->last_heartbeat_ms[i])<=master->heartbeat_timeout_ms);
}

void canopen_master_clear_runtime(
    CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return;
    canopen_master_set_drive_permission(master, false);
    if (
        master == NULL ||
        !master->initialized
    )
    {
        return;
    }

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        const uint8_t node_id =
            master->drives[i].node_id;

        (void)avatar_m_drive_init(
            &master->drives[i],
            node_id
        );

        master->last_heartbeat_ms[i] =
            0U;

        master->heartbeat_timestamp_valid[i] =
            false;

        master->tpdo_rx_count[i] =
            0U;
        memset(&master->latest_tpdo[i], 0, sizeof(master->latest_tpdo[i]));
        master->position_rx[i]=(CanopenVelocityRx){0};
        master->velocity_rx[i]=(CanopenVelocityRx){0};
    }

    canopen_master_sdo_clear(
        master
    );
}

void canopen_master_set_drive_permission(CanopenMaster *master,
                                         bool permitted)
{
    /* No permission may be established before the Supervisor task binds
     * its runtime owner. Foreign task calls cannot modify the gate. */
    if (master == NULL || master->owner_check == NULL ||
        !owner_access_allowed(master))
        return;
    /* An SDO write already transmitted to the drive cannot be recalled.
     * Prevent a late 6040h acknowledgement from being reported as a
     * successful in-flight enable after permission was withdrawn. */
    if (!permitted && master->sdo.state == CANOPEN_MASTER_SDO_PENDING &&
        !master->sdo.expects_read && master->sdo.index == 0x6040U)
    {
        memset(&master->sdo.response, 0, sizeof(master->sdo.response));
        master->sdo.state = CANOPEN_MASTER_SDO_TRANSPORT_ERROR;
    }
    master->drive_command_permission = master->initialized && permitted;
}

void canopen_master_set_heartbeat_timeout(
    CanopenMaster *master,
    uint32_t timeout_ms
)
{
    if (!owner_access_allowed(master)) return;
    if (master == NULL || !master->initialized)
    {
        return;
    }

    master->heartbeat_timeout_ms = timeout_ms;
}

static void process_heartbeat(
    CanopenMaster *master,
    const CanFrame *frame,
    uint32_t now_ms
)
{
    CanopenHeartbeat heartbeat;

    if (!canopen_heartbeat_parse(
            frame,
            &heartbeat))
    {
        return;
    }

    const int index =
        find_node_index(
            master,
            heartbeat.node_id
        );

    if (index < 0)
    {
        return;
    }

    if (avatar_m_drive_process_heartbeat(
            &master->drives[index],
            frame))
    {
        master->last_heartbeat_ms[index] =
            now_ms;

        master->heartbeat_timestamp_valid[index] =
            true;
        if (heartbeat.state!=CANOPEN_HEARTBEAT_OPERATIONAL)
            invalidate_velocity_axis(master,(size_t)index);
    }
}

static bool process_tpdo4(
    CanopenMaster *master,
    const CanFrame *frame,
    uint64_t now_us
)
{
    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        if (
            frame->id ==
            canopen_tpdo4_id(
                master->drives[i].node_id
            )
        )
        {
            const bool parsed =
                avatar_m_drive_process_tpdo4(
                    &master->drives[i],
                    frame
                );

            if (parsed)
            {
                master->tpdo_rx_count[i]++;
                master->latest_tpdo[i].value =
                    master->drives[i].feedback.actual_position;
                master->latest_tpdo[i].timestamp_us = now_us;
                master->latest_tpdo[i].valid = true;
            }

            return parsed;
        }
    }

    return false;
}

static void process_velocity_pdo(CanopenMaster *master,const CanFrame *frame,
                                 uint32_t now_ms)
{
    for (size_t i=0;i<master->node_count;++i) {
        AvatarMDrive *drive=&master->drives[i];
        bool position=frame->id==canopen_tpdo1_id(drive->node_id);
        if (!position && frame->id!=canopen_tpdo3_id(drive->node_id)) continue;
        /* Do not let traffic during a lost/non-operational session rebuild
         * a valid sample. Require an observed operational heartbeat first. */
        if (!axis_heartbeat_fresh(master,i,now_ms)) return;
        bool parsed=position?avatar_m_drive_process_tpdo1(drive,frame):
                              avatar_m_drive_process_tpdo3(drive,frame);
        if (parsed) {
            CanopenVelocityRx *rx=position?&master->position_rx[i]:&master->velocity_rx[i];
            rx->timestamp_ms=now_ms;
            ++rx->sequence;
        }
        return;
    }
}

static void process_sdo_response(
    CanopenMaster *master,
    const CanFrame *frame
)
{
    if (
        master->sdo.state !=
        CANOPEN_MASTER_SDO_PENDING
    )
    {
        return;
    }

    const AvatarMDrive *drive =
        &master->drives[
            master->sdo.node_index
        ];

    if (
        frame->id !=
        canopen_sdo_tx_id(
            drive->node_id
        )
    )
    {
        return;
    }

    CanopenSdoResponse response;

    if (!canopen_sdo_parse_response(
            drive->node_id,
            frame,
            &response))
    {
        return;
    }

    if (
        response.index != master->sdo.index ||
        response.subindex != master->sdo.subindex
    )
    {
        return;
    }

    master->sdo.response =
        response;

    if (
        response.type ==
        CANOPEN_SDO_RESPONSE_ABORT
    )
    {
        master->sdo.state =
            CANOPEN_MASTER_SDO_ABORT;

        return;
    }

    if (
        master->sdo.expects_read &&
        response.type ==
            CANOPEN_SDO_RESPONSE_READ
    )
    {
        master->sdo.state =
            CANOPEN_MASTER_SDO_COMPLETE;

        return;
    }

    if (
        !master->sdo.expects_read &&
        response.type ==
            CANOPEN_SDO_RESPONSE_WRITE_OK
    )
    {
        master->sdo.state =
            CANOPEN_MASTER_SDO_COMPLETE;
    }
}

bool canopen_master_service_heartbeat(
    CanopenMaster *master,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (master == NULL || !master->initialized)
    {
        return false;
    }

    if (master->controller_heartbeat_sent &&
        (uint32_t)(now_ms - master->last_controller_heartbeat_ms) <
            CANOPEN_CONTROLLER_HEARTBEAT_MS)
    {
        return true;
    }

    CanFrame frame;
    if (!canopen_heartbeat_build(
            CANOPEN_CONTROLLER_NODE_ID,
            CANOPEN_HEARTBEAT_OPERATIONAL,
            &frame) ||
        !send_frame(master, &frame))
    {
        /* Do not mark failed transmissions as sent. Retry on next tick. */
        return false;
    }

    master->last_controller_heartbeat_ms = now_ms;
    master->controller_heartbeat_sent = true;
    return true;
}

/* Runtime owner is installed by Supervisor after scheduling starts.
 * This coordinator is RTOS-independent; foreign callers fail closed.
 * Cross-task clients must use published snapshots and command queues. */
bool canopen_master_poll(
    CanopenMaster *master,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        !master->initialized
    )
    {
        return false;
    }

    /* Check old heartbeat ages BEFORE consuming a renewed heartbeat.
     * Recovery cannot make pre-outage samples valid again. */
    for (size_t i=0;i<master->node_count;++i)
        if (!axis_heartbeat_fresh(master,i,now_ms)) invalidate_velocity_axis(master,i);

    if (!canopen_master_service_heartbeat(master, now_ms))
    {
        canopen_master_invalidate_velocity_feedback(master);
        return false;
    }

    /* STM32 FDCAN receives up to 16 in hardware FIFO0. Drain at most
     * two FIFO depths per Supervisor cycle to bound RX work at 500 Hz.
     * Excess frames remain pending for the next poll; transport errors
     * still fail immediately. See Stage C2 continuous-RX regression. */
    for (uint32_t received = 0U;
         received < CANOPEN_MASTER_MAX_RX_PER_POLL; ++received)
    {
        CanFrame frame;

        const CanBackendResult result =
            can_backend_receive(
                master->backend,
                &frame
            );

        if (
            result ==
            CAN_BACKEND_WOULD_BLOCK
        )
        {
            break;
        }

        if (
            result ==
            CAN_BACKEND_ERROR
        )
        {
            if (
                master->sdo.state ==
                CANOPEN_MASTER_SDO_PENDING
            )
            {
                master->sdo.state =
                    CANOPEN_MASTER_SDO_TRANSPORT_ERROR;
            }

            canopen_master_invalidate_velocity_feedback(master);
            return false;
        }

        process_heartbeat(
            master,
            &frame,
            now_ms
        );

        /* CANopen-owner receive observation, 1-ms quantized until
         * the platform supplies a hardware microsecond time source. */
        (void)process_tpdo4(
            master,
            &frame,
            (uint64_t)now_ms * UINT64_C(1000)
        );

        process_velocity_pdo(master,&frame,now_ms);

        process_sdo_response(
            master,
            &frame
        );
    }

    if (
        master->sdo.state ==
            CANOPEN_MASTER_SDO_PENDING &&
        master->sdo_timeout_ms > 0U &&
        (uint32_t)(
            now_ms -
            master->sdo.started_ms
        ) >= master->sdo_timeout_ms
    )
    {
        master->sdo.state =
            CANOPEN_MASTER_SDO_TIMEOUT;
    }

    return true;
}

bool canopen_master_send_nmt_all(
    CanopenMaster *master,
    CanopenNmtCommand command
)
{
    if (!owner_access_allowed(master)) return false;
    if (master != NULL &&
        (command == CANOPEN_NMT_RESET_COMMUNICATION ||
         command == CANOPEN_NMT_RESET_APPLICATION))
        canopen_master_set_drive_permission(master, false);
    if (
        master == NULL ||
        !master->initialized
    )
    {
        return false;
    }

    if (command==CANOPEN_NMT_RESET_COMMUNICATION ||
        command==CANOPEN_NMT_RESET_APPLICATION ||
        command==CANOPEN_NMT_STOP ||
        command==CANOPEN_NMT_PRE_OPERATIONAL)
        canopen_master_invalidate_velocity_feedback(master);

    CanFrame frame;

    if (!canopen_nmt_build(
            command,
            0U,
            &frame))
    {
        return false;
    }

    return
        send_frame(
            master,
            &frame
        );
}

bool canopen_master_send_sync(
    CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        !master->drive_command_permission ||
        !master->initialized
    )
    {
        return false;
    }

    CanFrame frame;

    memset(
        &frame,
        0,
        sizeof(frame)
    );

    frame.id =
        CANOPEN_COBID_SYNC;

    frame.dlc =
        0U;

    return
        send_frame(
            master,
            &frame
        );
}

bool canopen_master_send_target_cycle(
    CanopenMaster *master,
    const int32_t *target_positions,
    size_t target_count
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        !master->drive_command_permission ||
        !master->initialized ||
        target_positions == NULL ||
        target_count != master->node_count
    )
    {
        return false;
    }

    TRACE_CAN_BEGIN();
    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        CanFrame frame;

        if (!avatar_m_drive_build_rpdo4_target(
                &master->drives[i],
                target_positions[i],
                &frame))
        {
            canopen_master_set_drive_permission(master, false);
            TRACE_CAN_END(false);
            return false;
        }

        if (!send_frame(
                master,
                &frame))
        {
            /* Some RPDOs may have been sent; do not send SYNC or allow
             * further cycles until the supervisor's C2B recovery path. */
            canopen_master_set_drive_permission(master, false);
            TRACE_CAN_END(false);
            return false;
        }
    }

    const bool success = canopen_master_send_sync(master);
    if (!success) canopen_master_set_drive_permission(master, false);
    TRACE_CAN_END(success);
    return success;
}

const AvatarMDrive *canopen_master_drive(
    const CanopenMaster *master,
    size_t node_index
)
{
    if (!owner_access_allowed(master)) return NULL;
    if (
        master == NULL ||
        !master->initialized ||
        node_index >= master->node_count
    )
    {
        return NULL;
    }

    return
        &master->drives[node_index];
}

uint32_t canopen_master_tpdo_rx_count(
    const CanopenMaster *master,
    size_t node_index
)
{
    if (!owner_access_allowed(master)) return 0U;
    if (
        master == NULL ||
        !master->initialized ||
        node_index >= master->node_count
    )
    {
        return 0U;
    }

    return
        master->tpdo_rx_count[node_index];
}

bool canopen_master_read_velocity_axis(const CanopenMaster *master,
    size_t node_index, uint32_t now_ms, uint32_t position_max_age_ms,
    uint32_t velocity_max_age_ms, CanopenVelocityAxisFeedback *out)
{
    if (!master || !master->initialized || !owner_access_allowed(master) ||
        node_index>=master->node_count || !out ||
        !position_max_age_ms || position_max_age_ms>INT32_MAX ||
        !velocity_max_age_ms || velocity_max_age_ms>INT32_MAX) return false;
    const AvatarMDrive *drive=&master->drives[node_index];
    const CanopenVelocityRx *p=&master->position_rx[node_index];
    const CanopenVelocityRx *v=&master->velocity_rx[node_index];
    const bool healthy=axis_heartbeat_fresh(master,node_index,now_ms);
    CanopenVelocityAxisFeedback sample={0};
    sample.position=(CanopenVelocityChannel){
        .value=drive->velocity_mode_position.actual_position,
        .statusword=drive->velocity_mode_position.statusword,
        .timestamp_ms=p->timestamp_ms,.sequence=p->sequence,
        .valid=drive->velocity_mode_position_valid,
        .fresh=drive->velocity_mode_position_valid && healthy &&
               (uint32_t)(now_ms-p->timestamp_ms)<=position_max_age_ms};
    sample.velocity=(CanopenVelocityChannel){
        .value=drive->velocity_feedback.actual_speed,
        .statusword=drive->velocity_feedback.statusword,
        .timestamp_ms=v->timestamp_ms,.sequence=v->sequence,
        .valid=drive->velocity_feedback_valid,
        .fresh=drive->velocity_feedback_valid && healthy &&
               (uint32_t)(now_ms-v->timestamp_ms)<=velocity_max_age_ms};
    *out=sample;
    return true;
}

bool canopen_master_velocity_feedback_ready(const CanopenMaster *master,
    uint32_t now_ms, uint32_t position_max_age_ms, uint32_t velocity_max_age_ms)
{
    if (!canopen_master_healthy(master,now_ms)) return false;
    for (size_t i=0;i<master->node_count;++i) {
        CanopenVelocityAxisFeedback sample;
        if (!canopen_master_read_velocity_axis(master,i,now_ms,
                position_max_age_ms,velocity_max_age_ms,&sample) ||
            !sample.position.fresh || !sample.velocity.fresh ||
            !cia402_is_operation_enabled(cia402_get_state(sample.position.statusword)) ||
            !cia402_is_operation_enabled(cia402_get_state(sample.velocity.statusword)))
            return false;
    }
    return true;
}

bool canopen_master_all_feedback_valid(
    const CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        !master->initialized ||
        master->node_count == 0U
    )
    {
        return false;
    }

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        if (!master->drives[i].feedback_valid)
        {
            return false;
        }
    }

    return true;
}

bool canopen_master_all_heartbeats_operational(
    const CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        !master->initialized ||
        master->node_count == 0U
    )
    {
        return false;
    }

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        const AvatarMDrive *drive =
            &master->drives[i];

        if (
            !drive->heartbeat_seen ||
            drive->heartbeat_state !=
                AVATAR_M_HEARTBEAT_STATE_OPERATIONAL ||
            avatar_m_drive_heartbeat_is_alarm(drive)
        )
        {
            return false;
        }
    }

    return true;
}

bool canopen_master_all_drives_operation_enabled(
    const CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return false;
    if (!canopen_master_all_feedback_valid(master))
    {
        return false;
    }

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        if (
            master->drives[i].cia402_state !=
            CIA402_STATE_OPERATION_ENABLED
        )
        {
            return false;
        }
    }

    return true;
}

bool canopen_master_healthy(
    const CanopenMaster *master,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (!canopen_master_all_heartbeats_operational(master))
    {
        return false;
    }

    if (master->heartbeat_timeout_ms == 0U)
    {
        return true;
    }

    for (uint8_t i = 0U; i < master->node_count; ++i)
    {
        if (
            !master->heartbeat_timestamp_valid[i] ||
            (uint32_t)(
                now_ms -
                master->last_heartbeat_ms[i]
            ) > master->heartbeat_timeout_ms
        )
        {
            return false;
        }
    }

    return true;
}

bool canopen_master_ready_for_motion(
    const CanopenMaster *master,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    return
        canopen_master_healthy(
            master,
            now_ms
        ) &&
        canopen_master_all_drives_operation_enabled(
            master
        );
}

CanopenMasterSdoState canopen_master_sdo_state(
    const CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return CANOPEN_MASTER_SDO_TRANSPORT_ERROR;
    if (master == NULL)
    {
        return
            CANOPEN_MASTER_SDO_TRANSPORT_ERROR;
    }

    return
        master->sdo.state;
}

const CanopenSdoResponse *canopen_master_sdo_response(
    const CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return NULL;
    if (
        master == NULL ||
        (
            master->sdo.state !=
                CANOPEN_MASTER_SDO_COMPLETE &&
            master->sdo.state !=
                CANOPEN_MASTER_SDO_ABORT
        )
    )
    {
        return NULL;
    }

    return
        &master->sdo.response;
}

void canopen_master_sdo_clear(
    CanopenMaster *master
)
{
    if (!owner_access_allowed(master)) return;
    if (master == NULL)
    {
        return;
    }

    memset(
        &master->sdo,
        0,
        sizeof(master->sdo)
    );

    master->sdo.state =
        CANOPEN_MASTER_SDO_IDLE;
}

static bool begin_sdo(
    CanopenMaster *master,
    size_t node_index,
    const CanFrame *frame,
    uint16_t index,
    uint8_t subindex,
    bool expects_read,
    uint32_t now_ms
)
{
    if (
        master == NULL ||
        !master->initialized ||
        frame == NULL ||
        node_index >= master->node_count ||
        master->sdo.state ==
            CANOPEN_MASTER_SDO_PENDING
    )
    {
        return false;
    }

    canopen_master_sdo_clear(
        master
    );

    if (!send_frame(
            master,
            frame))
    {
        master->sdo.state =
            CANOPEN_MASTER_SDO_TRANSPORT_ERROR;

        return false;
    }

    master->sdo.state =
        CANOPEN_MASTER_SDO_PENDING;

    master->sdo.node_index =
        (uint8_t)node_index;

    master->sdo.index =
        index;

    master->sdo.subindex =
        subindex;

    master->sdo.expects_read =
        expects_read;

    master->sdo.started_ms =
        now_ms;

    return true;
}

bool canopen_master_begin_set_interpolation_mode(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_set_interpolation_mode(
            &master->drives[node_index],
            &frame))
    {
        return false;
    }

    const bool started=begin_sdo(master,node_index,&frame,0x6060U,0x00U,false,now_ms);
    if (started) invalidate_velocity_axis(master,node_index);
    return started;
}

bool canopen_master_begin_read_work_mode(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_read_work_mode(
            &master->drives[node_index],
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x6060U,
            0x00U,
            true,
            now_ms
        );
}

bool canopen_master_begin_read_mode_display(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_read_mode_display(
            &master->drives[node_index],
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x6061U,
            0x00U,
            true,
            now_ms
        );
}

bool canopen_master_begin_read_identity(
    CanopenMaster *master,
    size_t node_index,
    uint8_t subindex,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count ||
        subindex < 1U ||
        subindex > 4U
    )
    {
        return false;
    }

    CanFrame frame;

    const uint8_t node_id =
        master->drives[node_index].node_id;

    if (!canopen_sdo_build_read(
            node_id,
            0x1018U,
            subindex,
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x1018U,
            subindex,
            true,
            now_ms
        );
}

bool canopen_master_begin_set_heartbeat_period(
    CanopenMaster *master,
    size_t node_index,
    uint16_t heartbeat_period_ms,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_set_heartbeat_period(
            &master->drives[node_index],
            heartbeat_period_ms,
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x1017U,
            0x00U,
            false,
            now_ms
        );
}

bool canopen_master_begin_set_heartbeat_consumer(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (master == NULL || node_index >= master->node_count)
    {
        return false;
    }

    CanFrame frame;
    if (!avatar_m_drive_build_set_heartbeat_consumer(
            &master->drives[node_index],
            CANOPEN_CONTROLLER_NODE_ID,
            CANOPEN_DRIVE_CONSUMER_TIMEOUT_MS,
            &frame))
    {
        return false;
    }

    return begin_sdo(
        master, node_index, &frame,
        CANOPEN_OD_HEARTBEAT_CONSUMER_TIME,
        CANOPEN_DRIVE_CONSUMER_SUBINDEX,
        false, now_ms
    );
}

bool canopen_master_begin_read_heartbeat_consumer(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (master == NULL || node_index >= master->node_count)
    {
        return false;
    }

    CanFrame frame;
    if (!avatar_m_drive_build_read_heartbeat_consumer(
            &master->drives[node_index], &frame))
    {
        return false;
    }

    return begin_sdo(
        master, node_index, &frame,
        CANOPEN_OD_HEARTBEAT_CONSUMER_TIME,
        CANOPEN_DRIVE_CONSUMER_SUBINDEX,
        true, now_ms
    );
}

bool canopen_master_begin_write_controlword(
    CanopenMaster *master,
    size_t node_index,
    uint16_t controlword,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    /* Permit attempts to disable voltage / quick-stop without approval;
     * these commands are not a substitute for a physical STO channel.
     * Every other controlword is denied before building/sending an SDO. */
    if (master == NULL ||
        (!master->drive_command_permission &&
         controlword != 0x0000U && controlword != 0x0002U))
        return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_write_controlword(
            &master->drives[node_index],
            controlword,
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x6040U,
            0x00U,
            false,
            now_ms
        );
}

bool canopen_master_begin_read_statusword(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_read_statusword(
            &master->drives[node_index],
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x6041U,
            0x00U,
            true,
            now_ms
        );
}

bool canopen_master_begin_read_actual_position(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_read_actual_position(
            &master->drives[node_index],
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x6064U,
            0x00U,
            true,
            now_ms
        );
}

bool canopen_master_begin_read_alarm(
    CanopenMaster *master,
    size_t node_index,
    uint32_t now_ms
)
{
    if (!owner_access_allowed(master)) return false;
    if (
        master == NULL ||
        node_index >= master->node_count
    )
    {
        return false;
    }

    CanFrame frame;

    if (!avatar_m_drive_build_read_alarm(
            &master->drives[node_index],
            &frame))
    {
        return false;
    }

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x260EU,
            0x00U,
            true,
            now_ms
        );
}
