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
#include "../../ServoDrive/AvatarM/avatar_m_commissioning_profile.h"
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
    if (master && (master->commissioning_hold || master->confirmed_cycle_fault)) {
        /* No automatic heartbeat, NMT Start/reset, configuration or demand.
         * Preserve existing explicit disable/quick-stop and NMT Stop
         * attempts; they do not establish physical safety. */
        if (!frame) return false;
        const bool sdo=frame->id>=0x601U && frame->id<=0x67FU && frame->dlc==8U;
        const bool upload=sdo && frame->data[0]==0x40U &&
            !frame->data[4] && !frame->data[5] && !frame->data[6] && !frame->data[7];
        const bool disable=sdo && frame->data[0]==0x2BU &&
            frame->data[1]==0x40U && frame->data[2]==0x60U && !frame->data[3] &&
            (frame->data[4]==0U || (frame->data[4]==2U && !master->confirmed_cycle_fault)) &&
            !frame->data[5] && !frame->data[6] && !frame->data[7];
        const bool stop=frame->id==0U && frame->dlc==2U && frame->data[0]==2U;
        if (!upload && !disable && !stop) return false;
    }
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
    master->commissioning_hold = config->commissioning_hold;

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
    }

    master->confirmed_poll_ready = false;
    canopen_master_sdo_clear(
        master
    );
}

static bool confirmed_cycle_failed(CanopenMaster *master);

/* Default CiA 301 EMCY identifiers only; actual AVATAR EMCY support and
 * configured COB-IDs remain to be established on hardware. Any configured
 * node's emergency traffic during an armed cycle (even error reset or
 * malformed payload) invalidates permission; never interpret it as rearm. */
static bool configured_emergency(const CanopenMaster *master, const CanFrame *frame)
{
    return frame->id > CANOPEN_EMCY_BASE &&
           frame->id <= CANOPEN_EMCY_BASE + CANOPEN_NODE_ID_MAX &&
           find_node_index(master, (uint8_t)(frame->id - CANOPEN_EMCY_BASE)) >= 0;
}

static bool confirmed_cycle_supported(const CanopenMaster *master)
{
    if (!master || !master->backend) return false;
    const CanBackendConfirmedCycle *ops = master->backend->confirmed_cycle;
    return ops && ops->now_us && ops->send_confirmed && ops->receive_until;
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
    const bool strict = master->backend != NULL &&
                        master->backend->confirmed_cycle_required;
    if (!permitted && master->drive_command_permission && strict)
        master->confirmed_poll_ready = false;
    if (!permitted && master->sdo.state == CANOPEN_MASTER_SDO_PENDING &&
        !master->sdo.expects_read &&
        (master->sdo.index == 0x6040U || master->sdo.index == 0x607AU))
    {
        if (strict) master->confirmed_cycle_fault = true;
        memset(&master->sdo.response, 0, sizeof(master->sdo.response));
        master->sdo.state = CANOPEN_MASTER_SDO_TRANSPORT_ERROR;
    }
    master->drive_command_permission = master->initialized && permitted &&
        !master->commissioning_hold &&
        can_backend_valid(master->backend) && !master->confirmed_cycle_fault &&
        (!master->backend->confirmed_cycle_required || confirmed_cycle_supported(master));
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

    /* HB restoration can clear the AVATAR watchdog alarm. A commissioning
     * hold is not permission to restore heartbeat, even from FAULT/BOOT. */
    if (master->commissioning_hold || master->confirmed_cycle_fault) return true;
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
static bool poll_internal(
    CanopenMaster *master,
    uint32_t now_ms,
    bool service_heartbeat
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

    master->confirmed_poll_ready = false;
    if (!can_backend_valid(master->backend)) {
        canopen_master_set_drive_permission(master, false);
        return false;
    }
    const bool strict = master->backend->confirmed_cycle_required &&
                        confirmed_cycle_supported(master);
    if (strict)
        master->confirmed_poll_start_us =
            master->backend->confirmed_cycle->now_us(master->backend->context);

    /* A reply queued after the timeout cannot rescue an expired SDO.
     * Physical SDOs have no wire-level transaction generation identifier. */
    if (strict && master->sdo.state == CANOPEN_MASTER_SDO_PENDING &&
        master->sdo_timeout_ms > 0U &&
        (uint32_t)(now_ms - master->sdo.started_ms) >= master->sdo_timeout_ms) {
        master->sdo.state = CANOPEN_MASTER_SDO_TIMEOUT;
        if (!master->sdo.expects_read || master->drive_command_permission)
            return confirmed_cycle_failed(master);
    }
    if (strict && master->drive_command_permission &&
        !canopen_master_healthy(master, now_ms))
        return confirmed_cycle_failed(master);

    if (service_heartbeat && !canopen_master_service_heartbeat(master, now_ms))
    {
        if (strict && master->drive_command_permission)
            return confirmed_cycle_failed(master);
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

            if (strict && master->drive_command_permission)
                return confirmed_cycle_failed(master);
            return false;
        }

        if (strict && master->drive_command_permission &&
            configured_emergency(master, &frame))
            return confirmed_cycle_failed(master);

        /* Catch the fault in arrival order, not just the last heartbeat
         * left in the queue. A subsequent 05 must not hide 04/boot-up. */
        if (strict && master->drive_command_permission &&
            frame.id > CANOPEN_HEARTBEAT_BASE &&
            frame.id <= CANOPEN_HEARTBEAT_BASE + CANOPEN_NODE_ID_MAX &&
            find_node_index(master, (uint8_t)(frame.id - CANOPEN_HEARTBEAT_BASE)) >= 0 &&
            (frame.dlc != 1U || frame.data[0] != CANOPEN_HEARTBEAT_OPERATIONAL)) {
            process_heartbeat(master, &frame, now_ms);
            return confirmed_cycle_failed(master);
        }

        process_heartbeat(
            master,
            &frame,
            now_ms
        );

        /* Strict cyclic feedback is collected inside its transaction,
         * not from an unrelated queue or an unsolicited PDO. */
        if (strict && frame.id > CANOPEN_TPDO4_BASE &&
            frame.id <= CANOPEN_TPDO4_BASE + CANOPEN_NODE_ID_MAX &&
            find_node_index(master, (uint8_t)(frame.id - CANOPEN_TPDO4_BASE)) >= 0) {
            if (master->drive_command_permission) {
                return confirmed_cycle_failed(master);
            }
        } else {
        /* CANopen-owner receive observation, 1-ms quantized until
         * the platform supplies a hardware microsecond time source. */
        (void)process_tpdo4(
            master,
            &frame,
            (uint64_t)now_ms * UINT64_C(1000)
        );

        }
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

    if (strict && service_heartbeat && !master->confirmed_cycle_fault) {
        master->confirmed_poll_ms = now_ms;
        master->confirmed_poll_ready = true;
    }
    return true;
}

bool canopen_master_poll(CanopenMaster *master, uint32_t now_ms)
{
    return poll_internal(master, now_ms, true);
}

bool canopen_master_poll_receive_only(CanopenMaster *master, uint32_t now_ms)
{
    return poll_internal(master, now_ms, false);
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

    /* Physical SYNC is private to a fully validated target cycle. */
    if (!can_backend_valid(master->backend) ||
        master->backend->confirmed_cycle_required) return false;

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

/* One poll-to-SYNC budget. This does not replace the Supervisor's
 * release-to-completion deadline or establish hardware WCET. */
#define CONFIRMED_CYCLE_BUDGET_US UINT64_C(2000)
#define CONFIRMED_CYCLE_RX_LIMIT 64U

static bool confirmed_cycle_failed(CanopenMaster *master)
{
    master->confirmed_cycle_fault = true;
    master->confirmed_poll_ready = false;
    /* Keep sequence counters for diagnostics, but never present pre-fault
     * position/status samples as current motion evidence. */
    for (uint8_t i = 0U; i < master->node_count; ++i) {
        master->drives[i].feedback_valid = false;
        master->latest_tpdo[i].valid = false;
    }
    canopen_master_set_drive_permission(master, false);
    return false;
}

void canopen_master_latch_fault_lockout(CanopenMaster *master)
{
    if (!master || !master->initialized || !master->owner_check ||
        !owner_access_allowed(master)) return;
    (void)confirmed_cycle_failed(master);
    if (master->sdo.state == CANOPEN_MASTER_SDO_PENDING &&
        !master->sdo.expects_read) {
        memset(&master->sdo.response, 0, sizeof(master->sdo.response));
        master->sdo.state = CANOPEN_MASTER_SDO_TRANSPORT_ERROR;
    }
}

static bool confirmed_cycle_control_rx(CanopenMaster *master, const CanFrame *frame)
{
    if (configured_emergency(master, frame)) return false;
    if (frame->id > CANOPEN_HEARTBEAT_BASE &&
        frame->id <= CANOPEN_HEARTBEAT_BASE + CANOPEN_NODE_ID_MAX &&
        find_node_index(master, (uint8_t)(frame->id - CANOPEN_HEARTBEAT_BASE)) >= 0) {
        if (frame->dlc != 1U || frame->data[0] != CANOPEN_HEARTBEAT_OPERATIONAL)
            return false;
        /* Age is conservatively anchored to the preceding owner poll. */
        process_heartbeat(master, frame, master->confirmed_poll_ms);
    }
    /* Another controller's SYNC/RPDO traffic invalidates correlation.
     * The contract requires a single controller and no periodic TPDO4. */
    if (frame->id == CANOPEN_COBID_SYNC ||
        (frame->id > CANOPEN_RPDO4_BASE &&
         frame->id <= CANOPEN_RPDO4_BASE + CANOPEN_NODE_ID_MAX))
        return false;
    return true;
}

static bool confirmed_target_cycle(CanopenMaster *master, const int32_t *targets)
{
    if (!confirmed_cycle_supported(master) || !master->confirmed_poll_ready ||
        master->confirmed_cycle_fault || master->sdo.state == CANOPEN_MASTER_SDO_PENDING ||
        master->node_count != JOINT_DRIVE_AXES ||
        master->confirmed_poll_start_us > UINT64_MAX - CONFIRMED_CYCLE_BUDGET_US)
        return confirmed_cycle_failed(master);

    master->confirmed_poll_ready = false;
    const CanBackendConfirmedCycle *ops = master->backend->confirmed_cycle;
    void *ctx = master->backend->context;
    const uint64_t start = master->confirmed_poll_start_us;
    const uint64_t deadline = start + CONFIRMED_CYCLE_BUDGET_US;
    const uint64_t first_now = ops->now_us(ctx);
    if (first_now < start || first_now >= deadline ||
        !canopen_master_healthy(master, master->confirmed_poll_ms +
                               (uint32_t)((first_now-start)/1000U)))
        return confirmed_cycle_failed(master);

    unsigned remaining = CONFIRMED_CYCLE_RX_LIMIT;
    /* Preflight: no old TPDO4 is eligible as evidence of this cycle.
     * The timestamped receive callback is nonblocking for deadline=now. */
    for (;;) {
        const uint64_t now = ops->now_us(ctx);
        if (remaining == 0U || now < first_now || now >= deadline)
            return confirmed_cycle_failed(master);
        --remaining;
        CanFrame f;
        uint64_t received = 0U;
        const CanBackendResult result = ops->receive_until(ctx, &f, now, &received);
        if (result == CAN_BACKEND_WOULD_BLOCK) break;
        if (result != CAN_BACKEND_OK || received > now ||
            (f.id > CANOPEN_TPDO4_BASE && f.id <= CANOPEN_TPDO4_BASE + CANOPEN_NODE_ID_MAX) ||
            !confirmed_cycle_control_rx(master, &f))
            return confirmed_cycle_failed(master);
    }

    CanFrame feedback[JOINT_DRIVE_AXES];
    uint64_t feedback_us[JOINT_DRIVE_AXES];
    uint64_t last = first_now;
    for (uint8_t i = 0U; i < master->node_count; ++i) {
        CanFrame target;
        const uint64_t before = ops->now_us(ctx);
        uint64_t tx_done = 0U;
        if (before < last || before >= deadline || !master->drive_command_permission ||
            !avatar_m_drive_build_rpdo4_target(&master->drives[i], targets[i], &target) ||
            ops->send_confirmed(ctx, &target, deadline, &tx_done) != CAN_BACKEND_OK ||
            tx_done < before || tx_done >= deadline || ops->now_us(ctx) < tx_done)
            return confirmed_cycle_failed(master);
        for (;;) {
            if (remaining == 0U || ops->now_us(ctx) >= deadline)
                return confirmed_cycle_failed(master);
            --remaining;
            CanFrame f;
            uint64_t rx_us = 0U;
            if (ops->receive_until(ctx, &f, deadline, &rx_us) != CAN_BACKEND_OK ||
                rx_us >= deadline || ops->now_us(ctx) < rx_us)
                return confirmed_cycle_failed(master);
            if (f.id > CANOPEN_TPDO4_BASE &&
                f.id <= CANOPEN_TPDO4_BASE + CANOPEN_NODE_ID_MAX) {
                AvatarMFeedback parsed;
                if (rx_us <= tx_done ||
                    !avatar_m_parse_tpdo4(master->drives[i].node_id, &f, &parsed) ||
                    cia402_get_state(parsed.statusword) != CIA402_STATE_OPERATION_ENABLED)
                    return confirmed_cycle_failed(master);
                feedback[i] = f;
                feedback_us[i] = rx_us;
                last = rx_us;
                break;
            }
            if (!confirmed_cycle_control_rx(master, &f))
                return confirmed_cycle_failed(master);
        }
    }

    /* No feedback publication or SYNC until all six replies validate. */
    /* Catch queued duplicate or unsolicited feedback and alarms before
     * releasing the staged targets. This is not an atomic bus barrier:
     * the board's independent stop remains required. */
    for (;;) {
        const uint64_t now = ops->now_us(ctx);
        if (remaining == 0U || now < last || now >= deadline)
            return confirmed_cycle_failed(master);
        --remaining;
        CanFrame f;
        uint64_t received = 0U;
        const CanBackendResult result = ops->receive_until(ctx, &f, now, &received);
        if (result == CAN_BACKEND_WOULD_BLOCK) break;
        if (result != CAN_BACKEND_OK || received > now ||
            (f.id > CANOPEN_TPDO4_BASE && f.id <= CANOPEN_TPDO4_BASE + CANOPEN_NODE_ID_MAX) ||
            !confirmed_cycle_control_rx(master, &f))
            return confirmed_cycle_failed(master);
    }
    const uint64_t before_sync = ops->now_us(ctx);
    uint64_t sync_done = 0U;
    CanFrame sync;
    avatar_m_build_sync(&sync);
    if (before_sync < last || before_sync >= deadline ||
        !master->drive_command_permission ||
        !canopen_master_healthy(master, master->confirmed_poll_ms +
                               (uint32_t)((before_sync-start)/1000U)) ||
        ops->send_confirmed(ctx, &sync, deadline, &sync_done) != CAN_BACKEND_OK ||
        sync_done < before_sync || sync_done >= deadline ||
        ops->now_us(ctx) < sync_done || ops->now_us(ctx) >= deadline)
        return confirmed_cycle_failed(master);
    for (uint8_t i = 0U; i < master->node_count; ++i)
        (void)process_tpdo4(master, &feedback[i], feedback_us[i]);
    return true;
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

    if (!can_backend_valid(master->backend)) {
        canopen_master_set_drive_permission(master, false);
        return false;
    }
    TRACE_CAN_BEGIN();
    if (master->backend->confirmed_cycle_required) {
        const bool ok = confirmed_target_cycle(master, target_positions);
        TRACE_CAN_END(ok);
        return ok;
    }
    /* Queue-only legacy simulation, not the physical transaction path. */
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
        master != NULL && !master->confirmed_cycle_fault &&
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

    return
        begin_sdo(
            master,
            node_index,
            &frame,
            0x6060U,
            0x00U,
            false,
            now_ms
        );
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

bool canopen_master_begin_set_rpdo4_synchronous(
    CanopenMaster *master, size_t node_index, uint32_t now_ms)
{
    if (!owner_access_allowed(master) || !master ||
        !master->initialized || node_index >= master->node_count ||
        master->drive_command_permission)
        return false;
    CanFrame frame;
    if (!canopen_sdo_build_write_u8(master->drives[node_index].node_id,
            CANOPEN_OD_RPDO4_COMMUNICATION, CANOPEN_PDO_SUBINDEX_TRANSMISSION_TYPE,
            AVATAR_M_REQUIRED_RPDO4_TYPE, &frame))
        return false;
    return begin_sdo(master, node_index, &frame, CANOPEN_OD_RPDO4_COMMUNICATION,
                     CANOPEN_PDO_SUBINDEX_TRANSMISSION_TYPE, false, now_ms);
}

bool canopen_master_begin_read_startup_check(
    CanopenMaster *master, size_t node_index, unsigned check, uint32_t now_ms)
{
    if (!owner_access_allowed(master) || !master ||
        !master->initialized || node_index >= master->node_count)
        return false;
    const uint8_t node = master->drives[node_index].node_id;
    AvatarMStartupRequirement requirement;
    CanFrame frame;
    if (!avatar_m_startup_requirement(node, check, &requirement) ||
        !canopen_sdo_build_read(node, requirement.index, requirement.subindex, &frame))
        return false;
    return begin_sdo(master, node_index, &frame, requirement.index,
                     requirement.subindex, true, now_ms);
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

/* BOOT-only neutral target initialization. Do not introduce a permission
 * bypass for 607A: even a nominal hold target is actuation-capable. */
bool canopen_master_begin_write_neutral_target(CanopenMaster *master, size_t node_index,
                                                uint32_t raw_position, uint32_t now_ms)
{
    if (!owner_access_allowed(master) || master == NULL ||
        master->owner_check == NULL || !master->drive_command_permission ||
        node_index >= master->node_count)
        return false;
    CanFrame frame;
    if (!canopen_sdo_build_write_u32(master->drives[node_index].node_id,
                                    0x607AU, 0U, raw_position, &frame))
        return false;
    return begin_sdo(master, node_index, &frame, 0x607AU, 0U, false, now_ms);
}

bool canopen_master_begin_read_target_position(CanopenMaster *master, size_t node_index,
                                               uint32_t now_ms)
{
    if (!owner_access_allowed(master) || master == NULL || node_index >= master->node_count)
        return false;
    CanFrame frame;
    if (!canopen_sdo_build_read(master->drives[node_index].node_id, 0x607AU, 0U, &frame))
        return false;
    return begin_sdo(master, node_index, &frame, 0x607AU, 0U, true, now_ms);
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

bool canopen_master_begin_read_observation(CanopenMaster *master, size_t node_index,
                                           uint16_t index, uint32_t now_ms)
{
    if (!owner_access_allowed(master) || !master || !master->initialized ||
        node_index>=master->node_count) return false;
    switch(index) {
        case 0x6040U: case 0x6041U: case 0x260EU: case 0x261CU:
        case 0x2613U: case 0x607AU: case 0x6064U: case 0x606CU: case 0x6060U:
            break;
        default: return false;
    }
    CanFrame frame;
    if (!canopen_sdo_build_read(master->drives[node_index].node_id,index,0U,&frame))
        return false;
    return begin_sdo(master,node_index,&frame,index,0U,true,now_ms);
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
