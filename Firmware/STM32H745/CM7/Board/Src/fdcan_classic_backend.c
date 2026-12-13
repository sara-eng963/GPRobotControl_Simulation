/*
 * STM32H745 CM7 CANopen physical transport using official STM32CubeH7 HAL1.
 * Not an FDCAN initializer: CubeMX must first generate clocks/pins/Message RAM.
 * Absent HAL_FDCAN_MODULE_ENABLED, deliberately compiles to no adapter.
 */
#include "main.h"

#if defined(HAL_FDCAN_MODULE_ENABLED)

#include "fdcan_classic_backend.h"
#include <string.h>

/* HAL1 uses DLC codes, not arbitrary byte counts. Classic CAN's valid
 * values are 0..8, but keep explicit official HAL constants here. */
static const uint32_t k_dlc[CAN_CLASSIC_MAX_DATA_BYTES + 1U] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

static bool fdcan_running(const FdcanClassicBackend *state)
{
    if (state == NULL || !state->started || state->transport_fault || state->handle == NULL ||
        HAL_FDCAN_GetState(state->handle) != HAL_FDCAN_STATE_BUSY)
        return false;

    FDCAN_ProtocolStatusTypeDef status = {0};
    return HAL_FDCAN_GetProtocolStatus(state->handle, &status) == HAL_OK &&
           status.BusOff == 0U && status.ErrorPassive == 0U &&
           !__HAL_FDCAN_GET_FLAG(state->handle, FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) &&
           !__HAL_FDCAN_GET_FLAG(state->handle, FDCAN_FLAG_TX_EVT_FIFO_ELT_LOST);
}

static CanBackendResult fdcan_send(void *context, const CanFrame *frame)
{
    FdcanClassicBackend *state = (FdcanClassicBackend *)context;
    if (!fdcan_running(state) || frame == NULL ||
        frame->id > CAN_STANDARD_ID_MAX ||
        frame->dlc > CAN_CLASSIC_MAX_DATA_BYTES)
        return CAN_BACKEND_ERROR;

    if (HAL_FDCAN_GetTxFifoFreeLevel(state->handle) == 0U)
        return CAN_BACKEND_WOULD_BLOCK;

    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = frame->id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = k_dlc[frame->dlc];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    /* HAL requires a non-null buffer even for a DLC=0 heartbeat/SYNC. */
    return HAL_FDCAN_AddMessageToTxFifoQ(
        state->handle, &header, frame->data) == HAL_OK
        ? CAN_BACKEND_OK : CAN_BACKEND_ERROR;
}

static CanBackendResult fdcan_receive_raw(void *context, CanFrame *frame,
                                         uint16_t *raw_timestamp)
{
    FdcanClassicBackend *state = (FdcanClassicBackend *)context;
    if (!fdcan_running(state) || frame == NULL)
        return CAN_BACKEND_ERROR;

    if (HAL_FDCAN_GetRxFifoFillLevel(state->handle, FDCAN_RX_FIFO0) == 0U) {
        if (state->clock_us != NULL)
            state->last_rx_empty_us = state->clock_us(state->clock_context);
        return CAN_BACKEND_WOULD_BLOCK;
    }

    FDCAN_RxHeaderTypeDef header = {0};
    /* Capacity 64 protects the HAL copy even if a malformed FD frame arrives
     * despite the Classic CAN configuration. Never pass it to CANopen. */
    uint8_t payload[64] = {0};
    if (HAL_FDCAN_GetRxMessage(
            state->handle, FDCAN_RX_FIFO0, &header, payload) != HAL_OK)
        return CAN_BACKEND_ERROR;

    if (header.IdType != FDCAN_STANDARD_ID ||
        header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_CLASSIC_CAN ||
        header.Identifier > CAN_STANDARD_ID_MAX ||
        header.DataLength > FDCAN_DLC_BYTES_8)
        return CAN_BACKEND_ERROR;

    CanFrame received = {0};
    received.id = (uint16_t)header.Identifier;
    received.dlc = (uint8_t)header.DataLength;
    memcpy(received.data, payload, received.dlc);
    *frame = received;
    if (raw_timestamp != NULL) *raw_timestamp = (uint16_t)header.RxTimestamp;
    return CAN_BACKEND_OK;
}

/* Bounded poll loops also terminate when the board clock stops. These
 * iteration ceilings are not measured WCET guarantees. */
#define FDCAN_CONFIRMED_MAX_POLLS 4096U
#define FDCAN_TIMESTAMP_WINDOW_US UINT64_C(10000)

static uint64_t fdcan_clock(void *context)
{
    FdcanClassicBackend *state = context;
    return state->clock_us(state->clock_context);
}

static CanBackendResult fdcan_latch_fault(FdcanClassicBackend *state,
                                          uint32_t pending_mask)
{
    state->transport_fault = true;
    if (pending_mask != 0U)
        (void)HAL_FDCAN_AbortTxRequest(state->handle, pending_mask);
    /* Request containment, not proof of cancellation or motor stopping.
     * A frame already on the wire cannot be recalled. No auto restart. */
    if (state->started && HAL_FDCAN_Stop(state->handle) == HAL_OK)
        state->started = false;
    return CAN_BACKEND_ERROR;
}

static bool fdcan_recent_empty(const FdcanClassicBackend *state, uint64_t now)
{
    return now >= state->last_rx_empty_us &&
           now - state->last_rx_empty_us <= FDCAN_TIMESTAMP_WINDOW_US;
}

static CanBackendResult fdcan_receive(void *context, CanFrame *frame)
{
    FdcanClassicBackend *state = context;
    if (state != NULL && state->clock_us != NULL &&
        !fdcan_recent_empty(state, fdcan_clock(state)))
        return fdcan_latch_fault(state, 0U);
    return fdcan_receive_raw(context, frame, NULL);
}

static CanBackendResult fdcan_send_confirmed(void *context, const CanFrame *frame,
                                             uint64_t deadline, uint64_t *done)
{
    FdcanClassicBackend *state = context;
    if (!fdcan_running(state) || state->clock_us == NULL || frame == NULL ||
        done == NULL || frame->id > CAN_STANDARD_ID_MAX ||
        frame->dlc > CAN_CLASSIC_MAX_DATA_BYTES)
        return CAN_BACKEND_ERROR;
    FDCAN_HandleTypeDef *h = state->handle;
    uint64_t previous = fdcan_clock(state);
    uint32_t pending = 0U;
    if (previous >= deadline ||
        __HAL_FDCAN_GET_FLAG(h, FDCAN_FLAG_TX_EVT_FIFO_NEW_DATA))
        return fdcan_latch_fault(state, 0U);

    /* Prior queue-only traffic must leave the FIFO before the exact
     * event-bearing request. Only the single CANopen owner may use it. */
    unsigned polls;
    for (polls = 0U; polls < FDCAN_CONFIRMED_MAX_POLLS; ++polls) {
        const uint64_t now = fdcan_clock(state);
        if (!fdcan_running(state) || now < previous || now >= deadline)
            return fdcan_latch_fault(state, 0U);
        previous = now;
        if (HAL_FDCAN_GetTxFifoFreeLevel(h) == h->Init.TxFifoQueueElmtsNbr)
            break;
    }
    if (polls == FDCAN_CONFIRMED_MAX_POLLS)
        return fdcan_latch_fault(state, 0U);

    FDCAN_TxHeaderTypeDef header = {0};
    header.Identifier = frame->id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = k_dlc[frame->dlc];
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
    header.MessageMarker = ++state->marker;
    if (fdcan_clock(state) >= deadline ||
        HAL_FDCAN_AddMessageToTxFifoQ(h, &header, frame->data) != HAL_OK)
        return fdcan_latch_fault(state, 0U);
    pending = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(h);
    if (pending == 0U || (pending & (pending - 1U)) != 0U)
        return fdcan_latch_fault(state, pending);

    for (polls = 0U; polls < FDCAN_CONFIRMED_MAX_POLLS; ++polls) {
        const uint64_t now = fdcan_clock(state);
        if (!fdcan_running(state) || now < previous || now >= deadline)
            return fdcan_latch_fault(state, pending);
        previous = now;
        if (!__HAL_FDCAN_GET_FLAG(h, FDCAN_FLAG_TX_EVT_FIFO_NEW_DATA))
            continue;
        FDCAN_TxEventFifoTypeDef event = {0};
        if (HAL_FDCAN_GetTxEvent(h, &event) != HAL_OK ||
            event.EventType != FDCAN_TX_EVENT ||
            event.Identifier != header.Identifier ||
            event.IdType != header.IdType || event.TxFrameType != header.TxFrameType ||
            event.DataLength != header.DataLength || event.FDFormat != header.FDFormat ||
            event.BitRateSwitch != header.BitRateSwitch ||
            event.MessageMarker != header.MessageMarker)
            return fdcan_latch_fault(state, pending);
        __HAL_FDCAN_CLEAR_FLAG(h, FDCAN_FLAG_TX_EVT_FIFO_NEW_DATA);
        /* HAL's event timestamp is SOF, NOT completion. Event dequeue
         * proves successful TX; use the monotonic observation as an upper
         * bound on completion, even if it rejects an otherwise fast reply. */
        const uint64_t observed = fdcan_clock(state);
        if (!fdcan_running(state) || observed < now || observed >= deadline)
            return fdcan_latch_fault(state, pending);
        *done = observed;
        return CAN_BACKEND_OK;
    }
    return fdcan_latch_fault(state, pending);
}

static CanBackendResult fdcan_receive_until(void *context, CanFrame *frame,
                                            uint64_t deadline, uint64_t *stamp)
{
    FdcanClassicBackend *state = context;
    if (!fdcan_running(state) || state->clock_us == NULL ||
        frame == NULL || stamp == NULL)
        return CAN_BACKEND_ERROR;
    uint64_t previous = fdcan_clock(state);
    const bool nonblocking = deadline <= previous;
    for (unsigned polls = 0U; polls < FDCAN_CONFIRMED_MAX_POLLS; ++polls) {
        const uint64_t now = fdcan_clock(state);
        if (now < previous || !fdcan_recent_empty(state, now))
            return fdcan_latch_fault(state, 0U);
        if (!nonblocking && now >= deadline) return CAN_BACKEND_WOULD_BLOCK;
        previous = now;
        uint16_t raw = 0U;
        const CanBackendResult result = fdcan_receive_raw(state, frame, &raw);
        if (result == CAN_BACKEND_ERROR) return fdcan_latch_fault(state, 0U);
        if (result == CAN_BACKEND_WOULD_BLOCK) {
            if (nonblocking) return result;
            continue;
        }
        /* RX SOF is a conservative lower bound on frame arrival.
         * Counter age is unambiguous only with frequent FIFO-empty checks.
         * Board qualification supplies error bound including clock drift
         * and timestamp quantization. Never substitute dequeue time. */
        const uint64_t before = fdcan_clock(state);
        const uint16_t counter = HAL_FDCAN_GetTimestampCounter(state->handle);
        const uint64_t after = fdcan_clock(state);
        const uint32_t age = (uint16_t)(counter - raw);
        const uint64_t total_age = (uint64_t)age + state->timestamp_error_us;
        if (!fdcan_running(state) || before < now || after < before ||
            !fdcan_recent_empty(state, after) ||
            after - before > state->timestamp_error_us ||
            age > FDCAN_TIMESTAMP_WINDOW_US || before < total_age ||
            (!nonblocking && after >= deadline))
            return fdcan_latch_fault(state, 0U);
        *stamp = before - total_age;
        return CAN_BACKEND_OK;
    }
    return fdcan_latch_fault(state, 0U);
}

static const CanBackendConfirmedCycle fdcan_confirmed_ops = {
    .now_us = fdcan_clock,
    .send_confirmed = fdcan_send_confirmed,
    .receive_until = fdcan_receive_until
};

bool fdcan_classic_backend_bind_confirmed(
    FdcanClassicBackend *state, CanBackend *interface,
    uint64_t (*clock_us)(void *context), void *clock_context,
    uint32_t timestamp_error_us)
{
    if (!fdcan_running(state) || interface == NULL ||
        interface->context != state || interface->send != fdcan_send ||
        interface->receive != fdcan_receive ||
        !interface->confirmed_cycle_required || interface->confirmed_cycle != NULL ||
        !state->timestamp_configured || state->clock_us != NULL ||
        clock_us == NULL || timestamp_error_us == 0U ||
        timestamp_error_us > 100U ||
        HAL_FDCAN_GetTxFifoFreeLevel(state->handle) !=
            state->handle->Init.TxFifoQueueElmtsNbr ||
        HAL_FDCAN_GetRxFifoFillLevel(state->handle, FDCAN_RX_FIFO0) != 0U ||
        __HAL_FDCAN_GET_FLAG(state->handle, FDCAN_FLAG_TX_EVT_FIFO_NEW_DATA))
        return false;
    state->clock_us = clock_us;
    state->clock_context = clock_context;
    state->timestamp_error_us = timestamp_error_us;
    state->last_rx_empty_us = clock_us(clock_context);
    interface->confirmed_cycle = &fdcan_confirmed_ops;
    return true;
}

static void fdcan_close(void *context)
{
    FdcanClassicBackend *state = (FdcanClassicBackend *)context;
    if (state == NULL || !state->started || state->handle == NULL)
        return;

    (void)HAL_FDCAN_Stop(state->handle);
    state->started = false;
}

/* Never change CAN bit timing here. The generated HAL_FDCAN_Init owns it. */
bool fdcan_classic_backend_open(FdcanClassicBackend *state,
                                   CanBackend *interface,
                                   FDCAN_HandleTypeDef *fdcan)
{
    if (state == NULL || interface == NULL || fdcan == NULL ||
        HAL_FDCAN_GetState(fdcan) != HAL_FDCAN_STATE_READY ||
        fdcan->Init.FrameFormat != FDCAN_FRAME_CLASSIC ||
        fdcan->Init.Mode != FDCAN_MODE_NORMAL ||
        fdcan->Init.TxFifoQueueMode != FDCAN_TX_FIFO_OPERATION ||
        fdcan->Init.TxFifoQueueElmtsNbr < 16U ||
        fdcan->Init.RxFifo0ElmtsNbr < 16U ||
        fdcan->Init.TxElmtSize != FDCAN_DATA_BYTES_8 ||
        fdcan->Init.RxFifo0ElmtSize != FDCAN_DATA_BYTES_8)
        return false;

    /* Accept 11-bit CANopen traffic; reject all extended/remote traffic.
     * Global filter is an official ST HAL1 API, not custom register writes.
     * A later bounded acceptance-filter set can reduce unrelated bus load. */
    if (HAL_FDCAN_ConfigGlobalFilter(
            fdcan,
            FDCAN_ACCEPT_IN_RX_FIFO0,
            FDCAN_REJECT,
            FDCAN_REJECT_REMOTE,
            FDCAN_REJECT_REMOTE) != HAL_OK)
        return false;

    const bool timestamp_candidate = fdcan->Init.TxEventsNbr > 0U &&
        fdcan->Init.TxBuffersNbr == 0U && fdcan->Init.AutoRetransmission == DISABLE;
    if (timestamp_candidate &&
        (HAL_FDCAN_ConfigTimestampCounter(fdcan, FDCAN_TIMESTAMP_PRESC_1) != HAL_OK ||
         HAL_FDCAN_EnableTimestampCounter(fdcan, FDCAN_TIMESTAMP_INTERNAL) != HAL_OK))
        return false;
    if (HAL_FDCAN_Start(fdcan) != HAL_OK)
        return false;

    memset(state, 0, sizeof(*state));
    state->handle = fdcan;
    state->started = true;
    state->timestamp_configured = timestamp_candidate;
    interface->context = state;
    interface->send = fdcan_send;
    interface->receive = fdcan_receive;
    interface->close = fdcan_close;
    /* Explicit board attachment is mandatory; current generated config
     * has no TX event RAM, so it cannot provide confirmed cycles. */
    interface->confirmed_cycle_required = true;
    interface->confirmed_cycle = NULL;
    return true;
}

#endif /* HAL_FDCAN_MODULE_ENABLED */
