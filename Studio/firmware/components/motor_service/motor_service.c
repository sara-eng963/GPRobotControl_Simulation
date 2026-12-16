/* Read-only candidate derived from D05 discovery and DADDR correlation.
 * Single actuator/controller, independent torque isolation required.
 * No NMT, SDO writes, PDO/SYNC, heartbeat restoration, retries or reset.
 */
#include "motor_service.h"
#include "canopen_sdo.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

static MotorServicePlatform platform;
static bool initialized;
static const char *lock_reason;
static char locked_response[64];

typedef struct {
    uint8_t node, nmt;
    unsigned heartbeats;
    int64_t last_heartbeat;
} Observation;

static int64_t now(void) { return platform.now_us(); }

static const char *lock(const char *reason)
{
    if (!lock_reason) {
        lock_reason = reason;
        snprintf(locked_response, sizeof locked_response, "LOCKED_%s", reason);
    }
    return reason;
}

static const char *observe(Observation *o, const CanFrame *f)
{
    uint8_t node = (uint8_t)(f->id & 0x7FU);
    if (node < 1 || node > 126) return "UNEXPECTED_FRAME";
    uint16_t base = f->id & 0x780U;
    if (base == 0x700U) {
        if (f->dlc != 1 || (f->data[0] != 4 && f->data[0] != 5 &&
                             f->data[0] != 127)) return "HEARTBEAT_STATE";
        if (o->heartbeats && o->nmt != f->data[0]) return "HEARTBEAT_CHANGED";
        o->nmt = f->data[0];
        o->heartbeats++;
        o->last_heartbeat = now();
    } else if (!((base == 0x180U && f->dlc == 6) ||
                 (base == 0x280U && f->dlc == 6) ||
                 (base == 0x380U && (f->dlc == 6 || f->dlc == 8)) ||
                 (base == 0x480U && f->dlc == 6))) {
        return "UNEXPECTED_FRAME";
    }
    if (o->node && o->node != node) return "MULTIPLE_NODES";
    o->node = node;
    return NULL;
}

bool motor_service_init(const MotorServicePlatform *dependencies)
{
    // One initialization per boot; reinitialization cannot clear a fault lock.
    if (initialized || !dependencies ||
        !can_backend_valid(&dependencies->can) ||
        !dependencies->prepare_detection || !dependencies->transport_clean ||
        !dependencies->report_transport || !dependencies->recover_transport || !dependencies->now_us ||
        !dependencies->wait) return false;
    platform = *dependencies;
    initialized = true;
    return true;
}

void motor_service_idle(void)
{
    if (!initialized) return;
    // No SDO request is outstanding here. Stale/foreign SDO traffic is a fault.
    for (unsigned i = 0; i < 64; ++i) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) break;
        if (rc != CAN_BACKEND_OK) { lock("RX_BACKEND"); break; }
        if (f.id >= 0x580U && f.id <= 0x67FU) lock("UNSOLICITED_SDO");
    }
}

void motor_service_report_transport(void)
{
    if (initialized) platform.report_transport();
}

const char *motor_service_recover_transport(void)
{
    if (!initialized) return "NOT_INITIALIZED";
    motor_service_idle();
    platform.report_transport();
    if (lock_reason) return locked_response;
    const char *reason = platform.recover_transport();
    // Preserve unsolicited SDO detection even across controller recovery.
    motor_service_idle();
    platform.report_transport();
    if (lock_reason) return locked_response;
    if (reason) return reason;
    return platform.transport_clean() ? NULL : "TRANSPORT";
}

static const char *drain(Observation *o, bool exchange_started)
{
    for (unsigned i = 0; i < 64; ++i) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK)
            return platform.transport_clean() ? NULL :
                (exchange_started ? lock("TRANSPORT") : "TRANSPORT");
        if (rc != CAN_BACKEND_OK) return lock("RX_BACKEND");
        if (f.id >= 0x580U && f.id <= 0x67FU) return lock("UNSOLICITED_SDO");
        const char *e = observe(o, &f);
        if (e) return exchange_started ? lock(e) : e;
    }
    return exchange_started ? lock("RX_BACKLOG") : "RX_BACKLOG";
}

static bool fresh(const Observation *o)
{
    return o->heartbeats && now() - o->last_heartbeat <= 1500000;
}

static const char *read_object(Observation *o, uint16_t index,
                               uint8_t width, uint32_t *value)
{
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o)) return lock("HEARTBEAT_STALE");
    CanFrame request = {0};
    if (!canopen_sdo_build_read(o->node, index, 0, &request))
        return lock("SDO_BUILD");
    if (can_backend_send(&platform.can, &request) != CAN_BACKEND_OK)
        return lock("SDO_TX");
    const int64_t deadline = now() + 250000;
    while (now() < deadline) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) { platform.wait(); continue; }
        if (rc != CAN_BACKEND_OK) return lock("SDO_RX");
        if (f.id == 0x580U + o->node) {
            CanopenSdoResponse reply = {0};
            if (!canopen_sdo_parse_response(o->node, &f, &reply) ||
                reply.index != index || reply.subindex != 0)
                return lock("SDO_CORRELATION");
            if (reply.type == CANOPEN_SDO_RESPONSE_ABORT)
                return lock("SDO_ABORT");
            if (reply.type != CANOPEN_SDO_RESPONSE_READ || reply.data_size != width)
                return lock("SDO_WIDTH_OR_TYPE");
            *value = reply.value;
            e = drain(o, true);
            if (e) return e;
            return fresh(o) ? NULL : lock("HEARTBEAT_STALE");
        }
        e = observe(o, &f);
        if (e) return lock(e);
    }
    // Never retry an uncertain exchange or accept a delayed response later.
    return lock("SDO_TIMEOUT");
}

const char *motor_service_detect(MotorDetection *result)
{
    if (!initialized) return "NOT_INITIALIZED";
    if (!result) return "INTERNAL";
    // Drain stale input before a new passive observation, with no CAN TX.
    motor_service_idle();
    if (lock_reason) return locked_response;
    const char *qualification = platform.prepare_detection();
    if (qualification) return qualification;
    Observation o = {0};
    const int64_t deadline = now() + 3500000;
    while (now() < deadline) {
        const char *e = drain(&o, false);
        if (e) return e;
        platform.wait();
    }
    if (o.heartbeats < 3) return "HEARTBEAT_MISSING";
    if (!fresh(&o)) return "HEARTBEAT_STALE";

    uint32_t id = 0, cw = 0, sw = 0, mode = 0;
    const char *e = read_object(&o, 0x2615, 2, &id);
    if (e) return e;
    if (id != o.node) return lock("NODE_MISMATCH");
    if ((e = read_object(&o, 0x6040, 2, &cw)) ||
        (e = read_object(&o, 0x6041, 2, &sw)) ||
        (e = read_object(&o, 0x6060, 1, &mode))) return e;

    *result = (MotorDetection){.node=o.node, .nmt=o.nmt,
        .configured_node=(uint16_t)id, .controlword=(uint16_t)cw,
        .statusword=(uint16_t)sw, .mode=(uint8_t)mode};
    return NULL;
}
