/* Detection and explicit address commissioning based on D05/DADDR.
 * Single actuator/controller, independent torque isolation required.
 * Address/save and explicitly authorized common configuration; no enable or motion.
 */
#include "motor_service.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

static MotorServicePlatform platform;
static bool initialized;
static const char *lock_reason;
static char locked_response[64];

typedef struct {
    uint8_t node, nmt, request_node, response_node, alternate_response;
    unsigned heartbeats;
    bool preop_pending, initialization_changed;
    int64_t last_heartbeat;
} Observation;

/* One commissioning operation at a time, held in MCU RAM, never auto-saved.
 * A live heartbeat can change before the stored address is activated. */
static struct {
    uint8_t phase, target, active, request_node, response_node;
    int64_t last_heartbeat;
    bool continuity_lost, interruption_seen;
} configuration;

static int64_t now(void) { return platform.now_us(); }

static const char *lock(const char *reason)
{
    if (!lock_reason) {
        lock_reason = reason;
        snprintf(locked_response, sizeof locked_response, "LOCKED_%s", reason);
    }
    return reason;
}

/* Observe continuity during commissioning only. Not proof of motor identity
 * or physical power history; the operator must repower the same motor. */
static void track_configuration(const CanFrame *f)
{
    if (!configuration.phase) return;
    int64_t t = now();
    bool gap = t - configuration.last_heartbeat > 1500000;
    if (configuration.phase == 1 && gap) configuration.continuity_lost = true;
    if (configuration.phase == 2 && gap) configuration.interruption_seen = true;
    if (!f || f->id < 0x701U || f->id > 0x77EU) return;
    uint8_t n = (uint8_t)(f->id - 0x700U);
    if (configuration.phase == 1) {
        if (n != configuration.active || f->dlc != 1 || f->data[0] != 5)
            configuration.continuity_lost = true;
        else configuration.last_heartbeat = t;
    } else if ((n == configuration.active || n == configuration.target) && f->dlc == 1) {
        if (f->data[0] == 0) configuration.interruption_seen = true;
        configuration.last_heartbeat = t;
    }
}

static const char *observe(Observation *o, const CanFrame *f)
{
    track_configuration(f);
    uint8_t node = (uint8_t)(f->id & 0x7FU);
    if (node < 1 || node > 126) return "UNEXPECTED_FRAME";
    uint16_t base = f->id & 0x780U;
    if (base == 0x700U) {
        if (f->dlc != 1 || (f->data[0] != 4 && f->data[0] != 5 &&
                             f->data[0] != 127)) return "HEARTBEAT_STATE";
        if (o->heartbeats && o->nmt != f->data[0] &&
            !(o->preop_pending && o->nmt == 5 && f->data[0] == 127))
            return "HEARTBEAT_CHANGED";
        if (o->preop_pending && f->data[0] == 127) o->preop_pending = false;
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
        track_configuration(&f);
    }
    track_configuration(NULL);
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

/* Exact node/index/subindex/type correlation; only the route-learning read
 * may accept a reply from either of the two explicitly known addresses. */
static const char *exchange_sub(Observation *o, uint16_t index, uint8_t sub,
                            uint8_t width, bool write, uint32_t *value,
                            bool route_probe, bool initialization_write)
{
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o)) return lock("HEARTBEAT_STALE");
    CanFrame request = {0};
    bool address_write = write && sub == 0 && width == 2 &&
        ((index == 0x2614 && *value == 1) ||
         (index == 0x2615 && *value >= 1 && *value <= 126));
    bool init_write = write && initialization_write &&
        ((sub == 0 && width == 2 &&
            ((index == 0x6040 && *value == 0) ||
             (index == 0x261d && (*value == 3503 || *value == 7003)) ||
             (index == 0x1017 && o->nmt == 127 && (*value == 100 || *value == 1000)))) ||
         (width == 4 &&
            ((sub == 1 && index == 0x1016 &&
                (*value == 0x007f03e8 || *value == 0x007f07d0)) ||
             (sub == 0 && index == 0x6081 && (*value == 0 || *value == 100)) ||
             (sub == 0 && index == 0x6083 && (*value == 100 || *value == 1000)))));
    if (write && !(address_write || init_write)) return lock("WRITE_ALLOWLIST");
    bool built = !write ? canopen_sdo_build_read(o->request_node, index, sub, &request) :
        width == 2 ? canopen_sdo_build_write_u16(o->request_node, index, sub,
                                               (uint16_t)*value, &request) :
        width == 4 ? canopen_sdo_build_write_u32(o->request_node, index, sub,
                                               *value, &request) : false;
    if (!built) return lock("SDO_BUILD");
    if (can_backend_send(&platform.can, &request) != CAN_BACKEND_OK)
        return lock("SDO_TX");
    const int64_t deadline = now() + 250000;
    while (now() < deadline) {
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) { platform.wait(); continue; }
        if (rc != CAN_BACKEND_OK) return lock("SDO_RX");
        uint8_t reply_node = (uint8_t)(f.id & 0x7FU);
        if ((f.id & 0x780U) == 0x580U &&
            (reply_node == o->response_node ||
             (route_probe && reply_node == o->alternate_response))) {
            CanopenSdoResponse reply = {0};
            if (!canopen_sdo_parse_response(reply_node, &f, &reply) ||
                reply.index != index || reply.subindex != sub)
                return lock("SDO_CORRELATION");
            if (reply.type == CANOPEN_SDO_RESPONSE_ABORT)
                return lock("SDO_ABORT");
            if (write ? reply.type != CANOPEN_SDO_RESPONSE_WRITE_OK :
                (reply.type != CANOPEN_SDO_RESPONSE_READ || reply.data_size != width))
                return lock("SDO_WIDTH_OR_TYPE");
            if (!write) *value = reply.value;
            o->response_node = reply_node;
            e = drain(o, true);
            if (e) return e;
            return fresh(o) ? NULL : lock("HEARTBEAT_STALE");
        }
        e = observe(o, &f);
        if (e) return lock(e);
    }
    // A clean, read-only route probe may time out. No download is retried.
    if (route_probe && platform.transport_clean() && fresh(o))
        return "ROUTE_NO_REPLY";
    return lock("SDO_TIMEOUT");
}

static const char *exchange(Observation *o, uint16_t index, uint8_t width,
                            bool write, uint32_t *value, bool route_probe)
{
    return exchange_sub(o, index, 0, width, write, value, route_probe, false);
}

static const char *read_object(Observation *o, uint16_t index, uint8_t width,
                               uint32_t *value)
{
    return exchange(o, index, width, false, value, false);
}

static const char *discover(Observation *o)
{
    if (!initialized) return "NOT_INITIALIZED";
    motor_service_idle();
    if (lock_reason) return locked_response;
    const char *e = platform.prepare_detection();
    if (e) return e;
    const int64_t deadline = now() + 3500000;
    while (now() < deadline) {
        e = drain(o, false);
        if (e) return e;
        platform.wait();
    }
    if (o->heartbeats < 3) return "HEARTBEAT_MISSING";
    if (!fresh(o)) return "HEARTBEAT_STALE";
    o->request_node = o->response_node = o->node;
    return NULL;
}

static const char *snapshot(Observation *o, MotorDetection *result)
{
    uint32_t id = 0, cw = 0, sw = 0, mode = 0, flag = 0;
    const char *e;
    if ((e = read_object(o, 0x2615, 2, &id)) ||
        (e = read_object(o, 0x6040, 2, &cw)) ||
        (e = read_object(o, 0x6041, 2, &sw)) ||
        (e = read_object(o, 0x6060, 1, &mode)) ||
        (e = read_object(o, 0x2614, 2, &flag))) return e;
    if (id < 1 || id > 126 || flag > 2) return lock("CONFIG_READBACK");
    *result = (MotorDetection){.node=o->node, .nmt=o->nmt,
        .configured_node=(uint16_t)id, .controlword=(uint16_t)cw,
        .statusword=(uint16_t)sw, .mode=(uint8_t)mode,
        .save_flag=(uint8_t)flag, .phase=configuration.phase};
    return NULL;
}

static const char *pending_route(Observation *o)
{
    if (configuration.continuity_lost || o->node != configuration.active ||
        o->nmt != 5) return "APPLIED_ADDRESS_CONTINUITY_LOST";
    o->request_node = configuration.request_node;
    o->response_node = configuration.response_node;
    return NULL;
}

const char *motor_service_detect(MotorDetection *result)
{
    if (!result) return "INTERNAL";
    Observation o = {0};
    const char *e = discover(&o);
    if (e) return e;
    if (configuration.phase == 1 && (e = pending_route(&o))) return e;
    if (configuration.phase == 2) {
        if (!configuration.interruption_seen) return "REPOWER_REQUIRED";
        if (o.node != configuration.target) return "NEW_NODE_NOT_ACTIVE";
    }
    if ((e = snapshot(&o, result))) return e;
    if (configuration.phase == 1) {
        if (result->configured_node != configuration.target)
            return lock("ADDRESS_READBACK");
        configuration.last_heartbeat = o.last_heartbeat;
    } else if (result->configured_node != o.node) return "NODE_MISMATCH";
    if (configuration.phase == 2) {
        configuration.phase = 0;
        result->phase = 3;
    }
    return NULL;
}

/* Accept only the old/new identifiers during the single address download
 * transition. No retry of the download, even if its ACK is lost. */
static const char *change_address(Observation *o, uint8_t target)
{
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o)) return "HEARTBEAT_STALE";
    const uint8_t old = o->node;
    CanFrame request = {0};
    if (!canopen_sdo_build_write_u16(old, 0x2615, 0, target, &request))
        return lock("SDO_BUILD");
    if (can_backend_send(&platform.can, &request) != CAN_BACKEND_OK)
        return lock("ADDRESS_TX");
    Observation old_obs = {0}, new_obs = {0};
    bool ack = false;
    const int64_t deadline = now() + 2500000;
    while (now() < deadline) {
        if (!platform.transport_clean()) return lock("ADDRESS_TRANSPORT");
        CanFrame f = {0};
        CanBackendResult rc = can_backend_receive(&platform.can, &f);
        if (rc == CAN_BACKEND_WOULD_BLOCK) { platform.wait(); continue; }
        if (rc != CAN_BACKEND_OK) return lock("ADDRESS_RX");
        uint8_t n = (uint8_t)(f.id & 0x7FU);
        if (n != old && n != target) return lock("ADDRESS_UNEXPECTED_NODE");
        if ((f.id & 0x780U) == 0x580U) {
            CanopenSdoResponse reply = {0};
            if (ack || !canopen_sdo_parse_response(n, &f, &reply) ||
                reply.index != 0x2615 || reply.subindex != 0 ||
                reply.type != CANOPEN_SDO_RESPONSE_WRITE_OK)
                return lock("ADDRESS_REPLY");
            ack = true;
        } else {
            Observation *seen = n == old ? &old_obs : &new_obs;
            if ((e = observe(seen, &f))) return lock(e);
            if (seen->heartbeats && seen->nmt != 5) return lock("ADDRESS_NMT");
        }
    }
    // Require one currently fresh heartbeat stream, not merely the ACK.
    bool old_live = fresh(&old_obs), new_live = fresh(&new_obs);
    if (old_live == new_live) return lock("ADDRESS_TRANSITION");
    *o = new_live ? new_obs : old_obs;
    o->request_node = old;
    o->response_node = old;
    o->alternate_response = target;
    uint32_t value = 0;
    // Distinct probe indexes avoid treating a delayed old-route reply as the
    // new-route reply. Only the clean read-only timeout permits fallback.
    e = exchange(o, 0x6079, 2, false, &value, true);
    if (e) {
        if (lock_reason || o->node != target) return lock(e);
        o->request_node = target;
        o->response_node = target;
        o->alternate_response = old;
        if ((e = exchange(o, 0x2615, 2, false, &value, true))) return lock(e);
        if (value != target) return lock("ADDRESS_READBACK");
    } else {
        if ((e = read_object(o, 0x2615, 2, &value))) return e;
        if (value != target) return lock("ADDRESS_READBACK");
    }
    printf("NODE_TRANSITION,old=%u,live=%u,configured=%u,request=%u,response=%u,ack=%u\n",
           (unsigned)old, (unsigned)o->node, (unsigned)target,
           (unsigned)o->request_node, (unsigned)o->response_node, (unsigned)ack);
    return NULL;
}

static bool commissioning_entry(const MotorDetection *s)
{
    // No drive state writes. Only the previously observed cold/disabled
    // controlword signatures; operator must independently inhibit torque.
    return s->nmt == 5 && (s->controlword == 0 || s->controlword == 2) &&
           !(s->statusword & 8) && (s->save_flag == 0 || s->save_flag == 2);
}

const char *motor_service_apply_node(uint8_t expected, uint8_t target,
                                     MotorDetection *result)
{
    if (!result || expected < 1 || expected > 126 ||
        target < 1 || target > 126 || expected == target) return "INVALID_NODE";
    if (configuration.phase == 1 || configuration.phase == 2) return "CONFIGURATION_PENDING";
    Observation o = {0};
    const char *e = discover(&o);
    if (e) return e;
    if (o.node != expected) return "NODE_CHANGED";
    MotorDetection before = {0};
    if ((e = snapshot(&o, &before))) return e;
    if (before.configured_node != expected) return "NODE_MISMATCH";
    if (!commissioning_entry(&before)) return "CONFIGURATION_ENTRY";
    if ((e = change_address(&o, target))) return e;
    configuration.phase = 1;
    configuration.target = target;
    configuration.active = o.node;
    configuration.request_node = o.request_node;
    configuration.response_node = o.response_node;
    configuration.last_heartbeat = o.last_heartbeat;
    configuration.continuity_lost = false;
    if ((e = snapshot(&o, result))) return lock(e);
    if (result->configured_node != target) return lock("ADDRESS_READBACK");
    configuration.last_heartbeat = o.last_heartbeat;
    return NULL;
}

const char *motor_service_save_node(uint8_t expected, MotorDetection *result)
{
    if (!result || configuration.phase != 1 ||
        expected != configuration.target) return "NO_APPLIED_ADDRESS";
    Observation o = {0};
    const char *e = discover(&o);
    if (e) return e;
    if ((e = pending_route(&o))) return e;
    MotorDetection before = {0};
    if ((e = snapshot(&o, &before))) return e;
    if (before.configured_node != expected) return lock("ADDRESS_READBACK");
    if (!commissioning_entry(&before)) return "CONFIGURATION_ENTRY";
    uint32_t one = 1, flag = 0;
    if ((e = exchange(&o, 0x2614, 2, true, &one, false))) return e;
    const int64_t deadline = now() + 5000000;
    do {
        if ((e = read_object(&o, 0x2614, 2, &flag))) return e;
        if (flag == 2) {
            configuration.phase = 2;
            configuration.last_heartbeat = o.last_heartbeat;
            configuration.interruption_seen = false;
            if ((e = snapshot(&o, result))) return lock(e);
            if (result->configured_node != expected || result->save_flag != 2)
                return lock("SAVE_READBACK");
            configuration.last_heartbeat = o.last_heartbeat;
            configuration.interruption_seen = false;
            return NULL;
        }
        if (flag > 2) return lock("SAVE_FLAG");
        int64_t wake = now() + 100000;
        while (now() < wake) {
            if ((e = drain(&o, true))) return e;
            platform.wait();
        }
    } while (now() < deadline);
    return lock("SAVE_TIMEOUT");
}

/* Adapter for the isolated shared initialization policy. No second CAN owner,
 * no change to the existing detection or node-configuration workflow. */
static const char *init_read(void *context, uint16_t index, uint8_t sub,
                             uint8_t width, uint32_t *value)
{
    return exchange_sub(context, index, sub, width, false, value, false, false);
}

static const char *init_disable(void *context)
{
    ((Observation *)context)->initialization_changed = true;
    uint32_t zero = 0;
    return exchange_sub(context, 0x6040, 0, 2, true, &zero, false, true);
}

static const char *init_configure(void *context, uint16_t index, uint8_t sub,
                                  uint8_t width, uint32_t value)
{
    ((Observation *)context)->initialization_changed = true;
    const char *e = exchange_sub(context, index, sub, width, true, &value, false, true);
    return e;
}

/* Only a targeted PRE-OP transition, after the initialization policy
 * has verified the disabled state. No start or reset. */
static const char *init_preoperational(void *context)
{
    Observation *o = context;
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o) || o->nmt != 5) return "INIT_PREOP_ENTRY";
    CanFrame frame = {0};
    if (!canopen_nmt_build(CANOPEN_NMT_PRE_OPERATIONAL, o->node, &frame))
        return "INIT_PREOP_BUILD";
    o->initialization_changed = true;
    o->preop_pending = true;
    if (can_backend_send(&platform.can, &frame) != CAN_BACKEND_OK)
        return lock("INIT_PREOP_TX");
    const int64_t end = now() + 2500000;
    while (now() < end) {
        if ((e = drain(o, true))) return e;
        if (!o->preop_pending && o->nmt == 127 && fresh(o)) return NULL;
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
        platform.wait();
    }
    return lock("INIT_PREOP_TIMEOUT");
}

static const char *init_pause(void *context)
{
    Observation *o = context;
    int64_t end = now() + 20000;
    while (now() < end) {
        const char *e = drain(o, true);
        if (e) return e;
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
        platform.wait();
    }
    return NULL;
}

static uint8_t init_nmt(void *context)
{
    return ((Observation *)context)->nmt;
}

const char *motor_service_initialize(uint8_t expected, const MotorInitSettings *settings,
                                     MotorInitReport *result)
{
    if (!result || expected < 1 || expected > 126) return "INVALID_NODE";
    if (configuration.phase) return "CONFIGURATION_PENDING";
    Observation o = {0};
    const char *e = discover(&o);
    if (e) return e;
    if (o.node != expected) return "NODE_CHANGED";
    MotorInitIo io = {.context=&o, .read=init_read, .disable=init_disable,
                      .configure=init_configure, .preoperational=init_preoperational,
                      .pause=init_pause, .nmt=init_nmt};
    e = motor_initialization_run(&io, expected, settings, result);
    if (e && o.initialization_changed) return lock(e);
    return e;
}
