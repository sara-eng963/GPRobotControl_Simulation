/* Detection and explicit address commissioning based on D05/DADDR.
 * Single actuator/controller, independent torque isolation required.
 * Address/save, isolated initialization and explicit bench mode tests.
 */
#include "motor_service.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include <limits.h>
#include "motion_scheduler.h"
#include <stdatomic.h>
#include <string.h>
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
    bool preop_pending, start_pending, recovery_pending, initialization_changed;
    int64_t last_heartbeat;
} Observation;

/* CAN ownership is unchanged. All session work runs on the CAN owner. */
enum { MODE_OFF, MODE_READY, MODE_PREPARED, MODE_RUNNING, MODE_STOPPING,
       MODE_COMPLETE, MODE_FAULT, MODE_STOPPED };
static struct {
    MotorModeStatus status;
    Observation obs;
    MotorInitSettings settings;
    MotorSettling settling;
    int64_t heartbeat_due, lease, deadline, steady;
    int32_t reference, target;
    unsigned stage, samples;
    bool heartbeat, armed, end_after_stop;
    bool finalizing, final_stopped;
} test;
static atomic_bool stop_requested;
static void mode_tick(void);
static const char *mode_heartbeat(void);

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
            !(o->preop_pending && o->nmt == 5 && f->data[0] == 127) &&
            !(o->start_pending && o->nmt == 127 && f->data[0] == 5) &&
            !(o->recovery_pending && o->nmt == 4 && (f->data[0] == 5 || f->data[0] == 127)))
            return "HEARTBEAT_CHANGED";
        if (o->preop_pending && f->data[0] == 127) o->preop_pending = false;
        if (o->start_pending && f->data[0] == 5) o->start_pending = false;
        if (o->recovery_pending && (f->data[0] == 5 || f->data[0] == 127)) o->recovery_pending = false;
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
    if (test.heartbeat) { mode_tick(); return; }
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
    const char *hb = mode_heartbeat();
    if (hb) return hb;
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
    /* Internal mode executor only; no generic host register downloads. */
    bool mode_write = write && o == &test.obs && sub == 0 &&
        ((index == 0x6060 && width == 1 && (*value == 1 || *value == 3) &&
            test.status.state != MODE_RUNNING && test.status.state != MODE_STOPPING) ||
         (index == 0x6040 && width == 2 &&
            (*value == 0 || *value == 15 || *value == 47 || *value == 79 ||
             *value == 95 || *value == 0x10f)) ||
         (width == 4 && (index == 0x607a || index == 0x60ff)));
    if (write && !(address_write || init_write || mode_write)) return lock("WRITE_ALLOWLIST");
    /* UART task may signal a stop without taking CAN ownership. Finish any
     * in-flight transaction, but never start another motion download. */
    if (mode_write && test.status.state == MODE_RUNNING &&
        !(index == 0x6040 && *value == 0) &&
        (atomic_load(&stop_requested) || now() > test.lease))
        return "MODE_STOP_REQUESTED";
    bool built = !write ? canopen_sdo_build_read(o->request_node, index, sub, &request) :
        width == 1 ? canopen_sdo_build_write_u8(o->request_node, index, sub,
                                              (uint8_t)*value, &request) :
        width == 2 ? canopen_sdo_build_write_u16(o->request_node, index, sub,
                                               (uint16_t)*value, &request) :
        width == 4 ? canopen_sdo_build_write_u32(o->request_node, index, sub,
                                               *value, &request) : false;
    if (!built) return lock("SDO_BUILD");
    if (can_backend_send(&platform.can, &request) != CAN_BACKEND_OK)
        return lock("SDO_TX");
    const int64_t deadline = now() + 250000;
    while (now() < deadline) {
        e = mode_heartbeat();
        if (e) return e;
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

/* Explicit initialization only, with the already-qualified stopped
 * signature. Same single CAN owner, no target/enable or NMT reset. */
static const char *init_restore_heartbeat(void *context)
{
    Observation *o = context;
    const char *e = drain(o, true);
    if (e) return e;
    if (!fresh(o) || o->nmt != 4 || test.heartbeat)
        return "INIT_WATCHDOG_ENTRY";
    o->initialization_changed = true;
    o->recovery_pending = true;
    test.heartbeat = true;
    test.heartbeat_due = now();
    if ((e = mode_heartbeat())) return e;
    const int64_t end = now() + 2500000;
    while (now() < end) {
        if ((e = drain(o, true))) return e;
        if (!fresh(o)) return lock("HEARTBEAT_STALE");
        if (!o->recovery_pending && (o->nmt == 5 || o->nmt == 127)) {
            printf("INIT_WATCHDOG_HEARTBEAT,nmt=%u,enable=0\n", (unsigned)o->nmt);
            fflush(stdout);
            return NULL;
        }
        platform.wait();
    }
    return lock("INIT_WATCHDOG_TIMEOUT");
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
    if (test.status.state == MODE_RUNNING || test.status.state == MODE_STOPPING)
        return "MODE_RUNNING";
    Observation local = {0};
    Observation *o = &local;
    const char *e;
    if (test.heartbeat) {
        o = &test.obs;
        if ((e = drain(o, true))) { test.heartbeat=false; test.status.state=MODE_FAULT; test.status.reason=e; return e; }
    } else if ((e = discover(o))) return e;
    if (o->node != expected) return "NODE_CHANGED";
    o->initialization_changed = false;
    MotorInitIo io = {.context=o, .read=init_read, .disable=init_disable,
                      .configure=init_configure, .preoperational=init_preoperational,
                      .restore_heartbeat=init_restore_heartbeat,
                      .pause=init_pause, .nmt=init_nmt};
    e = motor_initialization_run(&io, expected, settings, result);
    if (e) {
        if (result->node == expected) {
            printf("INIT_ENTRY,nmt=%u,mode=%u,cw=%04x,sw=%04x,pwm=%04x,alarm=%04x,sync=%u,velocity=%04x,consumer=%08x,reason=%s\n",
                (unsigned)result->nmt,(unsigned)result->mode,(unsigned)result->cw,
                (unsigned)result->sw,(unsigned)result->pwm,(unsigned)result->alarm,
                (unsigned)result->sync,(unsigned)result->velocity,(unsigned)result->consumer,e);
            fflush(stdout);
        }
        test.heartbeat = false;
        test.status.state = MODE_FAULT;
        test.status.reason = e;
        if (o->initialization_changed) return lock(e);
        return e;
    }
    test.obs = *o;
    test.settings = *settings;
    test.status = (MotorModeStatus){.state=MODE_READY,.position=result->position,
        .velocity=result->velocity,.statusword=result->sw,.reason="NONE"};
    test.armed = false;
    test.finalizing = false;
    test.end_after_stop = false;
    test.heartbeat = true;
    test.heartbeat_due = now();
    test.lease = now() + 3000000;
    e = mode_heartbeat();
    if (e) { test.heartbeat=false; test.status.state=MODE_FAULT; test.status.reason=e; }
    return e;
}

/* Node 127 heartbeat, nominal 100 ms, throughout a healthy initialized
 * session. Never automatically restore it after a fault. */
static const char *mode_heartbeat(void)
{
    if (!test.heartbeat) return NULL;
    if (lock_reason || !platform.transport_clean()) return lock("MODE_TRANSPORT");
    if (now() < test.heartbeat_due) return NULL;
    CanFrame frame = {0};
    if (!canopen_heartbeat_build(127, CANOPEN_HEARTBEAT_OPERATIONAL, &frame) ||
        can_backend_send(&platform.can, &frame) != CAN_BACKEND_OK)
        return lock("CONTROLLER_HEARTBEAT_TX");
    test.heartbeat_due = now() + 100000;
    return NULL;
}

static int32_t signed32(uint32_t v)
{
    return v <= INT32_MAX ? (int32_t)v : (int32_t)((int64_t)v - INT64_C(4294967296));
}
static int32_t signed16(uint32_t v) { return v < 32768 ? (int32_t)v : (int32_t)v - 65536; }
static int64_t distance(int32_t a, int32_t b)
{
    int64_t d = (int64_t)a - b;
    return d < 0 ? -d : d;
}
static bool speed_idle(void) { return distance(signed16(test.status.velocity),0) <= 1; }
static bool enabled(void) { return (test.status.statusword & 0x3fU) == 0x37U; }
static const char *mode_read(uint16_t idx, uint8_t sub, uint8_t width, uint32_t *value)
{
    return exchange_sub(&test.obs, idx, sub, width, false, value, false, false);
}
static const char *mode_eq(uint16_t idx,uint8_t sub,uint8_t width,uint32_t value)
{
    uint32_t actual = 0;
    const char *e = mode_read(idx,sub,width,&actual);
    return e ? e : actual == value ? NULL : "MODE_READBACK";
}
static const char *mode_wr(uint16_t idx,uint8_t width,uint32_t value)
{
    const char *e = exchange_sub(&test.obs,idx,0,width,true,&value,false,false);
    return e ? e : mode_eq(idx,0,width,value);
}
static const char *mode_sample(void)
{
    uint32_t alarm=0, voltage=0;
    const char *e;
    if ((e=mode_read(0x6064,0,4,&test.status.position)) ||
        (e=mode_read(0x606c,0,2,&test.status.velocity)) ||
        (e=mode_read(0x6041,0,2,&test.status.statusword)) ||
        (e=mode_read(0x260e,0,2,&alarm)) ||
        (e=mode_read(0x6079,0,2,&voltage))) return e;
    if (alarm || (test.status.statusword & 8U)) return "MOTOR_ALARM";
    if (voltage * 10U < 324U*327U || voltage * 10U > 396U*327U)
        return "MOTOR_VOLTAGE";
    return NULL;
}
static const char *mode_disabled(void)
{
    const char *e;
    if ((e=mode_eq(0x6040,0,2,0)) || (e=mode_eq(0x2613,0,2,0)) ||
        (e=mode_sample())) return e;
    return speed_idle() && (test.status.statusword==0x0414 ||
        test.status.statusword==0x0434) ? NULL : "MODE_NOT_DISABLED";
}
static void mode_fault(const char *reason)
{
    if (!strcmp(reason,"MODE_STOP_REQUESTED")) {
        if (now()>test.lease) test.end_after_stop=true;
        motor_service_mode_stop();
        return;
    }
    /* Only a clean, unambiguous route permits a terminal disable attempt. */
    if (test.armed && !lock_reason && platform.transport_clean() && fresh(&test.obs)) {
        const char *e = mode_wr(0x6040,2,0);
        if (!e) e=mode_eq(0x2613,0,2,0);
        printf("MODE_FAULT_DISABLE,%s\n",e ? e : "REGISTER_VERIFIED");
        fflush(stdout);
    }
    test.heartbeat=false;
    test.armed=false;
    test.finalizing=false;
    test.status.state=MODE_FAULT;
    test.status.reason=lock(reason);
}
static const char *mode_common(void)
{
    const char *e;
    if ((e=mode_eq(0x1017,0,2,test.settings.producer)) ||
        (e=mode_eq(0x1016,1,4,0x007f0000U|test.settings.consumer_timeout)) ||
        (e=mode_eq(0x261d,0,2,test.settings.current_limit)) ||
        (e=mode_eq(0x6081,0,4,test.settings.profile_velocity)) ||
        (e=mode_eq(0x6083,0,4,test.settings.profile_acceleration))) return e;
    return NULL;
}
static const char *mode_operational(void)
{
    if (test.obs.nmt==5) return NULL;
    if (test.obs.nmt!=127) return "MODE_NMT";
    CanFrame frame={0};
    if (!canopen_nmt_build(CANOPEN_NMT_START,test.obs.node,&frame)) return "MODE_NMT_BUILD";
    test.obs.start_pending=true;
    if (can_backend_send(&platform.can,&frame)!=CAN_BACKEND_OK) return lock("MODE_NMT_TX");
    int64_t end=now()+2500000;
    while (now()<end) {
        const char *e=drain(&test.obs,true);
        if (e) return e;
        if (!test.obs.start_pending && test.obs.nmt==5) return NULL;
        platform.wait();
    }
    return lock("MODE_NMT_TIMEOUT");
}

static const char *mode7_preflight(void);

const char *motor_service_mode_prepare(uint8_t mode, const MotorSettling *settling)
{
    if (mode==7) return mode7_preflight();
    // Mode 3 settings are supplied at Prepare and immutable during the test.
    if (mode==3 && (!settling || settling->timeout_ms<1200 || settling->timeout_ms>2400 ||
        settling->samples<3 || settling->samples>8 ||
        settling->interval_ms<20 || settling->interval_ms>100))
        return "SETTLING_SETTINGS_RANGE";
    if (!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if (mode!=1 && mode!=3) return "MODE_UNSUPPORTED";
    if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if (mode==1 && !test.settings.profile_velocity) return "POSITION_SPEED_ZERO";
    test.status.state=MODE_READY;
    const char *e;
    if ((e=mode_disabled()) || (e=mode_common()) || (e=mode_eq(0x261c,0,2,0))) {
        mode_fault(e); return e;
    }
    test.reference=signed32(test.status.position);
    if (test.reference < INT32_MIN+135168 || test.reference > INT32_MAX-135168)
        return "POSITION_RANGE";
    if ((e=mode_wr(0x60ff,4,0)) ||
        (e=mode_wr(0x607a,4,(uint32_t)test.reference)) ||
        (e=mode_wr(0x6060,1,mode)) || (e=mode_operational()) ||
        (e=mode_disabled()) || (e=mode_common())) {
        mode_fault(e); return e;
    }
    if (distance(signed32(test.status.position),test.reference)>32) {
        mode_fault("PREPARE_POSITION"); return "PREPARE_POSITION";
    }
    if (mode==3) test.settling=*settling;
    test.status.mode=mode;
    test.status.step=0;
    test.status.total=mode==1 ? 10 : 16;
    test.status.state=MODE_PREPARED;
    test.status.reason="NONE";
    test.lease=now()+3000000;
    return NULL;
}

const char *motor_service_mode_start(void)
{
    if (!test.heartbeat || test.status.state!=MODE_PREPARED || lock_reason ||
        now()>test.lease || atomic_load(&stop_requested))
        return "PREPARE_FIRST";
    /* START response precedes enable. */
    test.status.state=MODE_RUNNING;
    test.finalizing=false;
    test.stage=0;
    test.samples=0;
    test.steady=0;
    test.status.step=0;
    test.lease=now()+3000000;
    test.end_after_stop=false;
    return NULL;
}
void motor_service_signal_stop(void)
{
    atomic_store(&stop_requested,true);
}
const char *motor_service_mode_stop(void)
{
    atomic_store(&stop_requested,false);
    if (test.finalizing) {
        // Disable has already been issued. Continue the same settling window.
        test.final_stopped=true;
        test.status.state=MODE_STOPPING;
        return NULL;
    }
    if (test.status.state==MODE_RUNNING) {
        test.status.state=MODE_STOPPING;
        test.stage=0;
        test.steady=0;
        test.samples=0;
    } else if (test.status.state==MODE_PREPARED) {
        test.status.state=MODE_STOPPED;
    }
    return NULL;
}
const char *motor_service_mode_end(void)
{
    if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) {
        test.end_after_stop=true;
        motor_service_mode_stop();
        return "MODE_STOPPING";
    }
    test.heartbeat=false;
    atomic_store(&stop_requested,false);
    if (test.status.state!=MODE_FAULT) test.status.state=MODE_OFF;
    return NULL;
}
void motor_service_mode_status(MotorModeStatus *result)
{
    if (test.heartbeat && now()<=test.lease && !test.end_after_stop) test.lease=now()+3000000;
    *result=test.status;
    if (!result->reason) result->reason="NONE";
}

/* Fixed original regression profiles. Common acceleration and speed
 * settings remain owned by initialization. */
static const int32_t position_offsets[]={131072,0,-131072,0,131072,0,-131072,0};
static const int32_t velocity_demands[]={30,0,-30,0,30,0,-30,0,30,0,-30,0,30,50,30,0};

static const char *mode_issue(void)
{
    const char *e;
    unsigned k=test.status.step;
    int32_t actual=signed32(test.status.position);
    if (!enabled()) return "DRIVE_NOT_ENABLED";
    if (test.status.mode==1) {
        if (!speed_idle()) return "POSITION_NOT_SETTLED";
        if (k<8) {
            test.target=test.reference+position_offsets[k];
            if ((e=mode_wr(0x607a,4,(uint32_t)test.target))) return e;
        } else {
            int32_t delta=k==8 ? 131072 : -131072;
            int64_t target=(int64_t)actual+delta;
            if (target<INT32_MIN || target>INT32_MAX ||
                distance((int32_t)target,test.reference)>131104) return "RELATIVE_RANGE";
            test.target=(int32_t)target;
            if (k==8) {
                if ((e=mode_wr(0x6040,2,15)) || (e=mode_sample())) return e;
                if (!speed_idle() || distance(signed32(test.status.position),actual)>32)
                    return "RELATIVE_STAGE_MOVED";
            }
            if ((e=mode_wr(0x607a,4,(uint32_t)delta)) || (e=mode_sample())) return e;
            if (!speed_idle() || distance(signed32(test.status.position),actual)>32)
                return "RELATIVE_STAGE_MOVED";
            if (k==8 && ((e=mode_wr(0x6040,2,79)) || (e=mode_sample()))) return e;
            if (!speed_idle() || distance(signed32(test.status.position),actual)>32)
                return "RELATIVE_STAGE_MOVED";
            uint32_t cw=95; /* self-clearing bit 4; verify stable CW79 after settle */
            if ((e=exchange_sub(&test.obs,0x6040,0,2,true,&cw,false,false))) return e;
        }
        test.deadline=now()+20000000;
    } else {
        test.target=velocity_demands[k];
        if (distance(actual,test.reference)>(test.target?98304:131072))
            return "VELOCITY_TRAVEL";
        if ((e=mode_wr(0x60ff,4,(uint32_t)test.target))) return e;
        test.deadline=now()+(test.target?2000000:4000000);
    }
    test.samples=0; test.steady=0;
    test.stage=3;
    return NULL;
}
static void mode_finish_verified(bool stopped)
{
    test.armed=false;
    test.finalizing=false;
    test.status.state=stopped?MODE_STOPPED:MODE_COMPLETE;
    if (test.end_after_stop) { test.heartbeat=false; test.status.state=MODE_OFF; }
}

static const char *mode_finish(bool stopped)
{
    const char *e=mode_wr(0x6040,2,0);
    if (e) return e;
    // Keep the successful Mode 1 completion path unchanged.
    if (test.status.mode!=3) {
        if ((e=mode_disabled())) return e;
        mode_finish_verified(stopped);
        return NULL;
    }
    // Mode 3: verify the disable before starting a bounded settling window.
    if ((e=mode_eq(0x2613,0,2,0))) return e;
    test.finalizing=true;
    test.final_stopped=stopped;
    test.samples=0;
    test.deadline=now()+(int64_t)test.settling.timeout_ms*1000;
    test.steady=now();
    return NULL;
}

/* Each settling sample retains CAN ownership, heartbeat and normal dispatch.
 * A transient velocity is not a stationary sample. No target is sent here. */
static const char *mode3_finish_tick(void)
{
    if (now()>=test.deadline) return "FINAL_SETTLE_TIMEOUT";
    if (now()<test.steady) return NULL;
    const char *e;
    if ((e=mode_eq(0x6040,0,2,0)) || (e=mode_eq(0x2613,0,2,0)) ||
        (e=mode_sample())) return e;
    if (test.status.statusword!=0x0414 && test.status.statusword!=0x0434)
        return "MODE_NOT_DISABLED";
    // Retain the existing Mode 3 zero-demand travel and speed bounds.
    if (distance(signed32(test.status.position),test.reference)>131072 ||
        distance(signed16(test.status.velocity),0)>600)
        return "VELOCITY_TRAVEL_OR_DIRECTION";
    if (speed_idle()) ++test.samples;
    else test.samples=0;
    if (now()>=test.deadline) return "FINAL_SETTLE_TIMEOUT";
    if (test.samples>=test.settling.samples) {
        mode_finish_verified(test.final_stopped);
    } else {
        test.steady=now()+(int64_t)test.settling.interval_ms*1000;
    }
    return NULL;
}

/* Cooperative steps, with UART dispatch between steps. */
static void mode_tick(void)
{
    const char *e=drain(&test.obs,true);
    if (e || lock_reason || !fresh(&test.obs) ||
        (test.obs.nmt!=5 && test.obs.nmt!=127)) {
        mode_fault(e?e:"MODE_HEARTBEAT"); return;
    }
    if (atomic_load(&stop_requested) && test.status.state==MODE_RUNNING)
        motor_service_mode_stop();
    if (now()>test.lease && !test.end_after_stop) {
        if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) {
            test.end_after_stop=true; motor_service_mode_stop();
        } else { test.heartbeat=false; test.status.state=MODE_OFF; return; }
    }
    if (test.finalizing) {
        if ((e=mode3_finish_tick())) mode_fault(e);
        return;
    }
    if (test.status.state==MODE_STOPPING) {
        if (!test.armed) { test.status.state=MODE_STOPPED;
            if (test.end_after_stop) { test.heartbeat=false; test.status.state=MODE_OFF; }
            return;
        }
        if (!test.stage) {
            e=test.status.mode==3 ? mode_wr(0x60ff,4,0) : mode_wr(0x6040,2,0x10f);
            if (e) { mode_fault(e); return; }
            test.stage=1; test.deadline=now()+4000000; test.samples=0;
            return;
        }
        if ((e=mode_sample())) { mode_fault(e); return; }
        if (speed_idle()) ++test.samples; else test.samples=0;
        if (test.samples>=3) { if ((e=mode_finish(true))) mode_fault(e); }
        else if (now()>test.deadline) mode_fault("STOP_TIMEOUT");
        return;
    }
    if (test.status.state!=MODE_RUNNING) return;
    if (test.stage==0) {
        if ((e=mode_disabled()) || (e=mode_eq(0x6060,0,1,test.status.mode)) ||
            (e=mode_common()) || (e=mode_eq(0x607a,0,4,(uint32_t)test.reference)) ||
            (e=mode_eq(0x60ff,0,4,0)) ||
            distance(signed32(test.status.position),test.reference)>32) {
            mode_fault(e?e:"START_POSITION"); return;
        }
        if (atomic_load(&stop_requested) || now()>test.lease) {
            if (now()>test.lease) test.end_after_stop=true;
            motor_service_mode_stop(); return;
        }
        test.armed=true;
        if ((e=mode_wr(0x6040,2,15))) {
            if (!strcmp(e,"MODE_STOP_REQUESTED")) test.armed=false;
            mode_fault(e); return;
        }
        test.stage=1; test.deadline=now()+1500000; test.samples=0;
        return;
    }
    if ((e=mode_sample())) { mode_fault(e); return; }
    int32_t actual=signed32(test.status.position);
    if (test.stage==1) {
        if (enabled() && speed_idle() && distance(actual,test.reference)<=32) ++test.samples;
        else test.samples=0;
        if (test.samples>=3) {
            if (test.status.mode==1 && (e=mode_wr(0x6040,2,47))) { mode_fault(e); return; }
            test.stage=2;
        } else if (now()>test.deadline) mode_fault("ENABLE_TIMEOUT");
        return;
    }
    if (test.stage==2) {
        if ((e=mode_issue())) mode_fault(e);
        return;
    }
    if (!enabled()) { mode_fault("DRIVE_NOT_ENABLED"); return; }
    bool reached=false;
    if (test.status.mode==1) {
        if (distance(actual,test.reference)>135168) { mode_fault("POSITION_TRAVEL"); return; }
        reached=speed_idle() && (test.status.statusword&0x400U) &&
            distance(actual,test.target)<=32;
    } else {
        int32_t velocity=signed16(test.status.velocity);
        if (distance(velocity,0)>600 || distance(actual,test.reference)>(test.target?98304:131072) ||
            (test.target>0 && velocity< -10) || (test.target<0 && velocity>10)) {
            mode_fault("VELOCITY_TRAVEL_OR_DIRECTION"); return;
        }
        int32_t tolerance=test.target ? (test.target<0?-test.target:test.target) : 3;
        reached=distance(velocity,test.target*10)<=tolerance;
        if (test.status.step+1==test.status.total) reached=reached && speed_idle();
    }
    if (reached) {
        if (!test.samples) test.steady=now();
        ++test.samples;
    } else test.samples=0;
    if (test.samples>=3 && (test.status.mode==1 || now()-test.steady>=400000)) {
        if (test.status.mode==1 && test.status.step>=8 &&
            (e=mode_eq(0x6040,0,2,79))) { mode_fault(e); return; }
        ++test.status.step;
        if (test.status.step==test.status.total) {
            if (test.status.mode==1 && distance(actual,test.reference)>64) {
                mode_fault("FINAL_POSITION"); return;
            }
            if ((e=mode_finish(false))) mode_fault(e);
        } else test.stage=2;
    } else if (now()>test.deadline) mode_fault("TARGET_TIMEOUT");
}

static const char *preflight_service(void *context)
{
    (void)context;
    if(atomic_load(&stop_requested)) return "MOTION_PREFLIGHT_CANCELLED";
    const char *e=drain(&test.obs,true);
    if(e) return e;
    return fresh(&test.obs) && (test.obs.nmt==5 || test.obs.nmt==127) ? NULL : "MODE_HEARTBEAT";
}

static const char *mode7_preflight(void)
{
    const MotionProfile *profile=&MOTION_REGRESSION_MODE7;
    if(!motion_profile_valid(profile)) return "MOTION_PROFILE_RANGE";
    if(!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if(test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if(!platform.wait_until || !platform.send_deadline || !platform.receive_timed)
        return "MOTION_TIMING_UNAVAILABLE";
    const char *e=mode_disabled();
    if(e) { mode_fault(e); return e; }
    test.status.state=MODE_READY;
    test.status.mode=0; test.status.step=0; test.status.total=0;
    test.status.reason="NONE";
    MotionClock c={.now_us=platform.now_us,.wait_until=platform.wait_until,.service=preflight_service};
    MotionTiming r={0};
    e=motion_scheduler_preflight(&c,profile,&r);
    printf("MOTION_PREFLIGHT,%s,cycles=%u,release_max_us=%lld,slot_late_max_us=%lld,interval_error_max_us=%lld,release_over=%u,slot_over=%u,service_over=%u,min_offset=%ld,max_offset=%ld,RPDO=0,SYNC=0,enable=0\n",
           e?e:"PASS",(unsigned)r.cycles,(long long)r.max_release_us,(long long)r.max_slot_late_us,
           (long long)r.max_interval_error_us,(unsigned)r.release_over,(unsigned)r.slot_over,
           (unsigned)r.service_over,(long)r.min_offset,(long)r.max_offset);
    fflush(stdout);
    if(lock_reason || !platform.transport_clean() || !fresh(&test.obs)) {
        mode_fault(e?e:"MODE_TRANSPORT"); return e?e:"MODE_TRANSPORT";
    }
    // The drive was never enabled. A timing failure is not a motor fault.
    atomic_store(&stop_requested,false);
    const char *verify=mode_disabled();
    if(verify) { mode_fault(verify); return verify; }
    test.lease=now()+3000000;
    if(e) return e;
    test.status.reason="MOTION_PREFLIGHT_PASS";
    return NULL;
}
