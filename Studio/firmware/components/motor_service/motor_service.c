/* Detection and explicit address commissioning based on D05/DADDR.
 * Single actuator/controller, independent torque isolation required.
 * Address/save, isolated initialization and explicit bench mode tests.
 */
#include "motor_service.h"
#include "motor_lifecycle.h"
#include "motor_supply_profile.h"
#include "canopen_sdo.h"
#include "canopen_nmt.h"
#include "canopen_heartbeat.h"
#include <limits.h>
#include "motion_scheduler.h"
#include "motion_stream.h"
#include <stdatomic.h>
#include <string.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>

static MotorServicePlatform platform;
static bool initialized;
static const char *lock_reason;
static bool idle_transport_lock;
/* A recovered controller is not a fresh SDO transaction history. */
static bool sdo_uncertain, fault_diagnostics_eligible, diagnostic_epoch;
static char locked_response[64];

typedef struct {
    uint8_t node, nmt, request_node, response_node, alternate_response;
    unsigned heartbeats;
    unsigned init_ack_recoveries;
    int64_t init_ack_deadline;
    bool init_recovery_scope;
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
    MotorSettleWindow settle_window;
    int64_t heartbeat_due, lease, deadline, steady;
    /* Periodic Mode 1/3 status sampling is paced like V5 (50 ms after each
     * completed sample). Heartbeat, stop and lease checks still run every loop. */
    int64_t next_poll;
    int32_t reference, target;
    unsigned stage, samples;
    bool heartbeat, armed, end_after_stop;
    bool finalizing, final_stopped;
    bool m7_configured, m7_disable_attempted;
    uint32_t m7_previous_type;
    MotionStream m7;
} test;
/* Mode 7 terminal evidence: no formatting or extra SDO traffic inside the
 * 2 ms stream. Count distinct, spaced TPDO3 observations during the existing
 * final hold. Missing evidence can only prevent COMPLETE, never delay disable. */
/* Studio J6 regression: 800 ms fixed holds at both ends, within the
 * existing MotionProfile envelope. Preflight and live stream use one profile.
 * No dynamic extension for missing feedback. */
static const MotionProfile studio_mode7_profile = {
    .amplitude=16384, .leg_ms=2000, .hold_ms=800, .rounds=1
};
#define M7_HOLD_GOOD_REQUIRED 7U
#define M7_HOLD_SAMPLE_US 20000LL
#define M7_HOLD_MAX_GAP_US 100000LL
#define M7_POST_TRACE_CAP 10U
typedef struct {
    int64_t last_frame_us, last_count_us, min_gap_us, max_gap_us;
    int32_t position, velocity;
    unsigned good, frames;
} Mode7HoldEvidence;
typedef struct {
    int64_t time_us;
    int32_t position, velocity;
    uint32_t statusword, current;
    bool current_valid;
    uint8_t nmt;
} Mode7PostSample;
static struct {
    Mode7HoldEvidence hold;
    bool capture_post, hold_required, hold_qualified;
    int64_t disable_begin_us, disable_verified_us, hold_age_us;
    unsigned post_count;
    Mode7PostSample post[M7_POST_TRACE_CAP];
} m7_terminal;
/* Diagnostic-only snapshot; preserve the original guard priority and
 * wire-level fault reason. No I/O or formatting in the timed stream. */
static struct {
    const char *guard_cause, *prior_lock;
    bool started, captured;
    uint8_t nmt;
    unsigned heartbeat_frames, frames_at_end;
    int64_t last_heartbeat_us, min_gap_us, max_gap_us;
    int64_t at_us, age_us;
} m7_transport;
/* Read-only follow-up after an already latched, verified-disable velocity
 * fault. Keep the original lock, heartbeat cessation and all safety limits.
 * Idle CAN ownership already drains these frames. No additional bus I/O. */
#define M7_PASSIVE_TRACE_US 800000LL
#define M7_PASSIVE_TRACE_CAP 32U
static struct {
    bool active;
    uint8_t node;
    int64_t start_us, end_us, disable_us;
    unsigned count, dropped;
    struct { int64_t observed_us; CanFrame frame; } samples[M7_PASSIVE_TRACE_CAP];
} m7_passive;
static void mode7_passive_observe(const CanFrame *f);
static void mode7_passive_finish(const char *reason);
static atomic_bool stop_requested;
#define MODE_POLL_INTERVAL_US 50000LL
static void mode_tick(void);
static const char *mode_heartbeat(void);
static void mode7_tick(void);
static const char *mode7_prepare(void);
static const char *mode7_restore(void);
static const char *mode7_quiesce(bool stopped);
static const char *init_read(void *,uint16_t,uint8_t,uint8_t,uint32_t *);
static bool open_isolated_recovery(Observation *,int64_t);
static void close_isolated_recovery(Observation *,const char *);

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
    diagnostic_epoch=false;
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
        if (rc != CAN_BACKEND_OK) {
            if(!lock_reason && !configuration.phase && !test.armed &&
               !test.m7_configured && !test.m7.pending &&
               (test.status.state==MODE_OFF || test.status.state==MODE_COMPLETE ||
                test.status.state==MODE_STOPPED)) idle_transport_lock=true;
            lock("RX_BACKEND");
            mode7_passive_finish("RX_BACKEND"); break;
        }
        if (f.id >= 0x580U && f.id <= 0x67FU) {
            idle_transport_lock=false;
            sdo_uncertain=true;
            lock("UNSOLICITED_SDO");
        }
        mode7_passive_observe(&f);
        track_configuration(&f);
    }
    track_configuration(NULL);
    if(m7_passive.active && now()>=m7_passive.end_us)
        mode7_passive_finish("WINDOW_COMPLETE");
}

void motor_service_report_transport(void)
{
    if (initialized) platform.report_transport();
}

const char *motor_service_recover_transport(void)
{
    if (!initialized) return "NOT_INITIALIZED";
    mode7_passive_finish("RECOVERY_REQUESTED");
    if(test.armed || test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING)
        return "MODE_RUNNING";
    if(test.heartbeat && !lock_reason) {
        const char *e=motor_service_mode_end();
        if(e) return e;
    }
    test.heartbeat=false;
    platform.report_transport();
    const char *reason=platform.recover_transport();
    if(reason) {platform.report_transport();return reason;}
    // Inspect fresh traffic before deciding whether the old idle lock can clear.
    motor_service_idle();
    if(lock_reason && idle_transport_lock && !configuration.phase &&
       !test.m7_configured && !test.m7.pending && platform.transport_clean()) {
        lock_reason=NULL;idle_transport_lock=false;
    }
    if(!platform.transport_clean()) {platform.report_transport();return "TRANSPORT";}
    if(!lock_reason) test.status=(MotorModeStatus){.state=MODE_OFF,.reason="NONE"};
    else {
        diagnostic_epoch=fault_diagnostics_eligible && !sdo_uncertain && !configuration.phase;
        printf("MOTOR_LIFECYCLE,TRANSPORT_ONLY,motor_lock=%s,diagnostic_access=%u,rearm=0\n",
               lock_reason,(unsigned)diagnostic_epoch);
    }
    platform.report_transport();
    return NULL;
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
        if (f.id >= 0x580U && f.id <= 0x67FU) {
            sdo_uncertain=true;
            return lock("UNSOLICITED_SDO");
        }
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
             (index == 0x261c && *value == 0 && o->nmt == 127 && !test.armed) ||
             (index == 0x261d && (*value == 3503 || *value == 7003)) ||
             (index == 0x1017 && o->nmt == 127 && (*value == 100 || *value == 1000)))) ||
         (width == 4 &&
            ((sub == 1 && index == 0x1016 &&
                (*value == 0x007f03e8 || *value == 0x007f07d0)) ||
             (sub == 0 && index == 0x6081 && (*value == 0 || *value == 100)) ||
             (sub == 0 && index == 0x6083 && (*value == 100 || *value == 1000)))));
    /* Internal mode executor only; no generic host register downloads. */
    bool mode_write = write && o == &test.obs &&
        ((sub == 2 && index == 0x1403 && width == 1 &&
            (*value == 1 || *value == 255) && o->nmt == 127 &&
            test.status.state != MODE_RUNNING) ||
         (sub == 0 &&
        ((index == 0x6060 && width == 1 && (*value == 1 || *value == 3 || *value == 7) &&
            test.status.state != MODE_RUNNING && test.status.state != MODE_STOPPING) ||
         (index == 0x6040 && width == 2 &&
            (*value == 0 || *value == 15 || *value == 47 || *value == 79 ||
             *value == 95 || *value == 0x10f ||
             (test.status.mode == 7 && (*value == 6 || *value == 7)))) ||
         (index == 0x261c && width == 2 && *value == 0 && test.status.mode == 7 &&
             o->nmt == 127 && !test.armed && !test.m7.pending) ||
         (width == 4 && (index == 0x607a || index == 0x60ff)))));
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
    sdo_uncertain=true; // retain on any ambiguous transaction outcome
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
            if(!fresh(o)) return lock("HEARTBEAT_STALE");
            sdo_uncertain=false;
            return NULL;
        }
        e = observe(o, &f);
        if (e) return lock(e);
    }
    // A clean, read-only route probe may time out. No download is retried.
    if (route_probe && platform.transport_clean() && fresh(o)) {
        // Address commissioning owns this route-probe exception only.
        sdo_uncertain=false;
        return "ROUTE_NO_REPLY";
    }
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
    return o->init_recovery_scope ? init_read(o,index,0,width,value) :
        exchange(o, index, width, false, value, false);
}

static const char *discover_route(Observation *o,bool diagnostic)
{
    if (!initialized) return "NOT_INITIALIZED";
    motor_service_idle();
    if(lock_reason && !(diagnostic && diagnostic_epoch && !sdo_uncertain &&
                        !test.heartbeat && !configuration.phase)) return locked_response;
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
    if(lock_reason && o->node!=test.obs.node) return "FAULT_NODE_CHANGED";
    return NULL;
}

static const char *discover(Observation *o)
{
    return discover_route(o,false);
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
    const char *e = discover_route(&o,true);
    if (e) return e;
    if (configuration.phase == 1 && (e = pending_route(&o))) return e;
    if (configuration.phase == 2) {
        if (!configuration.interruption_seen) return "REPOWER_REQUIRED";
        if (o.node != configuration.target) return "NEW_NODE_NOT_ACTIVE";
    }
    open_isolated_recovery(&o,10000000LL);
    e=snapshot(&o,result);
    close_isolated_recovery(&o,e);
    if(e) return e;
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

/* Explicit offline Detect/Initialize only. Bound elapsed recovery time,
 * not an arbitrary total count of otherwise-qualified ACK faults. */
static bool open_isolated_recovery(Observation *o,int64_t window_us)
{
    o->init_recovery_scope = !test.heartbeat && !test.armed &&
        !test.m7_configured && !test.m7.pending && !configuration.phase &&
        !lock_reason && !sdo_uncertain &&
        test.status.state!=MODE_RUNNING && test.status.state!=MODE_STOPPING;
    o->init_ack_recoveries=0;
    o->init_ack_deadline=now()+window_us;
    return o->init_recovery_scope;
}
static void close_isolated_recovery(Observation *o,const char *e)
{
    if(o->init_ack_recoveries)
        printf("INIT_ACK_RECOVERY,END,node=%u,used=%u,result=%s\n",
               (unsigned)o->node,o->init_ack_recoveries,e?e:"COMPLETE");
    o->init_recovery_scope=false;o->init_ack_deadline=0;
}
static bool init_recovery_scope(const Observation *o)
{
    return o->init_recovery_scope &&
        platform.recover_isolated_sdo && !test.heartbeat && !test.armed &&
        !test.m7_configured && !test.m7.pending && !configuration.phase &&
        !o->preop_pending && !o->start_pending && !o->recovery_pending &&
        (o->nmt==5 || o->nmt==127 || o->nmt==4);
}
static const char *init_recover_ack(Observation *o,const CanFrame *request)
{
    if(!init_recovery_scope(o) || !lock_reason ||
       strcmp(lock_reason,"SDO_TX") || !sdo_uncertain)
        return "INIT_ACK_RECOVERY_NOT_ALLOWED";
    if(now()>=o->init_ack_deadline) {
        printf("INIT_ACK_RECOVERY,BLOCKED,node=%u,reason=RECOVERY_DEADLINE,used=%u\n",
               (unsigned)o->node,o->init_ack_recoveries);
        return "INIT_ACK_RECOVERY_DEADLINE";
    }
    ++o->init_ack_recoveries;
    const char *e=platform.recover_isolated_sdo(request);
    if(e) {
        printf("INIT_ACK_RECOVERY,BLOCKED,node=%u,reason=%s,used=%u\n",
               (unsigned)o->node,e,o->init_ack_recoveries);
        return e;
    }
    /* Only this exact SDO lock may be cleared. Motor-state qualification
     * and all original motion admission checks remain in force. */
    lock_reason=NULL;idle_transport_lock=false;sdo_uncertain=false;
    unsigned previous=o->heartbeats;
    int64_t deadline=now()+1500000;
    while(now()<deadline) {
        if((e=drain(o,true))) return e;
        if(o->heartbeats>previous && fresh(o)) {
            printf("INIT_ACK_RECOVERY,RESUME,node=%u,nmt=%u,used=%u\n",
                   (unsigned)o->node,(unsigned)o->nmt,o->init_ack_recoveries);
            return NULL;
        }
        platform.wait();
    }
    return lock("INIT_ACK_HEARTBEAT");
}
static const char *init_read(void *context, uint16_t index, uint8_t sub,
                             uint8_t width, uint32_t *value)
{
    Observation *o=context;
    for(unsigned attempt=0;;++attempt) {
        bool eligible=init_recovery_scope(o) && !lock_reason && !sdo_uncertain;
        const char *e=exchange_sub(o,index,sub,width,false,value,false,false);
        if(!e || !eligible || strcmp(e,"SDO_TX"))
            return e;
        CanFrame request={0};
        if(!canopen_sdo_build_read(o->request_node,index,sub,&request))
            return "INIT_ACK_BUILD";
        if((e=init_recover_ack(o,&request))) return e;
        printf("INIT_ACK_RECOVERY,RETRY_READ,index=%04X,sub=%u,attempt=%u\n",
               (unsigned)index,(unsigned)sub,attempt+2U);
    }
}
/* No transport-layer replay. Verify desired value with a fresh upload;
 * report a distinct outcome for lifecycle-level state requalification. */
static const char *init_write_checked(Observation *o,uint16_t index,uint8_t sub,
                                       uint8_t width,uint32_t value)
{
    bool eligible=init_recovery_scope(o) && !lock_reason && !sdo_uncertain;
    o->initialization_changed=true;
    const char *e=exchange_sub(o,index,sub,width,true,&value,false,true);
    if(!e || !eligible || strcmp(e,"SDO_TX")) return e;
    CanFrame request={0};
    bool built=width==1 ? canopen_sdo_build_write_u8(o->request_node,index,sub,(uint8_t)value,&request) :
        width==2 ? canopen_sdo_build_write_u16(o->request_node,index,sub,(uint16_t)value,&request) :
        width==4 && canopen_sdo_build_write_u32(o->request_node,index,sub,value,&request);
    if(!built) return "INIT_ACK_BUILD";
    if((e=init_recover_ack(o,&request))) return e;
    uint32_t actual=0;
    if((e=init_read(o,index,sub,width,&actual))) return e;
    printf("INIT_ACK_RECOVERY,WRITE_READBACK,index=%04X,sub=%u,expected=%08lX,actual=%08lX,no_replay=1\n",
           (unsigned)index,(unsigned)sub,(unsigned long)value,(unsigned long)actual);
    /* Only this recovered exact ACK outcome is eligible for a new isolated
     * state-qualified command. The outer lifecycle owns that decision. */
    return actual==value ? NULL : MOTOR_INIT_WRITE_REQUALIFY;
}
static const char *init_disable(void *context)
{
    return init_write_checked(context,0x6040,0,2,0);
}
static const char *init_configure(void *context, uint16_t index, uint8_t sub,
                                  uint8_t width, uint32_t value)
{
    return init_write_checked(context,index,sub,width,value);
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

const char *motor_service_fault_disable(uint8_t expected,MotorInitReport *result)
{
    if(!result || expected<1 || expected>126) return "INVALID_NODE";
    if(configuration.phase) return "CONFIGURATION_PENDING";
    if(test.heartbeat || test.armed || test.status.state==MODE_RUNNING ||
       test.status.state==MODE_STOPPING) return "FAULT_DISABLE_OFFLINE_REQUIRED";
    Observation o={0};
    const char *e=discover_route(&o,true);
    if(e) return e;
    if(o.node!=expected) return "NODE_CHANGED";
    MotorInitIo io={.context=&o,.read=init_read,.disable=init_disable,
                    .pause=init_pause,.nmt=init_nmt};
    e=motor_lifecycle_fault_disable(&io,expected,result);
    if(e) {
        if(o.initialization_changed) lock(e);
        printf("MOTOR_LIFECYCLE,FAULT_DISABLE_FAILED,node=%u,reason=%s,write_attempts=%u,rearm=0\n",
            (unsigned)expected,e,(unsigned)result->disable_writes);
        fflush(stdout);
        return e;
    }
    test.status=(MotorModeStatus){.state=MODE_FAULT,.mode=(uint8_t)result->mode,
        .position=result->position,.velocity=result->velocity,.statusword=result->sw,
        .reason="FAULT_DISABLED_CLEARANCE_REQUIRED"};
    test.finalizing=false;
    atomic_store(&stop_requested,false);
    printf("MOTOR_LIFECYCLE,FAULT_DISABLED,node=%u,nmt=%u,cw=%04x,sw=%04x,pwm=%04x,alarm=%04x,sync=%u,cache=%08x,disable_writes=%u,pending_clearance=UNVERIFIED,motor_lock=%s,rearm=0\n",
        (unsigned)result->node,(unsigned)result->nmt,(unsigned)result->cw,
        (unsigned)result->sw,(unsigned)result->pwm,(unsigned)result->alarm,
        (unsigned)result->sync,(unsigned)result->cache,(unsigned)result->disable_writes,
        lock_reason?lock_reason:"NONE");
    fflush(stdout);
    return NULL;
}

const char *motor_service_initialize(uint8_t expected, const MotorInitSettings *settings,
                                     MotorInitReport *result)
{
    if (!result || expected < 1 || expected > 126) return "INVALID_NODE";
    if (configuration.phase) return "CONFIGURATION_PENDING";
    if (test.status.state == MODE_RUNNING || test.status.state == MODE_STOPPING)
        return "MODE_RUNNING";
    if(test.m7_configured) {
        if(!test.heartbeat || lock_reason) return "MODE7_RECOVERY_REQUIRED";
        const char *restore=mode7_restore();
        if(restore) return lock(restore);
    }
    Observation local = {0};
    Observation *o = &local;
    const char *e;
    if (test.heartbeat) {
        o = &test.obs;
        if ((e = drain(o, true))) { test.heartbeat=false; test.status.state=MODE_FAULT; test.status.reason=e; return e; }
    } else if ((e = discover(o))) return e;
    if (o->node != expected) return "NODE_CHANGED";
    o->initialization_changed = false;
    open_isolated_recovery(o,45000000LL);
    MotorInitIo io = {.context=o, .read=init_read, .disable=init_disable,
                      .configure=init_configure, .preoperational=init_preoperational,
                      .restore_heartbeat=init_restore_heartbeat,
                      .pause=init_pause, .nmt=init_nmt};
    e = motor_initialization_run(&io, expected, settings, result);
    if(o->init_ack_recoveries)
        printf("INIT_ACK_RECOVERY,END,node=%u,used=%u,result=%s\n",
               (unsigned)expected,o->init_ack_recoveries,e?e:"INITIALIZED");
    o->init_recovery_scope=false;o->init_ack_deadline=0;
    if (e) {
        if (result->node == expected) {
            printf("INIT_ENTRY,node=%u,nmt=%u,mode=%u,cw=%04x,sw=%04x,pwm=%04x,alarm=%04x,sync=%u,velocity=%04x,producer=%u,consumer=%08x,current_limit=%u,current=%u,voltage=%u,cache=%08x,velocity_target=%08x,position=%u,profile_velocity=%u,profile_acceleration=%u,reason=%s\n",
                (unsigned)result->node,(unsigned)result->nmt,(unsigned)result->mode,(unsigned)result->cw,
                (unsigned)result->sw,(unsigned)result->pwm,(unsigned)result->alarm,
                (unsigned)result->sync,(unsigned)result->velocity,(unsigned)result->producer,
                (unsigned)result->consumer,(unsigned)result->current_limit,(unsigned)result->current,
                (unsigned)result->voltage,(unsigned)result->cache,(unsigned)result->velocity_target,
                (unsigned)result->position,(unsigned)result->profile_velocity,
                (unsigned)result->profile_acceleration,e);
            fflush(stdout);
        }
        test.heartbeat = false;
        test.status.state = MODE_FAULT;
        test.status.reason = e;
        if (o->initialization_changed) return lock(e);
        return e;
    }
    test.obs = *o;
    fault_diagnostics_eligible=false;
    diagnostic_epoch=false;
    test.settings = *settings;
    test.status = (MotorModeStatus){.state=MODE_READY,.position=result->position,
        .velocity=result->velocity,.statusword=result->sw,.reason="NONE"};
    test.armed = false;
    test.finalizing = false;
    test.m7=(MotionStream){0};
    test.m7_disable_attempted=false;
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
    if (!canopen_heartbeat_build(127, CANOPEN_HEARTBEAT_OPERATIONAL, &frame))
        return lock("CONTROLLER_HEARTBEAT_BUILD");
    if(can_backend_send(&platform.can,&frame)!=CAN_BACKEND_OK) {
        /* Native diagnostic only, already initialized, no outstanding SDO,
         * no motion preparation or demand. Do not refresh observation age,
         * change the consumer watchdog, or clear an existing motor lock. */
        if(!platform.recover_idle_heartbeat || !platform.motion_transport_qualified ||
           platform.motion_transport_qualified() || sdo_uncertain ||
           test.status.state!=MODE_READY || test.armed || test.finalizing ||
           test.m7_configured || test.m7.pending || configuration.phase ||
           test.obs.preop_pending || test.obs.start_pending || test.obs.recovery_pending ||
           !fresh(&test.obs) || (test.obs.nmt!=5 && test.obs.nmt!=127))
            return lock("CONTROLLER_HEARTBEAT_TX");
        const char *e=platform.recover_idle_heartbeat();
        if(e) {
            printf("CONTROLLER_HEARTBEAT_RECOVERY,BLOCKED,reason=%s\n",e);
            return lock("CONTROLLER_HEARTBEAT_TX");
        }
        /* Schedule the next heartbeat immediately, not a replay of the old
         * confirmed heartbeat. The original motor heartbeat age is retained. */
        test.heartbeat_due=now();
        return NULL;
    }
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
static bool speed_idle(void) { return motor_lifecycle_idle_velocity(test.status.velocity); }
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
    if (!motor_supply_matches(test.settings.nominal_voltage,voltage))
        return "MOTOR_VOLTAGE";
    return NULL;
}
static const char *mode_disabled(void)
{
    const char *e;
    if ((e=mode_eq(0x6040,0,2,0)) || (e=mode_eq(0x2613,0,2,0)) ||
        (e=mode_sample())) return e;
    return speed_idle() && motor_lifecycle_disabled_status(test.status.statusword) ?
        NULL : "MODE_NOT_DISABLED";
}
static void mode_fault(const char *reason)
{
    if (!strcmp(reason,"MODE_STOP_REQUESTED")) {
        if (now()>test.lease) test.end_after_stop=true;
        motor_service_mode_stop();
        return;
    }
    /* Common fault disposition. Only an explicitly qualified local timing
     * miss may use normal disabled cleanup; all other faults stay locked. */
    bool clean= !lock_reason && platform.transport_clean() &&
        fresh(&test.obs) && test.obs.nmt==5;
    const char *cleanup_error=NULL;
    if(test.stage==2 && test.m7_configured && !test.m7_disable_attempted &&
        motor_lifecycle_clean_timing_fault(reason,test.status.mode,clean,
            test.m7.pending,test.m7.cycles,test.m7.rpdo_count,test.m7.sync_count)) {
        cleanup_error=mode7_quiesce(true);
        if(!cleanup_error) {
            test.status.state=MODE_FAULT;
            test.status.reason="RECOVERABLE_TIMING_FAULT";
            test.finalizing=false;
            atomic_store(&stop_requested,false);
            if(test.end_after_stop || now()>test.lease) {
                test.heartbeat=false;
                test.status.reason="RECOVERABLE_TIMING_OFFLINE";
            }
            printf("MOTOR_LIFECYCLE,FAULT_QUIESCED,reason=%s,disable=verified,sync=0,configuration=restored,rearm=0\n",reason);
            fflush(stdout);
            return;
        }
        reason=cleanup_error;
    }
    /* Only a clean, unambiguous route permits a terminal disable attempt. */
    if (test.armed && !lock_reason && platform.transport_clean() && fresh(&test.obs) &&
        (test.status.mode!=7 || !test.m7_disable_attempted)) {
        if(test.status.mode==7) test.m7_disable_attempted=true;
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
    fault_diagnostics_eligible=!sdo_uncertain && !configuration.phase && test.obs.node;
    // Report only after containment/stop path; first TX fault retained by backend.
    platform.report_transport();
    if(cleanup_error) {
        printf("MOTOR_LIFECYCLE,FAULT_CLEANUP_FAILED,%s\n",cleanup_error);
        fflush(stdout);
    }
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
    if(platform.motion_transport_qualified && !platform.motion_transport_qualified())
        return "NATIVE_RETRY_MOTION_UNQUALIFIED";
    if(test.status.state==MODE_FAULT) return "INITIALIZE_FIRST";
    if(test.heartbeat && !motor_supply_profile(test.settings.nominal_voltage).regression_motion_qualified)
        return "MOTOR_PROFILE_MOTION_UNQUALIFIED";
    if (mode==7) return mode7_prepare();
    // Capture common settling settings once at Prepare.
    if ((mode==1 || mode==3) && !motor_settling_valid(settling))
        return "SETTLING_SETTINGS_RANGE";
    if (!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if (mode!=1 && mode!=3) return "MODE_UNSUPPORTED";
    if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if (mode==1 && !test.settings.profile_velocity) return "POSITION_SPEED_ZERO";
    test.status.state=MODE_READY;
    const char *e;
    if(test.m7_configured && (e=mode7_restore())) { mode_fault(e); return e; }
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
    test.settling=*settling;
    test.status.mode=mode;
    test.status.step=0;
    test.status.total=mode==1 ? 10 : 16;
    test.status.state=MODE_PREPARED;
    test.status.reason="NONE";
    test.lease=now()+3000000;
    test.next_poll=now();
    return NULL;
}

const char *motor_service_mode_start(void)
{
    if(platform.motion_transport_qualified && !platform.motion_transport_qualified())
        return "NATIVE_RETRY_MOTION_UNQUALIFIED";
    if (!test.heartbeat || test.status.state!=MODE_PREPARED || lock_reason ||
        now()>test.lease || atomic_load(&stop_requested))
        return "PREPARE_FIRST";
    /* START response precedes enable. */
    test.status.state=MODE_RUNNING;
    test.finalizing=false;
    test.stage=0;
    test.samples=0;
    test.steady=0;
    test.settle_window=(MotorSettleWindow){0};
    test.target=test.reference;
    test.status.step=0;
    test.lease=now()+3000000;
    test.end_after_stop=false;
    test.next_poll=now();
    if(test.status.mode==7) {
        test.m7_disable_attempted=false;
        memset(&m7_terminal,0,sizeof m7_terminal);
        memset(&m7_transport,0,sizeof m7_transport);
    }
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
        test.next_poll=now();
        test.settle_window=(MotorSettleWindow){0};
    } else if (test.status.state==MODE_PREPARED) {
        test.status.state=MODE_STOPPED;
        if(test.status.mode==7 && test.m7_configured) {
            const char *e=mode7_restore();
            if(e) { mode_fault(e); return e; }
        }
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
    if(test.m7_configured && test.heartbeat && !lock_reason) {
        const char *e=mode7_restore();
        if(e) { mode_fault(e); return e; }
    }
    test.heartbeat=false;
    atomic_store(&stop_requested,false);
    if (test.status.state!=MODE_FAULT) test.status.state=MODE_OFF;
    else if(test.status.reason && !strcmp(test.status.reason,"RECOVERABLE_TIMING_FAULT"))
        test.status.reason="RECOVERABLE_TIMING_OFFLINE";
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
    test.settle_window=(MotorSettleWindow){0};
    test.stage=3;
    test.next_poll=now()+MODE_POLL_INTERVAL_US;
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
    // Both SDO regression modes verify disable and then settle.
    if ((e=mode_eq(0x2613,0,2,0))) return e;
    test.finalizing=true;
    test.final_stopped=stopped;
    test.next_poll=now();
    motor_settling_begin(&test.settle_window,&test.settling,now());
    return NULL;
}

/* Each settling sample retains CAN ownership, heartbeat and normal dispatch.
 * A transient velocity is not a stationary sample. No target is sent here. */
static const char *mode_finish_tick(void)
{
    if(now()>=test.settle_window.deadline) return "FINAL_SETTLE_TIMEOUT";
    if(now()<test.settle_window.next_sample || now()<test.next_poll) return NULL;
    const char *e;
    if ((e=mode_eq(0x6040,0,2,0)) || (e=mode_eq(0x2613,0,2,0)) ||
        (e=mode_sample())) return e;
    test.next_poll=now()+MODE_POLL_INTERVAL_US;
    if (!motor_lifecycle_disabled_status(test.status.statusword))
        return "MODE_NOT_DISABLED";
    int32_t actual=signed32(test.status.position);
    if(test.status.mode==1) {
        if(distance(actual,test.reference)>135168) return "POSITION_TRAVEL";
        if(!test.final_stopped && distance(actual,test.reference)>64)
            return "FINAL_POSITION";
    } else if(distance(actual,test.reference)>131072 ||
              distance(signed16(test.status.velocity),0)>600)
        return "VELOCITY_TRAVEL_OR_DIRECTION";
    MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),speed_idle());
    if(r==SETTLE_TIMEOUT) return "FINAL_SETTLE_TIMEOUT";
    if(r==SETTLE_PASS) mode_finish_verified(test.final_stopped);
    else test.settle_window.next_sample=now()+(int64_t)test.settling.interval_ms*1000;
    return NULL;
}

/* Cooperative steps, with UART dispatch between steps. */
static void mode_tick(void)
{
    if(test.status.mode==7 && (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING)) {
        mode7_tick(); return;
    }
    bool idle_boundary=!lock_reason && !test.armed && !test.finalizing &&
        !configuration.phase && !test.m7_configured && !test.m7.pending &&
        (test.status.state==MODE_COMPLETE || test.status.state==MODE_STOPPED);
    const char *e=drain(&test.obs,true);
    if(idle_boundary && e && lock_reason &&
       (!strcmp(e,"CONTROLLER_HEARTBEAT_TX") || !strcmp(e,"MODE_TRANSPORT") ||
        !strcmp(e,"RX_BACKEND") || !strcmp(e,"TRANSPORT"))) idle_transport_lock=true;
    if (e || lock_reason || !fresh(&test.obs) ||
        (test.obs.nmt!=5 && test.obs.nmt!=127)) {
        mode_fault(e?e:"MODE_HEARTBEAT"); return;
    }
    if (atomic_load(&stop_requested) && test.status.state==MODE_RUNNING)
        motor_service_mode_stop();
    if (now()>test.lease && !test.end_after_stop) {
        if (test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) {
            test.end_after_stop=true; motor_service_mode_stop();
        } else { (void)motor_service_mode_end(); return; }
    }
    if (test.finalizing) {
        if ((e=mode_finish_tick())) mode_fault(e);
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
            test.settle_window=(MotorSettleWindow){0};
            test.next_poll=now();
            return;
        }
        if(now()<test.next_poll) return;
        if ((e=mode_sample())) { mode_fault(e); return; }
        test.next_poll=now()+MODE_POLL_INTERVAL_US;
        if(test.status.mode==1) {
            if(distance(signed32(test.status.position),test.reference)>135168) {
                mode_fault("POSITION_TRAVEL"); return;
            }
            if(now()>=test.deadline) { mode_fault("STOP_TIMEOUT"); return; }
            if(!test.settle_window.active && speed_idle())
                motor_settling_begin(&test.settle_window,&test.settling,now());
            if(test.settle_window.active) {
                MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),speed_idle());
                if(r==SETTLE_TIMEOUT) mode_fault("STOP_SETTLE_TIMEOUT");
                else if(r==SETTLE_PASS && (e=mode_finish(true))) mode_fault(e);
            }
        } else {
            if (speed_idle()) ++test.samples; else test.samples=0;
            if (test.samples>=3) { if ((e=mode_finish(true))) mode_fault(e); }
            else if (now()>test.deadline) mode_fault("STOP_TIMEOUT");
        }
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
        test.next_poll=now();
        return;
    }
    if(now()<test.next_poll) return;
    if ((e=mode_sample())) { mode_fault(e); return; }
    test.next_poll=now()+MODE_POLL_INTERVAL_US;
    int32_t actual=signed32(test.status.position);
    if (test.stage==1) {
        if (enabled() && speed_idle() && distance(actual,test.reference)<=32) ++test.samples;
        else test.samples=0;
        if (test.samples>=3) {
            if (test.status.mode==1 && (e=mode_wr(0x6040,2,47))) { mode_fault(e); return; }
            test.stage=2;
            if(test.status.mode==1)
                motor_settling_begin(&test.settle_window,&test.settling,now());
        } else if (now()>test.deadline) mode_fault("ENABLE_TIMEOUT");
        return;
    }
    if (test.stage==2) {
        if(test.status.mode==1) {
            if(!enabled()) { mode_fault("DRIVE_NOT_ENABLED"); return; }
            if(distance(actual,test.reference)>135168) { mode_fault("POSITION_TRAVEL"); return; }
            bool qualified=speed_idle() && distance(actual,test.target)<=32 &&
                (test.status.step==0 || (test.status.statusword&0x400U));
            MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),qualified);
            if(r==SETTLE_TIMEOUT) { mode_fault("POSITION_SETTLE_TIMEOUT"); return; }
            if(r!=SETTLE_PASS) return;
            // Issue only from the same newly qualified sample, not a stale
            // completion flag. A transient -3 is never accepted as idle.
        }
        if ((e=mode_issue())) mode_fault(e);
        return;
    }
    if (!enabled()) { mode_fault("DRIVE_NOT_ENABLED"); return; }
    bool reached=false;
    if (test.status.mode==1) {
        if (distance(actual,test.reference)>135168) { mode_fault("POSITION_TRAVEL"); return; }
        bool position_ok=(test.status.statusword&0x400U) &&
            distance(actual,test.target)<=32;
        if(now()>=test.deadline) { mode_fault("TARGET_TIMEOUT"); return; }
        if(!test.settle_window.active && position_ok)
            motor_settling_begin(&test.settle_window,&test.settling,now());
        if(!test.settle_window.active) return;
        MotorSettleResult r=motor_settling_observe(&test.settle_window,&test.settling,now(),position_ok && speed_idle());
        if(r==SETTLE_TIMEOUT) { mode_fault("POSITION_SETTLE_TIMEOUT"); return; }
        if(r!=SETTLE_PASS) return;
        if(test.status.step>=8 && (e=mode_eq(0x6040,0,2,79))) { mode_fault(e); return; }
        ++test.status.step;
        if(test.status.step==test.status.total) {
            if(distance(actual,test.reference)>64) { mode_fault("FINAL_POSITION"); return; }
            if((e=mode_finish(false))) mode_fault(e);
        } else {
            test.stage=2;
            motor_settling_begin(&test.settle_window,&test.settling,now());
        }
        return;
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
    if (test.samples>=3 && now()-test.steady>=400000) {
        ++test.status.step;
        if (test.status.step==test.status.total) {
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
    const MotionProfile *profile=&studio_mode7_profile;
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
    printf("MOTION_PREFLIGHT_RELEASE,lead_us=%d,entry_late_max_us=%lld,wake_late_max_us=%lld,missed_lead=%u\n",
        MOTION_RELEASE_LEAD_US,(long long)r.release_timing.max_entry_late_us,
        (long long)r.release_timing.max_wake_late_us,(unsigned)r.release_timing.missed_lead);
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

/* Mode 7 configuration is temporary and uses the same common settings.
 * No autonomous recovery from uncertain pending targets. */
static const char *mode7_mapping(uint32_t type)
{
    const uint32_t n=test.obs.node;
    const struct {uint16_t idx;uint8_t sub,width;uint32_t v;} map[]={
        {0x1005,0,4,0x80},{0x1403,1,4,0x500+n},{0x1403,2,1,type},
        {0x1603,0,1,1},{0x1603,1,4,0x607a0020},
        {0x1803,1,4,0x480+n},{0x1803,2,1,255},{0x1803,3,2,0},{0x1803,5,2,0},
        {0x1a03,0,1,2},{0x1a03,1,4,0x60640020},{0x1a03,2,4,0x60410010},
        {0x1800,1,4,0x180+n},{0x1a00,1,4,0x60640020},{0x1a00,2,4,0x60410010},
        {0x1802,1,4,0x380+n},{0x1a02,1,4,0x60640020},{0x1a02,2,4,0x606c0020}
    };
    for(unsigned i=0;i<sizeof map/sizeof map[0];++i) {
        const char *e=mode_eq(map[i].idx,map[i].sub,map[i].width,map[i].v);
        if(e) return e;
    }
    return NULL;
}
static const char *mode7_type(uint32_t type)
{
    uint32_t v=type;
    const char *e=exchange_sub(&test.obs,0x1403,2,1,true,&v,false,false);
    return e?e:mode_eq(0x1403,2,1,type);
}
static void mode7_record_post(uint32_t current,bool current_valid)
{
    if(!m7_terminal.capture_post || m7_terminal.post_count>=M7_POST_TRACE_CAP) return;
    m7_terminal.post[m7_terminal.post_count++]=(Mode7PostSample){
        .time_us=now(),.position=signed32(test.status.position),
        .velocity=signed16(test.status.velocity),.statusword=test.status.statusword,
        .current=current,.current_valid=current_valid,.nmt=test.obs.nmt};
}

static const char *mode7_stationary(int32_t anchor,bool active)
{
    int64_t deadline=now()+1200000;
    unsigned good=0,outliers=0;
    for(unsigned i=0;i<9 && now()<deadline;++i) {
        uint32_t current=0;
        const char *e=mode_sample();
        if(e) return e;
        if((e=mode_read(0x6078,0,2,&current))) return e;
        mode7_record_post(current,true);
        bool status=active?(test.status.statusword==0x0037 || test.status.statusword==0x0437):
            motor_lifecycle_disabled_status(test.status.statusword);
        if(!status || distance(signed32(test.status.position),anchor)>32 ||
            current>test.settings.current_limit) return "MODE7_STATIONARY_STATE";
        if(speed_idle()) { if(++good==3 && now()<deadline) return NULL; }
        else {
            if(distance(signed16(test.status.velocity),0)>5 || ++outliers>3)
                return "MODE7_STATIONARY_VELOCITY";
            good=0;
        }
        if((e=init_pause(&test.obs))) return e;
    }
    return "MODE7_STATIONARY_TIMEOUT";
}
static const char *mode7_prepare(void)
{
    if(!test.heartbeat || lock_reason || now()>test.lease) return "INITIALIZE_FIRST";
    if(test.status.state==MODE_RUNNING || test.status.state==MODE_STOPPING) return "MODE_RUNNING";
    if(test.settings.current_limit!=3503 || test.settings.profile_velocity!=100)
        return "MODE7_COMMON_PROFILE";
    const char *e;
    test.status.state=MODE_READY;
    if(test.m7_configured && (e=mode7_restore())) { mode_fault(e); return e; }
    if((e=mode7_preflight())) return e;
    test.status.mode=7;
    test.m7=(MotionStream){0};
    test.m7_disable_attempted=false;
    if((e=mode_disabled()) || (e=mode_common()) || (e=mode_eq(0x261c,0,2,0))) {
        mode_fault(e); return e;
    }
    test.reference=signed32(test.status.position);
    if(test.reference<INT32_MIN+24576 || test.reference>INT32_MAX-24576)
        return "POSITION_RANGE";
    uint32_t type=0;
    if((e=mode_read(0x1403,2,1,&type))) { mode_fault(e); return e; }
    if(type!=255 && type!=1) return "MODE7_RPDO_TYPE";
    if((e=mode7_mapping(type)) || (e=mode7_stationary(test.reference,false))) {
        mode_fault(e); return e;
    }
    if(test.obs.nmt==5 && (e=init_preoperational(&test.obs))) {
        mode_fault(e); return e;
    }
    if(test.obs.nmt!=127) { mode_fault("MODE7_PREOP"); return "MODE7_PREOP"; }
    test.m7_previous_type=type;
    test.m7_configured=true;
    if((e=mode_wr(0x60ff,4,0)) || (e=mode_wr(0x6060,1,7)) ||
        (type!=1 && (e=mode7_type(1))) || (e=mode7_mapping(1)) ||
        (e=mode_wr(0x607a,4,(uint32_t)test.reference)) ||
        (e=mode_eq(0x261c,0,2,0)) || (e=mode_operational()) ||
        (e=mode_disabled()) || (e=mode_common()) ||
        (e=mode7_stationary(test.reference,false))) {
        mode_fault(e); return e;
    }
    test.status.step=0; test.status.total=motion_profile_total_cycles(&studio_mode7_profile);
    test.status.state=MODE_PREPARED; test.status.reason="NONE";
    test.lease=now()+3000000;
    return NULL;
}
/* Restore temporary PDO type and turn synchronization off only after
 * verified disable and a fully correlated sequence (or no stream at all).
 * This is not evidence of hidden buffer clearance after an interrupted PDO. */
static const char *mode7_restore(void)
{
    if(!test.m7_configured) return NULL;
    if(test.armed || test.m7.pending || lock_reason) return "MODE7_PENDING_TARGET";
    const char *e;
    if((e=mode_disabled())) return e;
    if(test.obs.nmt==5 && (e=init_preoperational(&test.obs))) return e;
    if(test.obs.nmt!=127) return "MODE7_PREOP";
    uint32_t sync=0;
    if((e=mode_read(0x261c,0,2,&sync))) return e;
    if(sync>1) return "MODE7_SYNC_STATE";
    if(sync && (e=mode_wr(0x261c,2,0))) return e;
    uint32_t type=0;
    if((e=mode_read(0x1403,2,1,&type))) return e;
    if((type!=test.m7_previous_type && (e=mode7_type(test.m7_previous_type))) ||
        (e=mode7_mapping(test.m7_previous_type)) ||
        (e=mode_eq(0x261c,0,2,0)) || (e=mode_disabled()) ||
        (e=mode_operational()) || (e=mode_disabled())) return e;
    test.m7_configured=false;
    return NULL;
}
static const char *mode7_guard(void *ctx)
{
    (void)ctx;
    if(atomic_load(&stop_requested) || test.status.state!=MODE_RUNNING || now()>test.lease)
        return "MOTION_STOP";
    /* Same short-circuit order and safety predicates as before. */
    if(lock_reason) {
        m7_transport.guard_cause="MOTOR_LOCK";
        m7_transport.prior_lock=lock_reason;
    } else if(!platform.transport_clean()) {
        m7_transport.guard_cause="CAN_BACKEND";
    } else if(!fresh(&test.obs)) {
        m7_transport.guard_cause="HEARTBEAT_STALE";
    } else if(test.obs.nmt!=5) {
        m7_transport.guard_cause="NMT_NOT_OPERATIONAL";
    } else return NULL;
    return "MOTION_TRANSPORT";
}
/* Freeze evidence before cleanup can change heartbeat age or NMT. */
static void mode7_capture_transport(void)
{
    if(m7_transport.captured) return;
    m7_transport.captured=true;
    m7_transport.at_us=now();
    m7_transport.last_heartbeat_us=test.obs.last_heartbeat;
    m7_transport.age_us=test.obs.heartbeats ?
        m7_transport.at_us-test.obs.last_heartbeat : -1;
    m7_transport.nmt=test.obs.nmt;
    m7_transport.frames_at_end=test.obs.heartbeats;
}
static void mode7_observe_heartbeat(int64_t previous,int64_t t)
{
    if(!m7_transport.started) return;
    ++m7_transport.heartbeat_frames;
    if(t>previous && previous>0) {
        int64_t gap=t-previous;
        if(!m7_transport.min_gap_us || gap<m7_transport.min_gap_us)
            m7_transport.min_gap_us=gap;
        if(gap>m7_transport.max_gap_us) m7_transport.max_gap_us=gap;
    }
}
static uint32_t mode7_le32(const uint8_t *v)
{
    return (uint32_t)v[0]|((uint32_t)v[1]<<8)|((uint32_t)v[2]<<16)|((uint32_t)v[3]<<24);
}
/* Observe every genuine final-hold TPDO3, including intermediate outliers.
 * Repeated cached readings, old timestamps and gaps do not create a streak. */
static void mode7_hold_observe(Mode7HoldEvidence *h,int64_t t,int32_t position,
                               int32_t velocity,int32_t reference)
{
    if(t<=0 || (h->frames && t<=h->last_frame_us)) {
        h->good=0; h->last_count_us=0;
        return;
    }
    if(h->frames) {
        int64_t gap=t-h->last_frame_us;
        if(!h->min_gap_us || gap<h->min_gap_us) h->min_gap_us=gap;
        if(gap>h->max_gap_us) h->max_gap_us=gap;
        if(gap>M7_HOLD_MAX_GAP_US) {
            h->good=0; h->last_count_us=0;
        }
    }
    h->last_frame_us=t;
    h->position=position;
    h->velocity=velocity;
    ++h->frames;
    if(distance(position,reference)>32 || distance(velocity,0)>1) {
        h->good=0; h->last_count_us=0;
        return;
    }
    if(!h->good || t-h->last_count_us>=M7_HOLD_SAMPLE_US) {
        if(h->good<M7_HOLD_GOOD_REQUIRED) ++h->good;
        h->last_count_us=t;
    }
}

static bool mode7_hold_ready(const Mode7HoldEvidence *h,int64_t t)
{
    return h->good>=M7_HOLD_GOOD_REQUIRED && t>=h->last_frame_us &&
        t-h->last_frame_us<=M7_HOLD_MAX_GAP_US &&
        t>=h->last_count_us && t-h->last_count_us<=M7_HOLD_MAX_GAP_US;
}

static const char *mode7_observe(void *ctx,const CanFrame *f,int64_t t)
{
    (void)ctx;
    int64_t previous=test.obs.last_heartbeat;
    const char *e=observe(&test.obs,f);
    if(e) {
        /* Capture invalid heartbeat evidence without altering observe's result. */
        if(f->id==0x700U+test.obs.node) m7_transport.guard_cause=e;
        return e;
    }
    if(f->id==0x700U+test.obs.node) {
        mode7_observe_heartbeat(previous,t);
        test.obs.last_heartbeat=t;
        return test.obs.nmt==5?NULL:"MOTION_HEARTBEAT";
    }
    if(f->id==0x480U+test.obs.node) return NULL; // stream module correlates.
    if(f->id==0x180U+test.obs.node || f->id==0x280U+test.obs.node) {
        uint32_t sw=f->data[4]|((uint32_t)f->data[5]<<8);
        if(sw!=0x0037 && sw!=0x0437) return "MOTION_PDO_STATUS";
    } else if(f->id==0x380U+test.obs.node) {
        if(f->dlc!=8) return "MOTION_TPDO3_LENGTH";
        uint32_t raw=mode7_le32(f->data+4);
        int32_t speed=raw<=65535?signed16(raw):signed32(raw);
        if(distance(speed,0)>600) return "MOTION_SPEED_LIMIT";
        test.status.velocity=(uint16_t)speed;
        const uint32_t hold_cycles=studio_mode7_profile.hold_ms/2U;
        if(test.status.total>=hold_cycles &&
           test.m7.cycles>=test.status.total-hold_cycles &&
           test.m7.cycles<test.status.total) {
            const int64_t hold_begin=test.m7.release-
                (int64_t)(test.m7.cycles-(test.status.total-hold_cycles))*MOTION_CYCLE_US;
            if(t>=hold_begin) mode7_hold_observe(&m7_terminal.hold,t,
                signed32(mode7_le32(f->data)),speed,test.reference);
        }
    } else return "MOTION_UNEXPECTED_RX";
    return distance(signed32(mode7_le32(f->data)),test.reference)<=24576?NULL:"MOTION_TRAVEL";
}
static const char *mode7_heartbeat(void *ctx,int64_t deadline)
{
    (void)ctx;
    if(now()<test.heartbeat_due) return NULL;
    if(now()-test.heartbeat_due>50000) return "MOTION_HEARTBEAT_GAP";
    CanFrame f={0}; int64_t done=0;
    if(!canopen_heartbeat_build(127,CANOPEN_HEARTBEAT_OPERATIONAL,&f) ||
        platform.send_deadline(&f,deadline,&done)!=CAN_BACKEND_OK) return "MOTION_HEARTBEAT_TX";
    test.heartbeat_due=done+100000;
    return NULL;
}
static void mode7_report(const char *reason)
{
    printf("MODE7_STREAM,%s,cycles=%u,rpdo=%u,sync=%u,pending=%u,peak_error=%lld,release_max_us=%lld,slot_late_max_us=%lld,sync_interval_error_us=%lld,tpdo_max_us=%lld\n",
        reason,(unsigned)test.m7.cycles,(unsigned)test.m7.rpdo_count,(unsigned)test.m7.sync_count,
        (unsigned)test.m7.pending,(long long)test.m7.peak_error,(long long)test.m7.max_release,
        (long long)test.m7.max_slot_late,(long long)test.m7.max_interval_error,(long long)test.m7.max_reply);
    printf("MODE7_RELEASE_DETAIL,lead_us=%d,entry_late_max_us=%lld,wake_late_max_us=%lld,missed_lead=%u,cycle_max_us=%lld,dispatch_max_us=%lld\n",
        MOTION_RELEASE_LEAD_US,(long long)test.m7.release_timing.max_entry_late_us,
        (long long)test.m7.release_timing.max_wake_late_us,(unsigned)test.m7.release_timing.missed_lead,
        (long long)test.m7.max_cycle_us,(long long)test.m7.max_dispatch_us);
    /* Reporting is outside the timed stream, after the terminal path. */
    printf("MODE7_TRANSPORT_DETAIL,cause=%s,prior_lock=%s,started=%u,nmt=%u,producer_ms=%u,heartbeat_frames=%u,observed_total=%u,last_hb_us=%lld,snapshot_us=%lld,age_us=%lld,min_gap_us=%lld,max_gap_us=%lld\n",
        m7_transport.guard_cause?m7_transport.guard_cause:"NONE",
        m7_transport.prior_lock?m7_transport.prior_lock:"NONE",
        (unsigned)m7_transport.started,(unsigned)m7_transport.nmt,
        (unsigned)test.settings.producer,m7_transport.heartbeat_frames,m7_transport.frames_at_end,
        (long long)m7_transport.last_heartbeat_us,(long long)m7_transport.at_us,
        (long long)m7_transport.age_us,(long long)m7_transport.min_gap_us,
        (long long)m7_transport.max_gap_us);
    printf("MODE7_HOLD_CADENCE,frames=%u,min_gap_us=%lld,max_gap_us=%lld\n",
        m7_terminal.hold.frames,(long long)m7_terminal.hold.min_gap_us,
        (long long)m7_terminal.hold.max_gap_us);
    printf("MODE7_FINAL_HOLD,required=%u,qualified=%u,good=%u,frames=%u,age_us=%lld,pos=%ld,vel=%ld,disable_verified=%u,disable_us=%lld\n",
        (unsigned)m7_terminal.hold_required,(unsigned)m7_terminal.hold_qualified,
        m7_terminal.hold.good,m7_terminal.hold.frames,
        (long long)m7_terminal.hold_age_us,(long)m7_terminal.hold.position,
        (long)m7_terminal.hold.velocity,(unsigned)(m7_terminal.disable_verified_us!=0),
        (long long)(m7_terminal.disable_verified_us ?
            m7_terminal.disable_verified_us-m7_terminal.disable_begin_us : 0));
    for(unsigned i=0;i<m7_terminal.post_count;++i) {
        const Mode7PostSample *s=&m7_terminal.post[i];
        printf("MODE7_FINAL_SAMPLE,i=%u,t_us=%lld,pos=%ld,vel=%ld,sw=%04lX,current_valid=%u,current=%lu,nmt=%u\n",
            i,(long long)(s->time_us-m7_terminal.disable_verified_us),
            (long)s->position,(long)s->velocity,(unsigned long)s->statusword,
            (unsigned)s->current_valid,(unsigned long)s->current,(unsigned)s->nmt);
    }
    fflush(stdout);
}
static const char *mode7_quiesce(bool stopped)
{
    const char *e;
    if(test.m7.pending) return "MODE7_PENDING_TARGET";
    test.status.state=MODE_STOPPING;
    if(test.armed) {
        m7_terminal.disable_begin_us=now();
        test.m7_disable_attempted=true;
        if((e=mode_wr(0x6040,2,0)) || (e=mode_eq(0x2613,0,2,0))) return e;
        test.armed=false;
        m7_terminal.disable_verified_us=now();
    }
    if((e=mode_sample())) return e;
    m7_terminal.capture_post=true;
    mode7_record_post(0,false); /* Next sample obtains current via existing SDO. */
    int32_t anchor=stopped?signed32(test.status.position):test.reference;
    if(distance(anchor,test.reference)>24576) {
        m7_terminal.capture_post=false;
        return "MODE7_TRAVEL";
    }
    e=mode7_stationary(anchor,false);
    m7_terminal.capture_post=false;
    if(e) return e;
    if(test.m7.sync_count) {
        if((e=mode_eq(0x607a,0,4,(uint32_t)test.m7.last_target)) ||
            (e=mode_eq(0x261c,0,2,1))) return e;
    }
    if((e=mode7_restore())) return e;
    if(distance(signed32(test.status.position),anchor)>32) return "MODE7_EXIT_POSITION";
    return NULL;
}

static const char *mode7_finish(bool stopped)
{
    mode7_capture_transport();
    const int64_t t=now();
    m7_terminal.hold_required=!stopped;
    m7_terminal.hold_age_us=m7_terminal.hold.frames?t-m7_terminal.hold.last_frame_us:-1;
    m7_terminal.hold_qualified=!stopped && mode7_hold_ready(&m7_terminal.hold,t);
    /* Always disable at the fixed profile end boundary, even when evidence is
     * missing. Do not extend active holding, repeat commands or delay Stop. */
    const char *e=mode7_quiesce(stopped);
    if(e) return e;
    // A Stop received during final readback changes the terminal outcome.
    stopped=stopped || atomic_load(&stop_requested);
    atomic_store(&stop_requested,false);
    if(!stopped && !m7_terminal.hold_qualified)
        return "MODE7_PRE_DISABLE_STATIONARY";
    // No automatic restart; another Prepare/Start is a separate test.
    mode_finish_verified(stopped);
    mode7_report(stopped?"STOPPED":"COMPLETE");
    return NULL;
}

/* Evidence-only follow-up: pair observed TPDO3 velocity with a distinct
 * TPDO1 disabled status. This is not a safety-rated stop or fault clearance.
 * Never turn a recorded velocity fault into COMPLETE. */
static void mode7_passive_summary(const char *reason)
{
    unsigned good=0, pairs=0, heartbeats=0;
    bool consistent=true;
    int64_t last=0, vel_time=0;
    int32_t vel_pos=0;
    bool vel_pending=false;
    for(unsigned i=0;i<m7_passive.count;++i) {
        const CanFrame *f=&m7_passive.samples[i].frame;
        int64_t t=m7_passive.samples[i].observed_us;
        if(f->id==0x700U+m7_passive.node) {
            ++heartbeats;
            if(f->data[0]!=5) consistent=false;
        } else if(f->id==0x380U+m7_passive.node) {
            uint32_t raw=mode7_le32(f->data+4);
            int32_t v=raw<=65535?signed16(raw):signed32(raw);
            vel_pos=signed32(mode7_le32(f->data));
            if(distance(v,0)>1 || distance(vel_pos,test.reference)>32) {
                consistent=false; good=0; vel_pending=false;
            } else {
                vel_time=t; vel_pending=true;
            }
        } else if(f->id==0x180U+m7_passive.node) {
            uint32_t sw=f->data[4]|((uint32_t)f->data[5]<<8);
            int32_t pos=signed32(mode7_le32(f->data));
            if(!motor_lifecycle_disabled_status(sw) || distance(pos,test.reference)>32) {
                consistent=false; good=0; vel_pending=false;
            } else if(vel_pending && t>=vel_time &&
                      t-vel_time<=M7_HOLD_SAMPLE_US && distance(pos,vel_pos)<=32) {
                ++pairs;
                if(last && vel_time-last>M7_HOLD_MAX_GAP_US) good=0;
                if(!last || vel_time-last>=M7_HOLD_SAMPLE_US) {
                    ++good; last=vel_time;
                }
                vel_pending=false;
            }
        }
    }
    bool observed=!strcmp(reason,"WINDOW_COMPLETE") && !m7_passive.dropped &&
        consistent && heartbeats && good>=M7_HOLD_GOOD_REQUIRED;
    printf("MODE7_SHUTDOWN_OBSERVATION,result=%s,disable_verified=1,pairs=%u,good=%u,heartbeats=%u,regression=FAULT,rearm=0\n",
        observed?"STATIONARY_OBSERVED":"INSUFFICIENT_OR_INCONSISTENT",
        pairs,good,heartbeats);
}
static void mode7_passive_finish(const char *reason)
{
    if(!m7_passive.active) return;
    m7_passive.active=false; /* one report only */
    printf("MODE7_PASSIVE_END,reason=%s,frames=%u,dropped=%u,window_us=%lld,rearm=0\n",
        reason,m7_passive.count,m7_passive.dropped,
        (long long)(now()-m7_passive.start_us));
    for(unsigned i=0;i<m7_passive.count;++i) {
        const CanFrame *f=&m7_passive.samples[i].frame;
        int64_t t=m7_passive.samples[i].observed_us-m7_passive.disable_us;
        if(f->id==0x380U+m7_passive.node) {
            uint32_t raw=mode7_le32(f->data+4);
            int32_t vel=raw<=65535?signed16(raw):signed32(raw);
            printf("MODE7_PASSIVE_VEL,t_observed_us=%lld,pos=%ld,vel=%ld,raw=%08lX\n",
                (long long)t,(long)signed32(mode7_le32(f->data)),(long)vel,(unsigned long)raw);
        } else if(f->id==0x180U+m7_passive.node) {
            printf("MODE7_PASSIVE_STATUS,t_observed_us=%lld,pos=%ld,sw=%04X\n",
                (long long)t,(long)signed32(mode7_le32(f->data)),
                (unsigned)(f->data[4]|((uint32_t)f->data[5]<<8)));
        } else {
            printf("MODE7_PASSIVE_HEARTBEAT,t_observed_us=%lld,nmt=%u\n",
                (long long)t,(unsigned)f->data[0]);
        }
    }
    mode7_passive_summary(reason);
    fflush(stdout);
}
static void mode7_passive_observe(const CanFrame *f)
{
    if(!m7_passive.active) return;
    if(test.heartbeat || test.armed || test.status.state!=MODE_FAULT ||
       !lock_reason || strcmp(lock_reason,"MODE7_STATIONARY_VELOCITY")) {
        mode7_passive_finish("STATE_CHANGED"); return;
    }
    int64_t t=now();
    if(t>=m7_passive.end_us) {mode7_passive_finish("WINDOW_COMPLETE");return;}
    if(!((f->id==0x380U+m7_passive.node && f->dlc==8) ||
         (f->id==0x180U+m7_passive.node && f->dlc==6) ||
         (f->id==0x700U+m7_passive.node && f->dlc==1))) return;
    if(m7_passive.count>=M7_PASSIVE_TRACE_CAP) {++m7_passive.dropped; return;}
    unsigned i=m7_passive.count++;
    m7_passive.samples[i].observed_us=t;
    m7_passive.samples[i].frame=*f;
}
static void mode7_passive_start(const char *reason)
{
    if(strcmp(reason,"MODE7_STATIONARY_VELOCITY") || !lock_reason ||
       strcmp(lock_reason,reason) || test.status.state!=MODE_FAULT ||
       test.status.mode!=7 || test.armed || test.heartbeat || test.m7.pending ||
       !m7_terminal.disable_verified_us || !test.obs.node) return;
    memset(&m7_passive,0,sizeof m7_passive);
    m7_passive.active=true;
    m7_passive.node=test.obs.node;
    m7_passive.start_us=now();
    m7_passive.end_us=m7_passive.start_us+M7_PASSIVE_TRACE_US;
    m7_passive.disable_us=m7_terminal.disable_verified_us;
}
static void mode7_abort(const char *reason)
{
    mode7_capture_transport();
    mode_fault(reason);
    mode7_passive_start(reason);
    mode7_report(reason);
}
bool motor_service_realtime(void)
{
    return test.status.mode==7 && test.status.state==MODE_RUNNING && test.stage==2;
}
void motor_service_note_dispatch(int64_t elapsed_us)
{
    if(test.status.mode==7 && elapsed_us>test.m7.max_dispatch_us)
        test.m7.max_dispatch_us=elapsed_us;
}
static void mode7_tick(void)
{
    const char *e;
    if(now()>test.lease) test.end_after_stop=true;
    if(test.status.state==MODE_STOPPING || atomic_load(&stop_requested) || test.end_after_stop) {
        atomic_store(&stop_requested,false);
        test.status.state=MODE_STOPPING;
        if((e=mode7_finish(true))) mode7_abort(e);
        return;
    }
    if(test.stage==0) {
        if((e=mode_disabled()) || (e=mode_common()) || (e=mode7_mapping(1)) ||
            (e=mode_eq(0x6060,0,1,7)) || (e=mode_eq(0x261c,0,2,0)) ||
            (e=mode_eq(0x607a,0,4,(uint32_t)test.reference)) ||
            (e=mode_eq(0x60ff,0,4,0)) || (e=mode7_stationary(test.reference,false))) {
            mode7_abort(e); return;
        }
        if(atomic_load(&stop_requested) || now()>test.lease) {
            if(now()>test.lease) test.end_after_stop=true;
            motor_service_mode_stop(); return;
        }
        test.armed=true;
        if((e=mode_wr(0x6040,2,6)) || (e=mode_eq(0x6041,0,2,0x0434)) ||
            (e=mode7_stationary(test.reference,false)) ||
            (e=mode_wr(0x6040,2,7)) || (e=mode7_stationary(test.reference,true)) ||
            (e=mode_wr(0x6040,2,15)) || (e=mode7_stationary(test.reference,true))) {
            mode7_abort(e); return;
        }
        if((e=mode_eq(0x607a,0,4,(uint32_t)test.reference)) ||
            (e=mode_eq(0x261c,0,2,0)) || (e=drain(&test.obs,true))) {
            mode7_abort(e); return;
        }
        motion_stream_begin(&test.m7,test.reference,now());
        m7_transport.started=true;
        test.stage=2;
        return;
    }
    if(test.stage!=2) { mode7_abort("MODE7_STAGE"); return; }
    MotionStreamIo io={.node=test.obs.node,.now_us=platform.now_us,.wait_until=platform.wait_until,
        .send=platform.send_deadline,.receive=platform.receive_timed,.guard=mode7_guard,
        .observe=mode7_observe,.heartbeat=mode7_heartbeat};
    e=motion_stream_cycle(&test.m7,&io,&studio_mode7_profile);
    test.status.step=test.m7.cycles;
    test.status.position=(uint32_t)test.m7.actual;
    if(test.m7.statusword) test.status.statusword=test.m7.statusword;
    if(e) {
        if(!strcmp(e,"MOTION_STOP") && !test.m7.pending) {
            if(now()>test.lease) test.end_after_stop=true;
            motor_service_mode_stop();
            if((e=mode7_finish(true))) mode7_abort(e);
        } else mode7_abort(!strcmp(e,"MOTION_STOP")?"MODE7_PENDING_STOP":e);
        return;
    }
    if(test.m7.cycles==test.status.total) {
        if((e=mode7_finish(false))) mode7_abort(e);
    }
}
