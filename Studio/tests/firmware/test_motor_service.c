/* Host-only test: fake CAN transport, real CANopen SDO codec. */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "motor_service.h"

static int64_t clock_us, next_heartbeat;
static unsigned sends;
static bool pending;
static CanFrame response;
static const char *scenario;

static bool is(const char *name) { return strcmp(scenario, name) == 0; }
static int64_t fake_now(void) { return clock_us; }
static void fake_wait(void) { clock_us += 10000; }
static bool fake_clean(void) { return !is("transport"); }

static CanBackendResult fake_receive(void *ctx, CanFrame *frame)
{
    (void)ctx;
    if (pending) {
        *frame = response;
        pending = false;
        return CAN_BACKEND_OK;
    }
    if (!is("missing") && clock_us >= next_heartbeat) {
        *frame = (CanFrame){.id=0x703, .dlc=1, .data={5}};
        next_heartbeat += 1000000;
        return CAN_BACKEND_OK;
    }
    return CAN_BACKEND_WOULD_BLOCK;
}

static CanBackendResult fake_send(void *ctx, const CanFrame *frame)
{
    (void)ctx;
    static const uint16_t indexes[] = {0x2615, 0x6040, 0x6041, 0x6060};
    static const uint16_t values[] = {3, 2, 0x0414, 1};
    unsigned n = sends % 4;
    // A host test must fail if any non-upload or unexpected object is sent.
    assert(frame->id == 0x603 && frame->dlc == 8);
    assert(frame->data[0] == 0x40 && frame->data[3] == 0);
    assert((frame->data[1] | (frame->data[2] << 8)) == indexes[n]);
    ++sends;
    if (is("timeout")) return CAN_BACKEND_OK;
    response = (CanFrame){.id=0x583, .dlc=8};
    response.data[0] = n == 3 || is("width") ? 0x4F : 0x4B;
    response.data[1] = frame->data[1];
    response.data[2] = frame->data[2];
    response.data[4] = (uint8_t)(is("mismatch") ? 2 : values[n]);
    response.data[5] = (uint8_t)(values[n] >> 8);
    pending = true;
    return CAN_BACKEND_OK;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    scenario = argv[1];
    MotorServicePlatform platform = {
        .can = {.send=fake_send, .receive=fake_receive},
        .transport_clean=fake_clean, .now_us=fake_now, .wait=fake_wait,
    };
    MotorDetection result = {0};
    assert(strcmp(motor_service_detect(&result), "SESSION_LOCKED") == 0);
    if (is("invalid")) {
        platform.wait = NULL;
        assert(!motor_service_init(&platform));
        motor_service_idle();
        assert(strcmp(motor_service_detect(&result), "SESSION_LOCKED") == 0);
        assert(sends == 0);
        return 0;
    }
    assert(motor_service_init(&platform));
    const char *error = motor_service_detect(&result);
    if (is("success")) {
        assert(!error && sends == 4);
        assert(result.node == 3 && result.configured_node == 3 && result.nmt == 5);
        assert(result.controlword == 2 && result.statusword == 0x0414 && result.mode == 1);
        assert(!motor_service_detect(&result) && sends == 8);
    } else if (is("missing")) {
        assert(error && strcmp(error, "HEARTBEAT_MISSING") == 0 && sends == 0);
    } else if (is("transport")) {
        assert(error && strcmp(error, "SESSION_LOCKED") == 0 && sends == 0);
    } else {
        const char *expected = is("mismatch") ? "NODE_MISMATCH" :
            is("width") ? "SDO_WIDTH_OR_TYPE" : "SDO_TIMEOUT";
        assert(error && strcmp(error, expected) == 0 && sends == 1);
        assert(!motor_service_init(&platform));
        assert(strcmp(motor_service_detect(&result), "SESSION_LOCKED") == 0);
        assert(sends == 1);
    }
    puts("PASS");
    return 0;
}
