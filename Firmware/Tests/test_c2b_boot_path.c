/* Executes the PRODUCTION firmware state_boot.c with mocked ports.
 * No hardware is connected, and no physical stop claim is implied. */
#include "state_boot.h"
#include "cia402.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t reads;
    uint32_t writes;
    uint32_t targets;
    DriveCommissionOperation last_operation;
    uint16_t returned_status;
    uint32_t neutral[JOINT_DRIVE_AXES],axis;
} Mock;
static bool yes(void *ctx) { return ctx != NULL; }
static void reset_runtime(void *ctx, uint32_t ms) {(void)ctx; (void)ms;}
static bool nmt(void *ctx, DriveNetworkCommand c) {(void)c; return ctx != NULL;}
static bool heartbeat(void *ctx, DriveNodeHeartbeatState s)
{ (void)s; return ctx != NULL; }
static bool start_sdo(void *ctx, DriveCommissionOperation op,
                      size_t axis, uint32_t arg, uint32_t now)
{
    Mock *m = (Mock*)ctx;
    (void)axis; (void)arg; (void)now;
    m->last_operation = op;
    m->axis=(uint32_t)axis;
    if(op==DRIVE_COMMISSION_WRITE_NEUTRAL_TARGET)m->neutral[axis]=arg;
    if (op == DRIVE_COMMISSION_WRITE_CONTROLWORD) ++m->writes;
    if (op == DRIVE_COMMISSION_READ_STATUSWORD) ++m->reads;
    return true;
}
static DriveOperationResult sdo_result(void *ctx)
{
    Mock *m = (Mock*)ctx;
    DriveOperationResult r = {0};
    r.status = DRIVE_OPERATION_COMPLETE;
    r.has_response = true;
    r.is_read = m->last_operation == DRIVE_COMMISSION_READ_STATUSWORD ||
                m->last_operation == DRIVE_COMMISSION_READ_ACTUAL_POSITION ||
                m->last_operation == DRIVE_COMMISSION_READ_TARGET_POSITION;
    r.is_write_ok = !r.is_read;
    r.data_size = m->last_operation==DRIVE_COMMISSION_READ_STATUSWORD?2U:r.is_read?4U:0U;
    r.value = m->last_operation==DRIVE_COMMISSION_READ_STATUSWORD?m->returned_status:
              m->last_operation==DRIVE_COMMISSION_READ_TARGET_POSITION?m->neutral[m->axis]:142952049U;
    return r;
}
static void sdo_clear(void *ctx) {(void)ctx;}
static bool jp(void *ctx, uint32_t now) {(void)now; return ctx != NULL;}
static bool jr(void *ctx, size_t axis, JointDriveAxisFeedback *feedback)
{ (void)axis; (void)ctx; *feedback = (JointDriveAxisFeedback){0}; return true; }
static bool jt(void *ctx, const int32_t *target, size_t n)
{ (void)target; (void)n; ++((Mock*)ctx)->targets; return true; }
static uint32_t js(void *ctx, size_t axis)
{(void)ctx; (void)axis; return 0U;}
/* This fixture enters at PRE_ENABLE_STATUS: earlier configuration phases
 * are outside its scope. Never fabricate a successful profile readback. */
static bool startup_requirement(void *ctx,size_t axis,unsigned check,
                                uint8_t *width,uint32_t *expected)
{ (void)ctx; (void)axis; (void)check; (void)width; (void)expected; return false; }
static DriveCommissioningPort make_commissioning(Mock *m)
{
    DriveCommissioningPort p = {0};
    p.context=m; p.is_initialized=yes; p.is_configured=yes;
    p.reset_runtime=reset_runtime; p.send_network_command=nmt;
    p.all_heartbeat_state=heartbeat; p.begin_operation=start_sdo;
    p.operation_result=sdo_result; p.clear_operation=sdo_clear;
    p.required_heartbeat_period_ms=100U; p.startup_check_count=1U;
    p.startup_requirement=startup_requirement;
    return p;
}
static JointDrivePort make_joint(Mock *m)
{
    JointDrivePort p={0}; p.context=m; p.is_configured=yes;
    p.poll=jp; p.ready_for_motion=jp; p.healthy=jp;
    p.all_feedback_valid=yes; p.read_axis=jr;
    p.send_targets=jt; p.feedback_sequence=js; return p;
}
int main(void)
{
    Mock m={0}; m.returned_status=CIA402_STATE_SWITCH_ON_DISABLED;
    DriveCommissioningPort c=make_commissioning(&m);
    JointDrivePort d=make_joint(&m);
    BootState b;
    state_boot_enter(&b);
    /* Read six pre-enable statuswords and stop before any 6040 write. */
    b.phase=BOOT_PHASE_PRE_ENABLE_STATUS;
    for (unsigned i=0;i<13U;i++)
        assert(state_boot_step(&b,&c,&d,i*2U)==STATE_STEP_RUNNING);
    assert(b.phase==BOOT_PHASE_WAIT_AUTHORIZATION);
    assert(b.preenable_status_checked && m.reads==6U && m.writes==0U);
    for (unsigned i=0;i<100U;i++)
        assert(state_boot_step(&b,&c,&d,50U+i*2U)==STATE_STEP_RUNNING);
    assert(b.phase==BOOT_PHASE_WAIT_AUTHORIZATION && m.writes==0U);
    /* Only a fresh external gate decision may advance BOOT. */
    b.drive_enable_authorized=true;
    assert(state_boot_step(&b,&c,&d,300U)==STATE_STEP_RUNNING);
    assert(b.phase==BOOT_PHASE_PREPARE_NEUTRAL_TARGETS);
    uint32_t now=302U;
    while(b.phase==BOOT_PHASE_PREPARE_NEUTRAL_TARGETS && now<1000U){
        assert(state_boot_step(&b,&c,&d,now)==STATE_STEP_RUNNING);now+=2U;
        assert(m.writes==0U);
    }
    assert(b.phase==BOOT_PHASE_ENABLE_DRIVES && b.neutral_targets_verified);
    while(m.writes==0U && now<1200U){
        assert(state_boot_step(&b,&c,&d,now)==STATE_STEP_RUNNING);now+=2U;
    }
    assert(m.writes==1U);
    b.drive_enable_authorized=false;
    assert(state_boot_step(&b,&c,&d,now)==STATE_STEP_FAILED);
    assert(m.writes==1U && m.targets==0U);
    /* Directly entering the ENABLE phase with no auth must fail closed. */
    state_boot_enter(&b); b.phase=BOOT_PHASE_ENABLE_DRIVES;
    assert(state_boot_step(&b,&c,&d,320U)==STATE_STEP_FAILED);
    assert(m.writes==1U);
    /* An already-operation-enabled drive on controller startup is rejected. */
    state_boot_enter(&b); b.phase=BOOT_PHASE_PRE_ENABLE_STATUS;
    m.returned_status=CIA402_STATE_OPERATION_ENABLED;
    assert(state_boot_step(&b,&c,&d,322U)==STATE_STEP_RUNNING);
    assert(state_boot_step(&b,&c,&d,324U)==STATE_STEP_FAILED);
    assert(m.writes==1U);
    puts("PASS: production BOOT path requires authorization before 6040 SDO writes");
    return 0;
}
