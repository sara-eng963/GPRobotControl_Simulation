/*
 * BOOT is a nonblocking consumer of two fake interfaces: commissioning and
 * coordinated six-axis motion. No CANopen or SIL Kit code is linked here.
 */
#include "../../Firmware/STM32H745/CM7/Application/StateMachine/States/state_boot.h"
#include "../../ServoDrive/AvatarM/avatar_m_commissioning_profile.h"
#include "../../ServoDrive/AvatarM/avatar_m_observed_contract.h"
#include <stdio.h>
#include <string.h>

typedef struct {
    bool initialized;
    bool node_layout_ok;
    bool poll_ok;
    bool allow_reset;
    bool bootup_seen;
    bool operational_seen;
    bool pending_feedback;
    bool fail_identity;
    bool fail_identity_transaction;
    unsigned startup_failure; /* 1 write abort, 2 wrong value, 3 width, 4 timeout */
    unsigned failed_check;
    unsigned startup_reads;
    unsigned rpdo4_writes;
    uint16_t heartbeat_period[JOINT_DRIVE_AXES];
    uint8_t rpdo4_type[JOINT_DRIVE_AXES];
    unsigned requested_mode_case, requested_mode_reads;
    uint8_t requested_mode[JOINT_DRIVE_AXES];
    unsigned mode_display_case; /* 0 normal, 1 timeout, 2 wrong value, 3 wrong width */
    unsigned mode_display_requests;
    bool preop_observed;
    unsigned observation_reads,network_commands,configuration_writes;
    uint16_t observation_sync;
    uint32_t observation_cache;
    bool faulted_statusword;
    bool feedback_valid;
    unsigned poll_count;
    unsigned transactions;
    unsigned commands;
    unsigned controlword_writes;
    uint16_t premature_enable_controlword;
    unsigned explicit_enable_writes;
    unsigned neutral_writes,neutral_reads,neutral_failure;
    uint32_t actual_raw[JOINT_DRIVE_AXES],target_raw[JOINT_DRIVE_AXES];
    uint16_t statusword[JOINT_DRIVE_AXES];
    unsigned clears;
    uint32_t feedback_sequence[JOINT_DRIVE_AXES];
    DriveCommissionOperation operation;
    size_t operation_axis;
    uint32_t operation_arg;
    bool active_operation;
    uint32_t heartbeat_timeout_ms;
} FakeSystem;

static int failures;
#define CHECK(test,desc) do { \
    if (test) printf("[PASS] %s\n",desc); \
    else { printf("[FAIL] %s\n",desc); ++failures; } \
} while (0)

static bool motion_initialized(void *ctx)
{ return ((FakeSystem *)ctx)->initialized; }
static bool motion_configured(void *ctx)
{ return ((FakeSystem *)ctx)->initialized && ((FakeSystem *)ctx)->node_layout_ok; }
static bool motion_poll(void *ctx,uint32_t now_ms)
{
    (void)now_ms;
    FakeSystem *fake=ctx;
    ++fake->poll_count;
    if(fake->pending_feedback) {
        for(size_t axis=0;axis<JOINT_DRIVE_AXES;++axis)
            ++fake->feedback_sequence[axis];
        fake->pending_feedback=false;
    }
    return fake->poll_ok;
}
static bool motion_health(void *ctx,uint32_t now_ms)
{
    (void)now_ms;
    return ((FakeSystem *)ctx)->operational_seen;
}
static bool motion_feedback(void *ctx)
{ return ((FakeSystem *)ctx)->feedback_valid; }
static bool motion_axis(void *ctx,size_t axis,JointDriveAxisFeedback *out)
{
    FakeSystem *fake=ctx;
    if(axis>=JOINT_DRIVE_AXES || out==NULL)return false;
    *out=(JointDriveAxisFeedback){
        .feedback_valid=fake->feedback_valid,
        .operation_enabled=fake->statusword[axis]==0x0027U,
        .actual_position_units=0
    };
    return true;
}
static bool motion_send(void *ctx,const int32_t *target,size_t count)
{
    FakeSystem *fake=ctx;
    if(!target || count!=JOINT_DRIVE_AXES)return false;
    ++fake->commands;
    for(size_t axis=0;axis<JOINT_DRIVE_AXES;++axis)
        if(fake->statusword[axis]!=0x0027U)return false;
    fake->pending_feedback=true;
    return true;
}
static uint32_t motion_count(void *ctx,size_t axis)
{ return ((FakeSystem *)ctx)->feedback_sequence[axis]; }
static JointDrivePort make_motion(FakeSystem *f)
{
    JointDrivePort p={
        .context=f,
        .is_configured=motion_configured,.poll=motion_poll,
        .ready_for_motion=motion_health,.healthy=motion_health,
        .all_feedback_valid=motion_feedback,.read_axis=motion_axis,
        .send_targets=motion_send,.feedback_sequence=motion_count
    };
    return p;
}

static void reset_runtime(void *ctx,uint32_t timeout)
{
    FakeSystem *f=ctx;
    f->heartbeat_timeout_ms=timeout;
    memset(f->feedback_sequence,0,sizeof(f->feedback_sequence));
}
static bool network(void *ctx,DriveNetworkCommand command)
{
    FakeSystem *f=ctx;
    ++f->network_commands;
    if(command==DRIVE_NETWORK_RESET_COMMUNICATION) {
        if(!f->allow_reset)return false;
        f->bootup_seen=true;
        f->operational_seen=false;
        return true;
    }
    if(command==DRIVE_NETWORK_START) {
        f->operational_seen=true;
        return true;
    }
    return false;
}
static bool node_state(void *ctx,DriveNodeHeartbeatState state)
{
    FakeSystem *f=ctx;
    if(state==DRIVE_NODE_BOOTUP)return f->bootup_seen;
    if(state==DRIVE_NODE_OPERATIONAL)return f->operational_seen;
    return false;
}
static bool preop_fresh(void *ctx,uint32_t now_ms)
{ (void)now_ms;return ((FakeSystem *)ctx)->preop_observed; }
static bool begin(void *ctx,DriveCommissionOperation operation,
                  size_t axis,uint32_t arg,uint32_t now_ms)
{
    (void)now_ms;
    FakeSystem *f=ctx;
    if(axis>=JOINT_DRIVE_AXES || f->active_operation)return false;
    if(f->fail_identity && operation==DRIVE_COMMISSION_READ_IDENTITY)return false;
    f->operation=operation;
    f->operation_axis=axis;
    f->operation_arg=arg;
    f->active_operation=true;
    ++f->transactions;
    if(operation==DRIVE_COMMISSION_READ_MODE_DISPLAY)++f->mode_display_requests;
    if(operation==DRIVE_COMMISSION_READ_AVATAR_OBSERVATION)++f->observation_reads;
    if(operation==DRIVE_COMMISSION_SET_HEARTBEAT_PERIOD||
       operation==DRIVE_COMMISSION_SET_HEARTBEAT_CONSUMER||
       operation==DRIVE_COMMISSION_SET_INTERPOLATION_MODE||
       operation==DRIVE_COMMISSION_SET_RPDO4_SYNCHRONOUS)++f->configuration_writes;
    if(operation==DRIVE_COMMISSION_WRITE_CONTROLWORD){
        ++f->controlword_writes;
        if(f->neutral_reads!=JOINT_DRIVE_AXES)return false;
    }
    return true;
}
static DriveOperationResult result(void *ctx)
{
    FakeSystem *f=ctx;
    DriveOperationResult r={0};
    if(!f->active_operation) {
        r.status=DRIVE_OPERATION_IDLE;
        return r;
    }
    if(f->fail_identity_transaction &&
       f->operation==DRIVE_COMMISSION_READ_IDENTITY) {
        r.status=DRIVE_OPERATION_ABORT;
        r.abort_code=0x06020000U;
        return r;
    }
    if(f->operation==DRIVE_COMMISSION_READ_REQUESTED_MODE && f->operation_axis==1U &&
       (f->requested_mode_case==1U || f->requested_mode_case==4U || f->requested_mode_case==5U)) {
        r.status=f->requested_mode_case==1U ? DRIVE_OPERATION_TIMEOUT :
                 f->requested_mode_case==4U ? DRIVE_OPERATION_ABORT : DRIVE_OPERATION_TRANSPORT_ERROR;
        return r;
    }
    if(f->operation==DRIVE_COMMISSION_READ_MODE_DISPLAY && f->operation_axis==1U && f->mode_display_case==1U){
        r.status=DRIVE_OPERATION_TIMEOUT;
        return r;
    }
    if(f->operation_axis==1U &&
       ((f->startup_failure==1U && f->operation==DRIVE_COMMISSION_SET_RPDO4_SYNCHRONOUS) ||
        (f->startup_failure==4U && f->operation==DRIVE_COMMISSION_READ_STARTUP_CHECK &&
         f->operation_arg==f->failed_check))){
        r.status=f->startup_failure==1U?DRIVE_OPERATION_ABORT:DRIVE_OPERATION_TIMEOUT;
        return r;
    }
    r.status=DRIVE_OPERATION_COMPLETE;
    r.has_response=true;
    switch(f->operation) {
        case DRIVE_COMMISSION_READ_IDENTITY:
            r.is_read=true; r.data_size=4;
            r.value=f->operation_arg==1 ? 0x12345678U : 0x87654321U;
            break;
        case DRIVE_COMMISSION_READ_HEARTBEAT_CONSUMER:
            r.is_read=true; r.data_size=4; r.value=0x007F07D0U;
            break;
        case DRIVE_COMMISSION_SET_HEARTBEAT_PERIOD:
            f->heartbeat_period[f->operation_axis]=(uint16_t)f->operation_arg;
            r.is_write_ok=true;
            break;
        case DRIVE_COMMISSION_SET_INTERPOLATION_MODE:
            /* Deliberate mock side effect: verify final configuration after mode
             * selection even if a future firmware changes its PDO defaults. */
            f->rpdo4_type[f->operation_axis]=255U;
            f->requested_mode[f->operation_axis]=7U;
            r.is_write_ok=true;
            break;
        case DRIVE_COMMISSION_SET_RPDO4_SYNCHRONOUS:
            f->rpdo4_type[f->operation_axis]=AVATAR_M_REQUIRED_RPDO4_TYPE;
            ++f->rpdo4_writes;
            r.is_write_ok=true;
            break;
        case DRIVE_COMMISSION_READ_STARTUP_CHECK: {
            AvatarMStartupRequirement entry;
            if(!avatar_m_startup_requirement((uint8_t)(f->operation_axis+1U),
                                             f->operation_arg,&entry)){
                r.status=DRIVE_OPERATION_ABORT; break;
            }
            r.is_read=true; r.data_size=entry.width; r.value=entry.expected;
            if(f->operation_arg==AVATAR_M_STARTUP_HEARTBEAT)
                r.value=f->heartbeat_period[f->operation_axis];
            if(f->operation_arg==AVATAR_M_STARTUP_RPDO4_TYPE)
                r.value=f->rpdo4_type[f->operation_axis];
            ++f->startup_reads;
            if(f->operation_axis==1U && f->operation_arg==f->failed_check){
                if(f->startup_failure==2U){
                    if(f->operation_arg==AVATAR_M_STARTUP_HEARTBEAT) r.value=1000U;
                    else if(f->operation_arg==AVATAR_M_STARTUP_RPDO4_TYPE) r.value=255U;
                    else r.value ^= 1U;
                }
                if(f->startup_failure==3U) r.data_size=entry.width==1U?2U:1U;
            }
            break;
        }
        case DRIVE_COMMISSION_READ_AVATAR_OBSERVATION:
            r.is_read=true;r.data_size=2U;
            switch(f->operation_arg){
                case 0x6040U:case 0x260EU:case 0x2613U:case 0x606CU:r.value=0U;break;
                case 0x6041U:r.value=0x0414U;break;
                case 0x261CU:r.value=f->observation_sync;break;
                case 0x607AU:r.data_size=4U;r.value=f->observation_cache;break;
                case 0x6060U:r.data_size=1U;r.value=f->requested_mode[f->operation_axis];break;
                case 0x6064U:r.data_size=4U;r.value=f->actual_raw[f->operation_axis];break;
                default:r.status=DRIVE_OPERATION_ABORT;break;
            }
            break;
        case DRIVE_COMMISSION_READ_REQUESTED_MODE:
            ++f->requested_mode_reads;
            r.is_read=true;
            r.data_size=(f->operation_axis==1U && f->requested_mode_case==3U)?2U:1U;
            r.value=(f->operation_axis==1U && f->requested_mode_case==2U)?1U:
                f->requested_mode[f->operation_axis];
            break;
        case DRIVE_COMMISSION_READ_MODE_DISPLAY:
            r.is_read=true; r.data_size=(f->operation_axis==1U && f->mode_display_case==3U)?2U:1U;
            r.value=(f->operation_axis==1U && f->mode_display_case==2U)?1U:7U;
            break;
        case DRIVE_COMMISSION_READ_STATUSWORD:
            r.is_read=true; r.data_size=2;
            r.value=f->faulted_statusword ? 0x0008U : f->statusword[f->operation_axis];
            break;
        case DRIVE_COMMISSION_WRITE_CONTROLWORD: {
            /* Test-only CiA-402 transitions on actual requested controlword.
             * An invalid order is rejected, never silently enabled. */
            uint16_t *status=&f->statusword[f->operation_axis];
            if(f->operation_arg==0x000FU) ++f->explicit_enable_writes;
            if(f->operation_axis==1U && f->premature_enable_controlword!=0U &&
               f->operation_arg==f->premature_enable_controlword) *status=0x0437U;
            else if(*status==0x0040U && f->operation_arg==0x0006U) *status=0x0021U;
            else if(*status==0x0021U && f->operation_arg==0x0007U) *status=0x0023U;
            else if(*status==0x0023U && f->operation_arg==0x000FU) *status=0x0027U;
            else { r.status=DRIVE_OPERATION_ABORT; break; }
            r.is_write_ok=true;
            break;
        }
        case DRIVE_COMMISSION_READ_ACTUAL_POSITION:
            r.is_read=true; r.data_size=4; r.value=f->actual_raw[f->operation_axis];
            if(f->neutral_failure==4U&&f->operation_axis==1U&&f->neutral_reads>1U)r.value+=3U;
            break;
        case DRIVE_COMMISSION_WRITE_NEUTRAL_TARGET:
            if(f->controlword_writes||f->operation_arg!=f->actual_raw[f->operation_axis]||
               (f->neutral_failure==1U&&f->operation_axis==1U)){
                r.status=DRIVE_OPERATION_ABORT;break;
            }
            f->target_raw[f->operation_axis]=f->operation_arg;
            ++f->neutral_writes;r.is_write_ok=true;break;
        case DRIVE_COMMISSION_READ_TARGET_POSITION:
            r.is_read=true;r.data_size=4;r.value=f->target_raw[f->operation_axis];
            ++f->neutral_reads;
            if(f->operation_axis==1U&&f->neutral_failure==2U)r.value^=1U;
            if(f->operation_axis==1U&&f->neutral_failure==3U)r.data_size=2U;
            break;
        default:
            r.is_write_ok=true;
            break;
    }
    return r;
}
static void clear(void *ctx)
{
    FakeSystem *f=ctx;
    f->active_operation=false;
    ++f->clears;
}
static bool fake_startup_requirement(void *ctx,size_t axis,unsigned check,
                                     uint8_t *width,uint32_t *expected)
{
    (void)ctx;
    AvatarMStartupRequirement entry;
    if(!avatar_m_startup_requirement((uint8_t)(axis+1U),check,&entry))return false;
    *width=entry.width; *expected=entry.expected;
    return true;
}
static DriveCommissioningPort make_commissioning(FakeSystem *f)
{
    DriveCommissioningPort p={
        .context=f,
        .is_initialized=motion_initialized,
        .is_configured=motion_configured,
        .reset_runtime=reset_runtime,
        .send_network_command=network,
        .all_heartbeat_state=node_state,
        .all_preop_fresh=preop_fresh,
        .begin_operation=begin,
        .operation_result=result,
        .clear_operation=clear,
        .expected_vendor_id=0x12345678U,
        .expected_product_code=0x87654321U,
        .expected_heartbeat_consumer=0x007F07D0U,
        .expected_mode_display=7U,
        .required_heartbeat_period_ms=AVATAR_M_REQUIRED_HEARTBEAT_MS,
        .startup_check_count=AVATAR_M_STARTUP_CHECK_COUNT,
        .startup_requirement=fake_startup_requirement
    };
    return p;
}
static void fake_init(FakeSystem *f)
{
    memset(f,0,sizeof(*f));
    f->initialized=true;
    f->node_layout_ok=true;
    f->poll_ok=true;
    f->allow_reset=true;
    f->feedback_valid=true;
    for(size_t axis=0;axis<JOINT_DRIVE_AXES;++axis){
        f->statusword[axis]=0x0040U;
        f->actual_raw[axis]=142952049U+(uint32_t)axis;
        if(axis==2U)f->actual_raw[axis]=0xFFFF1234U;
        f->target_raw[axis]=0U;
        f->heartbeat_period[axis]=1000U;
        f->rpdo4_type[axis]=255U;
    }
}
static StateStepResult simulate(BootState *boot,
     DriveCommissioningPort *commissioning,JointDrivePort *motion,
     uint32_t max_steps)
{
    StateStepResult status=STATE_STEP_RUNNING;
    for(uint32_t ms=0;ms<max_steps && status==STATE_STEP_RUNNING;++ms)
        status=state_boot_step(boot,commissioning,motion,ms);
    return status;
}
static void observed_contract_regression(void)
{
    AvatarMReferenceObservation o={.state=AVATAR_M_REFERENCE_OBSERVED,
        .reference_raw=0x001B7739U};
    AvatarMObservedSnapshot s={.heartbeat=0x7FU,.requested_mode=7U,
        .cw=0U,.sw=0x0414U,.actual=0x001B773CU};
    CHECK(avatar_m_reference_begin(&o,&s,true,100U) &&
          o.state==AVATAR_M_REFERENCE_SETTLING && o.samples==0U &&
          o.reference_raw==0U,"S01/S02 disabled edge invalidates old reference");
    const uint16_t velocity[]={5U,UINT16_MAX,0U,1U,0U,UINT16_MAX};
    const uint32_t position[]={0x001B773DU,0x001B773DU,0x001B773DU,
        0x001B773EU,0x001B773DU,0x001B773DU};
    for(unsigned i=0;i<6U;++i){
        s.actual=position[i];s.velocity=velocity[i];
        AvatarMReferenceState result=avatar_m_reference_sample(&o,&s,true,100U+80U*i);
        CHECK(result==(i==5U?AVATAR_M_REFERENCE_OBSERVED:AVATAR_M_REFERENCE_SETTLING),
              "S03 observed F settling replay");
    }
    CHECK(o.reference_raw==0x001B773DU && o.maximum-o.minimum==1,
          "S03 reference excludes obsolete pre-disable position");
    s.heartbeat=4U;
    CHECK(!avatar_m_reference_begin(&o,&s,true,0U) &&
          o.state==AVATAR_M_REFERENCE_REJECTED,"S06 rejects watchdog resume");
    s.heartbeat=0x7FU;
    s.sync_control=1U;
    CHECK(!avatar_m_reference_begin(&o,&s,true,0U),"retained SYNC rejects cold reference");
    s.sync_control=0U;s.velocity=0U;s.actual=100U;
    CHECK(avatar_m_reference_begin(&o,&s,true,0U),"settling fault case begins");
    avatar_m_reference_sample(&o,&s,true,0U);
    avatar_m_reference_sample(&o,&s,true,1U);
    CHECK(o.samples==1U,"duplicate/early sample not counted");
    s.actual=105U;
    CHECK(avatar_m_reference_sample(&o,&s,true,80U)==AVATAR_M_REFERENCE_REJECTED,
          "stationary-window span violation remains rejected");
    s.actual=100U;
    CHECK(avatar_m_reference_begin(&o,&s,true,0U),"timeout case begins");
    CHECK(avatar_m_reference_sample(&o,&s,true,2500U)==AVATAR_M_REFERENCE_REJECTED,
          "settling timeout cannot authorize reference");
    CHECK(avatar_m_reference_begin(&o,&s,true,0U),"transport case begins");
    CHECK(avatar_m_reference_sample(&o,&s,false,0U)==AVATAR_M_REFERENCE_REJECTED,
          "transport failure rejects reference");
    AvatarMObservedSnapshot withheld={.heartbeat=5U,.requested_mode=7U,
        .cw=15U,.sw=0x0437U,.target=0x001B773DU};
    AvatarMObservedSnapshot applied=withheld;
    applied.target=0x001B773EU;applied.sync_control=1U;applied.sw=0x0037U;
    CHECK(avatar_m_observed_sync_marker(0x001B773DU,0x001B773EU,&withheld,&applied,0U),
          "P05 first marker replay");
    withheld=applied;applied.target=0x001B773DU;applied.sw=0x0437U;
    CHECK(avatar_m_observed_sync_marker(0x001B773EU,0x001B773DU,&withheld,&applied,1U),
          "P05 second marker restores original cache");
    withheld.target=applied.target;
    CHECK(!avatar_m_observed_sync_marker(0x001B773EU,0x001B773DU,&withheld,&applied,1U),
          "premature cache application rejected");
    applied.cw=0U;applied.sw=0x0434U;
    AvatarMObservedSnapshot wd=applied;wd.heartbeat=4U;wd.alarm=0x0020U;
    CHECK(avatar_m_observed_disable_and_watchdog(&applied,&wd,0x001B773DU),
          "C13/C14 healthy disable and retained SYNC replay");
    wd.sync_control=0U;
    CHECK(!avatar_m_observed_disable_and_watchdog(&applied,&wd,0x001B773DU),
          "unexpected retained SYNC readback rejected");
}

static void restricted_vendor_contract_regression(void)
{
    AvatarMReferenceObservation o={.state=AVATAR_M_REFERENCE_OBSERVED,
        .reference_raw=0x001B7742U};
    AvatarMObservedSnapshot s={.heartbeat=0x7FU,.requested_mode=7U,.cw=0U,
        .sw=0x0414U,.target=0x001B7742U,.actual=0x001B7741U};
    CHECK(avatar_m_observed_neutral_cache(&o,&s,true),"S04 exact cache, settled reference and fresh feedback");
    s.target++;
    CHECK(!avatar_m_observed_neutral_cache(&o,&s,true),"S04 rejects stale cache");
    s.target--; s.sync_control=1U;
    CHECK(!avatar_m_observed_neutral_cache(&o,&s,true),"S04 rejects retained SYNC");
    s.sync_control=0U;
    CHECK(!avatar_m_observed_neutral_cache(&o,&s,false),"S04 rejects stale observation");
    o.state=AVATAR_M_REFERENCE_SETTLING;
    CHECK(!avatar_m_observed_neutral_cache(&o,&s,true),"S04 rejects unqualified reference");
    s.heartbeat=5U;
    const uint16_t cw[]={0U,6U,7U,15U}, sw[]={0x0414U,0x0434U,0x0437U,0x0437U};
    for (unsigned i=0;i<4U;++i) {
        s.cw=cw[i]; s.sw=sw[i];
        CHECK(avatar_m_mode7_observed_step(&s,cw[i],s.target),"C07/C10-C14 exact observed vendor pair");
        s.requested_mode=1U;
        CHECK(!avatar_m_mode7_observed_step(&s,cw[i],s.target),"Reject wrong 6060");
        s.requested_mode=7U;
    }
    s.cw=0x002FU;
    CHECK(!avatar_m_mode7_observed_step(&s,0U,s.target),"R02 unexpected enable is not disabled");
}

int main(void)
{
    observed_contract_regression();
    restricted_vendor_contract_regression();
    FakeSystem fake;
    BootState boot;

    fake_init(&fake);
    JointDrivePort motion=make_motion(&fake);
    DriveCommissioningPort commissioning=make_commissioning(&fake);
    state_boot_enter(&boot);
    /* Advance from INIT to the actual authorization gate, without granting
     * any permission during network setup or pre-enable status checks. */
    uint32_t now=0U;
    StateStepResult status=STATE_STEP_RUNNING;
    while(now<1000U && status==STATE_STEP_RUNNING && boot.phase!=BOOT_PHASE_WAIT_AUTHORIZATION)
        status=state_boot_step(&boot,&commissioning,&motion,now++);
    CHECK(status==STATE_STEP_RUNNING && boot.phase==BOOT_PHASE_WAIT_AUTHORIZATION &&
          boot.preenable_status_checked && fake.controlword_writes==0U && fake.commands==0U,
          "BOOT reaches authorization gate without enable or motion");
    /* More than the normal 3000 ms phase timeout: elapsed time is not approval. */
    for(unsigned wait=0;wait<3500U && status==STATE_STEP_RUNNING;++wait)
        status=state_boot_step(&boot,&commissioning,&motion,now++);
    CHECK(status==STATE_STEP_RUNNING && boot.phase==BOOT_PHASE_WAIT_AUTHORIZATION &&
          fake.controlword_writes==0U && fake.commands==0U,
          "BOOT waits indefinitely for explicit authorization");
    boot.drive_enable_authorized=true; /* explicit test-only external decision */
    const uint32_t deadline=now+1000U;
    while(now<deadline && status==STATE_STEP_RUNNING)
        status=state_boot_step(&boot,&commissioning,&motion,now++);
    CHECK(status==STATE_STEP_COMPLETE && boot.phase==BOOT_PHASE_COMPLETE,
          "BOOT completes full nonblocking six-axis commissioning");
    CHECK(fake.neutral_writes==JOINT_DRIVE_AXES && fake.neutral_reads==JOINT_DRIVE_AXES &&
          memcmp(fake.target_raw,fake.actual_raw,sizeof fake.target_raw)==0,
          "BOOT primes all nonzero signed raw targets before enable");
    CHECK(fake.controlword_writes==18U,
          "BOOT performs three ordered enable transitions per axis");
    CHECK(fake.commands>=20U && fake.clears>=6U,
          "BOOT verifies 20 consecutive cyclic feedback exchanges");
    CHECK(fake.heartbeat_timeout_ms==300U,
          "BOOT configures heartbeat timeout");
    CHECK(fake.rpdo4_writes==JOINT_DRIVE_AXES &&
          fake.startup_reads==JOINT_DRIVE_AXES*AVATAR_M_STARTUP_CHECK_COUNT,
          "BOOT configures all RPDO4 types and verifies all startup checks");
    CHECK(fake.requested_mode_reads==JOINT_DRIVE_AXES,
          "BOOT independently reads back every requested mode");
    CHECK(fake.transactions>=50U,
          "BOOT performs per-drive identities, heartbeat and mode transactions");

    fake_init(&fake);
    fake.node_layout_ok=false;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,10U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_NODE_COUNT,
          "BOOT reports incorrect six-axis node layout");

    fake_init(&fake);
    fake.initialized=false;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,10U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_MASTER_INIT,
          "BOOT distinguishes uninitialized network master");

    fake_init(&fake);
    fake.allow_reset=false;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,100U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_RESET_COMMUNICATION,
          "BOOT fails closed when network reset cannot be sent");

    fake_init(&fake);
    fake.fail_identity=true;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,100U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_NODE_IDENTITY && boot.failed_axis==1,
          "BOOT identifies which drive failed identity request");

    fake_init(&fake);
    fake.fail_identity_transaction=true;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,100U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_NODE_IDENTITY,
          "BOOT rejects aborted identity read");

    fake_init(&fake);
    fake.faulted_statusword=true;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_DRIVE_STATE && boot.failed_axis==1 &&
          fake.controlword_writes==0U && fake.commands==0U,
          "BOOT rejects a pre-enable CiA402 drive fault before authorization");

    fake_init(&fake);
    fake.statusword[2]=0x0027U;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_DRIVE_STATE && boot.failed_axis==3 &&
          fake.controlword_writes==0U && fake.commands==0U,
          "BOOT rejects an already-enabled axis before authorization");

    /* F04: observed raw states are not canonical disabled evidence. */
    const uint16_t ambiguous_status[]={0x0414U,0x0434U,0xFFFFU,0x0000U};
    for(unsigned i=0U;i<sizeof ambiguous_status/sizeof ambiguous_status[0];++i){
        fake_init(&fake);
        fake.statusword[1]=ambiguous_status[i];
        state_boot_enter(&boot);
        CHECK(simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
              boot.error==BOOT_ERROR_DRIVE_STATE && boot.failed_axis==2 &&
              !boot.preenable_status_checked && fake.neutral_writes==0U &&
              fake.controlword_writes==0U && fake.commands==0U,
              "BOOT refuses ambiguous pre-enable state before authorization");
    }
    /* Replay J2's 0007/0437 anomaly and early enable after shutdown.
     * Axis 1 may already have finished its canonical sequence; axis 2
     * must not be accepted and no PDO cycle may start. */
    const uint16_t premature[]={0x0006U,0x0007U};
    for(unsigned i=0U;i<sizeof premature/sizeof premature[0];++i){
        fake_init(&fake);
        fake.premature_enable_controlword=premature[i];
        state_boot_enter(&boot);
        now=0U; status=STATE_STEP_RUNNING;
        while(now<1000U && status==STATE_STEP_RUNNING && boot.phase!=BOOT_PHASE_WAIT_AUTHORIZATION)
            status=state_boot_step(&boot,&commissioning,&motion,now++);
        CHECK(status==STATE_STEP_RUNNING && boot.phase==BOOT_PHASE_WAIT_AUTHORIZATION,
              "F04 fixture reaches explicit authorization gate");
        boot.drive_enable_authorized=true;
        while(now<2000U && status==STATE_STEP_RUNNING)
            status=state_boot_step(&boot,&commissioning,&motion,now++);
        CHECK(status==STATE_STEP_FAILED && boot.error==BOOT_ERROR_DRIVE_STATE &&
              boot.failed_axis==2 && fake.explicit_enable_writes==1U &&
              fake.controlword_writes==4U+i && fake.commands==0U,
              "BOOT rejects enabled status after a non-enable controlword");
        CHECK(state_boot_step(&boot,&commissioning,&motion,2001U)==STATE_STEP_FAILED &&
              fake.commands==0U && fake.explicit_enable_writes==1U,
              "Unexpected enabled state cannot automatically advance or retry");
    }

    fake_init(&fake);
    state_boot_enter(&boot);
    now=0U; status=STATE_STEP_RUNNING;
    while(now<1000U && status==STATE_STEP_RUNNING && boot.phase!=BOOT_PHASE_WAIT_AUTHORIZATION)
        status=state_boot_step(&boot,&commissioning,&motion,now++);
    CHECK(status==STATE_STEP_RUNNING && boot.phase==BOOT_PHASE_WAIT_AUTHORIZATION,
          "BOOT reaches authorization gate for fault-after-approval case");
    boot.drive_enable_authorized=true;
    fake.faulted_statusword=true;
    const uint32_t fault_deadline=now+100U;
    while(now<fault_deadline && status==STATE_STEP_RUNNING)
        status=state_boot_step(&boot,&commissioning,&motion,now++);
    CHECK(status==STATE_STEP_FAILED && boot.error==BOOT_ERROR_DRIVE_FAULT &&
          boot.failed_axis==1 && fake.controlword_writes==0U && fake.commands==0U,
          "BOOT rejects a drive fault after authorization");

    /* F01/F10: cold-start values are mutable, readback must match.
     * Every startup check is independently fault-injected at axis 2. */
    for(unsigned failure=1;failure<=4;failure++){
        unsigned count=failure==1U?1U:AVATAR_M_STARTUP_CHECK_COUNT;
        for(unsigned check=0;check<count;check++){
            fake_init(&fake);
            fake.startup_failure=failure;
            fake.failed_check=check;
            state_boot_enter(&boot);
            bool rejected=simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
                boot.error==BOOT_ERROR_STARTUP_CONFIGURATION && boot.failed_axis==2 &&
                !fake.operational_seen && fake.controlword_writes==0U && fake.commands==0U;
            printf("CONFIG_AUDIT,failure=%u,check=%u,axis=%d\n",failure,check,boot.failed_axis);
            CHECK(rejected,"BOOT refuses startup configuration mismatch before NMT Start");
        }
    }

    for(unsigned c=1U;c<=5U;++c){
        fake_init(&fake);
        fake.requested_mode_case=c;
        state_boot_enter(&boot);
        CHECK(simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
              boot.error==BOOT_ERROR_REQUESTED_MODE && boot.failed_axis==2 &&
              !fake.operational_seen && fake.controlword_writes==0U && fake.commands==0U,
              "BOOT rejects requested-mode timeout/mismatch/width/abort/transport failure");
    }

    /* Hardware audit F11: node 2 mode-display failure must stop commissioning
     * before any NMT Start, enable controlword or target cycle. */
    const char *mode_cases[]={"6061 timeout","6061 wrong mode","6061 wrong width"};
    for(unsigned c=1;c<=3;c++){
        fake_init(&fake);
        fake.mode_display_case=c;
        state_boot_enter(&boot);
        bool rejected=simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
            boot.error==BOOT_ERROR_MODE_VERIFICATION && boot.failed_axis==2 &&
            fake.requested_mode_reads==JOINT_DRIVE_AXES &&
            !fake.operational_seen && fake.controlword_writes==0U && fake.commands==0U;
        printf("MODE_AUDIT,%s,axis=%d,error=%d,controlwords=%u,targets=%u\n",
               mode_cases[c-1],boot.failed_axis,(int)boot.error,fake.controlword_writes,fake.commands);
        CHECK(rejected,mode_cases[c-1]);
        CHECK(state_boot_step(&boot,&commissioning,&motion,1001U)==STATE_STEP_FAILED &&
              fake.controlword_writes==0U && fake.commands==0U,
              "Failed mode verification does not automatically restart BOOT");
    }
    /* Physical AVATAR capability: no 6061 transaction, no fabricated
     * active mode, all safe PRE-OP readbacks completed, no NMT Start. */
    fake_init(&fake);
    commissioning.mode_display_unavailable=true;
    fake.mode_display_case=1U;
    state_boot_enter(&boot);
    CHECK(simulate(&boot,&commissioning,&motion,1000U)==STATE_STEP_FAILED &&
          boot.error==BOOT_ERROR_MODE_VERIFICATION && boot.failed_axis==0 &&
          fake.requested_mode_reads==JOINT_DRIVE_AXES &&
          fake.startup_reads==JOINT_DRIVE_AXES*AVATAR_M_STARTUP_CHECK_COUNT &&
          fake.mode_display_requests==0U && !fake.operational_seen &&
          fake.controlword_writes==0U && fake.commands==0U,
          "Unavailable AVATAR 6061 completes PRE-OP readbacks without authorizing operation");
    CHECK(!drive_commissioning_port_begin(&commissioning,DRIVE_COMMISSION_READ_MODE_DISPLAY,0U,0U,1000U) &&
          fake.mode_display_requests==0U,
          "Unavailable mode-display capability refuses direct port query");
    CHECK(state_boot_step(&boot,&commissioning,&motion,1001U)==STATE_STEP_FAILED &&
          !fake.operational_seen && fake.controlword_writes==0U && fake.commands==0U,
          "Unavailable active-mode evidence never restarts or enables");
    commissioning.mode_display_unavailable=false;
    for(unsigned failure=1;failure<=4;failure++){
        fake_init(&fake);fake.neutral_failure=failure;
        state_boot_enter(&boot);now=0U;status=STATE_STEP_RUNNING;
        while(now<1000U && status==STATE_STEP_RUNNING && boot.phase!=BOOT_PHASE_WAIT_AUTHORIZATION)
            status=state_boot_step(&boot,&commissioning,&motion,now++);
        boot.drive_enable_authorized=true;
        while(now<2000U && status==STATE_STEP_RUNNING)
            status=state_boot_step(&boot,&commissioning,&motion,now++);
        CHECK(status==STATE_STEP_FAILED && boot.error==BOOT_ERROR_NEUTRAL_TARGET &&
              boot.failed_axis==2 && fake.controlword_writes==0U && fake.commands==0U,
              "BOOT rejects neutral write/readback/width/drift failure before enable");
    }
    /* Actual BOOT observation branch: provisional 6060-only engineering
     * model never substitutes for a physical active-mode release. */
    for(unsigned scenario=0;scenario<4U;++scenario){
        fake_init(&fake);
        commissioning.commissioning_hold=true;
        commissioning.mode_display_unavailable=true;
        fake.preop_observed=scenario!=1U;
        fake.observation_sync=scenario==2U?1U:0U;
        fake.observation_cache=scenario==3U?0x001B773DU:0U;
        for(size_t axis=0;axis<JOINT_DRIVE_AXES;++axis){
            fake.heartbeat_period[axis]=100U;
            fake.rpdo4_type[axis]=1U;
            fake.requested_mode[axis]=7U;
        }
        state_boot_enter(&boot);
        CHECK(simulate(&boot,&commissioning,&motion,10000U)==STATE_STEP_FAILED &&
            boot.error==(scenario==0U?BOOT_ERROR_COMMISSIONING_HOLD:
                        scenario==1U?BOOT_ERROR_HEARTBEAT_TIMEOUT:BOOT_ERROR_NEUTRAL_TARGET) &&
            boot.observed_reference_mask==(scenario==0U?0x3FU:0U) &&
            fake.mode_display_requests==0U && fake.network_commands==0U &&
            fake.configuration_writes==0U && fake.controlword_writes==0U &&
            fake.neutral_writes==0U && fake.commands==0U,
            "Physical BOOT hold observes only; rejects unknown recovery or active mode");
    }
    CHECK(!drive_commissioning_port_network_command(&commissioning,DRIVE_NETWORK_START) &&
          !drive_commissioning_port_network_command(&commissioning,DRIVE_NETWORK_RESET_COMMUNICATION) &&
          !drive_commissioning_port_begin(&commissioning,DRIVE_COMMISSION_WRITE_NEUTRAL_TARGET,0U,0U,0U) &&
          !drive_commissioning_port_begin(&commissioning,DRIVE_COMMISSION_WRITE_CONTROLWORD,0U,0x000FU,0U),
          "Physical commissioning port refuses direct write and network bypass");
    fake_init(&fake); fake.preop_observed=true;
    state_boot_enter(&boot); boot.phase=BOOT_PHASE_ENABLE_DRIVES;
    boot.drive_enable_authorized=true;
    CHECK(state_boot_step(&boot,&commissioning,&motion,0U)==STATE_STEP_FAILED &&
          !fake.commands && !fake.controlword_writes && !fake.network_commands,
          "Physical hold rejects stale actuation-capable BOOT phase");
    printf("\nBOOT tests failed: %d\n",failures);
    return failures!=0;
}
