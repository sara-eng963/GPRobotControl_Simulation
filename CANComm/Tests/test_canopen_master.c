#include "../CANopen/canopen_master.h"
#include "../../ServoDrive/JointDrive/canopen_joint_drive_port.h"
#include "../../ServoDrive/AvatarM/avatar_m_pdo.h"
#include "../../ServoDrive/AvatarM/avatar_m_position.h"
#include "../../ServoDrive/AvatarM/avatar_m_commissioning_profile.h"
#include "../../ServoDrive/CiA402/cia402.h"

#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>

#define FAKE_CAPACITY 64U

typedef struct
{
    CanFrame tx[FAKE_CAPACITY];
    size_t tx_count;

    CanFrame rx[FAKE_CAPACITY];
    size_t rx_head;
    size_t rx_tail;

} FakeCan;

static int failures = 0;

static bool fake_runtime_owner(void *context)
{
    return context != NULL && *(const bool *)context;
}

#define CHECK(condition, message)     do     {         if (condition)         {             printf("[PASS] %s\n", message);         }         else         {             printf("[FAIL] %s\n", message);             failures++;         }     } while (0)

static CanBackendResult fake_send(
    void *context,
    const CanFrame *frame
)
{
    FakeCan *fake =
        (FakeCan *)context;

    if (
        fake == NULL ||
        frame == NULL ||
        fake->tx_count >= FAKE_CAPACITY
    )
    {
        return CAN_BACKEND_ERROR;
    }

    fake->tx[fake->tx_count++] =
        *frame;

    return CAN_BACKEND_OK;
}

static CanBackendResult fake_receive(
    void *context,
    CanFrame *frame
)
{
    FakeCan *fake =
        (FakeCan *)context;

    if (
        fake == NULL ||
        frame == NULL
    )
    {
        return CAN_BACKEND_ERROR;
    }

    if (
        fake->rx_head ==
        fake->rx_tail
    )
    {
        return CAN_BACKEND_WOULD_BLOCK;
    }

    *frame =
        fake->rx[
            fake->rx_head++
        ];

    return CAN_BACKEND_OK;
}

static void fake_close(
    void *context
)
{
    (void)context;
}

static void fake_push_rx(
    FakeCan *fake,
    const CanFrame *frame
)
{
    if (
        fake != NULL &&
        frame != NULL &&
        fake->rx_tail < FAKE_CAPACITY
    )
    {
        fake->rx[fake->rx_tail++] =
            *frame;
    }
}

static void fake_clear_tx(
    FakeCan *fake
)
{
    fake->tx_count =
        0U;
}

static void push_operational_nodes(
    FakeCan *fake
)
{
    for (uint8_t node = 1U; node <= 6U; ++node)
    {
        CanFrame tpdo;

        (void)avatar_m_build_tpdo4(
            node,
            (int32_t)(1000 * node),
            0x0027U,
            &tpdo
        );

        fake_push_rx(
            fake,
            &tpdo
        );

        CanFrame heartbeat =
        {
            .id = (uint16_t)(0x700U + node),
            .dlc = 1U,
            .data = {0x05U}
        };

        fake_push_rx(
            fake,
            &heartbeat
        );
    }
}

/* Strict physical-contract replay: simulated time and explicitly
 * timestamped TX/RX, never a physical WCET result. */
typedef struct {
    FakeCan bus;
    uint64_t now, tx_done;
    unsigned failure, axis;
    bool reply;
    bool duplicate_pending;
} ConfirmedFixture;

static uint64_t confirmed_now(void *ctx)
{ return ((ConfirmedFixture *)ctx)->now; }

static CanBackendResult confirmed_send(void *ctx, const CanFrame *f,
                                      uint64_t deadline, uint64_t *done)
{
    ConfirmedFixture *c=ctx;
    if(c->failure==8U && f->id==0x080U) return CAN_BACKEND_ERROR;
    if(f->id!=0x080U && ++c->axis==3U && c->failure==7U)
        return CAN_BACKEND_ERROR;
    c->now+=60U;
    if(c->now>=deadline) return CAN_BACKEND_ERROR;
    if(fake_send(&c->bus,f)!=CAN_BACKEND_OK) return CAN_BACKEND_ERROR;
    c->tx_done=*done=c->now;
    c->reply=f->id!=0x080U;
    return CAN_BACKEND_OK;
}
static CanBackendResult confirmed_receive(void *ctx,CanFrame *f,
                                           uint64_t deadline,uint64_t *stamp)
{
    ConfirmedFixture *c=ctx;
    if(!c->reply && c->duplicate_pending) {
        c->duplicate_pending=false;
        *stamp=c->now;
        return avatar_m_build_tpdo4(6U,6000,0x0437U,f)?CAN_BACKEND_OK:CAN_BACKEND_ERROR;
    }
    if(!c->reply) return CAN_BACKEND_WOULD_BLOCK;
    c->reply=false;
    if(c->axis==3U && c->failure==1U) return CAN_BACKEND_WOULD_BLOCK;
    if(c->axis==3U && c->failure==6U) {
        c->now=deadline;
        return CAN_BACKEND_WOULD_BLOCK;
    }
    c->now+=80U;
    if(c->now>=deadline) return CAN_BACKEND_WOULD_BLOCK;
    uint8_t node=(uint8_t)c->axis;
    uint16_t sw=0x0437U;
    if(c->axis==3U && c->failure==3U) node=4U;
    if(c->axis==3U && c->failure==5U) sw=0x0008U;
    if(c->axis==3U && c->failure==12U) {
        *f=(CanFrame){.id=0x083U,.dlc=8U,.data={0x00U,0x10U,1U}};
    } else if(c->axis==3U && c->failure==9U) {
        *f=(CanFrame){.id=0x703U,.dlc=1U,.data={0x04U}};
    } else {
        if(!avatar_m_build_tpdo4(node,1000*(int32_t)node,sw,f))
            return CAN_BACKEND_ERROR;
        if(c->axis==3U && c->failure==4U) f->dlc=7U;
    }
    if(c->axis==6U && c->failure==11U) c->duplicate_pending=true;
    *stamp=(c->axis==3U && c->failure==2U)?c->tx_done-1U:c->now;
    return CAN_BACKEND_OK;
}
static CanBackendResult confirmed_queue_send(void *ctx,const CanFrame *f)
{ return fake_send(&((ConfirmedFixture *)ctx)->bus,f); }
static CanBackendResult confirmed_queue_receive(void *ctx,CanFrame *f)
{ return fake_receive(&((ConfirmedFixture *)ctx)->bus,f); }

static void test_confirmed_cycle(void)
{
    const CanBackendConfirmedCycle ops={confirmed_now,confirmed_send,confirmed_receive};
    const int32_t targets[6]={1000,2000,3000,4000,5000,6000};
    for(unsigned failure=0U;failure<=12U;++failure){
        ConfirmedFixture c={.now=1000000U,.failure=failure};
        CanBackend back={.context=&c,.send=confirmed_queue_send,
            .receive=confirmed_queue_receive,.close=fake_close,
            .confirmed_cycle_required=true,.confirmed_cycle=failure==10U?NULL:&ops};
        CanopenMasterConfig cfg={.backend=&back,.node_ids={1,2,3,4,5,6},
            .node_count=6U,.heartbeat_timeout_ms=300U,.sdo_timeout_ms=10U};
        CanopenMaster m;
        bool owner=true;
        CHECK(canopen_master_init(&m,&cfg) &&
              canopen_master_bind_runtime_owner(&m,fake_runtime_owner,&owner),
              "Confirmed-cycle fixture initialized");
        for(uint8_t node=1U;node<=6U;++node){
            CanFrame hb={.id=(uint16_t)(0x700U+node),.dlc=1U,.data={5U}};
            fake_push_rx(&c.bus,&hb);
        }
        CHECK(canopen_master_poll(&m,1000U),"Confirmed-cycle poll preflight");
        canopen_master_set_drive_permission(&m,true);
        fake_clear_tx(&c.bus);
        CHECK(!canopen_master_send_sync(&m) && c.bus.tx_count==0U,
              "Standalone SYNC cannot bypass physical cycle");
        bool ok=canopen_master_send_target_cycle(&m,targets,6U);
        if(failure==0U){
            CHECK(ok && c.bus.tx_count==7U && c.bus.tx[6].id==0x080U &&
                  canopen_master_all_feedback_valid(&m),
                  "Six confirmed RPDO/TPDO pairs then confirmed SYNC");
            for(unsigned i=0U;i<6U;++i)
                CHECK(m.tpdo_rx_count[i]==1U && m.latest_tpdo[i].timestamp_us>1000000U,
                      "Successful cycle publishes one fresh feedback per axis");
        } else {
            CHECK(!ok && !m.drive_command_permission &&
                  !canopen_master_all_feedback_valid(&m),
                  "Missing/stale/wrong/malformed/fault/late/TX/heartbeat/capability failure denies cycle");
            bool sync_seen=false;
            for(size_t j=0;j<c.bus.tx_count;++j)
                if(c.bus.tx[j].id==0x080U) sync_seen=true;
            CHECK(!sync_seen,"Failed cycle emits no confirmed SYNC");
            const size_t before=c.bus.tx_count;
            canopen_master_clear_runtime(&m);
            canopen_master_set_drive_permission(&m,true);
            CHECK(!m.drive_command_permission &&
                  !canopen_master_send_target_cycle(&m,targets,6U) &&
                  !canopen_master_send_sync(&m) && c.bus.tx_count==before,
                  "Transport recovery/runtime reset cannot rearm failed physical cycle");
        }
    }
}

static void test_confirmed_recovery(void)
{
    const CanBackendConfirmedCycle ops={confirmed_now,confirmed_send,confirmed_receive};
    const int32_t q[6]={0};
    for(unsigned trial=0U;trial<8U;++trial){
        ConfirmedFixture c={.now=1000000U};
        CanBackend back={.context=&c,.send=confirmed_queue_send,
            .receive=confirmed_queue_receive,.close=fake_close,
            .confirmed_cycle_required=true,.confirmed_cycle=&ops};
        CanopenMasterConfig cfg={.backend=&back,.node_ids={1,2,3,4,5,6},
            .node_count=6U,.heartbeat_timeout_ms=300U,.sdo_timeout_ms=10U};
        CanopenMaster m;
        bool owner=true;
        CHECK(canopen_master_init(&m,&cfg) &&
              canopen_master_bind_runtime_owner(&m,fake_runtime_owner,&owner),
              "Recovery fixture initialized");
        for(uint8_t node=1U;node<=6U;++node){
            CanFrame hb={.id=(uint16_t)(0x700U+node),.dlc=1U,.data={5U}};
            fake_push_rx(&c.bus,&hb);
        }
        CHECK(canopen_master_poll(&m,1000U),"Recovery fixture heartbeat");
        canopen_master_set_drive_permission(&m,true);
        CHECK(canopen_master_send_target_cycle(&m,q,6U),"Recovery fixture valid prior cycle");
        CanFrame hb={.id=0x702U,.dlc=1U,.data={5U}};
        uint32_t now=1002U;
        if(trial==0U || trial==1U){
            hb.data[0]=trial==0U?4U:0U;
            fake_push_rx(&c.bus,&hb);
            hb.data[0]=5U;
            fake_push_rx(&c.bus,&hb);
        } else if(trial==2U) {
            now=1301U; /* stale even with recovery traffic already queued */
            fake_push_rx(&c.bus,&hb);
        } else if(trial==3U) {
            hb.dlc=2U;
            fake_push_rx(&c.bus,&hb);
        } else if(trial>=5U) {
            /* Default EMCY: error, error reset, and malformed frame must
             * each latch permission, even with healthy heartbeat queued. */
            const CanFrame emergency={.id=0x082U,.dlc=trial==7U?2U:8U,
                .data={0U,trial==5U?0x10U:0U,trial==5U?1U:0U}};
            fake_push_rx(&c.bus,&emergency);
            fake_push_rx(&c.bus,&hb);
        } else {
            CHECK(canopen_master_begin_write_controlword(&m,1U,0x000FU,1002U),
                  "Recovery fixture pending SDO write");
            const CanFrame ack={.id=0x582U,.dlc=8U,.data={0x60,0x40,0x60,0,0,0,0,0}};
            fake_push_rx(&c.bus,&ack);
            now=1012U;
        }
        CHECK(!canopen_master_poll(&m,now) && m.confirmed_cycle_fault &&
              !m.drive_command_permission && !canopen_master_all_feedback_valid(&m) &&
              !canopen_master_ready_for_motion(&m,now),
              "Alarm/boot-up/stale heartbeat/malformed heartbeat/late SDO/EMCY latches veto");
        if(trial==4U)
            CHECK(canopen_master_sdo_state(&m)==CANOPEN_MASTER_SDO_TIMEOUT,
                  "Late SDO ACK cannot complete expired transaction");
        canopen_master_clear_runtime(&m);
        canopen_master_set_drive_permission(&m,true);
        const size_t before=c.bus.tx_count;
        CHECK(!m.drive_command_permission &&
              !canopen_master_send_target_cycle(&m,q,6U) &&
              !canopen_master_send_sync(&m) && c.bus.tx_count==before,
              "Runtime reset and permission request cannot release fault latch");
    }
}

int main(void)
{
    test_confirmed_cycle();
    test_confirmed_recovery();
    /* A broken composition must fail closed rather than dereference NULL. */
    bool missing_owner=true;
    CanopenMaster missing={.initialized=true,.owner_check=fake_runtime_owner,
        .owner_check_context=&missing_owner};
    canopen_master_set_drive_permission(&missing,true);
    CHECK(!missing.drive_command_permission && !canopen_master_poll(&missing,0U) &&
          !canopen_master_send_sync(&missing),
          "Missing backend denies permission and poll without crashing");
    FakeCan fake =
        {0};

    CanBackend backend =
    {
        .context = &fake,
        .send = fake_send,
        .receive = fake_receive,
        .close = fake_close
    };

    CanopenMaster master;

    CanopenMasterConfig config =
    {
        .backend = &backend,
        .node_ids = {1U, 2U, 3U, 4U, 5U, 6U},
        .node_count = 6U,
        .heartbeat_timeout_ms = 20U,
        .sdo_timeout_ms = 10U
    };

    CHECK(
        canopen_master_init(
            &master,
            &config
        ),
        "Initialize six-node CANopen master"
    );

    CHECK(
        canopen_master_begin_read_identity(&master, 1U, 1U, 0U) &&
        fake.tx_count == 1U && fake.tx[0].id == 0x602U &&
        canopen_master_poll_receive_only(&master, 10U) &&
        canopen_master_sdo_state(&master) == CANOPEN_MASTER_SDO_TIMEOUT &&
        fake.tx_count == 1U && !master.controller_heartbeat_sent,
        "Inhibited receive-only poll expires an SDO without sending controller heartbeat"
    );
    canopen_master_sdo_clear(&master);
    fake_clear_tx(&fake);

    CHECK(
        canopen_master_service_heartbeat(&master, 0U) &&
        fake.tx_count == 1U &&
        fake.tx[0].id == 0x77FU &&
        fake.tx[0].dlc == 1U &&
        fake.tx[0].data[0] == 0x05U,
        "Master produces 0x77F operational heartbeat"
    );
    CHECK(
        canopen_master_service_heartbeat(&master, 99U) &&
        fake.tx_count == 1U,
        "Heartbeat period suppresses duplicate transmission"
    );
    CHECK(
        canopen_master_service_heartbeat(&master, 100U) &&
        fake.tx_count == 2U,
        "Master heartbeat repeats at 100ms"
    );
    fake_clear_tx(&fake);

    CHECK(
        canopen_master_send_nmt_all(
            &master,
            CANOPEN_NMT_START
        ) &&
        fake.tx_count == 1U &&
        fake.tx[0].id == 0x000U &&
        fake.tx[0].dlc == 2U &&
        fake.tx[0].data[0] == 0x01U &&
        fake.tx[0].data[1] == 0x00U,
        "NMT Start is broadcast once to all nodes"
    );

    fake_clear_tx(
        &fake
    );

    const int32_t targets[6] =
    {
        1000,
        2000,
        3000,
        4000,
        5000,
        6000
    };

    /* Production defaults to denied, even if a caller attempts to grant
     * permission before binding the owner. This is a fake CAN transport. */
    CHECK(!master.drive_command_permission, "Master starts with motion denied");
    canopen_master_set_drive_permission(&master, true);
    CHECK(!master.drive_command_permission &&
          !canopen_master_send_target_cycle(&master, targets, 6U) &&
          !canopen_master_send_sync(&master) && fake.tx_count == 0U,
          "Unbound master cannot grant motion or send RPDO/SYNC");
    bool on_owner = true;
    CHECK(canopen_master_bind_runtime_owner(&master, fake_runtime_owner,
                                            &on_owner),
          "Bind a single CANopen runtime owner");
    CHECK(!canopen_master_send_target_cycle(&master, targets, 6U) &&
          fake.tx_count == 0U, "Owner binding alone does not authorize motion");
    canopen_master_set_drive_permission(&master, true);
    CHECK(master.drive_command_permission, "Bound owner explicitly authorizes fixture motion");

    CHECK(
        canopen_master_send_target_cycle(
            &master,
            targets,
            6U
        ) &&
        fake.tx_count == 7U,
        "Six RPDO4 targets plus one SYNC form one command cycle"
    );

    bool cycle_ids_ok =
        fake.tx_count == 7U;

    for (uint8_t i = 0U; i < 6U && cycle_ids_ok; ++i)
    {
        cycle_ids_ok =
            fake.tx[i].id ==
                (uint16_t)(0x501U + i) &&
            fake.tx[i].dlc == 4U;
    }

    cycle_ids_ok =
        cycle_ids_ok &&
        fake.tx[6].id == 0x080U &&
        fake.tx[6].dlc == 0U;

    CHECK(
        cycle_ids_ok,
        "Command cycle uses RPDO4 0x501..0x506 then SYNC 0x080"
    );

    push_operational_nodes(
        &fake
    );

    CHECK(
        canopen_master_poll(
            &master,
            100U
        ),
        "Poll accepts six TPDO4 frames and six heartbeats"
    );

    CHECK(
        canopen_master_all_feedback_valid(
            &master
        ),
        "TPDO4 feedback becomes valid for all six axes"
    );

    CHECK(
        canopen_master_all_drives_operation_enabled(
            &master
        ),
        "CiA-402 statusword reports all six drives Operation Enabled"
    );

    CHECK(
        canopen_master_healthy(
            &master,
            110U
        ),
        "Fresh OPERATIONAL heartbeats mark communication healthy"
    );

    /* Application-facing adapter must preserve master semantics. */
    JointDrivePort port = canopen_joint_drive_port_make(&master);
    CHECK(joint_drive_port_valid(&port), "JointDrivePort accepts six-node CANopen master");
    CHECK(joint_drive_port_ready(&port, 110U), "JointDrivePort reports ready on valid feedback");
    uint32_t first_count = 0U;
    uint32_t last_count = 0U;
    CHECK(joint_drive_port_feedback_sequence(&port, 0U, &first_count) &&
          joint_drive_port_feedback_sequence(&port, 5U, &last_count) &&
          first_count > 0U && last_count > 0U,
          "JointDrivePort exposes fresh TPDO4 counters");
    uint32_t unchanged = 12345U;
    CHECK(!joint_drive_port_feedback_sequence(NULL, 0U, &unchanged) &&
          !joint_drive_port_feedback_sequence(&port, 6U, &unchanged) &&
          !joint_drive_port_feedback_sequence(&port, 0U, NULL) &&
          unchanged == 12345U,
          "Invalid counter requests do not overwrite the output");
    fake_clear_tx(&fake);
    CHECK(joint_drive_port_poll(&port, 110U), "JointDrivePort polls CANopen coordinator");
    CHECK(joint_drive_port_send_targets(&port, targets) && fake.tx_count == 7U,
          "JointDrivePort sends six RPDO4 frames and SYNC");
    bool port_order_ok = fake.tx_count == 7U;
    for (size_t i = 0U; i < 6U && port_order_ok; ++i)
        port_order_ok = fake.tx[i].id == (uint16_t)(0x501U + i);
    port_order_ok = port_order_ok && fake.tx[6].id == 0x080U;
    CHECK(port_order_ok, "JointDrivePort retains exact RPDO4/SYNC order");
    JointDriveAxisFeedback axis0 = {0};
    CHECK(joint_drive_port_healthy(&port, 110U) &&
          joint_drive_port_all_feedback_valid(&port),
          "JointDrivePort exposes network and feedback health");
    CHECK(joint_drive_port_read_axis(&port, 0U, &axis0) &&
          axis0.feedback_valid && axis0.operation_enabled &&
          axis0.actual_position_units == 1000,
          "JointDrivePort returns actual position and enable state");
    CHECK(!joint_drive_port_read_axis(&port, 6U, &axis0) &&
          !joint_drive_port_read_axis(&port, 0U, NULL),
          "JointDrivePort rejects invalid axis feedback requests");
    CHECK(!joint_drive_port_send_targets(NULL, targets) &&
          !joint_drive_port_send_targets(&port, NULL),
          "JointDrivePort rejects invalid commands");


    canopen_master_set_heartbeat_timeout(&master, 300U);
    CHECK(
        master.heartbeat_timeout_ms == 300U &&
        canopen_master_healthy(&master, 121U),
        "Master heartbeat timeout API updates health deadline"
    );
    canopen_master_set_heartbeat_timeout(&master, 20U);

    CHECK(
        !canopen_master_healthy(
            &master,
            121U
        ),
        "Heartbeat timeout marks communication unhealthy"
    );
    CHECK(!joint_drive_port_ready(&port, 121U),
          "JointDrivePort rejects stale network heartbeat");
    fake_clear_tx(&fake);

    fake_clear_tx(&fake);
    CHECK(
        canopen_master_begin_set_heartbeat_consumer(&master, 0U, 140U) &&
        fake.tx_count == 1U &&
        fake.tx[0].id == 0x601U &&
        fake.tx[0].data[0] == 0x23U &&
        fake.tx[0].data[1] == 0x16U &&
        fake.tx[0].data[2] == 0x10U &&
        fake.tx[0].data[3] == 0x01U &&
        fake.tx[0].data[4] == 0xD0U &&
        fake.tx[0].data[5] == 0x07U &&
        fake.tx[0].data[6] == 0x7FU &&
        fake.tx[0].data[7] == 0x00U,
        "SDO writes 0x1016:01 = 0x007F07D0"
    );
    canopen_master_sdo_clear(&master);
    fake_clear_tx(&fake);

    CHECK(
        canopen_master_begin_set_interpolation_mode(
            &master,
            0U,
            200U
        ) &&
        fake.tx_count == 1U &&
        fake.tx[0].id == 0x601U &&
        fake.tx[0].data[0] == 0x2FU &&
        fake.tx[0].data[1] == 0x60U &&
        fake.tx[0].data[2] == 0x60U &&
        fake.tx[0].data[3] == 0x00U &&
        fake.tx[0].data[4] == 0x07U,
        "Boot SDO writes AVATAR interpolation mode 0x6060 = 7"
    );

    CanFrame sdo_ok =
    {
        .id = 0x581U,
        .dlc = 8U,
        .data =
        {
            0x60U,
            0x60U,
            0x60U,
            0x00U,
            0x00U,
            0x00U,
            0x00U,
            0x00U
        }
    };

    fake_push_rx(
        &fake,
        &sdo_ok
    );

    CHECK(
        canopen_master_poll(
            &master,
            201U
        ) &&
        canopen_master_sdo_state(
            &master
        ) ==
            CANOPEN_MASTER_SDO_COMPLETE,
        "Matching SDO acknowledgement completes nonblocking transaction"
    );

    canopen_master_sdo_clear(
        &master
    );

    CHECK(
        canopen_master_begin_read_work_mode(
            &master,
            1U,
            300U
        ),
        "Start readback transaction for node 2"
    );

    CHECK(
        canopen_master_poll(
            &master,
            311U
        ) &&
        canopen_master_sdo_state(
            &master
        ) ==
            CANOPEN_MASTER_SDO_TIMEOUT,
        "Unanswered SDO transaction times out"
    );

    AvatarMPositionScale scale;

    CHECK(
        avatar_m_position_scale_default(
            &scale,
            51.0
        ),
        "Create AVATAR joint scale for 51:1 reducer"
    );

    int32_t units = 0;

    const double one_motor_turn_at_output =
        2.0 * 3.14159265358979323846 /
        51.0;

    CHECK(
        avatar_m_joint_rad_to_position_units(
            &scale,
            one_motor_turn_at_output,
            &units
        ) &&
        units == 32768,
        "One motor revolution maps to 32768 AVATAR position units"
    );

    double represented_rad = 0.0;

    CHECK(
        avatar_m_position_units_to_joint_rad(
            &scale,
            units,
            &represented_rad
        ) &&
        fabs(
            represented_rad -
            one_motor_turn_at_output
        ) < 1e-12,
        "AVATAR position conversion round-trips joint radians"
    );

    /* Synthetic calibration values are test inputs, not J2 measurements. */
    AvatarMPositionScale calibrated;
    CHECK(avatar_m_position_scale_from_calibration(&calibrated, 100.0,
          3600000.0, -1, 142220851), "Explicit calibrated gain/direction/zero");
    CHECK(avatar_m_joint_rad_to_position_units(&calibrated,0.0,&units) &&
          units==142220851, "Mechanical zero uses installed offset");
    CHECK(avatar_m_joint_rad_to_position_units(&calibrated,
          3.14159265358979323846/180.0,&units) && units==142210851,
          "Negative direction and effective joint gain");
    CHECK(avatar_m_position_units_to_joint_rad(&calibrated,units,&represented_rad) &&
          fabs(represented_rad-3.14159265358979323846/180.0)<1e-12,
          "Calibrated inverse round-trip");
    const AvatarMPositionScale original=calibrated;
    CHECK(!avatar_m_position_scale_from_calibration(&calibrated,100.0,0.0,1,0) &&
          !avatar_m_position_scale_from_calibration(&calibrated,100.0,1.0,0,0) &&
          calibrated.zero_offset_units==original.zero_offset_units &&
          calibrated.units_per_motor_rev==original.units_per_motor_rev &&
          calibrated.direction==original.direction,
          "Reject invalid calibration without replacing valid scale");
    AvatarMPositionScale invalid={.units_per_motor_rev=DBL_MAX,
        .reduction_ratio=2.0,.direction=1};
    CHECK(!avatar_m_position_scale_valid(&invalid),
          "Reject overflowing effective scale");
    invalid.units_per_motor_rev=DBL_MIN; invalid.reduction_ratio=DBL_MIN;
    CHECK(!avatar_m_position_scale_valid(&invalid),
          "Reject underflowing effective scale");
    invalid.units_per_motor_rev=DBL_MIN; invalid.reduction_ratio=1.0;
    represented_rad=123.0;
    CHECK(!avatar_m_position_units_to_joint_rad(&invalid,INT32_MAX,&represented_rad) &&
          represented_rad==123.0,"Inverse overflow leaves output unchanged");
    units=77;
    CHECK(!avatar_m_joint_rad_to_position_units(&calibrated,NAN,&units) &&
          !avatar_m_joint_rad_to_position_units(&calibrated,1e10,&units) &&
          units==77,"Invalid or out-of-range command leaves output unchanged");

    /* Wrong callers must fail without emitting CAN frames or accessing
     * live drive objects, even when the actual owner has granted permission. */
    CHECK(!canopen_master_bind_runtime_owner(&master, fake_runtime_owner,
                                             &on_owner),
          "Second owner binding is rejected");
    const size_t tx_before_foreign = fake.tx_count;
    const int32_t foreign_targets[6] = {1, 2, 3, 4, 5, 6};
    on_owner = false;
    canopen_master_set_drive_permission(&master, false);
    CHECK(master.drive_command_permission, "Foreign task cannot alter permission");
    CHECK(!canopen_master_poll(&master, 400U),
          "Foreign task cannot poll CANopen");
    CHECK(!canopen_master_send_target_cycle(&master, foreign_targets, 6U),
          "Foreign task cannot command six motors");
    CHECK(canopen_master_drive(&master, 0U) == NULL,
          "Foreign task cannot access live drive feedback");
    CHECK(fake.tx_count == tx_before_foreign,
          "Foreign task generated no CAN traffic");
    on_owner = true;
    CHECK(canopen_master_drive(&master, 0U) != NULL,
          "Owner retains drive feedback access");
    canopen_master_set_drive_permission(&master, false);
    CHECK(!master.drive_command_permission &&
          !canopen_master_send_target_cycle(&master, targets, 6U) &&
          !canopen_master_send_sync(&master) &&
          fake.tx_count == tx_before_foreign,
          "Revoked permission blocks subsequent RPDO/SYNC traffic");

    /* F01/F10 exact startup SDO frames; no writes while authorized. */
    fake_clear_tx(&fake);
    CHECK(canopen_master_begin_set_rpdo4_synchronous(&master,1U,500U) &&
          fake.tx_count==1U && fake.tx[0].id==0x602U && fake.tx[0].dlc==8U &&
          memcmp(fake.tx[0].data,(uint8_t[]){0x2F,0x03,0x14,0x02,0x01,0,0,0},8)==0,
          "Startup RPDO4 type 1 exact SDO download");
    canopen_master_sdo_clear(&master);
    static const uint16_t startup_indices[]={0x1017,0x1005,0x1403,0x1403,0x1603,0x1603,0x1803,0x1803,0x1A03,0x1A03,0x1A03,0x260E,0x261C};
    static const uint8_t startup_subs[]={0,0,1,2,0,1,1,2,0,1,2,0,0};
    CHECK(sizeof startup_subs==AVATAR_M_STARTUP_CHECK_COUNT,"Startup request fixtures cover all checks");
    for(unsigned check=0;check<sizeof startup_subs;check++){
        fake_clear_tx(&fake);
        CHECK(canopen_master_begin_read_startup_check(&master,1U,check,501U+check) &&
              fake.tx_count==1U && fake.tx[0].id==0x602U && fake.tx[0].dlc==8U &&
              fake.tx[0].data[0]==0x40U &&
              fake.tx[0].data[1]==(uint8_t)startup_indices[check] &&
              fake.tx[0].data[2]==(uint8_t)(startup_indices[check]>>8) &&
              fake.tx[0].data[3]==startup_subs[check],
              "Startup allowlisted read request matches audited OD");
        canopen_master_sdo_clear(&master);
    }
    fake_clear_tx(&fake);
    CHECK(!canopen_master_begin_read_startup_check(&master,1U,AVATAR_M_STARTUP_CHECK_COUNT,520U) &&
          fake.tx_count==0U,"Reject out-of-range startup check");
    canopen_master_set_drive_permission(&master,true);
    CHECK(!canopen_master_begin_set_rpdo4_synchronous(&master,1U,521U) &&
          fake.tx_count==0U,"Reject RPDO4 configuration while motion permission granted");
    canopen_master_set_drive_permission(&master,false);

    /* F06: replay observed silent stop and non-operational heartbeat values.
     * Readiness and motion permission are separate contracts; explicit
     * supervisor revocation is simulated here, not claimed to occur in poll. */
    memset(&fake,0,sizeof fake);
    config.heartbeat_timeout_ms=300U;
    CHECK(canopen_master_init(&master,&config) &&
          canopen_master_bind_runtime_owner(&master,fake_runtime_owner,&on_owner),
          "F06 replay fixture initializes");
    port=canopen_joint_drive_port_make(&master);
    push_operational_nodes(&fake);
    CHECK(canopen_master_poll(&master,1000U) && joint_drive_port_ready(&port,1000U),
          "F06 initial operational readiness");
    canopen_master_set_drive_permission(&master,true);
    CHECK(!joint_drive_port_ready(&port,1301U),
          "F06 silence beyond 300 ms denies readiness");
    /* Model the supervisor revoking authorization, without assuming poll does it. */
    canopen_master_set_drive_permission(&master,false);
    const uint8_t replay[]={0x7FU,0x04U,0x00U,0x55U};
    for(unsigned j=0;j<sizeof replay/sizeof replay[0];++j){
        uint32_t now_ms=1400U+j*100U;
        memset(&fake,0,sizeof fake);
        push_operational_nodes(&fake);
        CanFrame hb={.id=0x702U,.dlc=1U,.data={replay[j]}};
        fake_push_rx(&fake,&hb);
        bool polled=canopen_master_poll(&master,now_ms);
        fake_clear_tx(&fake);
        bool denied=!joint_drive_port_ready(&port,now_ms);
        printf("NMT_AUDIT,0x%02X,ready=%u,permission=%u\n",
               (unsigned)replay[j],(unsigned)!denied,(unsigned)master.drive_command_permission);
        CHECK(polled && denied && !master.drive_command_permission &&
              !canopen_master_send_target_cycle(&master,targets,6U) &&
              !canopen_master_send_sync(&master) && fake.tx_count==0U,
              "F06 non-operational or ambiguous heartbeat denies readiness; revoked output stays blocked");
    }
    memset(&fake,0,sizeof fake);
    push_operational_nodes(&fake);
    CHECK(canopen_master_poll(&master,1900U) && joint_drive_port_ready(&port,1900U),
          "F06 fresh operational traffic restores readiness");
    fake_clear_tx(&fake);
    CHECK(!master.drive_command_permission &&
          !canopen_master_send_target_cycle(&master,targets,6U) &&
          !canopen_master_send_sync(&master) && fake.tx_count==0U,
          "F06 restored communication does not re-grant revoked permission");
    /* An unresolved physical commissioning session cannot restore heartbeat
     * even after runtime clear or fresh Operational feedback. */
    FakeCan held_bus={0};
    CanBackend held_backend={.context=&held_bus,.send=fake_send,
        .receive=fake_receive,.close=fake_close};
    CanopenMasterConfig held_cfg=config;
    held_cfg.backend=&held_backend;held_cfg.commissioning_hold=true;
    CanopenMaster held;bool held_owner=true;
    CHECK(canopen_master_init(&held,&held_cfg) &&
          canopen_master_bind_runtime_owner(&held,fake_runtime_owner,&held_owner),
          "Commissioning hold master initialized");
    canopen_master_set_drive_permission(&held,true);
    CHECK(canopen_master_poll(&held,0U) &&
          canopen_master_service_heartbeat(&held,100U) &&
          !held.drive_command_permission && held_bus.tx_count==0U &&
          !canopen_master_send_nmt_all(&held,CANOPEN_NMT_START) &&
          !canopen_master_send_nmt_all(&held,CANOPEN_NMT_RESET_COMMUNICATION) &&
          !canopen_master_begin_set_interpolation_mode(&held,0U,100U) &&
          !canopen_master_begin_write_controlword(&held,0U,0x0002U,100U) &&
          !canopen_master_send_sync(&held) && held_bus.tx_count==0U,
          "Hold prevents heartbeat restoration, reset, config and SYNC");
    canopen_master_clear_runtime(&held);
    CHECK(held.commissioning_hold && canopen_master_poll(&held,200U) &&
          !held.drive_command_permission && held_bus.tx_count==0U &&
          canopen_master_begin_read_observation(&held,0U,0x6060U,200U) &&
          held_bus.tx_count==1U && held_bus.tx[0].data[0]==0x40U,
          "Runtime clear retains hold and permits read-only requested mode");
    canopen_master_sdo_clear(&held);
    CHECK(!canopen_master_begin_read_observation(&held,0U,0x6061U,201U) &&
          canopen_master_begin_write_controlword(&held,0U,0U,201U),
          "Hold read allowlist excludes 6061; explicit disable remains available");
    /* R02: exercise without commissioning hold so it cannot mask the latch. */
    FakeCan locked_bus={0};
    CanBackend locked_backend={.context=&locked_bus,.send=fake_send,
        .receive=fake_receive,.close=fake_close};
    CanopenMasterConfig locked_cfg=config;
    locked_cfg.backend=&locked_backend; locked_cfg.commissioning_hold=false;
    CanopenMaster locked; bool locked_owner=true;
    CHECK(canopen_master_init(&locked,&locked_cfg) &&
          canopen_master_bind_runtime_owner(&locked,fake_runtime_owner,&locked_owner),
          "R02 lockout fixture initialized");
    canopen_master_set_drive_permission(&locked,true);
    CHECK(locked.drive_command_permission &&
          canopen_master_service_heartbeat(&locked,100U),
          "R02 fixture initially permits heartbeat");
    fake_clear_tx(&locked_bus);
    canopen_master_latch_fault_lockout(&locked);
    CHECK(locked.confirmed_cycle_fault && !locked.drive_command_permission,
          "R02 fault latches CAN lockout");
    canopen_master_clear_runtime(&locked);
    push_operational_nodes(&locked_bus);
    CHECK(canopen_master_poll(&locked,300U) &&
          canopen_master_all_heartbeats_operational(&locked),
          "R02 returned heartbeats observable without recovery");
    canopen_master_set_drive_permission(&locked,true);
    CHECK(!locked.drive_command_permission &&
          !canopen_master_ready_for_motion(&locked,300U) &&
          canopen_master_service_heartbeat(&locked,400U) &&
          !canopen_master_send_nmt_all(&locked,CANOPEN_NMT_START) &&
          !canopen_master_send_nmt_all(&locked,CANOPEN_NMT_RESET_COMMUNICATION) &&
          !canopen_master_send_nmt_all(&locked,CANOPEN_NMT_RESET_APPLICATION) &&
          !canopen_master_begin_set_interpolation_mode(&locked,0U,400U) &&
          !canopen_master_begin_write_neutral_target(&locked,0U,0U,400U) &&
          !canopen_master_begin_write_controlword(&locked,0U,0x000FU,400U) &&
          !canopen_master_begin_write_controlword(&locked,0U,0x0002U,400U) &&
          !canopen_master_send_target_cycle(&locked,targets,6U) &&
          !canopen_master_send_sync(&locked) && locked_bus.tx_count==0U,
          "R02 lockout blocks recovery, replacement, enable and SYNC");
    canopen_master_sdo_clear(&locked);
    CHECK(canopen_master_begin_read_observation(&locked,0U,0x6060U,401U) &&
          locked_bus.tx_count==1U && locked_bus.tx[0].data[0]==0x40U,
          "R02 observation remains available");
    canopen_master_sdo_clear(&locked);
    CHECK(canopen_master_begin_write_controlword(&locked,0U,0U,402U) &&
          locked_bus.tx_count==2U && locked_bus.tx[1].data[4]==0U,
          "R02 explicit disable attempt remains available");
    canopen_master_sdo_clear(&locked);
    CHECK(canopen_master_send_nmt_all(&locked,CANOPEN_NMT_STOP) &&
          locked_bus.tx_count==3U && locked.confirmed_cycle_fault,
          "R02 NMT Stop does not unlock");
    printf(
        "\nTests failed: %d\n",
        failures
    );

    return
        failures != 0;
}
