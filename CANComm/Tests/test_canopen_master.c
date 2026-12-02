#include "../../Firmware/STM32H745/CM7/Application/CANComm/CANopen/canopen_master.h"
#include "../../ServoDrive/JointDrive/canopen_joint_drive_port.h"
#include "../../ServoDrive/AvatarM/avatar_m_pdo.h"
#include "../../ServoDrive/AvatarM/avatar_m_position.h"
#include "../../ServoDrive/CiA402/cia402.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define FAKE_CAPACITY 64U

typedef struct
{
    CanFrame tx[FAKE_CAPACITY];
    size_t tx_count;
    size_t fail_at_tx_count; /* zero disables; fail once */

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

    if (fake->fail_at_tx_count && fake->tx_count==fake->fail_at_tx_count) {
        fake->fail_at_tx_count=0;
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

int main(void)
{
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

    /* Separate session: no legacy feedback should be manufactured by
     * TPDO1/TPDO3. Use a fake bus and wrap-safe caller clock. */
    FakeCan vf={0};
    CanBackend vb=backend; vb.context=&vf;
    config.backend=&vb;
    config.heartbeat_timeout_ms=100U;
    CanopenMaster vm;
    CHECK(canopen_master_init(&vm,&config) &&
          canopen_master_bind_runtime_owner(&vm,fake_runtime_owner,&on_owner),
          "Initialize isolated velocity-feedback session");
    CanopenVelocityAxisFeedback sample={0};
    CanFrame f;
    CHECK(avatar_m_build_tpdo3(1,-600,0x0037,&f),"Build speed feedback");
    fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,10) &&
          canopen_master_read_velocity_axis(&vm,0,10,20,5,&sample) &&
          !sample.velocity.valid && !sample.position.valid,
          "PDO before operational heartbeat cannot establish validity");
    for (uint8_t i=1;i<=6;++i) {
        f=(CanFrame){.id=(uint16_t)(0x700U+i),.dlc=1,.data={5}};
        fake_push_rx(&vf,&f);
        (void)avatar_m_build_tpdo3(i,-100*(int32_t)i,0x0037,&f);
        fake_push_rx(&vf,&f);
    }
    CHECK(canopen_master_poll(&vm,20) &&
          canopen_master_read_velocity_axis(&vm,0,20,20,5,&sample) &&
          sample.velocity.fresh && sample.velocity.value==-100 &&
          sample.velocity.sequence==1 && sample.velocity.timestamp_ms==20 &&
          !sample.position.valid && !canopen_master_all_feedback_valid(&vm),
          "TPDO3 never refreshes position or legacy TPDO4");
    for (uint8_t i=1;i<=6;++i) {
        (void)avatar_m_build_tpdo1(i,1000*(int32_t)i,0x0037,&f);
        fake_push_rx(&vf,&f);
    }
    CHECK(canopen_master_poll(&vm,23) &&
          canopen_master_velocity_feedback_ready(&vm,25,20,5) &&
          !canopen_master_velocity_feedback_ready(&vm,26,20,5) &&
          canopen_master_read_velocity_axis(&vm,5,26,20,5,&sample) &&
          sample.position.fresh && sample.position.value==6000 &&
          sample.position.timestamp_ms==23 && sample.position.sequence==1 &&
          !sample.velocity.fresh && sample.velocity.value==-600 &&
          sample.velocity.timestamp_ms==20 && sample.velocity.sequence==1,
          "Six axes retain independent timestamps and deadline boundaries");
    (void)avatar_m_build_tpdo3(1,999,0x0037,&f); f.dlc=4;
    fake_push_rx(&vf,&f);
    (void)avatar_m_build_tpdo3(7,999,0x0037,&f);
    fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,27) &&
          canopen_master_read_velocity_axis(&vm,0,27,20,5,&sample) &&
          sample.velocity.value==-100 && sample.velocity.sequence==1 &&
          sample.velocity.timestamp_ms==20,
          "Malformed and unconfigured-node frames cannot refresh velocity");
    for (uint8_t i=1;i<=6;++i) {
        (void)avatar_m_build_tpdo3(i,0,0x0037,&f);
        fake_push_rx(&vf,&f);
    }
    (void)avatar_m_build_tpdo1(1,1000,0x0008,&f); fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,28) &&
          !canopen_master_velocity_feedback_ready(&vm,28,20,5),
          "Fault on position channel vetoes feedback readiness");
    (void)avatar_m_build_tpdo1(1,1000,0x0037,&f); fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,29) &&
          canopen_master_velocity_feedback_ready(&vm,29,20,5),
          "Fresh enabled samples on both channels restore feedback readiness");
    f=(CanFrame){.id=0x701,.dlc=1,.data={4}};
    fake_push_rx(&vf,&f);
    (void)avatar_m_build_tpdo3(1,0,0x0037,&f); fake_push_rx(&vf,&f);
    f=(CanFrame){.id=0x701,.dlc=1,.data={5}}; fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,30) &&
          canopen_master_read_velocity_axis(&vm,0,30,20,5,&sample) &&
          !sample.position.valid && !sample.velocity.valid &&
          sample.velocity.sequence==2,
          "Alarm and recovery discard samples without resurrecting old speed");
    f=(CanFrame){.id=0x702,.dlc=1,.data={5}}; fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,130) &&
          canopen_master_read_velocity_axis(&vm,1,130,20,5,&sample) &&
          !sample.position.valid && !sample.velocity.valid,
          "Heartbeat renewal after expiry cannot revive previous session");
    on_owner=false;
    sample.position.value=1234;
    CHECK(!canopen_master_read_velocity_axis(&vm,0,130,20,5,&sample) &&
          sample.position.value==1234 &&
          !canopen_master_velocity_feedback_ready(&vm,130,20,5),
          "Foreign task denied velocity feedback access");
    on_owner=true;
    CHECK(!canopen_master_read_velocity_axis(&vm,0,130,0,5,&sample),
          "Zero age budget rejected");
    canopen_master_clear_runtime(&vm);
    /* Reuse RX buffer after draining; time wraps between samples. */
    vf.rx_head=vf.rx_tail=0;
    f=(CanFrame){.id=0x701,.dlc=1,.data={5}}; fake_push_rx(&vf,&f);
    (void)avatar_m_build_tpdo1(1,42,0x0037,&f); fake_push_rx(&vf,&f);
    (void)avatar_m_build_tpdo3(1,0,0x0037,&f); fake_push_rx(&vf,&f);
    CHECK(canopen_master_poll(&vm,UINT32_MAX-2U) &&
          canopen_master_read_velocity_axis(&vm,0,2,5,5,&sample) &&
          sample.position.fresh && sample.velocity.fresh &&
          sample.position.sequence==1 && sample.velocity.sequence==1,
          "Freshness survives millisecond clock wrap");
    canopen_master_invalidate_velocity_feedback(&vm);
    CHECK(canopen_master_read_velocity_axis(&vm,0,2,5,5,&sample) &&
          !sample.position.valid && !sample.velocity.valid &&
          sample.position.sequence==1 && sample.velocity.sequence==1,
          "Explicit invalidation preserves receive counters");
    puts("V05.1 INDEPENDENT MASTER FEEDBACK");

    FakeCan cf={0};
    CanBackend cb=backend; cb.context=&cf;
    config.backend=&cb; config.heartbeat_timeout_ms=100;
    CanopenMaster cm;
    CHECK(canopen_master_init(&cm,&config) &&
          canopen_master_bind_runtime_owner(&cm,fake_runtime_owner,&on_owner),
          "Initialize commissioning fixture");
    CHECK(!canopen_master_begin_velocity_config_step(&cm,0,10,0),
          "Require observed pre-operational or boot-up heartbeat");
    for (uint8_t node=1;node<=6;++node) {
        f=(CanFrame){.id=(uint16_t)(0x700+node),.dlc=1,.data={0x7F}};
        fake_push_rx(&cf,&f);
    }
    CHECK(canopen_master_poll(&cm,0),"All six pre-operational heartbeats observed");
    const uint16_t indices[]={0x60FF,0x6060,0x6061,0x60FF,0x1800,0x1800};
    const uint8_t subs[]={0,0,0,0,5,5};
    const uint8_t commands[]={0x23,0x2F,0x40,0x40,0x2B,0x40};
    const uint8_t values[]={0,3,0,0,10,0};
    const uint8_t replies[]={0x60,0x60,0x4F,0x43,0x60,0x4B};
    const uint8_t reply_values[]={0,0,3,0,0,10};
    uint32_t now=1;
    bool all_ok=true;
    for (size_t axis=0;axis<6;++axis) {
        for(size_t step=0;step<6;++step) {
            fake_clear_tx(&cf);
            cf.rx_head=cf.rx_tail=0;
            if (!canopen_master_begin_velocity_config_step(&cm,axis,10,now) ||
                cf.tx_count!=1 || cf.tx[0].id!=0x601U+axis ||
                cf.tx[0].data[0]!=commands[step] ||
                cf.tx[0].data[1]!=(uint8_t)indices[step] ||
                cf.tx[0].data[2]!=(uint8_t)(indices[step]>>8) ||
                cf.tx[0].data[3]!=subs[step] || cf.tx[0].data[4]!=values[step]) {
                all_ok=false; break;
            }
            if (canopen_master_begin_velocity_config_step(&cm,axis,10,now)) all_ok=false;
            canopen_master_set_drive_permission(&cm,true);
            if (cm.drive_command_permission) all_ok=false;
            f=(CanFrame){.id=(uint16_t)(0x581+axis),.dlc=8,
                .data={replies[step],(uint8_t)indices[step],
                       (uint8_t)(indices[step]>>8),subs[step],reply_values[step]}};
            fake_push_rx(&cf,&f);
            if (!canopen_master_poll(&cm,now+1) ||
                canopen_master_sdo_state(&cm)!=CANOPEN_MASTER_SDO_COMPLETE ||
                canopen_master_velocity_config_state(&cm,axis)!=(CanopenVelocityConfigState)(step+1))
                all_ok=false;
            if (axis==5 && step<5 && canopen_master_all_velocity_configured(&cm)) all_ok=false;
            canopen_master_sdo_clear(&cm);
            now+=2;
        }
    }
    CHECK(all_ok && canopen_master_all_velocity_configured(&cm) &&
          !cm.drive_command_permission,"Six axes verify zero, active mode and timer without enabling motion");
    CHECK(canopen_master_send_nmt_all(&cm,CANOPEN_NMT_START) &&
          canopen_master_all_velocity_configured(&cm),"NMT Start preserves verified configuration");
    /* Snapshot the successful fake-bus commissioning fixture for isolated
     * cyclic tests; no production state is copied or fabricated. */
    CanopenMaster txm=cm;
    FakeCan txf={0};
    CanBackend txb=backend; txb.context=&txf; txm.backend=&txb;
    const uint32_t tick=now;
    for (uint8_t node=1;node<=6;++node) {
        f=(CanFrame){.id=(uint16_t)(0x700+node),.dlc=1,.data={5}};
        fake_push_rx(&txf,&f);
        (void)avatar_m_build_tpdo1(node,1000*node,0x0037,&f); fake_push_rx(&txf,&f);
    }
    CHECK(canopen_master_poll(&txm,tick),"Receive fresh position and operational heartbeats");
    fake_clear_tx(&txf);
    CHECK(!canopen_master_prime_velocity_cycle(&txm,tick,20,5,10) && txf.tx_count==0,
          "Prime denied before explicit permission");
    canopen_master_set_drive_permission(&txm,true);
    CHECK(!canopen_master_send_target_cycle(&txm,targets,6) &&
          !canopen_master_send_sync(&txm) && txf.tx_count==0,
          "Velocity session blocks legacy position commands and SYNC");
    CHECK(!canopen_master_send_velocity_cycle(&txm,targets,6,tick),
          "Nonzero transmission denied before prime");
    CHECK(canopen_master_prime_velocity_cycle(&txm,tick,20,5,10) &&
          txf.tx_count==6,"Prime sends exactly six zero-speed RPDO3 frames");
    bool zero_ok=true;
    for (size_t axis=0;axis<6;++axis) {
        AvatarMVelocityCommand vc;
        zero_ok=zero_ok && avatar_m_parse_rpdo3((uint8_t)(axis+1),&txf.tx[axis],&vc) &&
            vc.target_speed==0 && vc.controlword==0x000F;
        (void)avatar_m_build_tpdo3((uint8_t)(axis+1),0,0x0037,&f); fake_push_rx(&txf,&f);
    }
    CHECK(zero_ok && canopen_master_poll(&txm,tick+1),"Zero prime obtains independent TPDO3");
    const int32_t speeds[6]={100,-200,300,-400,500,-600};
    fake_clear_tx(&txf);
    on_owner=false;
    CHECK(!canopen_master_send_velocity_cycle(&txm,speeds,6,tick+1) &&
          txf.tx_count==0,"Foreign caller cannot transmit velocity");
    on_owner=true;
    CHECK(canopen_master_send_velocity_cycle(&txm,speeds,6,tick+1) &&
          txf.tx_count==6,"Six signed velocity commands without SYNC");
    bool signed_ok=true;
    for (size_t axis=0;axis<6;++axis) {
        AvatarMVelocityCommand vc;
        signed_ok=signed_ok && avatar_m_parse_rpdo3((uint8_t)(axis+1),&txf.tx[axis],&vc) &&
            vc.target_speed==speeds[axis] && vc.controlword==0x000F;
    }
    CHECK(signed_ok,"All six signed command payloads match");
    CanopenMaster saved_master=txm;
    int32_t invalid[6]={100,200,300,400,500,3001};
    fake_clear_tx(&txf);
    CHECK(!canopen_master_send_velocity_cycle(&txm,invalid,6,tick+1) &&
          txf.tx_count==6 && txm.velocity_fault_latched,
          "Invalid final axis prevalidated: only stop frames sent");
    bool stops_ok=true;
    for (size_t axis=0;axis<6;++axis) {
        AvatarMVelocityCommand vc;
        stops_ok=stops_ok && avatar_m_parse_rpdo3((uint8_t)(axis+1),&txf.tx[axis],&vc) &&
            vc.target_speed==0 && vc.controlword==CIA402_CONTROLWORD_QUICK_STOP;
    }
    CHECK(stops_ok,"All stop frames carry zero and quick-stop controlword");
    canopen_master_set_drive_permission(&txm,true);
    CHECK(!txm.drive_command_permission && !canopen_master_prime_velocity_cycle(&txm,tick+1,20,5,10),
          "Latched failure blocks immediate reauthorization");
    txm=saved_master; fake_clear_tx(&txf); txf.fail_at_tx_count=2;
    CHECK(!canopen_master_send_velocity_cycle(&txm,speeds,6,tick+1) &&
          txf.tx_count==8 && !txm.drive_command_permission && txm.velocity_fault_latched,
          "Partial send failure: two commands then six best-effort stops");
    txm=saved_master; fake_clear_tx(&txf);
    CHECK(!canopen_master_send_velocity_cycle(&txm,speeds,6,tick+7) &&
          txf.tx_count==6 && txm.velocity_fault_latched,
          "Stale velocity feedback triggers stop and latch");
    txm=saved_master; fake_clear_tx(&txf);
    canopen_master_set_drive_permission(&txm,false);
    CHECK(txf.tx_count==6 && txm.velocity_fault_latched && !txm.drive_command_permission,
          "Permission withdrawal stops active velocity session");
    uint32_t stop_mask=UINT32_MAX;
    CHECK(canopen_master_velocity_stop_pending(&txm,&stop_mask) && stop_mask==0,
          "Accepted stop requests distinguished from physical stopping");
    /* Deadline failure during poll even when application sends no command. */
    txm=saved_master; fake_clear_tx(&txf);
    CHECK(!canopen_master_poll(&txm,tick+12) &&
          txm.velocity_fault_latched && txf.tx_count==6,
          "Missing command deadline detected by polling");
    txm=saved_master; fake_clear_tx(&txf);
    CHECK(!canopen_master_poll(&txm,tick+7) &&
          txm.velocity_fault_latched && txf.tx_count==6,
          "Feedback expiry detected by polling without new command");
    /* A received fault latches during decode, then stops at poll boundary. */
    txm=saved_master; fake_clear_tx(&txf);
    txf.rx_head=txf.rx_tail=0;
    (void)avatar_m_build_tpdo3(3,0,0x0008,&f); fake_push_rx(&txf,&f);
    CHECK(!canopen_master_poll(&txm,tick+2) &&
          txm.velocity_fault_latched && txf.tx_count==6,
          "Statusword fault stops at owner poll boundary");
    /* Backend refuses one stop request; success is never manufactured. */
    txm=saved_master; fake_clear_tx(&txf); txf.fail_at_tx_count=2;
    CHECK(!canopen_master_abort_velocity(&txm) &&
          canopen_master_velocity_stop_pending(&txm,&stop_mask) &&
          stop_mask==(UINT32_C(1)<<2) && txf.tx_count==5,
          "Failed stop remains explicitly pending for axis 3");
    fake_clear_tx(&txf);
    CHECK(canopen_master_abort_velocity(&txm) &&
          canopen_master_velocity_stop_pending(&txm,&stop_mask) &&
          stop_mask==0 && txf.tx_count==1 && txf.tx[0].id==0x403,
          "Explicit retry sends only outstanding stop request");
    txm=saved_master; fake_clear_tx(&txf); txf.rx_head=txf.rx_tail=0;
    f=(CanFrame){.id=0x703,.dlc=1,.data={0}}; fake_push_rx(&txf,&f);
    CHECK(!canopen_master_poll(&txm,tick+2) &&
          canopen_master_velocity_stop_pending(&txm,&stop_mask) &&
          stop_mask==(UINT32_C(1)<<2) && txf.tx_count==5,
          "Rebooted axis is not forced into mode 3 by stop frame");
    fake_clear_tx(&txf);
    CHECK(!canopen_master_abort_velocity(&txm) && txf.tx_count==0,
          "Unknown-mode stop stays unresolved, never reports success");
    puts("V05.3 AUDITED SIX-AXIS VELOCITY TRANSMISSION");

    /* Same production master, SI adapter only. Distinct fixture gear
     * ratios, encoder zeros, signs and speed factors on every axis. */
    CanopenMaster si_master=cm;
    FakeCan si_bus={0};
    CanBackend si_backend=backend; si_backend.context=&si_bus;
    si_master.backend=&si_backend;
    AvatarMPositionScale positions[6];
    AvatarMVelocityScale velocity_scales[6];
    double joint_commands[6];
    const double two_pi=6.28318530717958647692;
    for (size_t axis=0;axis<6;++axis) {
        CHECK(avatar_m_position_scale_default(&positions[axis],51.0+axis),
              "Explicit test installation position calibration");
        positions[axis].direction=axis%2?-1:1;
        positions[axis].zero_offset_units=(int32_t)(100*axis);
        velocity_scales[axis]=(AvatarMVelocityScale){1.0+axis,10.0,2000,30000};
        joint_commands[axis]=(double)speeds[axis]*two_pi*positions[axis].direction/
            (60.0*positions[axis].reduction_ratio*(1.0+axis));
    }
    CanopenJointVelocityAdapter adapter={0};
    JointDriveVelocityPort si_port={0};
    const JointDriveVelocityTiming timing={20,5,10};
    velocity_scales[5].target_units_per_motor_rpm=0;
    CHECK(!canopen_joint_velocity_port_init(&adapter,&si_master,positions,
          velocity_scales,timing,&si_port) && !joint_drive_velocity_port_valid(&si_port),
          "Reject incomplete calibration without publishing port");
    velocity_scales[5].target_units_per_motor_rpm=6;
    CHECK(canopen_joint_velocity_port_init(&adapter,&si_master,positions,
          velocity_scales,timing,&si_port) && joint_drive_velocity_port_valid(&si_port),
          "SI port binds the existing six-axis master");
    positions[0].direction=-1; /* constructor copied configuration */
    for (uint8_t node=1;node<=6;++node) {
        f=(CanFrame){.id=(uint16_t)(0x700+node),.dlc=1,.data={5}};
        fake_push_rx(&si_bus,&f);
        (void)avatar_m_build_tpdo1(node,1000*node,0x0037,&f); fake_push_rx(&si_bus,&f);
    }
    CHECK(joint_drive_velocity_poll(&si_port,tick),"SI port receives position feedback");
    JointDriveVelocityFeedback sample_si={0};
    CHECK(joint_drive_velocity_read_axis(&si_port,0,tick,&sample_si) &&
          sample_si.position.valid && sample_si.position.fresh &&
          fabs(sample_si.position.value-1000.0*two_pi/(32768.0*51.0))<1e-12 &&
          !sample_si.velocity.valid,
          "SI position conversion and independent missing velocity validity");
    fake_clear_tx(&si_bus);
    CHECK(!joint_drive_velocity_prime(&si_port,tick) && si_bus.tx_count==0,
          "SI adapter cannot grant motion permission");
    canopen_master_set_drive_permission(&si_master,true);
    CHECK(joint_drive_velocity_prime(&si_port,tick) && si_bus.tx_count==6 &&
          !joint_drive_velocity_ready(&si_port,tick),
          "SI zero prime requires subsequent velocity feedback");
    for (uint8_t node=1;node<=6;++node) {
        (void)avatar_m_build_tpdo3(node,-1000*node,0x0037,&f); fake_push_rx(&si_bus,&f);
    }
    CHECK(joint_drive_velocity_poll(&si_port,tick+1) &&
          joint_drive_velocity_ready(&si_port,tick+1),"SI port ready after independent feedback");
    bool si_ok=true;
    for(size_t i=0;i<6;++i) {
        double sign=i%2?-1.0:1.0;
        double q=(1000.0*(i+1)-100.0*i)*two_pi*sign/(32768.0*(51.0+i));
        double qd=-1000.0*(i+1)*two_pi*sign/(10.0*60.0*(51.0+i));
        si_ok=si_ok && joint_drive_velocity_read_axis(&si_port,i,tick+1,&sample_si) &&
            fabs(sample_si.position.value-q)<1e-12 &&
            fabs(sample_si.velocity.value-qd)<1e-12 &&
            sample_si.position.timestamp_ms==tick && sample_si.velocity.timestamp_ms==tick+1 &&
            sample_si.position.sequence==1 && sample_si.velocity.sequence==1 &&
            sample_si.position.operation_enabled && sample_si.velocity.operation_enabled;
    }
    CHECK(si_ok,"All six SI feedback conversions preserve independent metadata");
    fake_clear_tx(&si_bus);
    on_owner=false;
    CHECK(!joint_drive_velocity_send(&si_port,joint_commands,tick+1) &&
          !joint_drive_velocity_read_axis(&si_port,0,tick+1,&sample_si) &&
          si_bus.tx_count==0,"Foreign task cannot use SI port");
    on_owner=true;
    CHECK(joint_drive_velocity_send(&si_port,joint_commands,tick+1) &&
          si_bus.tx_count==6,"SI commands produce exactly six RPDO3 frames");
    si_ok=true;
    for(size_t i=0;i<6;++i) {
        AvatarMVelocityCommand vc;
        si_ok=si_ok && avatar_m_parse_rpdo3((uint8_t)(i+1),&si_bus.tx[i],&vc) &&
            vc.target_speed==speeds[i];
    }
    CHECK(si_ok,"Independent target conversion preserves all six signs and ratios");
    CanopenMaster si_saved=si_master;
    fake_clear_tx(&si_bus);
    joint_commands[5]=NAN;
    CHECK(!joint_drive_velocity_send(&si_port,joint_commands,tick+1) &&
          si_bus.tx_count==6 && si_master.velocity_fault_latched,
          "Invalid final SI target aborts without transmitting partial motion");
    si_ok=true;
    for(size_t i=0;i<6;++i) {
        AvatarMVelocityCommand vc;
        si_ok=si_ok && avatar_m_parse_rpdo3((uint8_t)(i+1),&si_bus.tx[i],&vc) &&
            vc.target_speed==0 && vc.controlword==CIA402_CONTROLWORD_QUICK_STOP;
    }
    CHECK(si_ok,"Only stop frames emitted on invalid SI target");
    si_master=si_saved; fake_clear_tx(&si_bus);
    si_bus.rx_head=si_bus.rx_tail=0;
    (void)avatar_m_build_tpdo3(6,30001,0x0037,&f); fake_push_rx(&si_bus,&f);
    CHECK(!joint_drive_velocity_poll(&si_port,tick+2) &&
          si_master.velocity_fault_latched && si_bus.tx_count==6,
          "Implausible raw speed detected at SI boundary during poll");
    CHECK(!joint_drive_velocity_ready(&si_port,tick+2) &&
          joint_drive_velocity_stop_pending(&si_port,&stop_mask) && stop_mask==0,
          "Fault readiness and stop request status exposed generically");
    puts("V05.4 GENERIC SI JOINT DRIVE PORT");

    CHECK(canopen_master_send_nmt_all(&cm,CANOPEN_NMT_PRE_OPERATIONAL) &&
          !canopen_master_all_velocity_configured(&cm),"New pre-op session clears verification");

    /* A matched transport read response with wrong mode must fail verification. */
    for (size_t step=0;step<3;++step) {
        cf.rx_head=cf.rx_tail=0;
        CHECK(canopen_master_begin_velocity_config_step(&cm,0,10,now),"Start mode mismatch fixture step");
        f=(CanFrame){.id=0x581,.dlc=8,.data={replies[step],(uint8_t)indices[step],
            (uint8_t)(indices[step]>>8),subs[step],step==2?7:0}};
        fake_push_rx(&cf,&f);
        (void)canopen_master_poll(&cm,now+1);
        canopen_master_sdo_clear(&cm);
        now+=2;
    }
    CHECK(canopen_master_velocity_config_state(&cm,0)==CANOPEN_VELOCITY_CONFIG_FAILED &&
          !canopen_master_begin_velocity_config_step(&cm,0,10,now),
          "Wrong active mode readback fails closed");
    CHECK(canopen_master_send_nmt_all(&cm,CANOPEN_NMT_PRE_OPERATIONAL),"Reset failed configuration");
    CHECK(canopen_master_begin_velocity_config_step(&cm,0,10,now),"Start timeout fixture");
    cf.rx_head=cf.rx_tail=0;
    f=(CanFrame){.id=0x581,.dlc=8,.data={0x60,0xFF,0x60,0}};
    fake_push_rx(&cf,&f);
    CHECK(canopen_master_poll(&cm,now+10) &&
          canopen_master_sdo_state(&cm)==CANOPEN_MASTER_SDO_TIMEOUT &&
          canopen_master_velocity_config_state(&cm,0)==CANOPEN_VELOCITY_CONFIG_FAILED,
          "Late write acknowledgement cannot advance configuration");
    canopen_master_sdo_clear(&cm);
    on_owner=false;
    CHECK(!canopen_master_begin_velocity_config_step(&cm,1,10,now+10) &&
          !canopen_master_all_velocity_configured(&cm),"Foreign task denied configuration");
    on_owner=true;
    puts("V05.2 SPEED MODE CONFIGURATION");

    printf(
        "\nTests failed: %d\n",
        failures
    );

    return
        failures != 0;
}
