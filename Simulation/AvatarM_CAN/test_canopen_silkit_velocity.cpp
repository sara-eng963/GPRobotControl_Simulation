#include "avatar_m_silkit_node.h"

extern "C" {
#include "../../ServoDrive/JointDrive/canopen_joint_drive_port.h"
#include "../../ServoDrive/CiA402/cia402.h"
}

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace {
using namespace std::chrono_literals;
constexpr std::size_t axes=JOINT_DRIVE_AXES;
constexpr double two_pi=6.28318530717958647692;
constexpr uint32_t period_ms=4;
constexpr uint16_t position_period_ms=10;
constexpr JointDriveVelocityTiming timing{20,12,12};
constexpr std::array<int32_t,axes> speeds{60,-120,180,-240,300,-360};

#define REQUIRE(condition, message) do { \
    if (!(condition)) { std::fprintf(stderr,"[FAIL] %s (line %d)\n",message,__LINE__); return false; } \
    std::printf("[PASS] %s\n",message); \
} while (0)

bool owner_check(void *) { return true; } // single test thread owns the master

struct Fixture {
    std::array<AvatarMSilKitNode,axes> motors{};
    CanBackend backend{};
    CanopenMaster master{};
    CanopenJointVelocityAdapter adapter{};
    JointDriveVelocityPort port{};
    std::size_t created=0;
    bool backend_created=false;
    uint32_t now=0;

    ~Fixture() {
        if (backend_created) can_backend_close(&backend);
        for (std::size_t i=0;i<created;++i) avatar_m_silkit_node_close(&motors[i]);
    }

    bool create() {
        const char *uri=std::getenv("SILKIT_REGISTRY_URI");
        if (!uri || !*uri) uri="silkit://localhost:8500";
        std::array<AvatarMPositionScale,axes> pos{};
        std::array<AvatarMVelocityScale,axes> vel{};
        for (std::size_t i=0;i<axes;++i) {
            char name[32];
            std::snprintf(name,sizeof name,"VelocityMotor%zu",i+1);
            AvatarMSilKitNodeConfig nc{};
            nc.node_id=static_cast<uint8_t>(i+1);
            nc.participant_name=name; nc.controller_name="CAN";
            nc.network_name="CAN1"; nc.registry_uri=uri; nc.bitrate=1000000;
            if (!avatar_m_silkit_node_create(&motors[i],&nc)) return false;
            ++created;
            if (!avatar_m_node_configure_speed_model(&motors[i].motor,
                    AVATAR_M_MANUAL_UNITS_PER_MOTOR_REV/60.0,10.0)) return false;
            avatar_m_node_set_actual_position(&motors[i].motor,initial(i));
            if (!avatar_m_position_scale_default(&pos[i],gear(i))) return false;
            pos[i].direction=direction(i);
            pos[i].zero_offset_units=offset(i);
            vel[i]=AvatarMVelocityScale{1.0,10.0,3000,30000};
        }
        SilKitCanBackendConfig bc{};
        bc.participant_name="VelocityMasterTest"; bc.controller_name="CAN";
        bc.network_name="CAN1"; bc.registry_uri=uri; bc.bitrate=1000000;
        if (!silkit_can_backend_create(&backend,&bc)) return false;
        backend_created=true;
        // Participant creation starts an asynchronous lifecycle. Use the
        // same readiness barrier as production before the first CAN send.
        for (std::size_t i=0;i<axes;++i) {
            if (!silkit_can_backend_wait_ready(&motors[i].backend,3000U)) {
                std::fprintf(stderr,"Motor %zu CAN controller not ready\n",i+1);
                return false;
            }
        }
        if (!silkit_can_backend_wait_ready(&backend,3000U)) {
            std::fprintf(stderr,"Master CAN controller not ready\n");
            return false;
        }
        std::puts("[PASS] All seven SIL Kit CAN controllers ready");
        CanopenMasterConfig cfg{};
        cfg.backend=&backend; cfg.node_count=axes;
        cfg.heartbeat_timeout_ms=2000; cfg.sdo_timeout_ms=100;
        for (std::size_t i=0;i<axes;++i) cfg.node_ids[i]=static_cast<uint8_t>(i+1);
        return canopen_master_init(&master,&cfg) &&
            canopen_master_bind_runtime_owner(&master,owner_check,nullptr) &&
            canopen_joint_velocity_port_init(&adapter,&master,pos.data(),vel.data(),timing,&port);
    }

    static double gear(std::size_t i) { return 51.0+i; }
    static int direction(std::size_t i) { return i%3==1?-1:1; }
    static int32_t initial(std::size_t i) { return static_cast<int32_t>(1000*(i+1)); }
    static int32_t offset(std::size_t i) { return static_cast<int32_t>(100*i); }

    bool pump_motors() {
        for (auto &motor:motors) {
            for (unsigned n=0;n<32;++n) {
                auto result=avatar_m_silkit_node_pump_once(&motor);
                if (result==AVATAR_M_SILKIT_ERROR) {
                    std::fprintf(stderr,"Motor %u receive/response failure at logical ms %u\n",
                        static_cast<unsigned>(motor.motor.node_id),static_cast<unsigned>(now));
                    return false;
                }
                if (result==AVATAR_M_SILKIT_IDLE) break;
            }
        }
        return true;
    }

    // Transport waits have bounded wall-clock time. Logical time is frozen
    // until tick(): this is protocol integration, NOT a latency benchmark.
    template<class Predicate>
    bool wait(Predicate predicate,bool poll_master=true) {
        const auto deadline=std::chrono::steady_clock::now()+3s;
        while (std::chrono::steady_clock::now()<deadline) {
            if (!pump_motors()) return false;
            if (poll_master && !joint_drive_velocity_poll(&port,now)) {
                std::fprintf(stderr,"Master poll failed at logical ms %u (SDO state %d, velocity fault %d)\n",
                    static_cast<unsigned>(now),static_cast<int>(canopen_master_sdo_state(&master)),
                    static_cast<int>(master.velocity_fault_latched));
                return false;
            }
            if (predicate()) return true;
            std::this_thread::sleep_for(1ms);
        }
        std::fprintf(stderr,"Transport predicate timeout at logical ms %u\n",
            static_cast<unsigned>(now));
        return false;
    }

    bool tick(uint32_t delta) {
        now+=delta;
        for (auto &motor:motors)
            if (avatar_m_silkit_node_tick_ms(&motor,delta)==AVATAR_M_SILKIT_ERROR) return false;
        return true;
    }

    bool sdo_complete() {
        if (!wait([&]{return canopen_master_sdo_state(&master)!=CANOPEN_MASTER_SDO_PENDING;}))
            return false;
        return canopen_master_sdo_state(&master)==CANOPEN_MASTER_SDO_COMPLETE;
    }

    bool configure() {
        if (!canopen_master_send_nmt_all(&master,CANOPEN_NMT_RESET_COMMUNICATION)) {
            std::fprintf(stderr,"NMT Reset Communication send rejected\n");
            return false;
        }
        if (!wait([&]{
            for (std::size_t i=0;i<axes;++i)
                if (!master.heartbeat_timestamp_valid[i] ||
                    master.drives[i].heartbeat_raw!=0) return false;
            return true;
        })) {
            std::fprintf(stderr,"Missing boot-up heartbeat after NMT Reset Communication\n");
            return false;
        }
        std::puts("[PASS] Six boot-up heartbeats received by production master");
        for (std::size_t i=0;i<axes;++i) {
            for (unsigned step=0;step<6;++step) {
                if (!canopen_master_begin_velocity_config_step(&master,i,position_period_ms,now) ||
                    !sdo_complete() ||
                    canopen_master_velocity_config_state(&master,i)!=
                        static_cast<CanopenVelocityConfigState>(step+1)) {
                    const auto *reply=canopen_master_sdo_response(&master);
                    std::fprintf(stderr,"Configuration failed axis %zu step %u (SDO state %d, progress %d, abort 0x%08x)\n",
                        i+1,step+1,static_cast<int>(canopen_master_sdo_state(&master)),
                        static_cast<int>(canopen_master_velocity_config_state(&master,i)),
                        static_cast<unsigned>(reply?reply->abort_code:0U));
                    return false;
                }
                canopen_master_sdo_clear(&master);
            }
        }
        return canopen_master_all_velocity_configured(&master) &&
               !master.drive_command_permission;
    }

    bool enable() {
        canopen_master_set_drive_permission(&master,true);
        if (!master.drive_command_permission) return false;
        // This is fixture orchestration, not a replacement production BOOT.
        constexpr uint16_t words[]={0x0006,0x0007,0x000F};
        constexpr uint16_t states[]={CIA402_STATE_READY_TO_SWITCH_ON,
            CIA402_STATE_SWITCHED_ON,CIA402_STATE_OPERATION_ENABLED};
        for (std::size_t i=0;i<axes;++i) {
            for (std::size_t j=0;j<3;++j) {
                if (!canopen_master_begin_write_controlword(&master,i,words[j],now) ||
                    !sdo_complete()) return false;
                canopen_master_sdo_clear(&master);
                if (!canopen_master_begin_read_statusword(&master,i,now) ||
                    !sdo_complete()) return false;
                const auto *reply=canopen_master_sdo_response(&master);
                if (!reply || reply->data_size!=2 ||
                    cia402_get_state(static_cast<uint16_t>(reply->value))!=states[j])
                    return false;
                canopen_master_sdo_clear(&master);
            }
        }
        if (!canopen_master_send_nmt_all(&master,CANOPEN_NMT_START)) return false;
        if (!wait([&]{
            for (const auto &m:motors)
                if (m.motor.nmt_state!=AVATAR_M_NMT_OPERATIONAL ||
                    !m.motor.consumer_heartbeat_seen) return false;
            return true;
        })) return false;
        if (!tick(1000)) return false;
        return wait([&]{
            if (!canopen_master_healthy(&master,now)) return false;
            for (std::size_t i=0;i<axes;++i) {
                JointDriveVelocityFeedback s{};
                if (!joint_drive_velocity_read_axis(&port,i,now,&s) ||
                    !s.position.fresh || !s.position.operation_enabled) return false;
            }
            return true;
        });
    }

    bool wait_velocity(const std::array<uint32_t,axes>& previous,
                       const std::array<int32_t,axes>& expected) {
        return wait([&]{
            for (std::size_t i=0;i<axes;++i) {
                JointDriveVelocityFeedback s{};
                if (!joint_drive_velocity_read_axis(&port,i,now,&s) ||
                    !s.velocity.fresh || s.velocity.sequence==previous[i] ||
                    std::abs(s.velocity.value-joint_speed(i,expected[i]))>1e-12)
                    return false;
            }
            return joint_drive_velocity_ready(&port,now);
        });
    }

    static double joint_speed(std::size_t i,int32_t raw) {
        return raw*two_pi*direction(i)/(60.0*gear(i));
    }

    bool sequences(std::array<uint32_t,axes>& seq) {
        for (std::size_t i=0;i<axes;++i) {
            JointDriveVelocityFeedback s{};
            if (!joint_drive_velocity_read_axis(&port,i,now,&s)) return false;
            seq[i]=s.velocity.sequence;
        }
        return true;
    }

    bool send(const std::array<int32_t,axes>& raw) {
        std::array<double,axes> si{};
        std::array<uint32_t,axes> previous{};
        if (!sequences(previous)) return false;
        for (std::size_t i=0;i<axes;++i) si[i]=joint_speed(i,raw[i]);
        return joint_drive_velocity_send(&port,si.data(),now) &&
               wait_velocity(previous,raw);
    }

    bool tick_and_receive_position(uint32_t elapsed) {
        std::array<uint32_t,axes> seq{};
        for (std::size_t i=0;i<axes;++i) {
            JointDriveVelocityFeedback s{};
            if (!joint_drive_velocity_read_axis(&port,i,now,&s)) return false;
            seq[i]=s.position.sequence;
        }
        const bool due=(now%position_period_ms+elapsed)>=position_period_ms;
        if (!tick(elapsed)) return false;
        return wait([&]{
            if (!due) return true;
            for (std::size_t i=0;i<axes;++i) {
                JointDriveVelocityFeedback s{};
                if (!joint_drive_velocity_read_axis(&port,i,now,&s) ||
                    !s.position.fresh || s.position.sequence==seq[i]) return false;
            }
            return true;
        });
    }
};

bool run() {
    Fixture f;
    REQUIRE(f.create(),"Real SIL Kit backend, six virtual nodes, production master and SI port");
    REQUIRE(f.configure(),"36 actual SDO configuration transactions verified over SIL Kit");
    REQUIRE(f.enable(),"Six CiA-402 enable sequences with actual statusword readback");
    std::array<uint32_t,axes> previous{};
    const std::array<int32_t,axes> zero{};
    REQUIRE(f.sequences(previous) && joint_drive_velocity_prime(&f.port,f.now) &&
            f.wait_velocity(previous,zero),"Zero prime receives six actual TPDO3 replies");
    REQUIRE(f.send(speeds),"Six signed SI commands traverse production master and SIL Kit");
    // 25 x 4 ms: 250 Hz reference command cadence, 100 Hz position events.
    // Re-send at every logical command period, preserving the same target.
    bool cyclic=true;
    for (unsigned cycle=0;cycle<25;++cycle) {
        if (!f.tick_and_receive_position(period_ms) || !f.send(speeds)) {
            cyclic=false; break;
        }
    }
    REQUIRE(cyclic,"25 consecutive 4 ms logical velocity cycles");
    bool positions_ok=true;
    for (std::size_t i=0;i<axes;++i) {
        JointDriveVelocityFeedback s{};
        const double expected_counts=Fixture::initial(i)+
            speeds[i]*AVATAR_M_MANUAL_UNITS_PER_MOTOR_REV/60.0*0.1;
        const double expected_q=(expected_counts-Fixture::offset(i))*two_pi*
            Fixture::direction(i)/(AVATAR_M_MANUAL_UNITS_PER_MOTOR_REV*Fixture::gear(i));
        const double one_count=two_pi/(AVATAR_M_MANUAL_UNITS_PER_MOTOR_REV*Fixture::gear(i));
        positions_ok=positions_ok && joint_drive_velocity_read_axis(&f.port,i,f.now,&s) &&
            s.position.fresh && s.velocity.fresh &&
            std::abs(s.position.value-expected_q)<=one_count+1e-12 &&
            std::abs(s.velocity.value-Fixture::joint_speed(i,speeds[i]))<1e-12 &&
            s.position.sequence>=11 && s.velocity.sequence>=27;
    }
    REQUIRE(positions_ok,"Integrated joint positions and velocities match independent ideal reference");
    REQUIRE(f.send(zero),"Zero velocity delivered through the same SI port");
    std::array<int32_t,axes> held{};
    for (std::size_t i=0;i<axes;++i) held[i]=f.motors[i].motor.actual_position;
    REQUIRE(f.tick_and_receive_position(10) && f.send(zero),"Stationary cyclic command and feedback");
    bool stationary=true;
    for (std::size_t i=0;i<axes;++i)
        stationary=stationary && f.motors[i].motor.actual_position==held[i] &&
            f.motors[i].motor.actual_speed==0;
    REQUIRE(stationary,"All six ideal motors hold position at zero speed");
    REQUIRE(f.send(speeds),"Start fresh moving cycle before deadline fault");
    REQUIRE(f.tick(timing.command_max_gap_ms+1),"Advance logical motor time beyond command deadline");
    REQUIRE(!joint_drive_velocity_poll(&f.port,f.now) && f.master.velocity_fault_latched &&
            !f.master.drive_command_permission,"Missed cyclic deadline latches fault");
    REQUIRE(f.wait([&]{
        for (const auto &m:f.motors)
            if (m.motor.active_target_speed!=0 || m.motor.actual_speed!=0 ||
                cia402_get_state(m.motor.statusword)!=CIA402_STATE_QUICK_STOP_ACTIVE)
                return false;
        return true;
    },false),"Actual quick-stop frames stop all six virtual drives");
    uint32_t pending=UINT32_MAX;
    REQUIRE(joint_drive_velocity_stop_pending(&f.port,&pending) && pending==0,
            "All stop requests accepted; simulated stop independently observed");
    canopen_master_set_drive_permission(&f.master,true);
    std::array<double,axes> command{};
    command.fill(0.1);
    REQUIRE(!joint_drive_velocity_send(&f.port,command.data(),f.now) &&
            !f.master.drive_command_permission,"Fault latch prevents motion restart");
    std::puts("V05.5 PRODUCTION MASTER / SI PORT / SIX-NODE SIL KIT: PASS");
    return true;
}
} // namespace

int main() { return run()?EXIT_SUCCESS:EXIT_FAILURE; }
