#ifndef D2D_PROFILE_H
#define D2D_PROFILE_H
#include <stdbool.h>
#include <stdint.h>
#define D2D_MAX_NODES 6
#define D2D_MAX_STEPS 6
typedef struct {uint16_t word,mask,expected;uint32_t settle_ms;} D2dStep;
typedef struct {
    uint8_t id;
    uint16_t initial_cw,initial_mask,initial_status,run_mask,run_status;
    uint16_t heartbeat_ms;
    uint32_t heartbeat_timeout_us;
    uint16_t sync_setting; /* actual 261C value, confirmed by 2A */
    uint8_t rpdo_type,tpdo_type;
    uint32_t serial; /* 1018:04, if available and verified */
    int32_t neutral_cmd,reference_feedback,lower_feedback,upper_feedback;
    int32_t lower_cmd,upper_cmd;
    uint32_t neutral_tolerance_raw,tracking_tolerance_raw;
    double command_counts_per_rad,feedback_counts_per_rad;
    double amplitude_rad,max_speed_rad_s,max_accel_rad_s2;
    unsigned enable_n,stop_n,disable_n;
    D2dStep enable[D2D_MAX_STEPS],stop[D2D_MAX_STEPS],disable[D2D_MAX_STEPS];
} D2dMotor;
typedef struct {
    bool approved; /* Set last, after actual 2A and earlier D-series gates. */
    bool pre_sync_feedback_verified,static_hold_verified,stop_without_sync_verified;
    bool cache_recovery_verified,no_controller_heartbeat_required,controller_heartbeat_verified;
    bool group_fixture_approved; /* D09/D10 only: independent guarded actuators */
    unsigned count,cycles,hold_cycles,move_cycles;
    uint32_t period_us,release_jitter_us,feedback_timeout_us,stop_budget_us;
    bool motion,full_trace;
    D2dMotor motor[D2D_MAX_NODES];
} D2dProfile;
/* Joint-specific single-axis profiles: columns D07, D08, D11, D12.
 * All entries intentionally locked. Populate only reviewed lab evidence.
 * Multi-actuator profiles are separately qualified. */
#define D2D_LOCKED_SINGLE { .approved=false,.count=1,.cycles=100,.full_trace=true }
static const volatile D2dProfile lab_single_profiles[6][4]={
    [0]={D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE},
    [1]={D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE},
    [2]={D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE},
    [3]={D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE},
    [4]={D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE},
    [5]={D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE,D2D_LOCKED_SINGLE}
};
#undef D2D_LOCKED_SINGLE
static const volatile D2dProfile lab_group_profiles[2]={
    [0]={.approved=false,.count=2,.cycles=100,.full_trace=true}, /* D09 */
    [1]={.approved=false,.count=3,.cycles=100,.full_trace=true}  /* D10 */
};
#endif
