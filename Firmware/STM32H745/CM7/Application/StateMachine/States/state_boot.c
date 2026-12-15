#include "state_boot.h"

#include "../../ServoDrive/CiA402/cia402.h"
#include "../../../../../../ServoDrive/AvatarM/avatar_m_observed_contract.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define BOOT_HEARTBEAT_TIMEOUT_MS           300U
#define BOOT_PHASE_TIMEOUT_MS               3000U
#define BOOT_CYCLIC_RESPONSE_TIMEOUT_MS     100U
#define BOOT_DRIVE_ENABLE_MAX_ATTEMPTS      20U
#define BOOT_STABILITY_REQUIRED_CYCLES      20U
/* Conservative raw encoder stability guard, not a calibrated physical limit. */
#define BOOT_NEUTRAL_DRIFT_COUNTS            2LL

static bool boot_near_raw(uint32_t raw, int32_t reference)
{
    int32_t position;
    memcpy(&position, &raw, sizeof(position));
    int64_t delta=(int64_t)position-(int64_t)reference;
    return delta>=-BOOT_NEUTRAL_DRIFT_COUNTS && delta<=BOOT_NEUTRAL_DRIFT_COUNTS;
}

static bool boot_disabled_state(uint16_t state)
{
    return state==CIA402_STATE_SWITCH_ON_DISABLED ||
           state==CIA402_STATE_READY_TO_SWITCH_ON || state==CIA402_STATE_SWITCHED_ON;
}

typedef enum
{
    BOOT_SDO_WAITING = 0,
    BOOT_SDO_DONE,
    BOOT_SDO_FAILED
} BootSdoPollResult;

static void boot_advance(
    BootState *boot,
    BootPhase next_phase,
    uint32_t now_ms
)
{
    boot->phase = next_phase;
    boot->axis_index = 0U;
    boot->identity_subindex = 1U;
    boot->startup_check_index = 0U;
    boot->transaction_started = false;
    boot->stable_cycles = 0U;
    boot->phase_started_ms = now_ms;
}

static StateStepResult boot_fail(
    BootState *boot,
    BootError error,
    int failed_axis
)
{
    boot->error = error;
    boot->failed_axis = failed_axis;
    boot->phase = BOOT_PHASE_FAILED;
    return STATE_STEP_FAILED;
}

static bool phase_timed_out(
    const BootState *boot,
    uint32_t now_ms
)
{
    return
        (uint32_t)(now_ms - boot->phase_started_ms) >=
        BOOT_PHASE_TIMEOUT_MS;
}

static BootSdoPollResult collect_sdo(
    BootState *boot,
    const DriveCommissioningPort *commissioning,
    bool expect_read,
    uint8_t expected_size,
    uint32_t *value
)
{
    const DriveOperationResult result =
        drive_commissioning_port_result(commissioning);

    if (result.status == DRIVE_OPERATION_PENDING)
        return BOOT_SDO_WAITING;

    if (result.status == DRIVE_OPERATION_COMPLETE)
    {
        if (!result.has_response ||
            (expect_read &&
             (!result.is_read || result.data_size != expected_size)) ||
            (!expect_read && !result.is_write_ok))
            return BOOT_SDO_FAILED;

        if (expect_read && value != NULL)
            *value = result.value;

        drive_commissioning_port_clear(commissioning);
        boot->transaction_started = false;
        return BOOT_SDO_DONE;
    }

    if (result.status == DRIVE_OPERATION_ABORT)
        printf("BOOT: SDO abort 0x%08lX\n",
               (unsigned long)result.abort_code);

    return BOOT_SDO_FAILED;
}

void state_boot_enter(
    BootState *boot
)
{
    if (boot == NULL)
    {
        return;
    }

    memset(boot, 0, sizeof(*boot));

    boot->phase = BOOT_PHASE_INIT;
    boot->error = BOOT_ERROR_NONE;
    boot->enable_stage = BOOT_ENABLE_READ_STATUS;
    boot->identity_subindex = 1U;
}

StateStepResult state_boot_step(
    BootState *boot,
    const DriveCommissioningPort *commissioning,
    const JointDrivePort *drive_port,
    uint32_t now_ms
)
{
    if (
        boot == NULL ||
        !drive_commissioning_port_valid(commissioning) ||
        !commissioning->is_initialized(commissioning->context) ||
        drive_port == NULL
    )
    {
        if (boot != NULL)
        {
            return boot_fail(
                boot,
                BOOT_ERROR_MASTER_INIT,
                0
            );
        }

        return STATE_STEP_FAILED;
    }

    /* Preserve the original distinction between an uninitialized
     * coordinator and an incorrect six-axis node layout. */
    if (boot->phase == BOOT_PHASE_INIT &&
        !commissioning->is_configured(commissioning->context))
        return boot_fail(boot, BOOT_ERROR_NODE_COUNT, 0);

    if (!joint_drive_port_valid(drive_port))
        return boot_fail(boot, BOOT_ERROR_MASTER_INIT, 0);

    if (!joint_drive_port_poll(drive_port, now_ms))
    {
        return boot_fail(
            boot,
            BOOT_ERROR_SDO,
            boot->axis_index < JOINT_DRIVE_AXES
                ? (int)boot->axis_index + 1
                : 0
        );
    }

    if (commissioning->commissioning_hold &&
        boot->phase!=BOOT_PHASE_INIT && boot->phase!=BOOT_PHASE_WAIT_AVATAR_PREOP &&
        boot->phase!=BOOT_PHASE_FAILED &&
        !commissioning->all_preop_fresh(commissioning->context,now_ms))
        return boot_fail(boot,BOOT_ERROR_HEARTBEAT_TIMEOUT,0);
    /* The physical hold is a separate permission boundary, not a mode
     * capability exception. A stale/incorrect phase cannot enter an
     * actuation-capable commissioning path. */
    if (commissioning->commissioning_hold) {
        boot->drive_enable_authorized=false;
        boot->neutral_targets_verified=false;
        switch (boot->phase) {
            case BOOT_PHASE_INIT:
            case BOOT_PHASE_WAIT_AVATAR_PREOP:
            case BOOT_PHASE_VERIFY_IDENTITIES:
            case BOOT_PHASE_VERIFY_HEARTBEAT_CONSUMER:
            case BOOT_PHASE_VERIFY_REQUESTED_MODE:
            case BOOT_PHASE_VERIFY_STARTUP_CONFIGURATION:
            case BOOT_PHASE_OBSERVE_AVATAR_REFERENCE:
            case BOOT_PHASE_FAILED:
                break;
            default:
                return boot_fail(boot, BOOT_ERROR_SAFETY, 0);
        }
    }
    switch (boot->phase)
    {
        case BOOT_PHASE_INIT:
        {
            if (!commissioning->is_configured(commissioning->context))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_NODE_COUNT,
                    0
                );
            }

            drive_commissioning_port_reset_runtime(
                commissioning, BOOT_HEARTBEAT_TIMEOUT_MS);

            boot_advance(
                boot,
                commissioning->commissioning_hold ? BOOT_PHASE_WAIT_AVATAR_PREOP :
                    BOOT_PHASE_RESET_COMMUNICATION,
                now_ms
            );

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_WAIT_AVATAR_PREOP:
        {
            /* Read-only path: an existing healthy PRE-OP checkpoint must
             * be independently established. Never recover HB04 or reset
             * remote drives merely to obtain a reference. */
            if(commissioning->all_preop_fresh(commissioning->context,now_ms)){
                boot_advance(boot,BOOT_PHASE_VERIFY_IDENTITIES,now_ms);
                return STATE_STEP_RUNNING;
            }
            if(phase_timed_out(boot,now_ms))
                return boot_fail(boot,BOOT_ERROR_HEARTBEAT_TIMEOUT,0);
            return STATE_STEP_RUNNING;
        }
        case BOOT_PHASE_RESET_COMMUNICATION:
        {
            if (!drive_commissioning_port_network_command(
                    commissioning, DRIVE_NETWORK_RESET_COMMUNICATION))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_RESET_COMMUNICATION,
                    0
                );
            }

            boot_advance(
                boot,
                BOOT_PHASE_WAIT_BOOTUP,
                now_ms
            );

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_WAIT_BOOTUP:
        {
            if (drive_commissioning_port_all_heartbeat_state(
                    commissioning, DRIVE_NODE_BOOTUP))
            {
                boot_advance(
                    boot,
                    BOOT_PHASE_VERIFY_IDENTITIES,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (phase_timed_out(boot, now_ms))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_BOOTUP_TIMEOUT,
                    0
                );
            }

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_VERIFY_IDENTITIES:
        {
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(
                    boot,
                    commissioning->commissioning_hold ? BOOT_PHASE_VERIFY_HEARTBEAT_CONSUMER :
                        BOOT_PHASE_CONFIGURE_HEARTBEAT,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (!boot->transaction_started)
            {
                if (!drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_READ_IDENTITY, boot->axis_index, boot->identity_subindex, now_ms))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_NODE_IDENTITY,
                        (int)boot->axis_index + 1
                    );
                }

                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }

            uint32_t value = 0U;

            const BootSdoPollResult sdo =
                collect_sdo(
                    boot,
                    commissioning,
                    true,
                    4U,
                    &value
                );

            if (sdo == BOOT_SDO_WAITING)
            {
                return STATE_STEP_RUNNING;
            }

            if (sdo == BOOT_SDO_FAILED)
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_NODE_IDENTITY,
                    (int)boot->axis_index + 1
                );
            }

            if (
                boot->identity_subindex == 1U &&
                value != (uint32_t)commissioning->expected_vendor_id
            )
            {
                printf(
                    "BOOT: Node %u vendor mismatch. "
                    "Expected=0x%08lX Actual=0x%08lX\n",
                    (unsigned)boot->axis_index + 1U,
                    (unsigned long)commissioning->expected_vendor_id,
                    (unsigned long)value
                );

                return boot_fail(
                    boot,
                    BOOT_ERROR_NODE_IDENTITY,
                    (int)boot->axis_index + 1
                );
            }

            if (
                boot->identity_subindex == 2U &&
                value != (uint32_t)commissioning->expected_product_code
            )
            {
                printf(
                    "BOOT: Node %u product mismatch. "
                    "Expected=0x%08lX Actual=0x%08lX\n",
                    (unsigned)boot->axis_index + 1U,
                    (unsigned long)commissioning->expected_product_code,
                    (unsigned long)value
                );

                return boot_fail(
                    boot,
                    BOOT_ERROR_NODE_IDENTITY,
                    (int)boot->axis_index + 1
                );
            }

            if (boot->identity_subindex == 1U)
            {
                boot->identity_subindex = 2U;
            }
            else
            {
                boot->identity_subindex = 1U;
                boot->axis_index++;
            }

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_CONFIGURE_HEARTBEAT:
        {
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(
                    boot,
                    BOOT_PHASE_CONFIGURE_HEARTBEAT_CONSUMER,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (!boot->transaction_started)
            {
                if (!drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_SET_HEARTBEAT_PERIOD, boot->axis_index, commissioning->required_heartbeat_period_ms, now_ms))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_HEARTBEAT_CONFIGURATION,
                        (int)boot->axis_index + 1
                    );
                }

                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }

            const BootSdoPollResult sdo =
                collect_sdo(
                    boot,
                    commissioning,
                    false,
                    0U,
                    NULL
                );

            if (sdo == BOOT_SDO_WAITING)
            {
                return STATE_STEP_RUNNING;
            }

            if (sdo == BOOT_SDO_FAILED)
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_HEARTBEAT_CONFIGURATION,
                    (int)boot->axis_index + 1
                );
            }

            boot->axis_index++;
            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_CONFIGURE_HEARTBEAT_CONSUMER:
        case BOOT_PHASE_VERIFY_HEARTBEAT_CONSUMER:
        {
            const bool verify =
                boot->phase == BOOT_PHASE_VERIFY_HEARTBEAT_CONSUMER;
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(boot,
                    verify ? (commissioning->commissioning_hold ? BOOT_PHASE_VERIFY_REQUESTED_MODE :
                              BOOT_PHASE_CONFIGURE_INTERPOLATION_MODE)
                           : BOOT_PHASE_VERIFY_HEARTBEAT_CONSUMER,
                    now_ms);
                return STATE_STEP_RUNNING;
            }
            if (!boot->transaction_started)
            {
                const bool sent = verify
                    ? drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_READ_HEARTBEAT_CONSUMER,
                        boot->axis_index, 0U, now_ms)
                    : drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_SET_HEARTBEAT_CONSUMER,
                        boot->axis_index, 0U, now_ms);
                if (!sent)
                    return boot_fail(boot, BOOT_ERROR_HEARTBEAT_CONFIGURATION,
                                     (int)boot->axis_index + 1);
                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }
            uint32_t readback = 0U;
            const BootSdoPollResult result =
                collect_sdo(
                    boot,
                    commissioning, verify, verify ? 4U : 0U,
                            verify ? &readback : NULL);
            if (result == BOOT_SDO_WAITING) return STATE_STEP_RUNNING;
            if (result != BOOT_SDO_DONE ||
                (verify && readback != commissioning->expected_heartbeat_consumer))
                return boot_fail(boot, BOOT_ERROR_HEARTBEAT_CONFIGURATION,
                                 (int)boot->axis_index + 1);
            boot->axis_index++;
            return STATE_STEP_RUNNING;
        }

        /* Configure only the confirmed volatile RPDO4 type. Do not rewrite
         * PDO maps or save parameters: mismatched maps fail commissioning. */
        case BOOT_PHASE_CONFIGURE_RPDO4:
        case BOOT_PHASE_VERIFY_STARTUP_CONFIGURATION:
        {
            const bool verify = boot->phase == BOOT_PHASE_VERIFY_STARTUP_CONFIGURATION;
            if (boot->axis_index >= JOINT_DRIVE_AXES) {
                boot_advance(boot, verify ? (commissioning->commissioning_hold ?
                            BOOT_PHASE_OBSERVE_AVATAR_REFERENCE : BOOT_PHASE_REQUEST_OPERATIONAL)
                                         : BOOT_PHASE_VERIFY_STARTUP_CONFIGURATION, now_ms);
                return STATE_STEP_RUNNING;
            }
            uint8_t width = 0U;
            uint32_t expected = 0U;
            if (verify && !commissioning->startup_requirement(commissioning->context,
                    boot->axis_index, boot->startup_check_index, &width, &expected))
                return boot_fail(boot, BOOT_ERROR_STARTUP_CONFIGURATION,
                                 (int)boot->axis_index + 1);
            if (!boot->transaction_started) {
                if (!drive_commissioning_port_begin(commissioning,
                        verify ? DRIVE_COMMISSION_READ_STARTUP_CHECK
                               : DRIVE_COMMISSION_SET_RPDO4_SYNCHRONOUS,
                        boot->axis_index, verify ? boot->startup_check_index : 0U, now_ms))
                    return boot_fail(boot, BOOT_ERROR_STARTUP_CONFIGURATION,
                                     (int)boot->axis_index + 1);
                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }
            uint32_t actual = 0U;
            const BootSdoPollResult sdo = collect_sdo(boot, commissioning,
                                                    verify, width, &actual);
            if (sdo == BOOT_SDO_WAITING) return STATE_STEP_RUNNING;
            if (sdo != BOOT_SDO_DONE || (verify && actual != expected)) {
                printf("BOOT: startup configuration node=%u check=%u expected=0x%08lX actual=0x%08lX\n",
                       (unsigned)boot->axis_index + 1U, (unsigned)boot->startup_check_index,
                       (unsigned long)expected, (unsigned long)actual);
                return boot_fail(boot, BOOT_ERROR_STARTUP_CONFIGURATION,
                                 (int)boot->axis_index + 1);
            }
            if (!verify || ++boot->startup_check_index == commissioning->startup_check_count) {
                boot->startup_check_index = 0U;
                ++boot->axis_index;
            }
            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_CONFIGURE_INTERPOLATION_MODE:
        {
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(
                    boot,
                    BOOT_PHASE_VERIFY_REQUESTED_MODE,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (!boot->transaction_started)
            {
                if (!drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_SET_INTERPOLATION_MODE, boot->axis_index, 0U, now_ms))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_MODE_CONFIGURATION,
                        (int)boot->axis_index + 1
                    );
                }

                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }

            const BootSdoPollResult sdo =
                collect_sdo(
                    boot,
                    commissioning,
                    false,
                    0U,
                    NULL
                );

            if (sdo == BOOT_SDO_WAITING)
            {
                return STATE_STEP_RUNNING;
            }

            if (sdo == BOOT_SDO_FAILED)
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_MODE_CONFIGURATION,
                    (int)boot->axis_index + 1
                );
            }

            boot->axis_index++;
            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_VERIFY_REQUESTED_MODE:
        case BOOT_PHASE_VERIFY_INTERPOLATION_MODE:
        {
            /* Requested mode is not independent evidence of the active mode. */
            const bool requested = boot->phase == BOOT_PHASE_VERIFY_REQUESTED_MODE;
            const BootError error = requested ? BOOT_ERROR_REQUESTED_MODE
                                              : BOOT_ERROR_MODE_VERIFICATION;
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(
                    boot,
                    commissioning->commissioning_hold ? BOOT_PHASE_VERIFY_STARTUP_CONFIGURATION :
                        (requested && !commissioning->mode_display_unavailable
                              ? BOOT_PHASE_VERIFY_INTERPOLATION_MODE
                              : BOOT_PHASE_CONFIGURE_RPDO4),
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (!boot->transaction_started)
            {
                if (!drive_commissioning_port_begin(commissioning,
                        requested ? DRIVE_COMMISSION_READ_REQUESTED_MODE
                                  : DRIVE_COMMISSION_READ_MODE_DISPLAY,
                        boot->axis_index, 0U, now_ms))
                {
                    return boot_fail(
                        boot,
                        error,
                        (int)boot->axis_index + 1
                    );
                }

                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }

            uint32_t value = 0U;

            const BootSdoPollResult sdo =
                collect_sdo(
                    boot,
                    commissioning,
                    true,
                    1U,
                    &value
                );

            if (sdo == BOOT_SDO_WAITING)
            {
                return STATE_STEP_RUNNING;
            }

            if (
                sdo == BOOT_SDO_FAILED ||
                value != (uint32_t)commissioning->expected_mode_display
            )
            {
                printf("BOOT: %s verification failed axis=%u value=%lu\n",
                       requested ? "requested mode" : "active mode display",
                       (unsigned)boot->axis_index + 1U,
                       (unsigned long)value);
                return boot_fail(
                    boot,
                    error,
                    (int)boot->axis_index + 1
                );
            }

            boot->axis_index++;
            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_OBSERVE_AVATAR_REFERENCE:
        {
            /* S01-S03 in the actual BOOT state machine, observation only.
             * No target write, disable command or heartbeat recovery here.
             * S04 and later actuation-capable commissioning remain blocked. */
            static const uint16_t indices[]={0x6040U,0x6041U,0x260EU,0x261CU,
                0x2613U,0x607AU,0x6060U,0x606CU,0x6064U};
            static const uint8_t widths[]={2U,2U,2U,2U,2U,4U,1U,2U,4U};
            if(!commissioning->commissioning_hold)
                return boot_fail(boot,BOOT_ERROR_SAFETY,0);
            if(boot->axis_index>=JOINT_DRIVE_AXES){
                printf("BOOT: candidate references observed; physical commissioning hold retained\n");
                return boot_fail(boot,BOOT_ERROR_COMMISSIONING_HOLD,0);
            }
            if(phase_timed_out(boot,now_ms))
                return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
            AvatarMReferenceObservation *o=&boot->reference_observation;
            AvatarMObservedSnapshot *s=&boot->observation;
            unsigned field=boot->observation_field;
            if(field>=sizeof indices/sizeof indices[0])
                return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
            if(!field && !boot->transaction_started && o->state==AVATAR_M_REFERENCE_SETTLING){
                if((uint32_t)(now_ms-o->started_ms)>=2500U)
                    return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
                if(o->samples && (uint32_t)(now_ms-o->last_sample_ms)<80U)
                    return STATE_STEP_RUNNING;
            }
            if(!boot->transaction_started){
                if(!drive_commissioning_port_begin(commissioning,
                    DRIVE_COMMISSION_READ_AVATAR_OBSERVATION,boot->axis_index,indices[field],now_ms))
                    return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
                boot->transaction_started=true;
                return STATE_STEP_RUNNING;
            }
            uint32_t raw=0U;
            BootSdoPollResult r=collect_sdo(boot,commissioning,true,widths[field],&raw);
            if(r==BOOT_SDO_WAITING)return STATE_STEP_RUNNING;
            if(r!=BOOT_SDO_DONE)
                return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
            switch(field){
                case 0:s->cw=(uint16_t)raw;break;
                case 1:s->sw=(uint16_t)raw;break;
                case 2:s->alarm=(uint16_t)raw;break;
                case 3:s->sync_control=(uint16_t)raw;break;
                case 4:s->pwm=(uint16_t)raw;break;
                case 5:s->target=raw;break;
                case 6:s->requested_mode=(uint8_t)raw;break;
                case 7:s->velocity=(uint16_t)raw;break;
                case 8:s->actual=raw;break;
                default:break;
            }
            if(++boot->observation_field<sizeof indices/sizeof indices[0])
                return STATE_STEP_RUNNING;
            boot->observation_field=0U;
            s->heartbeat=0x7FU; /* all_preop_fresh checked on every step */
            if(o->state==AVATAR_M_REFERENCE_INVALID){
                /* First complete disabled edge is not a settling sample. */
                if(!avatar_m_reference_begin(o,s,true,now_ms))
                    return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
                return STATE_STEP_RUNNING;
            }
            AvatarMReferenceState st=avatar_m_reference_sample(o,s,true,now_ms);
            if(st==AVATAR_M_REFERENCE_REJECTED)
                return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
            if(st==AVATAR_M_REFERENCE_OBSERVED){
                boot->observed_reference_raw[boot->axis_index]=o->reference_raw;
                boot->observed_reference_mask|=(uint8_t)(1U<<boot->axis_index);
                printf("BOOT: observed disabled reference axis=%u raw=%08lX\n",
                    (unsigned)boot->axis_index+1U,(unsigned long)o->reference_raw);
                ++boot->axis_index;
                *o=(AvatarMReferenceObservation){0};
                *s=(AvatarMObservedSnapshot){0};
                boot->phase_started_ms=now_ms;
            }
            return STATE_STEP_RUNNING;
        }
        case BOOT_PHASE_REQUEST_OPERATIONAL:
        {
            /* An unavailable display is a known capability, not a timeout
             * or proof of mode activation. Complete PRE-OP configuration
             * readback, then deny motion commissioning until independently
             * validated vendor-specific mode evidence is implemented. */
            if (commissioning->mode_display_unavailable)
            {
                printf("BOOT: mode display unavailable; requested mode verified only; active mode qualification required\n");
                return boot_fail(boot, BOOT_ERROR_MODE_VERIFICATION, 0);
            }
            if (!drive_commissioning_port_network_command(
                    commissioning, DRIVE_NETWORK_START))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_OPERATIONAL,
                    0
                );
            }

            boot_advance(
                boot,
                BOOT_PHASE_WAIT_OPERATIONAL_HEARTBEAT,
                now_ms
            );

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_WAIT_OPERATIONAL_HEARTBEAT:
        {
            if (drive_commissioning_port_all_heartbeat_state(
                    commissioning, DRIVE_NODE_OPERATIONAL))
            {
                boot_advance(
                    boot,
                    BOOT_PHASE_PRE_ENABLE_STATUS,
                    now_ms
                );
                boot->preenable_status_checked = false;
                boot->drive_enable_authorized = false;
                return STATE_STEP_RUNNING;
            }

            if (phase_timed_out(boot, now_ms))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_HEARTBEAT_TIMEOUT,
                    0
                );
            }

            return STATE_STEP_RUNNING;
        }

        /* Read the actual 6041h statusword for EVERY axis before the operator
         * approval window opens. An already-enabled axis after MCU reset is
         * a commissioning fault, not evidence of safe readiness. */
        case BOOT_PHASE_PRE_ENABLE_STATUS:
        {
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot->preenable_status_checked = true;
                boot_advance(boot, BOOT_PHASE_WAIT_AUTHORIZATION, now_ms);
                return STATE_STEP_RUNNING;
            }
            if (!boot->transaction_started)
            {
                if (!drive_commissioning_port_begin(commissioning,
                    DRIVE_COMMISSION_READ_STATUSWORD, boot->axis_index, 0U,
                    now_ms))
                    return boot_fail(boot, BOOT_ERROR_DRIVE_STATE,
                                     (int)boot->axis_index + 1);
                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }
            uint32_t raw_statusword = 0U;
            const BootSdoPollResult result = collect_sdo(
                boot, commissioning, true, 2U, &raw_statusword);
            if (result == BOOT_SDO_WAITING) return STATE_STEP_RUNNING;
            if (result != BOOT_SDO_DONE)
                return boot_fail(boot, BOOT_ERROR_DRIVE_STATE,
                                 (int)boot->axis_index + 1);
            const uint16_t drive_state = cia402_get_state(
                (uint16_t)raw_statusword);
            /* Noncanonical AVATAR observations (e.g. 0414/0434) are
             * not independently verified disabled states. Never open the
             * authorization window for unknown or already enabled states. */
            if (!boot_disabled_state(drive_state)) {
                printf("BOOT: pre-enable state rejected axis=%u sw=0x%04X\n",
                       (unsigned)boot->axis_index + 1U, (unsigned)raw_statusword);
                if (avatar_m_observed_status_pattern((uint16_t)raw_statusword))
                    printf("BOOT: observed AVATAR raw pattern is not production authorization\n");
                return boot_fail(boot, BOOT_ERROR_DRIVE_STATE,
                                 (int)boot->axis_index + 1);
            }
            boot->axis_index++;
            return STATE_STEP_RUNNING;
        }

        /* Intentional non-timed wait: time passing never grants authorization.
         * Safety/board evidence is observed every Supervisor cycle. */
        case BOOT_PHASE_WAIT_AUTHORIZATION:
        {
            if (!boot->preenable_status_checked)
                return boot_fail(boot, BOOT_ERROR_SAFETY, 0);
            if (!drive_commissioning_port_all_heartbeat_state(
                    commissioning, DRIVE_NODE_OPERATIONAL))
                return boot_fail(boot, BOOT_ERROR_HEARTBEAT_TIMEOUT, 0);
            if (!boot->drive_enable_authorized)
                return STATE_STEP_RUNNING;
            boot_advance(boot, BOOT_PHASE_PREPARE_NEUTRAL_TARGETS, now_ms);
            boot->neutral_stage = 0U;
            boot->neutral_targets_verified = false;
            return STATE_STEP_RUNNING;
        }

        /* All axes must have a verified fresh neutral cache before ANY
         * enable controlword. Authorization is required even for this write. */
        case BOOT_PHASE_PREPARE_NEUTRAL_TARGETS:
        {
            if (!boot->drive_enable_authorized || !boot->preenable_status_checked)
                return boot_fail(boot, BOOT_ERROR_SAFETY, 0);
            if (!drive_commissioning_port_all_heartbeat_state(commissioning, DRIVE_NODE_OPERATIONAL))
                return boot_fail(boot, BOOT_ERROR_HEARTBEAT_TIMEOUT, 0);
            if (phase_timed_out(boot, now_ms))
                return boot_fail(boot, BOOT_ERROR_NEUTRAL_TARGET, (int)boot->axis_index+1);
            if (boot->axis_index >= JOINT_DRIVE_AXES) {
                boot->neutral_targets_verified = true;
                boot_advance(boot, BOOT_PHASE_ENABLE_DRIVES, now_ms);
                boot->enable_stage = BOOT_ENABLE_READ_STATUS;
                boot->drive_enable_attempts = 0U;
                return STATE_STEP_RUNNING;
            }
            static const DriveCommissionOperation operations[]={
                DRIVE_COMMISSION_READ_STATUSWORD, DRIVE_COMMISSION_READ_ACTUAL_POSITION,
                DRIVE_COMMISSION_WRITE_NEUTRAL_TARGET, DRIVE_COMMISSION_READ_TARGET_POSITION,
                DRIVE_COMMISSION_READ_ACTUAL_POSITION, DRIVE_COMMISSION_READ_STATUSWORD
            };
            if (boot->neutral_stage >= sizeof(operations)/sizeof(operations[0]))
                return boot_fail(boot, BOOT_ERROR_NEUTRAL_TARGET, (int)boot->axis_index+1);
            const unsigned stage=boot->neutral_stage;
            const bool write=stage==2U;
            const bool status=stage==0U||stage==5U;
            uint32_t expected=0U;
            memcpy(&expected,&boot->hold_position[boot->axis_index],sizeof(expected));
            if (!boot->transaction_started) {
                if (!drive_commissioning_port_begin(commissioning, operations[stage],
                        boot->axis_index, write?expected:0U, now_ms))
                    return boot_fail(boot, BOOT_ERROR_NEUTRAL_TARGET, (int)boot->axis_index+1);
                boot->transaction_started=true;
                return STATE_STEP_RUNNING;
            }
            uint32_t raw=0U;
            const BootSdoPollResult result=collect_sdo(boot,commissioning,!write,status?2U:4U,&raw);
            if(result==BOOT_SDO_WAITING)return STATE_STEP_RUNNING;
            if(result!=BOOT_SDO_DONE)
                return boot_fail(boot, BOOT_ERROR_NEUTRAL_TARGET, (int)boot->axis_index+1);
            if(status){
                const uint16_t state=cia402_get_state((uint16_t)raw);
                if(cia402_is_fault(state))return boot_fail(boot,BOOT_ERROR_DRIVE_FAULT,(int)boot->axis_index+1);
                if(cia402_is_quick_stop(state))return boot_fail(boot,BOOT_ERROR_DRIVE_QUICK_STOP,(int)boot->axis_index+1);
                if(!boot_disabled_state(state))return boot_fail(boot,BOOT_ERROR_DRIVE_STATE,(int)boot->axis_index+1);
            }else if(stage==1U){
                memcpy(&boot->hold_position[boot->axis_index],&raw,sizeof(raw));
            }else if((stage==3U&&raw!=expected)||
                     (stage==4U&&!boot_near_raw(raw,boot->hold_position[boot->axis_index]))) {
                return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
            }
            if(++boot->neutral_stage==6U){boot->neutral_stage=0U;++boot->axis_index;}
            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_ENABLE_DRIVES:
        {
            if (!boot->drive_enable_authorized || !boot->neutral_targets_verified)
                return boot_fail(boot, BOOT_ERROR_SAFETY, 0);
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(
                    boot,
                    BOOT_PHASE_READ_POSITION_FEEDBACK,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (boot->enable_stage == BOOT_ENABLE_READ_STATUS)
            {
                if (!boot->transaction_started)
                {
                    if (!drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_READ_STATUSWORD, boot->axis_index, 0U, now_ms))
                    {
                        return boot_fail(
                            boot,
                            BOOT_ERROR_DRIVE_ENABLE,
                            (int)boot->axis_index + 1
                        );
                    }

                    boot->transaction_started = true;
                    return STATE_STEP_RUNNING;
                }

                uint32_t raw_statusword = 0U;

                const BootSdoPollResult sdo =
                    collect_sdo(
                    boot,
                    commissioning,
                        true,
                        2U,
                        &raw_statusword
                    );

                if (sdo == BOOT_SDO_WAITING)
                {
                    return STATE_STEP_RUNNING;
                }

                if (sdo == BOOT_SDO_FAILED)
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_DRIVE_ENABLE,
                        (int)boot->axis_index + 1
                    );
                }

                const uint16_t drive_state =
                    cia402_get_state(
                        (uint16_t)raw_statusword
                    );

                if (cia402_is_fault(drive_state))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_DRIVE_FAULT,
                        (int)boot->axis_index + 1
                    );
                }

                if (cia402_is_quick_stop(drive_state))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_DRIVE_QUICK_STOP,
                        (int)boot->axis_index + 1
                    );
                }

                if (drive_state == CIA402_STATE_OPERATION_ENABLED)
                {
                    /* F04: J2 reported 0437 after 0007. Do not silently
                     * promote a switch-on command into an enable command,
                     * or accept an already-enabled drive on restart. */
                    if (boot->drive_enable_attempts == 0U ||
                        boot->pending_controlword != CIA402_CONTROLWORD_ENABLE_OPERATION) {
                        printf("BOOT: unexpected enabled state axis=%u cw=0x%04X sw=0x%04X\n",
                               (unsigned)boot->axis_index + 1U,
                               (unsigned)boot->pending_controlword,
                               (unsigned)raw_statusword);
                        return boot_fail(boot, BOOT_ERROR_DRIVE_STATE, (int)boot->axis_index+1);
                    }
                    boot->axis_index++;
                    boot->drive_enable_attempts = 0U;
                    boot->pending_controlword = 0U;
                    return STATE_STEP_RUNNING;
                }

                if (!cia402_get_enable_controlword(
                        drive_state,
                        &boot->pending_controlword))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_DRIVE_STATE,
                        (int)boot->axis_index + 1
                    );
                }

                boot->enable_stage = boot->drive_enable_attempts==0U ?
                    BOOT_ENABLE_VERIFY_NEUTRAL_POSITION : BOOT_ENABLE_WRITE_CONTROLWORD;

                return STATE_STEP_RUNNING;
            }

            if (boot->enable_stage == BOOT_ENABLE_VERIFY_NEUTRAL_POSITION) {
                if (!boot->transaction_started) {
                    if (!drive_commissioning_port_begin(commissioning,DRIVE_COMMISSION_READ_ACTUAL_POSITION,
                            boot->axis_index,0U,now_ms))
                        return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
                    boot->transaction_started=true;
                    return STATE_STEP_RUNNING;
                }
                uint32_t raw=0U;
                const BootSdoPollResult result=collect_sdo(boot,commissioning,true,4U,&raw);
                if(result==BOOT_SDO_WAITING)return STATE_STEP_RUNNING;
                if(result!=BOOT_SDO_DONE||!boot_near_raw(raw,boot->hold_position[boot->axis_index]))
                    return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);
                boot->enable_stage=BOOT_ENABLE_WRITE_CONTROLWORD;
                return STATE_STEP_RUNNING;
            }

            if (!boot->transaction_started)
            {
                /* Recheck immediately before the hazardous SDO submission. */
                if (!boot->drive_enable_authorized)
                    return boot_fail(boot, BOOT_ERROR_SAFETY, 0);
                if (!drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_WRITE_CONTROLWORD, boot->axis_index, boot->pending_controlword, now_ms))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_DRIVE_ENABLE,
                        (int)boot->axis_index + 1
                    );
                }

                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }

            const BootSdoPollResult sdo =
                collect_sdo(
                    boot,
                    commissioning,
                    false,
                    0U,
                    NULL
                );

            if (sdo == BOOT_SDO_WAITING)
            {
                return STATE_STEP_RUNNING;
            }

            if (sdo == BOOT_SDO_FAILED)
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_DRIVE_ENABLE,
                    (int)boot->axis_index + 1
                );
            }

            boot->drive_enable_attempts++;

            if (
                boot->drive_enable_attempts >
                BOOT_DRIVE_ENABLE_MAX_ATTEMPTS
            )
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_DRIVE_ENABLE,
                    (int)boot->axis_index + 1
                );
            }

            boot->enable_stage =
                BOOT_ENABLE_READ_STATUS;

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_READ_POSITION_FEEDBACK:
        {
            if (boot->axis_index >= JOINT_DRIVE_AXES)
            {
                boot_advance(
                    boot,
                    BOOT_PHASE_INITIAL_PDO_EXCHANGE,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            if (!boot->transaction_started)
            {
                if (!drive_commissioning_port_begin(commissioning,
                        DRIVE_COMMISSION_READ_ACTUAL_POSITION, boot->axis_index, 0U, now_ms))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_POSITION_FEEDBACK,
                        (int)boot->axis_index + 1
                    );
                }

                boot->transaction_started = true;
                return STATE_STEP_RUNNING;
            }

            uint32_t raw_position = 0U;

            const BootSdoPollResult sdo =
                collect_sdo(
                    boot,
                    commissioning,
                    true,
                    4U,
                    &raw_position
                );

            if (sdo == BOOT_SDO_WAITING)
            {
                return STATE_STEP_RUNNING;
            }

            if (sdo == BOOT_SDO_FAILED)
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_POSITION_FEEDBACK,
                    (int)boot->axis_index + 1
                );
            }

            /* Do not replace the pre-enable cache with a newly observed
             * position after enable; movement/drift is a commissioning fault. */
            if (!boot_near_raw(raw_position,boot->hold_position[boot->axis_index]))
                return boot_fail(boot,BOOT_ERROR_NEUTRAL_TARGET,(int)boot->axis_index+1);

            boot->axis_index++;
            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_INITIAL_PDO_EXCHANGE:
        {
            for (size_t i = 0U; i < JOINT_DRIVE_AXES; ++i)
            {
                if (!joint_drive_port_feedback_sequence(
                        drive_port, i, &boot->last_tpdo_count[i]))
                    return boot_fail(boot, BOOT_ERROR_CYCLIC_COMMUNICATION, 0);
            }

            if (!joint_drive_port_send_targets(
                    drive_port, boot->hold_position))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_CYCLIC_COMMUNICATION,
                    0
                );
            }

            boot_advance(
                boot,
                BOOT_PHASE_VERIFY_CYCLIC_COMMUNICATION,
                now_ms
            );

            boot->cycle_started_ms = now_ms;

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_VERIFY_CYCLIC_COMMUNICATION:
        {
            bool all_fresh = true;

            for (size_t i = 0U; i < JOINT_DRIVE_AXES; ++i)
            {
                uint32_t current_sequence = 0U;
                if (!joint_drive_port_feedback_sequence(
                        drive_port, i, &current_sequence) ||
                    current_sequence <= boot->last_tpdo_count[i])
                {
                    all_fresh = false;
                    break;
                }
            }

            if (!all_fresh)
            {
                if (
                    (uint32_t)(now_ms - boot->cycle_started_ms) >=
                    BOOT_CYCLIC_RESPONSE_TIMEOUT_MS
                )
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_CYCLIC_COMMUNICATION,
                        0
                    );
                }

                return STATE_STEP_RUNNING;
            }

            if (
                !joint_drive_port_all_feedback_valid(drive_port) ||
                !joint_drive_port_all_enabled(drive_port)
            )
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_DRIVE_STATE,
                    0
                );
            }

            boot->stable_cycles++;

            if (
                boot->stable_cycles >=
                BOOT_STABILITY_REQUIRED_CYCLES
            )
            {
                if (!joint_drive_port_ready(drive_port, now_ms))
                {
                    return boot_fail(
                        boot,
                        BOOT_ERROR_CYCLIC_COMMUNICATION,
                        0
                    );
                }

                boot_advance(
                    boot,
                    BOOT_PHASE_VERIFY_SAFETY,
                    now_ms
                );

                return STATE_STEP_RUNNING;
            }

            for (size_t i = 0U; i < JOINT_DRIVE_AXES; ++i)
            {
                if (!joint_drive_port_feedback_sequence(
                        drive_port, i, &boot->last_tpdo_count[i]))
                    return boot_fail(boot, BOOT_ERROR_CYCLIC_COMMUNICATION, 0);
            }

            if (!joint_drive_port_send_targets(
                    drive_port, boot->hold_position))
            {
                return boot_fail(
                    boot,
                    BOOT_ERROR_CYCLIC_COMMUNICATION,
                    0
                );
            }

            boot->cycle_started_ms = now_ms;

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_VERIFY_SAFETY:
        {
            /*
             * Physical E-stop/safety-relay feedback remains a Supervisor
             * responsibility, exactly as in the previous BOOT implementation.
             */
            boot_advance(
                boot,
                BOOT_PHASE_COMPLETE,
                now_ms
            );

            return STATE_STEP_RUNNING;
        }

        case BOOT_PHASE_COMPLETE:
            return STATE_STEP_COMPLETE;

        case BOOT_PHASE_FAILED:
        default:
            return STATE_STEP_FAILED;
    }
}
