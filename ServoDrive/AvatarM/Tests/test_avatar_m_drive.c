#include "../avatar_m_drive.h"
#include "../avatar_m_registers.h"
#include "../../CiA402/cia402.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

#define CHECK(condition, message) \
    do \
    { \
        if (condition) \
        { \
            printf("[PASS] %s\n", message); \
        } \
        else \
        { \
            printf("[FAIL] %s\n", message); \
            failures++; \
        } \
    } while (0)

static bool bytes_equal(
    const uint8_t *actual,
    const uint8_t *expected,
    size_t count
)
{
    return memcmp(actual, expected, count) == 0;
}

int main(void)
{
    AvatarMDrive drive;

    CHECK(
        avatar_m_drive_init(&drive, 1U),
        "AVATAR M drive node 1 initialized"
    );

    CHECK(
        drive.node_id == 1U &&
        !drive.feedback_valid &&
        !drive.heartbeat_seen &&
        drive.cia402_state == CIA402_STATE_UNKNOWN,
        "Drive starts with no invented feedback/state"
    );

    CanFrame frame;

    CHECK(
        avatar_m_drive_build_nmt(
            &drive,
            CANOPEN_NMT_START,
            &frame
        ) &&
        frame.id == 0x000U &&
        frame.dlc == 2U &&
        frame.data[0] == 0x01U &&
        frame.data[1] == 0x01U,
        "Drive builds node-specific NMT Start"
    );

    {
        const uint8_t expected[8] =
            {0x2FU, 0x60U, 0x60U, 0x00U, 0x07U, 0x00U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_set_interpolation_mode(
                &drive,
                &frame
            ) &&
            frame.id == 0x601U &&
            frame.dlc == 8U &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Interpolation mode writes 0x6060:00 = 7"
        );
    }

    {
        const uint8_t expected[8] =
            {0x40U, 0x60U, 0x60U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_read_work_mode(
                &drive,
                &frame
            ) &&
            frame.id == 0x601U &&
            frame.dlc == 8U &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Work mode read targets 0x6060:00"
        );
    }

    {
        const uint8_t expected[8] =
            {0x2BU, 0x17U, 0x10U, 0x00U, 0xE8U, 0x03U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_set_heartbeat_period(
                &drive,
                AVATAR_M_DEFAULT_HEARTBEAT_PRODUCER_MS,
                &frame
            ) &&
            frame.id == 0x601U &&
            frame.dlc == 8U &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Heartbeat period writes 0x1017:00 = 1000 ms"
        );
    }

    {
        const uint8_t expected[8] =
            {0x2BU, 0x40U, 0x60U, 0x00U, 0x0FU, 0x00U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_write_controlword(
                &drive,
                0x000FU,
                &frame
            ) &&
            frame.id == 0x601U &&
            frame.dlc == 8U &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Controlword write targets 0x6040:00"
        );
    }

    {
        const uint8_t expected[8] =
            {0x40U, 0x41U, 0x60U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_read_statusword(
                &drive,
                &frame
            ) &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Statusword read targets 0x6041:00"
        );
    }

    {
        const uint8_t expected[8] =
            {0x40U, 0x64U, 0x60U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_read_actual_position(
                &drive,
                &frame
            ) &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Actual-position read targets 0x6064:00"
        );
    }

    {
        const uint8_t expected[8] =
            {0x40U, 0x0EU, 0x26U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_read_alarm(
                &drive,
                &frame
            ) &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "AVATAR alarm read targets vendor object 0x260E:00"
        );
    }

    {
        const uint8_t expected[4] =
            {0x50U, 0xC3U, 0x00U, 0x00U};

        CHECK(
            avatar_m_drive_build_rpdo4_target(
                &drive,
                50000,
                &frame
            ) &&
            frame.id == 0x501U &&
            frame.dlc == 4U &&
            bytes_equal(frame.data, expected, sizeof(expected)),
            "Drive builds AVATAR RPDO4 target 50000"
        );
    }

    /* Manual interpolation feedback example: actual 3448, Statusword 0x0437. */
    memset(&frame, 0, sizeof(frame));
    frame.id = 0x481U;
    frame.dlc = 6U;
    frame.data[0] = 0x78U;
    frame.data[1] = 0x0DU;
    frame.data[2] = 0x00U;
    frame.data[3] = 0x00U;
    frame.data[4] = 0x37U;
    frame.data[5] = 0x04U;

    CHECK(
        avatar_m_drive_process_tpdo4(
            &drive,
            &frame
        ),
        "TPDO4 feedback accepted for node 1"
    );

    CHECK(
        drive.feedback_valid &&
        drive.feedback.actual_position == 3448 &&
        drive.feedback.statusword == 0x0437U,
        "TPDO4 updates raw AVATAR feedback"
    );

    CHECK(
        drive.cia402_state == CIA402_STATE_OPERATION_ENABLED,
        "Statusword 0x0437 decodes through generic CiA-402 layer"
    );

    memset(&frame, 0, sizeof(frame));
    frame.id = 0x701U;
    frame.dlc = 1U;
    frame.data[0] = 0x05U;

    CHECK(
        avatar_m_drive_process_heartbeat(
            &drive,
            &frame
        ) &&
        drive.heartbeat_state == AVATAR_M_HEARTBEAT_STATE_OPERATIONAL &&
        !avatar_m_drive_heartbeat_is_alarm(&drive),
        "AVATAR heartbeat 0x05 interpreted as Operational"
    );

    frame.data[0] = 0x04U;

    CHECK(
        avatar_m_drive_process_heartbeat(
            &drive,
            &frame
        ) &&
        drive.heartbeat_state == AVATAR_M_HEARTBEAT_STATE_ALARM &&
        avatar_m_drive_heartbeat_is_alarm(&drive),
        "AVATAR vendor heartbeat 0x04 interpreted as alarm"
    );

    frame.id = 0x702U;
    frame.data[0] = 0x05U;

    CHECK(
        !avatar_m_drive_process_heartbeat(
            &drive,
            &frame
        ),
        "Drive rejects heartbeat belonging to another node"
    );

    CHECK(
        !avatar_m_drive_init(&drive, 0U),
        "Drive rejects CANopen node ID 0"
    );

    /* Separate mode-3 protocol state, with no legacy readiness changes. */
    CHECK(avatar_m_drive_init(&drive,1U) &&
          !drive.velocity_mode_position_valid && !drive.velocity_feedback_valid,
          "Mode-3 feedback initially invalid");
    const uint8_t mode3[]={0x2F,0x60,0x60,0,3,0,0,0};
    const uint8_t zero[]={0x23,0xFF,0x60,0,0,0,0,0};
    const uint8_t speed_read[]={0x40,0x6C,0x60,0,0,0,0,0};
    const uint8_t event_write[]={0x2B,0,0x18,5,10,0,0,0};
    const uint8_t event_read[]={0x40,0,0x18,5,0,0,0,0};
    CHECK(avatar_m_drive_build_set_speed_mode(&drive,&frame) &&
          frame.id==0x601 && frame.dlc==8 && bytes_equal(frame.data,mode3,8),
          "Speed mode SDO writes 0x6060:00 = 3");
    CHECK(avatar_m_drive_build_zero_target_speed(&drive,&frame) &&
          frame.id==0x601 && frame.dlc==8 && bytes_equal(frame.data,zero,8),
          "Zero target speed SDO writes 0x60FF:00 = 0");
    CHECK(avatar_m_drive_build_read_actual_speed(&drive,&frame) &&
          bytes_equal(frame.data,speed_read,8),"Read speed object 0x606C:00");
    CHECK(avatar_m_drive_build_set_position_event_timer(&drive,10,&frame) &&
          bytes_equal(frame.data,event_write,8),"TPDO1 event timer 0x1800:05 = 10 ms");
    CHECK(avatar_m_drive_build_read_position_event_timer(&drive,&frame) &&
          bytes_equal(frame.data,event_read,8),"Read TPDO1 event timer");
    CHECK(avatar_m_drive_build_set_position_event_timer(&drive,0,&frame) &&
          frame.data[4]==0 && frame.data[5]==0,"Disable periodic TPDO1");
    CHECK(!avatar_m_drive_build_set_position_event_timer(&drive,1001,&frame),
          "Reject event timer above manual range");
    const uint8_t negative[]={0x0F,0,3,0xA8,0xFD,0xFF,0xFF};
    CHECK(avatar_m_drive_build_rpdo3_target(&drive,0x000F,-600,&frame) &&
          frame.id==0x401 && frame.dlc==7 && bytes_equal(frame.data,negative,7),
          "Drive builds signed RPDO3 command");
    CHECK(!avatar_m_drive_build_rpdo3_target(&drive,0x000F,3001,&frame),
          "Drive rejects excessive raw velocity");
    CHECK(!drive.feedback_valid && drive.cia402_state==CIA402_STATE_UNKNOWN &&
          !drive.velocity_mode_position_valid && !drive.velocity_feedback_valid,
          "Frame builders do not invent state or feedback");

    CHECK(avatar_m_build_tpdo3(1,-600,0x0037,&frame) &&
          avatar_m_drive_process_tpdo3(&drive,&frame) &&
          drive.velocity_feedback_valid && drive.velocity_feedback.actual_speed==-600 &&
          drive.velocity_feedback.statusword==0x0037 &&
          !drive.velocity_mode_position_valid && !drive.feedback_valid &&
          drive.cia402_state==CIA402_STATE_UNKNOWN,
          "Speed response updates only velocity feedback");
    CHECK(avatar_m_build_tpdo1(1,3448,0x0008,&frame) &&
          avatar_m_drive_process_tpdo1(&drive,&frame) &&
          drive.velocity_mode_position_valid &&
          drive.velocity_mode_position.actual_position==3448 &&
          drive.velocity_mode_position.statusword==0x0008 &&
          drive.velocity_feedback.statusword==0x0037,
          "Position response retains independent fault statusword");
    frame.dlc=5;
    CHECK(!avatar_m_drive_process_tpdo1(&drive,&frame) &&
          drive.velocity_mode_position.actual_position==3448,
          "Malformed position frame does not overwrite received sample");
    CHECK(avatar_m_build_tpdo3(2,100,0x0037,&frame) &&
          !avatar_m_drive_process_tpdo3(&drive,&frame) &&
          drive.velocity_feedback.actual_speed==-600,
          "Wrong-node speed frame rejected");
    CHECK(avatar_m_build_tpdo4(1,50000,0x0437,&frame) &&
          avatar_m_drive_process_tpdo4(&drive,&frame) &&
          drive.feedback_valid && drive.feedback.actual_position==50000 &&
          drive.velocity_mode_position.actual_position==3448 &&
          drive.velocity_feedback.actual_speed==-600,
          "Legacy TPDO4 does not overwrite mode-3 channels");
    frame=(CanFrame){.id=0x701,.dlc=1,.data={0x04}};
    CHECK(avatar_m_drive_process_heartbeat(&drive,&frame) &&
          !drive.velocity_feedback_valid && !drive.velocity_mode_position_valid,
          "Alarm invalidates both mode-3 channels");
    frame.data[0]=0x05;
    CHECK(avatar_m_drive_process_heartbeat(&drive,&frame) &&
          !drive.velocity_feedback_valid && !drive.velocity_mode_position_valid,
          "Recovered heartbeat cannot resurrect old feedback");
    CHECK(avatar_m_build_tpdo3(1,0,0x0037,&frame) &&
          avatar_m_drive_process_tpdo3(&drive,&frame),"Fresh speed sample accepted");
    avatar_m_drive_invalidate_velocity_feedback(&drive);
    CHECK(!drive.velocity_feedback_valid && !drive.velocity_mode_position_valid,
          "Explicit session reset clears mode-3 feedback");
    puts("V04.3 AVATAR DRIVE ABSTRACTION");

    printf("\nTests failed: %d\n", failures);

    return failures != 0;
}
