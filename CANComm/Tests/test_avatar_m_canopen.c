#include "../../ServoDrive/AvatarM/avatar_m_pdo.h"

#include <stdio.h>
#include <string.h>


static int failures = 0;


#define CHECK(condition, message)          \
    do                                     \
    {                                      \
        if (!(condition))                  \
        {                                  \
            printf("[FAIL] %s\n", message);\
            failures++;                    \
        }                                  \
        else                               \
        {                                  \
            printf("[PASS] %s\n", message);\
        }                                  \
    } while (0)


int main(void)
{
    CanFrame frame;

    CHECK(
        avatar_m_build_rpdo4(1U, 50000, &frame),
        "Build node-1 RPDO4"
    );

    CHECK(
        frame.id == 0x501U,
        "Node-1 RPDO4 COB-ID is 0x501"
    );

    CHECK(
        frame.dlc == 4U,
        "RPDO4 DLC is four bytes"
    );

    CHECK(
        frame.data[0] == 0x50 &&
        frame.data[1] == 0xC3 &&
        frame.data[2] == 0x00 &&
        frame.data[3] == 0x00,
        "50000 encodes as 50 C3 00 00"
    );


    CanFrame feedback_frame =
    {
        .id = 0x481U,
        .dlc = 6U,
        .data = {
            0x78, 0x0D, 0x00, 0x00,
            0x37, 0x04
        }
    };

    AvatarMFeedback feedback;

    CHECK(
        avatar_m_parse_tpdo4(
            1U,
            &feedback_frame,
            &feedback
        ),
        "Parse node-1 TPDO4"
    );

    CHECK(
        feedback.actual_position == 3448,
        "TPDO4 actual position decodes correctly"
    );

    CHECK(
        feedback.statusword == 0x0437U,
        "TPDO4 statusword decodes correctly"
    );


    /* Exact six-byte mapping: reject every other classic CAN DLC,
     * preserving the caller's output on rejection. */
    for (uint8_t dlc = 0U; dlc <= 8U; ++dlc)
    {
        if (dlc == 6U)
            continue;

        feedback_frame.dlc = dlc;
        feedback.actual_position = -123;
        feedback.statusword = 0xABCDU;
        CHECK(
            !avatar_m_parse_tpdo4(1U, &feedback_frame, &feedback) &&
            feedback.actual_position == -123 &&
            feedback.statusword == 0xABCDU,
            "Reject non-six-byte TPDO4 without modifying feedback"
        );
    }

    feedback_frame.dlc = 6U;
    CHECK(
        avatar_m_parse_tpdo4(1U, &feedback_frame, &feedback) &&
        feedback.actual_position == 3448 &&
        feedback.statusword == 0x0437U,
        "Valid TPDO4 still decodes after malformed frames"
    );


    /* Signed multirevolution boundaries and little-endian wire encoding. */
    const int32_t positions[] = {INT32_MIN, -1, -32768, 0, 142220851, INT32_MAX};
    for (size_t i = 0; i < sizeof positions / sizeof positions[0]; ++i) {
        int32_t decoded = 0;
        CHECK(avatar_m_build_rpdo4(2U, positions[i], &frame) &&
              avatar_m_parse_rpdo4(2U, &frame, &decoded) &&
              decoded == positions[i],
              "Signed RPDO4 round-trip");
        CHECK(avatar_m_build_tpdo4(2U, positions[i], 0x0437U, &frame) &&
              avatar_m_parse_tpdo4(2U, &frame, &feedback) &&
              feedback.actual_position == positions[i] &&
              feedback.statusword == 0x0437U,
              "Signed TPDO4 round-trip");
    }
    CHECK(avatar_m_build_rpdo4(2U, INT32_MIN, &frame) &&
          memcmp(frame.data, (uint8_t[]){0,0,0,0x80}, 4U) == 0,
          "INT32_MIN exact wire representation");
    CHECK(avatar_m_build_rpdo4(2U, -1, &frame) &&
          memcmp(frame.data, (uint8_t[]){0xFF,0xFF,0xFF,0xFF}, 4U) == 0,
          "Negative one exact wire representation");
    int32_t unchanged_target = 17;
    frame.dlc = 5U;
    CHECK(!avatar_m_parse_rpdo4(2U, &frame, &unchanged_target) &&
          unchanged_target == 17, "Malformed RPDO4 leaves target unchanged");

    avatar_m_build_sync(&frame);

    CHECK(
        frame.id == 0x080U,
        "SYNC COB-ID is 0x080"
    );

    CHECK(
        frame.dlc == 0U,
        "SYNC carries no payload"
    );


    printf(
        "\nTests failed: %d\n",
        failures
    );

    return failures == 0 ? 0 : 1;
}