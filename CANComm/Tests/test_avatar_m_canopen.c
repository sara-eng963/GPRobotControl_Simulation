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


    avatar_m_build_sync(&frame);

    CHECK(
        frame.id == 0x080U,
        "SYNC COB-ID is 0x080"
    );

    CHECK(
        frame.dlc == 0U,
        "SYNC carries no payload"
    );


    /* Independent manufacturer examples: manual v1.6, page 28. */
    const uint8_t positive[]={0x0F,0,3,0x58,2,0,0};
    const uint8_t negative[]={0x0F,0,3,0xA8,0xFD,0xFF,0xFF};
    CHECK(avatar_m_build_rpdo3(1,0x000F,600,&frame) &&
          frame.id==0x401 && frame.dlc==7 &&
          memcmp(frame.data,positive,7)==0,"RPDO3 manual +600");
    CHECK(avatar_m_build_rpdo3(1,0x000F,-600,&frame) &&
          frame.id==0x401 && frame.dlc==7 &&
          memcmp(frame.data,negative,7)==0,"RPDO3 manual -600");
    AvatarMVelocityCommand command={0};
    CHECK(avatar_m_parse_rpdo3(1,&frame,&command) &&
          command.target_speed==-600 && command.controlword==0x000F,
          "Decode signed speed command");
    CHECK(avatar_m_build_rpdo3(127,0x0100,0,&frame) &&
          frame.id==0x47F && frame.data[0]==0 && frame.data[1]==1,
          "Zero speed, node 127 and explicit controlword");
    CHECK(avatar_m_build_rpdo3(1,0x000F,-3000,&frame) &&
          avatar_m_parse_rpdo3(1,&frame,&command) && command.target_speed==-3000,
          "Lower raw target boundary");
    CHECK(avatar_m_build_rpdo3(1,0x000F,3000,&frame) &&
          avatar_m_parse_rpdo3(1,&frame,&command) && command.target_speed==3000,
          "Upper raw target boundary");
    CanFrame saved=frame;
    CHECK(!avatar_m_build_rpdo3(1,0x000F,3001,&frame) &&
          !avatar_m_build_rpdo3(1,0x000F,-3001,&frame) &&
          !avatar_m_build_rpdo3(0,0x000F,0,&frame) &&
          !avatar_m_build_rpdo3(128,0x000F,0,&frame) &&
          !avatar_m_build_rpdo3(1,0x000F,0,NULL) &&
          memcmp(&saved,&frame,sizeof frame)==0,"Invalid command rejected without output change");
    frame.data[2]=7;
    CHECK(!avatar_m_parse_rpdo3(1,&frame,&command) && command.target_speed==3000,
          "Reject wrong mode");
    frame=saved; frame.dlc=6;
    CHECK(!avatar_m_parse_rpdo3(1,&frame,&command),"Reject malformed RPDO3 DLC");
    frame=saved; frame.data[3]=0xB9; frame.data[4]=0x0B;
    CHECK(!avatar_m_parse_rpdo3(1,&frame,&command),"Reject out-of-range incoming speed");
    CHECK(!avatar_m_parse_rpdo3(2,&saved,&command),"Reject wrong RPDO3 node");

    const CanFrame reply={.id=0x381,.dlc=6,.data={0xA8,0xFD,0xFF,0xFF,0x37,0x04}};
    AvatarMVelocityFeedback speed={0};
    CHECK(avatar_m_parse_tpdo3(1,&reply,&speed) &&
          speed.actual_speed==-600 && speed.statusword==0x0437,
          "TPDO3 manual signed -600 and statusword");
    CHECK(avatar_m_build_tpdo3(1,600,0x0037,&frame) &&
          frame.id==0x381 && frame.dlc==6 &&
          frame.data[0]==0x58 && frame.data[1]==2 &&
          frame.data[4]==0x37 && frame.data[5]==0 &&
          avatar_m_parse_tpdo3(1,&frame,&speed) && speed.actual_speed==600,
          "TPDO3 manual +600");
    frame=reply; frame.dlc=4;
    CHECK(!avatar_m_parse_tpdo3(1,&frame,&speed) && speed.actual_speed==600,
          "Reject ambiguous four-byte speed feedback");
    frame.dlc=8;
    CHECK(!avatar_m_parse_tpdo3(1,&frame,&speed),"Reject oversized speed feedback");
    CHECK(!avatar_m_parse_tpdo3(2,&reply,&speed),"Reject wrong TPDO3 node");
    CHECK(avatar_m_build_tpdo3(127,INT32_MIN,0xFFFF,&frame) &&
          avatar_m_parse_tpdo3(127,&frame,&speed) &&
          speed.actual_speed==INT32_MIN && speed.statusword==0xFFFF,
          "Full signed wire-width decoding");

    CHECK(avatar_m_build_tpdo1(1,-3448,0x0037,&frame) &&
          frame.id==0x181 && frame.dlc==6 &&
          avatar_m_parse_tpdo1(1,&frame,&feedback) &&
          feedback.actual_position==-3448 && feedback.statusword==0x0037,
          "Independent TPDO1 position feedback");
    CHECK(!avatar_m_parse_tpdo3(1,&frame,&speed) &&
          !avatar_m_parse_tpdo1(1,&reply,&feedback),
          "Position and velocity feedback cannot be confused");
    frame.dlc=5;
    CHECK(!avatar_m_parse_tpdo1(1,&frame,&feedback),"Reject malformed TPDO1 DLC");
    puts("V04.1 raw velocity protocol vectors (provisional six-byte TPDO3)");

    printf(
        "\nTests failed: %d\n",
        failures
    );

    return failures == 0 ? 0 : 1;
}