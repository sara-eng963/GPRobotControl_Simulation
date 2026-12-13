#!/usr/bin/env bash
# Compile in isolation from Firmware/, RTOS, HAL, simulation libraries and
# the root project build. No hardware access.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
cp -R "$ROOT/CANComm" "$ROOT/ServoDrive" "$TMP/"
cd "$TMP"
CC="${CC:-cc}"
flags=(-std=c11 -O2 -Wall -Wextra -Werror -pedantic)
sources=(CANComm/CANopen/canopen_master.c
         CANComm/CANopen/canopen_heartbeat.c
         CANComm/CANopen/canopen_nmt.c
         CANComm/CANopen/canopen_sdo.c
         ServoDrive/AvatarM/avatar_m_drive.c
         ServoDrive/AvatarM/avatar_m_pdo.c
         ServoDrive/AvatarM/avatar_m_position.c
         ServoDrive/CiA402/cia402.c
         ServoDrive/JointDrive/canopen_joint_drive_port.c
         ServoDrive/JointDrive/canopen_drive_commissioning_port.c)
for test in CANComm/Tests/test_can_backend.c \
            CANComm/Tests/test_canopen_management.c \
            CANComm/Tests/test_avatar_m_canopen.c \
            CANComm/Tests/test_canopen_master.c \
            CANComm/Tests/test_canopen_bounded_rx.c \
            ServoDrive/AvatarM/Tests/test_avatar_m_drive.c; do
    "$CC" "${flags[@]}" "$test" "${sources[@]}" -lm -o portable_test
    ./portable_test
    echo "PASS: $test (isolated portable source tree)"
done
echo "PASS: 6/6 standalone portable CAN/actuator test executables"
