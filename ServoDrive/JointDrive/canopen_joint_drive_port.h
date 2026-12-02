#ifndef CANOPEN_JOINT_DRIVE_PORT_H
#define CANOPEN_JOINT_DRIVE_PORT_H

#include "joint_drive_port.h"
#include "../AvatarM/avatar_m_velocity.h"
#include "../../CANComm/CANopen/canopen_master.h"

/*
 * Construct a non-owning adapter around the existing CANopen coordinator.
 * The master must outlive the port, and only the supervisor/drive owner may
 * call the port concurrently with other master operations.
 */
JointDrivePort canopen_joint_drive_port_make(CanopenMaster *master);

/* Caller-owned adapter; initialize once before use, keep immutable
 * while bound. Master and adapter must outlive the returned port.
 * One velocity adapter per master/session. Do not copy/rebind during
 * motion. Calibration is numeric configuration, NOT hardware approval. */
typedef struct {
    CanopenMaster *master;
    AvatarMPositionScale position[JOINT_DRIVE_AXES];
    AvatarMVelocityScale velocity[JOINT_DRIVE_AXES];
    JointDriveVelocityTiming timing;
} CanopenJointVelocityAdapter;

/* Copies all six explicit calibrations. No default units, allocation,
 * CAN traffic or change of permission. Outputs unchanged on failure. */
bool canopen_joint_velocity_port_init(CanopenJointVelocityAdapter *adapter,
    CanopenMaster *master,const AvatarMPositionScale position[JOINT_DRIVE_AXES],
    const AvatarMVelocityScale velocity[JOINT_DRIVE_AXES],
    JointDriveVelocityTiming timing,JointDriveVelocityPort *out);

#endif /* CANOPEN_JOINT_DRIVE_PORT_H */
