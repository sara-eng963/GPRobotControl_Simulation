#ifndef CANOPEN_OBJECTS_H
#define CANOPEN_OBJECTS_H

#include <stdint.h>

/*
 * Generic CANopen communication-profile object dictionary entries.
 *
 * Keep device/drive-specific objects out of this file.
 */
#define CANOPEN_OD_DEVICE_TYPE                  0x1000U
#define CANOPEN_OD_SYNC_COB_ID                  0x1005U
#define CANOPEN_OD_HEARTBEAT_CONSUMER_TIME      0x1016U
#define CANOPEN_OD_HEARTBEAT_PRODUCER_TIME      0x1017U
#define CANOPEN_OD_IDENTITY                     0x1018U

/* Fourth receive/transmit PDO communication and mapping records. */
#define CANOPEN_OD_RPDO4_COMMUNICATION         0x1403U
#define CANOPEN_OD_RPDO4_MAPPING               0x1603U
#define CANOPEN_OD_TPDO4_COMMUNICATION         0x1803U
#define CANOPEN_OD_TPDO4_MAPPING               0x1A03U
#define CANOPEN_PDO_SUBINDEX_COB_ID             1U
#define CANOPEN_PDO_SUBINDEX_TRANSMISSION_TYPE  2U

#define CANOPEN_SUBINDEX_0                      0x00U

#endif /* CANOPEN_OBJECTS_H */
