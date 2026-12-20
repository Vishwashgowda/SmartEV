#ifndef CAN_H
#define CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "auth.h"
#include "sensor.h"

#define CAN_MAX_DATA 8

/*
 * Use of the data bytes in every protected message:
 *
 *   [payload: 1 or 2 bytes] [tick] [sequence] [tag: 4 bytes]
 *
 * The tick shows when the message was sent, the sequence number counts the
 * messages of one ID within that tick, and the tag proves that the sender
 * knows the key (see auth.h). The assignment's frame layout and checksum are
 * unchanged.
 */
#define CAN_TRAILER_SIZE (2 + AUTH_TAG_SIZE)
#define CAN_MAX_PAYLOAD  (CAN_MAX_DATA - CAN_TRAILER_SIZE)

#define CAN_HANDLER_COUNT 11

/* Message IDs: sensor simulator -> controller */
#define CAN_ID_TICK         0x010 /* [tick packets] end of tick, UDP packets sent */
#define CAN_ID_SPEED        0x100 /* [km/h]      wheel speed sensor          */
#define CAN_ID_BATTERY_SOC  0x101 /* [%]         pack SOC, sent once at key-on */
#define CAN_ID_BATTERY_TEMP 0x102 /* [C]                                     */
#define CAN_ID_COOLANT_TEMP 0x103 /* [C]                                     */
#define CAN_ID_DRIVER_SPEED 0x110 /* [km/h]      driver requested speed      */
#define CAN_ID_MEDIA        0x111 /* [0|1]       music off / on              */
#define CAN_ID_LIDAR        0x120 /* [hi lo]     distance in cm              */
#define CAN_ID_CAMERA       0x121 /* [hi lo]     distance in cm              */
#define CAN_ID_CLOSING      0x122 /* [hi lo]     closing speed in cm/s       */
#define CAN_ID_ROAD_CLOSED  0x160 /* [row col]                               */
#define CAN_ID_OBD_REQUEST  0x7DF /* [mode pid]  diagnostic scan tool        */

/* Message IDs: controller -> outside world */
#define CAN_ID_ACTUATOR     0x200 /* [duty% brake] brake in km/h per second  */
#define CAN_ID_OBD_RESPONSE 0x7E8

typedef struct
{
    uint16_t id;
    uint8_t length;
    uint8_t data[CAN_MAX_DATA];
    uint8_t checksum;

} CanFrame;

/* Frames cross the pipe as raw bytes, so the struct must contain no padding. */
_Static_assert(sizeof(CanFrame) == 12, "CanFrame must be exactly 12 bytes");

typedef enum
{
    CAN_OK = 0,
    CAN_ERR_NULL,
    CAN_ERR_LENGTH,
    CAN_ERR_CHECKSUM,
    CAN_ERR_UNKNOWN_ID,
    CAN_ERR_AUTH,      /* the tag is wrong: sender does not know the key */
    CAN_ERR_STALE,     /* recorded or delayed: sent in another tick */
    CAN_ERR_DUPLICATE, /* repeated, or more than allowed per tick */
    CAN_ERR_VALUE      /* genuine, but the value is out of range */

} CanStatus;

/*
 * A handler decodes one validated frame into the sensor data structure. It
 * returns false, without changing anything, if the value is out of range.
 */
typedef bool (*CanHandler)(const CanFrame *frame, SensorData_t *out);

typedef struct
{
    uint16_t id;
    uint8_t payload_length;
    uint8_t max_per_tick;
    CanHandler handler;

} CanHandlerEntry;

/* What has been accepted in the current tick, per row of the handler table. */
typedef struct
{
    uint32_t tick;
    uint8_t accepted[CAN_HANDLER_COUNT];
    uint8_t next_sequence[CAN_HANDLER_COUNT];

} CanSession;

void can_session_start(CanSession *session, uint32_t tick);

/* XOR of both ID bytes, the length and every data byte. */
uint8_t can_calculate_checksum(const CanFrame *frame);

/* Generic check: length is 0..8 and the checksum matches. */
bool can_validate_frame(const CanFrame *frame);

/* Check length, checksum, tag and tick of a protected frame. */
CanStatus can_check_protected(const CanFrame *frame, uint8_t payload_length,
                              uint32_t tick);

/* Full check against the handler table. Never calls a handler. */
CanStatus can_check_frame(const CanFrame *frame, const CanSession *session);

/* Runs can_check_frame() and calls the handler only if it returns CAN_OK. */
CanStatus can_dispatch_frame(const CanFrame *frame, CanSession *session,
                             SensorData_t *out);

const char *can_status_text(CanStatus status);

/* Build a frame with a correct checksum. Length is limited to CAN_MAX_DATA. */
CanFrame can_make_frame(uint16_t id, const uint8_t *data, uint8_t length);

/* Build a protected frame. Payload is limited to CAN_MAX_PAYLOAD bytes. */
CanFrame can_make_protected(uint16_t id, const uint8_t *payload,
                            uint8_t length, uint32_t tick, uint8_t sequence);

#endif
