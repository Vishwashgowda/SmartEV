#ifndef CAN_H
#define CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "sensor.h"

#define CAN_MAX_DATA 8

/* Message IDs: sensor simulator -> controller */
#define CAN_ID_TICK         0x010 /* [tick]      end-of-tick marker          */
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
    CAN_ERR_UNKNOWN_ID

} CanStatus;

/* A handler decodes one validated frame into the sensor data structure. */
typedef void (*CanHandler)(const CanFrame *frame, SensorData_t *out);

typedef struct
{
    uint16_t id;
    uint8_t expected_length;
    CanHandler handler;

} CanHandlerEntry;

/* XOR of both ID bytes, the length and every data byte. */
uint8_t can_calculate_checksum(const CanFrame *frame);

/* Generic check: length is 0..8 and the checksum matches. */
bool can_validate_frame(const CanFrame *frame);

/* Full check against the handler table. Never calls a handler. */
CanStatus can_check_frame(const CanFrame *frame);

/* Runs can_check_frame() and calls the handler only if it returns CAN_OK. */
CanStatus can_dispatch_frame(const CanFrame *frame, SensorData_t *out);

const char *can_status_text(CanStatus status);

/* Build a frame with a correct checksum. Length is limited to CAN_MAX_DATA. */
CanFrame can_make_frame(uint16_t id, const uint8_t *data, uint8_t length);

#endif
