#include <stddef.h>
#include <string.h>

#include "can.h"

/* Two data bytes, most significant first, in hundredths of a unit. */
static float decode_u16_hundredths(const CanFrame *frame)
{
    uint16_t raw = (uint16_t)((frame->data[0] << 8) | frame->data[1]);

    return (float)raw / 100.0f;
}

static void handle_speed(const CanFrame *frame, SensorData_t *out)
{
    out->speed = frame->data[0];
    out->speed_received = true;
}

static void handle_battery(const CanFrame *frame, SensorData_t *out)
{
    out->battery_soc = frame->data[0];
    out->soc_received = true;
}

static void handle_temperature(const CanFrame *frame, SensorData_t *out)
{
    out->battery_temp = frame->data[0];
}

static void handle_coolant(const CanFrame *frame, SensorData_t *out)
{
    out->coolant_temp = frame->data[0];
}

static void handle_driver_speed(const CanFrame *frame, SensorData_t *out)
{
    out->driver_speed = frame->data[0];
}

static void handle_media(const CanFrame *frame, SensorData_t *out)
{
    out->media_on = frame->data[0] != 0;
}

static void handle_lidar(const CanFrame *frame, SensorData_t *out)
{
    out->lidar_m = decode_u16_hundredths(frame);
}

static void handle_camera(const CanFrame *frame, SensorData_t *out)
{
    out->camera_m = decode_u16_hundredths(frame);
}

static void handle_closing(const CanFrame *frame, SensorData_t *out)
{
    out->closing_mps = decode_u16_hundredths(frame);
}

static void handle_road(const CanFrame *frame, SensorData_t *out)
{
    out->closed_row = frame->data[0];
    out->closed_col = frame->data[1];
    out->road_closed = true;
}

static void handle_obd(const CanFrame *frame, SensorData_t *out)
{
    if (out->obd_count < OBD_QUEUE_SIZE)
    {
        out->obd[out->obd_count].mode = frame->data[0];
        out->obd[out->obd_count].pid = frame->data[1];
        out->obd_count++;
    }
}

/*
 * Function-pointer dispatch table. It is also the whitelist of accepted IDs:
 * supporting a new message means adding one row and one handler.
 */
static const CanHandlerEntry handlers[] =
{
    {CAN_ID_SPEED,        1, handle_speed},
    {CAN_ID_BATTERY_SOC,  1, handle_battery},
    {CAN_ID_BATTERY_TEMP, 1, handle_temperature},
    {CAN_ID_COOLANT_TEMP, 1, handle_coolant},
    {CAN_ID_DRIVER_SPEED, 1, handle_driver_speed},
    {CAN_ID_MEDIA,        1, handle_media},
    {CAN_ID_LIDAR,        2, handle_lidar},
    {CAN_ID_CAMERA,       2, handle_camera},
    {CAN_ID_CLOSING,      2, handle_closing},
    {CAN_ID_ROAD_CLOSED,  2, handle_road},
    {CAN_ID_OBD_REQUEST,  2, handle_obd}
};

static const CanHandlerEntry *find_handler(uint16_t id)
{
    for (size_t i = 0; i < sizeof(handlers) / sizeof(handlers[0]); i++)
    {
        if (handlers[i].id == id)
            return &handlers[i];
    }

    return NULL;
}

uint8_t can_calculate_checksum(const CanFrame *frame)
{
    uint8_t checksum = 0;

    checksum ^= (uint8_t)(frame->id >> 8);
    checksum ^= (uint8_t)(frame->id & 0xFF);
    checksum ^= frame->length;

    /* The second condition stops a corrupt length reading past data[]. */
    for (uint8_t i = 0; i < frame->length && i < CAN_MAX_DATA; i++)
    {
        checksum ^= frame->data[i];
    }

    return checksum;
}

bool can_validate_frame(const CanFrame *frame)
{
    if (frame == NULL)
        return false;

    if (frame->length > CAN_MAX_DATA)
        return false;

    return frame->checksum == can_calculate_checksum(frame);
}

CanStatus can_check_frame(const CanFrame *frame)
{
    if (frame == NULL)
        return CAN_ERR_NULL;

    if (frame->length > CAN_MAX_DATA)
        return CAN_ERR_LENGTH;

    if (!can_validate_frame(frame))
        return CAN_ERR_CHECKSUM;

    const CanHandlerEntry *entry = find_handler(frame->id);

    if (entry == NULL)
        return CAN_ERR_UNKNOWN_ID;

    if (entry->expected_length != frame->length)
        return CAN_ERR_LENGTH;

    return CAN_OK;
}

CanStatus can_dispatch_frame(const CanFrame *frame, SensorData_t *out)
{
    CanStatus status = can_check_frame(frame);

    if (status == CAN_OK)
        find_handler(frame->id)->handler(frame, out);

    return status;
}

const char *can_status_text(CanStatus status)
{
    switch (status)
    {
        case CAN_OK:             return "OK";
        case CAN_ERR_NULL:       return "NO FRAME";
        case CAN_ERR_LENGTH:     return "WRONG LENGTH";
        case CAN_ERR_CHECKSUM:   return "INVALID CHECKSUM";
        case CAN_ERR_UNKNOWN_ID: return "UNKNOWN ID";
    }

    return "?";
}

CanFrame can_make_frame(uint16_t id, const uint8_t *data, uint8_t length)
{
    CanFrame frame = {0};

    frame.id = id;
    frame.length = length > CAN_MAX_DATA ? CAN_MAX_DATA : length;
    memcpy(frame.data, data, frame.length);
    frame.checksum = can_calculate_checksum(&frame);

    return frame;
}
