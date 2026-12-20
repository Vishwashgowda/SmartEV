#include <stddef.h>
#include <string.h>

#include "can.h"

/* Two data bytes, most significant first, in hundredths of a unit. */
static float decode_u16_hundredths(const CanFrame *frame)
{
    uint16_t raw = (uint16_t)((frame->data[0] << 8) | frame->data[1]);

    return (float)raw / 100.0f;
}

static bool handle_speed(const CanFrame *frame, SensorData_t *out)
{
    if (frame->data[0] > MAX_SENSOR_SPEED_KMH)
        return false;

    out->speed = frame->data[0];
    out->received[SENSOR_SPEED] = true;
    return true;
}

static bool handle_battery(const CanFrame *frame, SensorData_t *out)
{
    if (frame->data[0] > 100)
        return false;

    out->battery_soc = frame->data[0];
    out->soc_received = true;
    return true;
}

static bool handle_temperature(const CanFrame *frame, SensorData_t *out)
{
    out->battery_temp = frame->data[0];
    out->received[SENSOR_BATTERY_TEMP] = true;
    return true;
}

static bool handle_coolant(const CanFrame *frame, SensorData_t *out)
{
    out->coolant_temp = frame->data[0];
    out->received[SENSOR_COOLANT_TEMP] = true;
    return true;
}

static bool handle_driver_speed(const CanFrame *frame, SensorData_t *out)
{
    if (frame->data[0] > MAX_DRIVER_SPEED_KMH)
        return false; /* the previous request stays valid */

    out->driver_speed = frame->data[0];
    return true;
}

static bool handle_media(const CanFrame *frame, SensorData_t *out)
{
    if (frame->data[0] > 1)
        return false;

    out->media_on = frame->data[0] == 1;
    return true;
}

static bool handle_lidar(const CanFrame *frame, SensorData_t *out)
{
    float distance = decode_u16_hundredths(frame);

    if (distance > MAX_RANGE_M)
        return false;

    out->lidar_m = distance;
    out->received[SENSOR_LIDAR] = true;
    return true;
}

static bool handle_camera(const CanFrame *frame, SensorData_t *out)
{
    float distance = decode_u16_hundredths(frame);

    if (distance > MAX_RANGE_M)
        return false;

    out->camera_m = distance;
    out->received[SENSOR_CAMERA] = true;
    return true;
}

static bool handle_closing(const CanFrame *frame, SensorData_t *out)
{
    float closing = decode_u16_hundredths(frame);

    if (closing > MAX_CLOSING_MPS)
        return false;

    out->closing_mps = closing;
    out->received[SENSOR_CLOSING] = true;
    return true;
}

/* Several roads may close at once. The map limits are checked later. */
static bool handle_road(const CanFrame *frame, SensorData_t *out)
{
    if (out->closure_count >= ROAD_QUEUE_SIZE)
        return false;

    out->closures[out->closure_count].row = frame->data[0];
    out->closures[out->closure_count].col = frame->data[1];
    out->closure_count++;
    return true;
}

static bool handle_obd(const CanFrame *frame, SensorData_t *out)
{
    if (out->obd_count >= OBD_QUEUE_SIZE)
        return false;

    out->obd[out->obd_count].mode = frame->data[0];
    out->obd[out->obd_count].pid = frame->data[1];
    out->obd_count++;
    return true;
}

/*
 * Function-pointer dispatch table. It is also the whitelist of accepted IDs:
 * supporting a new message means adding one row and one handler. A sensor may
 * report once per tick; closures and diagnostic requests may be repeated.
 */
static const CanHandlerEntry handlers[] =
{
    /* ID                payload  per tick  handler */
    {CAN_ID_SPEED,        1,      1,        handle_speed},
    {CAN_ID_BATTERY_SOC,  1,      1,        handle_battery},
    {CAN_ID_BATTERY_TEMP, 1,      1,        handle_temperature},
    {CAN_ID_COOLANT_TEMP, 1,      1,        handle_coolant},
    {CAN_ID_DRIVER_SPEED, 1,      1,        handle_driver_speed},
    {CAN_ID_MEDIA,        1,      1,        handle_media},
    {CAN_ID_LIDAR,        2,      1,        handle_lidar},
    {CAN_ID_CAMERA,       2,      1,        handle_camera},
    {CAN_ID_CLOSING,      2,      1,        handle_closing},
    {CAN_ID_ROAD_CLOSED,  2,      5,        handle_road},
    {CAN_ID_OBD_REQUEST,  2,      5,        handle_obd}
};

_Static_assert(sizeof(handlers) / sizeof(handlers[0]) == CAN_HANDLER_COUNT,
               "CAN_HANDLER_COUNT must match the handler table");

const char *sensor_name(SensorId id)
{
    static const char *const names[SENSOR_COUNT] =
        {"speed", "lidar", "camera", "closing", "battery_temp", "coolant"};

    return names[id];
}

/* Row of the table for this ID, or -1. */
static int find_handler(uint16_t id)
{
    for (int i = 0; i < CAN_HANDLER_COUNT; i++)
    {
        if (handlers[i].id == id)
            return i;
    }

    return -1;
}

void can_session_start(CanSession *session, uint32_t tick)
{
    *session = (CanSession){.tick = tick};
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

/* The tag covers the ID and everything before the tag itself. */
static uint32_t calculate_tag(const CanFrame *frame)
{
    uint8_t input[2 + CAN_MAX_DATA] = {(uint8_t)(frame->id >> 8),
                                       (uint8_t)(frame->id & 0xFF)};
    size_t size = (size_t)frame->length - AUTH_TAG_SIZE;

    memcpy(input + 2, frame->data, size);
    return auth_tag(AUTH_KEY_CAN, input, 2 + size);
}

CanStatus can_check_protected(const CanFrame *frame, uint8_t payload_length,
                              uint32_t tick)
{
    if (frame == NULL)
        return CAN_ERR_NULL;

    if (frame->length > CAN_MAX_DATA)
        return CAN_ERR_LENGTH;

    if (!can_validate_frame(frame))
        return CAN_ERR_CHECKSUM;

    if (frame->length != payload_length + CAN_TRAILER_SIZE)
        return CAN_ERR_LENGTH;

    if (auth_read_tag(frame->data + frame->length - AUTH_TAG_SIZE) !=
        calculate_tag(frame))
        return CAN_ERR_AUTH;

    if (frame->data[payload_length] != (uint8_t)tick)
        return CAN_ERR_STALE;

    return CAN_OK;
}

CanStatus can_check_frame(const CanFrame *frame, const CanSession *session)
{
    if (frame == NULL)
        return CAN_ERR_NULL;

    if (frame->length > CAN_MAX_DATA)
        return CAN_ERR_LENGTH;

    if (!can_validate_frame(frame))
        return CAN_ERR_CHECKSUM;

    int row = find_handler(frame->id);

    if (row < 0)
        return CAN_ERR_UNKNOWN_ID;

    uint8_t payload = handlers[row].payload_length;
    CanStatus status = can_check_protected(frame, payload, session->tick);

    if (status != CAN_OK)
        return status;

    if (frame->data[payload + 1] < session->next_sequence[row] ||
        session->accepted[row] >= handlers[row].max_per_tick)
        return CAN_ERR_DUPLICATE;

    return CAN_OK;
}

CanStatus can_dispatch_frame(const CanFrame *frame, CanSession *session,
                             SensorData_t *out)
{
    CanStatus status = can_check_frame(frame, session);

    if (status != CAN_OK)
        return status;

    int row = find_handler(frame->id);

    session->next_sequence[row] =
        (uint8_t)(frame->data[handlers[row].payload_length + 1] + 1);
    session->accepted[row]++;

    return handlers[row].handler(frame, out) ? CAN_OK : CAN_ERR_VALUE;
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
        case CAN_ERR_AUTH:       return "NOT AUTHENTIC";
        case CAN_ERR_STALE:      return "OLD MESSAGE";
        case CAN_ERR_DUPLICATE:  return "DUPLICATE";
        case CAN_ERR_VALUE:      return "INVALID VALUE";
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

CanFrame can_make_protected(uint16_t id, const uint8_t *payload,
                            uint8_t length, uint32_t tick, uint8_t sequence)
{
    uint8_t data[CAN_MAX_DATA] = {0};

    if (length > CAN_MAX_PAYLOAD)
        length = CAN_MAX_PAYLOAD;

    memcpy(data, payload, length);
    data[length] = (uint8_t)tick;
    data[length + 1] = sequence;

    CanFrame frame = can_make_frame(id, data,
                                    (uint8_t)(length + CAN_TRAILER_SIZE));

    auth_write_tag(frame.data + length + 2, calculate_tag(&frame));
    frame.checksum = can_calculate_checksum(&frame);
    return frame;
}
