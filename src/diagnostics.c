#include <stdio.h>
#include <stdlib.h>

#include "diagnostics.h"
#include "log.h"
#include "thermal.h"

#define OBD_NEGATIVE           0x7F
#define OBD_ERR_NOT_SUPPORTED  0x12
#define OBD_ERR_CONDITIONS     0x22

bool dtc_contains(const DtcList *list, uint16_t code)
{
    for (const DtcNode *node = list->head; node != NULL; node = node->next)
    {
        if (node->code == code)
            return true;
    }

    return false;
}

bool dtc_add(DtcList *list, uint16_t code, uint32_t tick)
{
    if (dtc_contains(list, code))
        return false;

    DtcNode *node = malloc(sizeof(*node));

    if (node == NULL)
        return false;

    node->code = code;
    node->tick = tick;
    node->next = list->head; /* insert at the front */
    list->head = node;
    return true;
}

unsigned dtc_count(const DtcList *list)
{
    unsigned count = 0;

    for (const DtcNode *node = list->head; node != NULL; node = node->next)
        count++;

    return count;
}

void dtc_clear_all(DtcList *list)
{
    while (list->head != NULL)
    {
        DtcNode *next = list->head->next; /* save before freeing */

        free(list->head);
        list->head = next;
    }
}

bool diagnostics_try_clear(DtcList *list, float battery_temp)
{
    if (thermal_battery_overheated(battery_temp))
        return false;

    dtc_clear_all(list);
    return true;
}

void dtc_format(uint16_t code, char text[6])
{
    /* The top two bits select the system, the rest are four digits. */
    static const char system[] = {'P', 'C', 'B', 'U'};

    snprintf(text, 6, "%c%u%03X", system[code >> 14],
             (unsigned)((code >> 12) & 0x3), (unsigned)(code & 0xFFF));
}

static CanFrame respond(const uint8_t *data, uint8_t length)
{
    return can_make_frame(CAN_ID_OBD_RESPONSE, data, length);
}

static CanFrame respond_error(uint8_t mode, uint8_t reason)
{
    uint8_t data[] = {OBD_NEGATIVE, mode, reason};

    return respond(data, sizeof(data));
}

/* Round and limit to one byte. Converting 260.0f directly is undefined in C. */
static uint8_t to_byte(float value)
{
    if (value <= 0.0f)
        return 0;

    return value >= 255.0f ? 255 : (uint8_t)(value + 0.5f);
}

static CanFrame handle_live_data(uint8_t pid, const ObdReadings *readings)
{
    uint8_t data[] = {OBD_MODE_LIVE_DATA + OBD_POSITIVE, pid, 0};

    switch (pid)
    {
        case OBD_PID_SPEED:
            data[2] = to_byte(readings->speed);
            log_msg("OBD", "PID 0x0D vehicle speed   : %.0f km/h",
                    readings->speed);
            break;

        case OBD_PID_COOLANT: /* sent with an offset of 40 degrees */
            data[2] = to_byte(readings->coolant_temp + 40.0f);
            log_msg("OBD", "PID 0x05 coolant temp    : %.0f C",
                    readings->coolant_temp);
            break;

        case OBD_PID_BATTERY: /* 0..100 % is sent as 0..255 */
            data[2] = to_byte(readings->battery_soc * 255.0f / 100.0f);
            log_msg("OBD", "PID 0x5B battery charge  : %.1f %%",
                    readings->battery_soc);
            break;

        default:
            log_msg("OBD", "PID 0x%02X not supported", pid);
            return respond_error(OBD_MODE_LIVE_DATA, OBD_ERR_NOT_SUPPORTED);
    }

    return respond(data, sizeof(data));
}

static CanFrame handle_read_dtc(const DtcList *list)
{
    uint8_t data[CAN_MAX_DATA] = {OBD_MODE_READ_DTC + OBD_POSITIVE,
                                  (uint8_t)dtc_count(list)};
    uint8_t length = 2;

    if (list->head == NULL)
        log_msg("OBD", "Fault codes: none");

    for (const DtcNode *node = list->head; node != NULL; node = node->next)
    {
        char text[6];

        dtc_format(node->code, text);
        log_msg("OBD", "Fault code : %s (stored at t=%u s)", text,
                (unsigned)node->tick);

        if (length + 2 <= CAN_MAX_DATA)
        {
            data[length++] = (uint8_t)(node->code >> 8);
            data[length++] = (uint8_t)(node->code & 0xFF);
        }
    }

    return respond(data, length);
}

static CanFrame handle_clear_dtc(const ObdReadings *readings, DtcList *list)
{
    if (!readings->battery_temp_ok)
    {
        log_msg("OBD", "Clear fault codes: REFUSED, battery temperature is "
                "unknown");
        return respond_error(OBD_MODE_CLEAR_DTC, OBD_ERR_CONDITIONS);
    }

    if (!diagnostics_try_clear(list, readings->battery_temp))
    {
        log_msg("OBD", "Clear fault codes: REFUSED, battery %.0f C is above "
                "%.0f C", readings->battery_temp, BATTERY_MAX_TEMP_C);
        return respond_error(OBD_MODE_CLEAR_DTC, OBD_ERR_CONDITIONS);
    }

    log_msg("OBD", "Clear fault codes: ACCEPTED, battery %.0f C",
            readings->battery_temp);

    uint8_t data[] = {OBD_MODE_CLEAR_DTC + OBD_POSITIVE};
    return respond(data, sizeof(data));
}

CanFrame diagnostics_handle(ObdRequest request, const ObdReadings *readings,
                            DtcList *list)
{
    switch (request.mode)
    {
        case OBD_MODE_LIVE_DATA:
            return handle_live_data(request.pid, readings);
        case OBD_MODE_READ_DTC:
            return handle_read_dtc(list);
        case OBD_MODE_CLEAR_DTC:
            return handle_clear_dtc(readings, list);
        default:
            log_msg("OBD", "Mode 0x%02X not supported", request.mode);
            return respond_error(request.mode, OBD_ERR_NOT_SUPPORTED);
    }
}
