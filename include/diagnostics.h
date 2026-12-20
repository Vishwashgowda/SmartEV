#ifndef DIAGNOSTICS_H
#define DIAGNOSTICS_H

#include <stdbool.h>
#include <stdint.h>

#include "can.h"
#include "sensor.h"

#define DTC_BATTERY_OVERHEAT 0x0A7E /* P0A7E */

#define OBD_MODE_LIVE_DATA   0x01
#define OBD_MODE_READ_DTC    0x03
#define OBD_MODE_CLEAR_DTC   0x04
#define OBD_POSITIVE         0x40 /* response mode = request mode + 0x40 */
#define OBD_PID_COOLANT      0x05
#define OBD_PID_SPEED        0x0D
#define OBD_PID_BATTERY      0x5B

/* One stored diagnostic trouble code: a node of a singly linked list. */
typedef struct DtcNode
{
    uint16_t code;
    uint32_t tick; /* when it was first detected */
    struct DtcNode *next;

} DtcNode;

typedef struct
{
    DtcNode *head;

} DtcList;

/* Store a code. Returns false if it is already stored or memory ran out. */
bool dtc_add(DtcList *list, uint16_t code, uint32_t tick);
bool dtc_contains(const DtcList *list, uint16_t code);
unsigned dtc_count(const DtcList *list);

/* Free all nodes. */
void dtc_clear_all(DtcList *list);

/* Clear the codes, but only when the battery is at 60 C or below. */
bool diagnostics_try_clear(DtcList *list, float battery_temp);

/* Write a code in its usual form, e.g. 0x0A7E -> "P0A7E". */
void dtc_format(uint16_t code, char text[6]);

typedef struct
{
    float speed;
    float coolant_temp;
    float battery_soc;
    float battery_temp;
    bool battery_temp_ok; /* false: the temperature is unknown */

} ObdReadings;

/*
 * Answer one scan tool request: logs it in readable form and returns the
 * OBD-II-style response frame (ID 0x7E8).
 */
CanFrame diagnostics_handle(ObdRequest request, const ObdReadings *readings,
                            DtcList *list);

#endif
