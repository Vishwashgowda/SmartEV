#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>

#include "vehicle.h"

#define LOW_BATTERY_SPEED_KMH 30.0f
#define DEGRADED_SPEED_KMH    50.0f /* one of the distance sensors is lost */

/* Lower number = higher priority. The order is fixed by the assignment. */
typedef enum
{
    PRIORITY_BATTERY_FAULT = 1,
    PRIORITY_OBSTACLE,
    PRIORITY_V2V,
    PRIORITY_LOW_BATTERY,
    PRIORITY_DRIVER

} SafetyPriority;

/*
 * Why the car does what it does, most important first. The assignment defines
 * five priorities. Conditions it does not mention are placed in the level of
 * the danger they may hide:
 *
 *   level 1: the car cannot be operated safely at all
 *   level 2: an obstacle is there, or cannot be ruled out
 *   level 4: the car may drive, but only slowly
 */
typedef enum
{
    REASON_BATTERY_FAULT,
    REASON_SPEED_LOST,
    REASON_BATTERY_TEMP_LOST,
    REASON_BATTERY_EMPTY,
    REASON_OBSTACLE,
    REASON_RANGE_LOST,
    REASON_V2V,
    REASON_LOW_BATTERY,
    REASON_SENSOR_DEGRADED,
    REASON_DRIVER,
    REASON_COUNT

} SafetyReason;

/* All requests for control of the speed, indexed by their reason. */
typedef struct
{
    bool active[REASON_COUNT]; /* REASON_DRIVER is always treated as active */
    float driver_speed;

} SafetyRequests;

typedef struct
{
    SafetyReason reason;
    SafetyPriority priority;
    VehicleState_t state;
    float target_speed;

} SafetyDecision;

/*
 * The only place where conflicting requests are resolved. It is a pure
 * function: the same requests always give the same decision.
 */
SafetyDecision safety_arbitrate(const SafetyRequests *requests);

const char *safety_reason_name(SafetyReason reason);

#endif
