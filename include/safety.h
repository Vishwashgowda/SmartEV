#ifndef SAFETY_H
#define SAFETY_H

#include <stdbool.h>

#include "vehicle.h"

#define LOW_BATTERY_SPEED_KMH 30.0f

/* Lower number = higher priority. The order is fixed by the assignment. */
typedef enum
{
    PRIORITY_BATTERY_FAULT = 1,
    PRIORITY_OBSTACLE,
    PRIORITY_V2V,
    PRIORITY_LOW_BATTERY,
    PRIORITY_DRIVER

} SafetyPriority;

/* Everything that may ask for control of the vehicle's speed. */
typedef struct
{
    bool battery_fault;
    bool obstacle;
    bool v2v_warning;
    bool low_battery;
    bool battery_empty;
    float driver_speed;

} SafetyRequests;

typedef struct
{
    SafetyPriority priority;
    VehicleState_t state;
    float target_speed;

} SafetyDecision;

/*
 * The only place where conflicting requests are resolved. It is a pure
 * function: the same requests always give the same decision.
 */
SafetyDecision safety_arbitrate(const SafetyRequests *requests);

const char *safety_priority_name(SafetyPriority priority);

#endif
