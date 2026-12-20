#include "safety.h"
#include "v2v.h"

typedef struct
{
    const char *name;
    SafetyPriority priority;
    VehicleState_t state;
    float speed_limit; /* km/h */

} SafetyRule;

/* One row per reason, in the same order as the enum. */
static const SafetyRule rules[REASON_COUNT] =
{
    [REASON_BATTERY_FAULT] =
        {"BATTERY FAULT", PRIORITY_BATTERY_FAULT, STOPPED, 0.0f},
    [REASON_SPEED_LOST] =
        {"SPEED SENSOR LOST", PRIORITY_BATTERY_FAULT, STOPPED, 0.0f},
    [REASON_BATTERY_TEMP_LOST] =
        {"BATTERY TEMPERATURE UNKNOWN", PRIORITY_BATTERY_FAULT, STOPPED, 0.0f},
    [REASON_BATTERY_EMPTY] =
        {"BATTERY EMPTY", PRIORITY_BATTERY_FAULT, STOPPED, 0.0f},
    [REASON_OBSTACLE] =
        {"OBSTACLE", PRIORITY_OBSTACLE, BRAKE, 0.0f},
    [REASON_RANGE_LOST] =
        {"DISTANCE SENSORS LOST", PRIORITY_OBSTACLE, BRAKE, 0.0f},
    [REASON_V2V] =
        {"V2V WARNING", PRIORITY_V2V, SLOW, V2V_SPEED_KMH},
    [REASON_LOW_BATTERY] =
        {"LOW BATTERY", PRIORITY_LOW_BATTERY, SLOW, LOW_BATTERY_SPEED_KMH},
    [REASON_SENSOR_DEGRADED] =
        {"DISTANCE SENSOR DEGRADED", PRIORITY_LOW_BATTERY, SLOW,
         DEGRADED_SPEED_KMH},
    [REASON_DRIVER] =
        {"DRIVER REQUEST", PRIORITY_DRIVER, CRUISE, 0.0f}
};

SafetyDecision safety_arbitrate(const SafetyRequests *r)
{
    /* Checked from highest to lowest priority. The first match wins. */
    for (int i = 0; i < REASON_DRIVER; i++)
    {
        if (!r->active[i])
            continue;

        /* A limit never makes the car faster than the driver asked for. */
        float target = rules[i].speed_limit < r->driver_speed
                           ? rules[i].speed_limit : r->driver_speed;

        return (SafetyDecision){(SafetyReason)i, rules[i].priority,
                                rules[i].state, target};
    }

    return (SafetyDecision){REASON_DRIVER, PRIORITY_DRIVER,
                            r->driver_speed > 0.0f ? CRUISE : STOPPED,
                            r->driver_speed};
}

const char *safety_reason_name(SafetyReason reason)
{
    return rules[reason].name;
}
