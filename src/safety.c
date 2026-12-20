#include "safety.h"
#include "v2v.h"

static float lower_of(float a, float b)
{
    return a < b ? a : b;
}

SafetyDecision safety_arbitrate(const SafetyRequests *r)
{
    /* Checked from highest to lowest priority. The first match wins. */
    if (r->battery_fault)
        return (SafetyDecision){PRIORITY_BATTERY_FAULT, STOPPED, 0.0f};

    if (r->obstacle)
        return (SafetyDecision){PRIORITY_OBSTACLE, BRAKE, 0.0f};

    /* A speed limit never makes the car faster than the driver asked for. */
    if (r->v2v_warning)
        return (SafetyDecision){PRIORITY_V2V, SLOW,
                                lower_of(V2V_SPEED_KMH, r->driver_speed)};

    if (r->battery_empty)
        return (SafetyDecision){PRIORITY_LOW_BATTERY, STOPPED, 0.0f};

    if (r->low_battery)
        return (SafetyDecision){PRIORITY_LOW_BATTERY, SLOW,
                                lower_of(LOW_BATTERY_SPEED_KMH,
                                         r->driver_speed)};

    return (SafetyDecision){PRIORITY_DRIVER,
                            r->driver_speed > 0.0f ? CRUISE : STOPPED,
                            r->driver_speed};
}

const char *safety_priority_name(SafetyPriority priority)
{
    switch (priority)
    {
        case PRIORITY_BATTERY_FAULT: return "BATTERY FAULT";
        case PRIORITY_OBSTACLE:      return "OBSTACLE";
        case PRIORITY_V2V:           return "V2V WARNING";
        case PRIORITY_LOW_BATTERY:   return "LOW BATTERY";
        case PRIORITY_DRIVER:        return "DRIVER REQUEST";
    }

    return "?";
}
