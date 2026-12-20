#include "health.h"

/*
 * How many ticks a reading may be missing before the sensor is in FAULT.
 * Distances change quickly, temperatures slowly.
 */
static const uint32_t missing_limit[SENSOR_COUNT] =
{
    [SENSOR_SPEED]        = 2,
    [SENSOR_LIDAR]        = 1,
    [SENSOR_CAMERA]       = 1,
    [SENSOR_CLOSING]      = 1,
    [SENSOR_BATTERY_TEMP] = 3,
    [SENSOR_COOLANT_TEMP] = 3
};

void health_init(HealthMonitor *monitor)
{
    *monitor = (HealthMonitor){0};

    for (int i = 0; i < SENSOR_COUNT; i++)
        monitor->sensor[i].state = HEALTH_FAULT;
}

HealthState health_update(HealthMonitor *monitor, SensorId id, bool valid,
                          uint32_t tick)
{
    SensorHealth *s = &monitor->sensor[id];

    if (valid)
    {
        s->good_readings++;
        s->last_valid_tick = tick;

        /* The very first reading is accepted; later faults must be earned
           back, so that a loose contact does not switch the car on and off. */
        if (!s->seen || s->state != HEALTH_FAULT ||
            s->good_readings >= HEALTH_RECOVERY_READINGS)
            s->state = HEALTH_NORMAL;

        s->seen = true;
    }
    else
    {
        s->good_readings = 0;

        if (!s->seen || tick - s->last_valid_tick > missing_limit[id])
            s->state = HEALTH_FAULT;
        else if (s->state == HEALTH_NORMAL)
            s->state = HEALTH_DEGRADED;
    }

    return s->state;
}

bool health_usable(const HealthMonitor *monitor, SensorId id)
{
    return monitor->sensor[id].state != HEALTH_FAULT;
}

HealthState health_worst(HealthState a, HealthState b)
{
    return a > b ? a : b;
}

HealthState health_all_sensors(const HealthMonitor *monitor)
{
    HealthState worst = HEALTH_NORMAL;

    for (int i = 0; i < SENSOR_COUNT; i++)
        worst = health_worst(worst, monitor->sensor[i].state);

    return worst;
}

const char *health_name(HealthState state)
{
    static const char *const names[] = {"NORMAL", "DEGRADED", "FAULT"};

    return names[state];
}
