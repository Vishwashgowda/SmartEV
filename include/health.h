#ifndef HEALTH_H
#define HEALTH_H

#include <stdbool.h>
#include <stdint.h>

#include "sensor.h"

/* Valid readings in a row that end a sensor fault. */
#define HEALTH_RECOVERY_READINGS 3

typedef enum
{
    HEALTH_NORMAL,
    HEALTH_DEGRADED, /* reading missing: the last value is still used */
    HEALTH_FAULT     /* missing for too long: the value must not be used */

} HealthState;

typedef struct
{
    HealthState state;
    uint32_t last_valid_tick;
    uint32_t good_readings;  /* valid readings in a row */
    bool seen;               /* at least one valid reading so far */

} SensorHealth;

typedef struct
{
    SensorHealth sensor[SENSOR_COUNT];

} HealthMonitor;

/* All sensors start in FAULT: "never received" is not the same as zero. */
void health_init(HealthMonitor *monitor);

/*
 * Call once per tick and sensor. valid tells whether a trustworthy reading
 * arrived in this tick. Returns the new state.
 */
HealthState health_update(HealthMonitor *monitor, SensorId id, bool valid,
                          uint32_t tick);

/* May the stored value of this sensor still be used? */
bool health_usable(const HealthMonitor *monitor, SensorId id);

HealthState health_worst(HealthState a, HealthState b);
HealthState health_all_sensors(const HealthMonitor *monitor);

const char *health_name(HealthState state);

#endif
