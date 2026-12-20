#ifndef THERMAL_H
#define THERMAL_H

#include <stdbool.h>

#define FAN_ON_C           90.0f
#define FAN_OFF_C          80.0f
#define BATTERY_MAX_TEMP_C 60.0f

/* Hysteresis: between the two limits the fan keeps its previous state. */
bool thermal_fan_update(bool fan_on, float coolant_c);

bool thermal_battery_overheated(float battery_c);

#endif
