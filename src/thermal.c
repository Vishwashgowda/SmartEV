#include "thermal.h"

bool thermal_fan_update(bool fan_on, float coolant_c)
{
    if (coolant_c >= FAN_ON_C)
        return true;

    if (coolant_c <= FAN_OFF_C)
        return false;

    return fan_on;
}

bool thermal_battery_overheated(float battery_c)
{
    return battery_c > BATTERY_MAX_TEMP_C;
}
