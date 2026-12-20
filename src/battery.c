#include "battery.h"

static void update_status(Battery *battery)
{
    if (battery->soc > 100.0f)
        battery->soc = 100.0f;

    if (battery->soc <= 0.0f)
    {
        battery->soc = 0.0f;
        battery->depleted = true;
    }

    /*
     * Hysteresis: slowing to 30 km/h recovers a little charge. Without a
     * separate release level, SOC would cross 20 % repeatedly and the speed
     * limit would switch on and off.
     */
    if (battery->soc < BATTERY_LOW_PERCENT)
        battery->low = true;
    else if (battery->soc >= BATTERY_LOW_RELEASE)
        battery->low = false;
}

void battery_init(Battery *battery, float soc)
{
    *battery = (Battery){.soc = soc};
    update_status(battery);
}

float battery_discharge_percent(float amps, float seconds)
{
    float amp_hours = amps * seconds / 3600.0f;

    return amp_hours / BATTERY_CAPACITY_AH * 100.0f;
}

void battery_update(Battery *battery, bool driving, float braked_kmh)
{
    if (driving)
        battery->soc -= battery_discharge_percent(BATTERY_DRIVE_CURRENT_A,
                                                  BATTERY_SECONDS_PER_TICK);

    if (braked_kmh > 0.0f)
        battery->soc += braked_kmh * BATTERY_REGEN_PER_KMH;

    update_status(battery);
}
