#ifndef BATTERY_H
#define BATTERY_H

#include <stdbool.h>

#define BATTERY_CAPACITY_AH      50.0f
#define BATTERY_DRIVE_CURRENT_A  100.0f

/*
 * The assignment uses two clocks. Vehicle time advances 1 s per tick (see
 * TICK_SECONDS in vehicle.h). For coulomb counting only, a tick counts as 10 s.
 */
#define BATTERY_SECONDS_PER_TICK 10.0f

#define BATTERY_REGEN_PER_KMH    0.02f /* % of charge per km/h lost */
#define BATTERY_LOW_PERCENT      20.0f
#define BATTERY_LOW_RELEASE      25.0f /* limit is lifted again here */

typedef struct
{
    float soc;      /* state of charge, 0..100 % */
    bool low;       /* latched below 20 %, released at 25 % */
    bool depleted;  /* latched at 0 %: no energy left for the motor */

} Battery;

void battery_init(Battery *battery, float soc);

/* Percent of capacity used by a current flowing for some seconds. */
float battery_discharge_percent(float amps, float seconds);

/*
 * Account for one tick: discharge if the motor was driven, then add the energy
 * recovered from speed lost under braking. Keeps the SOC within 0..100 %.
 */
void battery_update(Battery *battery, bool driving, float braked_kmh);

#endif
