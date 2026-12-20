#ifndef VEHICLE_H
#define VEHICLE_H

#include <stdbool.h>
#include <stdint.h>

/* One tick is one second of vehicle time. Compare BATTERY_SECONDS_PER_TICK. */
#define TICK_SECONDS 1.0f

typedef enum
{
    CRUISE,
    SLOW,
    BRAKE,
    STOPPED

} VehicleState_t;

typedef enum
{
    MEDIA_OFF,
    MEDIA_PLAYING,
    MEDIA_MUTED

} MediaState_t;

/* Warnings are bit flags, so one integer holds any combination of them. */
#define WARN_OVERSPEED      (1u << 0)
#define WARN_LOW_BATTERY    (1u << 1)
#define WARN_OBSTACLE       (1u << 2)
#define WARN_V2V            (1u << 3)
#define WARN_COOLANT_HOT    (1u << 4)
#define WARN_BATTERY_HOT    (1u << 5)
#define WARN_FAULT_CODE     (1u << 6)
#define WARN_SECURITY       (1u << 7)
#define WARN_SENSOR         (1u << 8)
#define WARN_BATTERY_EMPTY  (1u << 9)
#define WARN_SENSOR_LOST    (1u << 10)

typedef struct
{
    VehicleState_t state;
    MediaState_t media;
    uint16_t warnings;

    float actual_speed;  /* km/h, measured; predicted if no valid reading */
    float target_speed;  /* km/h, chosen by the safety supervisor */
    float pwm_duty;      /* %, 0..100 */
    float brake_rate;    /* km/h per second, 0 = brakes released */

    bool fan_on;

} VehicleContext_t;

#endif
