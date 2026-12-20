#ifndef SENSOR_H
#define SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#define OBD_QUEUE_SIZE 8

typedef struct
{
    uint8_t mode;
    uint8_t pid;

} ObdRequest;

/*
 * Values decoded from validated CAN frames. Only the CAN handlers in can.c
 * write here, so a rejected frame cannot change any of these fields.
 */
typedef struct
{
    /* Periodic sensors: hold the last valid value. */
    float speed;         /* km/h */
    float battery_temp;  /* C    */
    float coolant_temp;  /* C    */
    float lidar_m;
    float camera_m;
    float closing_mps;

    /* Driver inputs. */
    float driver_speed;  /* km/h */
    bool media_on;

    /* One-shot events: cleared by the controller once consumed. */
    bool speed_received;
    bool soc_received;
    float battery_soc;   /* %    */
    bool road_closed;
    uint8_t closed_row;
    uint8_t closed_col;
    ObdRequest obd[OBD_QUEUE_SIZE];
    uint8_t obd_count;

} SensorData_t;

#endif
