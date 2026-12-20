#ifndef SENSOR_H
#define SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#define OBD_QUEUE_SIZE  8
#define ROAD_QUEUE_SIZE 8

/* Largest values accepted from the network, whatever the sender claims. */
#define MAX_DRIVER_SPEED_KMH 120
#define MAX_SENSOR_SPEED_KMH 250
#define MAX_RANGE_M          200.0f
#define MAX_CLOSING_MPS      100.0f

/* Sensors that must report in every tick. */
typedef enum
{
    SENSOR_SPEED,
    SENSOR_LIDAR,
    SENSOR_CAMERA,
    SENSOR_CLOSING,
    SENSOR_BATTERY_TEMP,
    SENSOR_COOLANT_TEMP,
    SENSOR_COUNT

} SensorId;

const char *sensor_name(SensorId id);

typedef struct
{
    uint8_t mode;
    uint8_t pid;

} ObdRequest;

typedef struct
{
    uint8_t row;
    uint8_t col;

} RoadClosure;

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

    /* Valid for one tick: cleared by the controller before each new one. */
    bool received[SENSOR_COUNT]; /* a new reading arrived in this tick */
    RoadClosure closures[ROAD_QUEUE_SIZE];
    uint8_t closure_count;
    ObdRequest obd[OBD_QUEUE_SIZE];
    uint8_t obd_count;

    /* Sent once at key-on. */
    bool soc_received;
    float battery_soc;   /* %    */

} SensorData_t;

#endif
