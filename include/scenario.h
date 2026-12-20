#ifndef SCENARIO_H
#define SCENARIO_H

#include <stdbool.h>
#include <stdint.h>

#define SCENARIO_MAX_EVENTS 64
#define SCENARIO_TEXT_SIZE  32
#define SCENARIO_MAX_TICK   255 /* the tick travels in one CAN data byte */

typedef enum
{
    EV_DRIVER_SPEED,    /* km/h */
    EV_MEDIA,           /* 0 or 1 */
    EV_LIDAR,           /* metres */
    EV_CAMERA,          /* metres */
    EV_CLOSING,         /* m/s */
    EV_OBSTACLE_CLEAR,
    EV_ROAD_CLOSED,     /* row column */
    EV_V2V,             /* text */
    EV_COOLANT,         /* C */
    EV_BATTERY_TEMP,    /* C */
    EV_OBD_READ,
    EV_OBD_CLEAR,

    /* Attacks by someone who does not know the key. */
    EV_ATTACK_UNKNOWN,
    EV_ATTACK_LENGTH,
    EV_ATTACK_FLOOD,    /* total speed frames in the tick */
    EV_ATTACK_CHECKSUM,
    EV_ATTACK_REPLAY,   /* repeat the speed frame of the previous tick */
    EV_ATTACK_DUPLICATE,/* repeat the speed frame of this tick */
    EV_SPOOF_SPEED,     /* km/h, everything correct except the tag */
    EV_V2V_FORGED,      /* text, wrong tag */
    EV_V2V_UNKNOWN,     /* text, correct tag but unknown sender */
    EV_V2V_REPLAY,      /* repeat the last genuine packet */

    /* Faults of genuine parts. */
    EV_FAULTY_SPEED,    /* km/h: the sensor itself reports a false value */
    EV_FAULTY_DRIVER,   /* km/h: driver request beyond the permitted range */
    EV_DROP,            /* sensor, ticks: the sensor sends nothing */
    EV_SIM_DELAY,       /* ms: the sensor process answers late */
    EV_SIM_EXIT         /* the sensor process ends unexpectedly */

} EventType;

typedef struct
{
    uint32_t tick;
    EventType type;
    float a;
    float b;
    char text[SCENARIO_TEXT_SIZE];

} ScenarioEvent;

typedef struct
{
    uint32_t duration;  /* last tick, inclusive */
    uint8_t initial_soc;
    uint16_t v2v_port;
    int ipc_timeout_ms; /* waiting time per attempt */
    float pid_kp;
    float pid_ki;
    float pid_kd;
    ScenarioEvent events[SCENARIO_MAX_EVENTS];
    uint32_t event_count;

} Scenario;

/* Read a scenario file. Prints the file name and line of the first error. */
bool scenario_load(const char *path, Scenario *scenario);

#endif
