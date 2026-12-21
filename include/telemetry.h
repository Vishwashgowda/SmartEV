#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "sensor.h"

/*
 * Telemetry: one snapshot of the controller per tick, and the CSV format that
 * carries it to every presentation interface (terminal dashboard, web replay,
 * spreadsheets). The controller fills the snapshot; nothing here makes a
 * decision, and no interface ever reads controller internals directly.
 *
 * The first 21 columns are the original telemetry.csv format and keep their
 * order and formatting. Newer columns are only ever appended.
 */
#define TELEMETRY_MAX_DTC_TEXT 48  /* "P0A7E P0A7F ..." */

typedef struct
{
    uint32_t tick;
    const char *state;          /* CRUISE, SLOW, BRAKE, STOPPED */
    const char *reason;         /* who is in control */
    float speed_kmh;            /* measured, or predicted if not trusted */
    float target_kmh;           /* chosen by the safety supervisor */
    float pwm_percent;
    float brake_kmh_per_s;
    float soc_percent;
    bool battery_temp_known;    /* false: the value is not written */
    float battery_temp_c;
    bool coolant_temp_known;
    float coolant_temp_c;
    bool fan_on;
    uint16_t warnings;          /* WARN_* bit flags */
    uint8_t row;
    uint8_t col;
    const char *health;         /* overall: NORMAL, DEGRADED, FAULT */
    const char *sensor_health[SENSOR_COUNT];

    /* Appended columns. */
    const char *media;          /* OFF, PLAYING, MUTED */
    int priority;               /* 1..5, as in the assignment */
    float driver_kmh;           /* speed requested by the driver */
    bool distance_known;        /* false while both distance sensors are lost */
    float distance_m;           /* fused obstacle distance */
    float ttc_s;                /* INFINITY when nothing is approaching */
    bool v2v_active;            /* V2V speed limit in force */
    uint32_t can_accepted;
    uint32_t can_rejected;      /* all reasons together */
    uint32_t can_not_authentic;
    uint32_t can_stale;
    uint32_t can_duplicate;
    uint32_t can_flooded;
    uint32_t speed_implausible;
    uint32_t v2v_dropped;
    unsigned dtc_count;
    char dtc_codes[TELEMETRY_MAX_DTC_TEXT]; /* separated by spaces */
    unsigned route_moves_left;  /* 0 also when no route exists */
    bool route_exists;
    bool arrived;

} TelemetrySnapshot;

/* Number of columns, and the name of each. */
size_t telemetry_column_count(void);
const char *telemetry_column_name(size_t index);

/* Write the header line, or one row. Both return false on a write error. */
bool telemetry_write_header(FILE *file);
bool telemetry_write_row(FILE *file, const TelemetrySnapshot *snapshot);

/*
 * Reader side, for interfaces: split one CSV line in place into fields.
 * Handles quoted fields ("a,b" and doubled quotes). Removes the line end.
 * Returns the number of fields, or -1 for a malformed line.
 */
int telemetry_split_line(char *line, char *fields[], int max_fields);

#endif
