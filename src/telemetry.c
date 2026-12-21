#include <math.h>
#include <string.h>

#include "telemetry.h"

static const char *const columns[] =
{
    /* The original 21 columns: order and formatting must not change. */
    "time", "state", "reason", "speed_kmh", "target_kmh", "pwm_percent",
    "brake_kmh_per_s", "soc_percent", "battery_temp_c", "coolant_temp_c",
    "fan", "warnings", "row", "column", "health", "speed", "lidar", "camera",
    "closing", "battery_temp", "coolant",

    /* Appended later. */
    "media", "priority", "driver_kmh", "distance_m", "ttc_s", "v2v_active",
    "can_accepted", "can_rejected", "can_not_authentic", "can_stale",
    "can_duplicate", "can_flooded", "speed_implausible", "v2v_dropped",
    "dtc_count", "dtc_codes", "route_moves_left", "route_exists", "arrived"
};

#define COLUMN_COUNT (sizeof(columns) / sizeof(columns[0]))

size_t telemetry_column_count(void)
{
    return COLUMN_COUNT;
}

const char *telemetry_column_name(size_t index)
{
    return index < COLUMN_COUNT ? columns[index] : NULL;
}

bool telemetry_write_header(FILE *file)
{
    for (size_t i = 0; i < COLUMN_COUNT; i++)
        fprintf(file, "%s%s", i ? "," : "", columns[i]);

    fputc('\n', file);
    return !ferror(file);
}

/*
 * A text field. Quotes are needed only if it contains a comma, a quote or a
 * line break; our names never do, so the original columns stay unchanged.
 */
static void write_text(FILE *file, const char *text)
{
    if (strpbrk(text, ",\"\r\n") == NULL)
    {
        fputs(text, file);
        return;
    }

    fputc('"', file);

    for (const char *p = text; *p != '\0'; p++)
    {
        if (*p == '"')
            fputc('"', file);

        fputc(*p, file);
    }

    fputc('"', file);
}

/* A value that may be unknown: an empty field, never a misleading zero. */
static void write_optional(FILE *file, bool known, float value)
{
    if (known)
        fprintf(file, "%.2f", value);
}

bool telemetry_write_row(FILE *file, const TelemetrySnapshot *s)
{
    fprintf(file, "%u,", (unsigned)s->tick);
    write_text(file, s->state);
    fputc(',', file);
    write_text(file, s->reason);
    fprintf(file, ",%.1f,%.0f,%.0f,%.0f,%.2f,", s->speed_kmh, s->target_kmh,
            s->pwm_percent, s->brake_kmh_per_s, s->soc_percent);
    write_optional(file, s->battery_temp_known, s->battery_temp_c);
    fputc(',', file);
    write_optional(file, s->coolant_temp_known, s->coolant_temp_c);
    fprintf(file, ",%d,0x%03X,%u,%u,", s->fan_on, s->warnings, s->row,
            s->col);
    write_text(file, s->health);

    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        fputc(',', file);
        write_text(file, s->sensor_health[i]);
    }

    /* Appended columns. */
    fputc(',', file);
    write_text(file, s->media);
    fprintf(file, ",%d,%.0f,", s->priority, s->driver_kmh);
    write_optional(file, s->distance_known, s->distance_m);
    fputc(',', file);

    if (s->distance_known && isinf(s->ttc_s))
        fputs("inf", file);
    else
        write_optional(file, s->distance_known, s->ttc_s);

    fprintf(file, ",%d,%u,%u,%u,%u,%u,%u,%u,%u,%u,", s->v2v_active,
            (unsigned)s->can_accepted, (unsigned)s->can_rejected,
            (unsigned)s->can_not_authentic, (unsigned)s->can_stale,
            (unsigned)s->can_duplicate, (unsigned)s->can_flooded,
            (unsigned)s->speed_implausible, (unsigned)s->v2v_dropped,
            s->dtc_count);
    write_text(file, s->dtc_codes);
    fprintf(file, ",%u,%d,%d\n", s->route_moves_left, s->route_exists,
            s->arrived);

    return !ferror(file);
}

int telemetry_split_line(char *line, char *fields[], int max_fields)
{
    int count = 0;
    char *read = line;

    line[strcspn(line, "\r\n")] = '\0';

    for (;;)
    {
        if (count == max_fields)
            return -1;

        char *write = read;

        fields[count++] = write;

        if (*read == '"')
        {
            read++;

            for (;;)
            {
                if (*read == '\0')
                    return -1;              /* quote not closed */

                if (*read == '"' && read[1] == '"')
                {
                    *write++ = '"';
                    read += 2;
                }
                else if (*read == '"')
                {
                    read++;
                    break;
                }
                else
                {
                    *write++ = *read++;
                }
            }

            if (*read != ',' && *read != '\0')
                return -1;                  /* text after the closing quote */
        }
        else
        {
            while (*read != ',' && *read != '\0')
            {
                if (*read == '"')
                    return -1;              /* quote inside a plain field */

                *write++ = *read++;
            }
        }

        bool more = *read == ',';

        *write = '\0';

        if (!more)
            return count;

        read++;
    }
}
