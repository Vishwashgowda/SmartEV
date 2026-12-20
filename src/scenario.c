#include <stdio.h>
#include <string.h>

#include "scenario.h"

typedef struct
{
    const char *name;
    EventType type;
    int numbers; /* how many numeric arguments the event needs */
    float min;
    float max;

} EventSpec;

static const EventSpec event_specs[] =
{
    {"driver_speed",    EV_DRIVER_SPEED,    1, 0, 120},
    {"media",           EV_MEDIA,           1, 0, 1},
    {"lidar",           EV_LIDAR,           1, 0, 200},
    {"camera",          EV_CAMERA,          1, 0, 200},
    {"closing",         EV_CLOSING,         1, 0, 100},
    {"obstacle_clear",  EV_OBSTACLE_CLEAR,  0, 0, 0},
    {"road_closed",     EV_ROAD_CLOSED,     2, 0, 255},
    {"v2v",             EV_V2V,             0, 0, 0},
    {"coolant",         EV_COOLANT,         1, 0, 255},
    {"battery_temp",    EV_BATTERY_TEMP,    1, 0, 255},
    {"attack_unknown",  EV_ATTACK_UNKNOWN,  0, 0, 0},
    {"attack_length",   EV_ATTACK_LENGTH,   0, 0, 0},
    {"attack_flood",    EV_ATTACK_FLOOD,    1, 1, 200},
    {"attack_checksum", EV_ATTACK_CHECKSUM, 0, 0, 0},
    {"spoof_speed",     EV_SPOOF_SPEED,     1, 0, 255},
    {"obd_read",        EV_OBD_READ,        0, 0, 0},
    {"obd_clear",       EV_OBD_CLEAR,       0, 0, 0}
};

static bool in_range(float value, float min, float max)
{
    return value >= min && value <= max;
}

static bool parse_setting(const char *line, Scenario *s)
{
    char key[32];
    float value;

    if (sscanf(line, "set %31s %f", key, &value) != 2)
        return false;

    if (strcmp(key, "duration") == 0 && in_range(value, 1, SCENARIO_MAX_TICK))
        s->duration = (uint32_t)value;
    else if (strcmp(key, "initial_soc") == 0 && in_range(value, 0, 100))
        s->initial_soc = (uint8_t)value;
    else if (strcmp(key, "v2v_port") == 0 && in_range(value, 0, 65535))
        s->v2v_port = (uint16_t)value;
    else if (strcmp(key, "pid_kp") == 0 && in_range(value, 0, 1000))
        s->pid_kp = value;
    else if (strcmp(key, "pid_ki") == 0 && in_range(value, 0, 1000))
        s->pid_ki = value;
    else if (strcmp(key, "pid_kd") == 0 && in_range(value, 0, 1000))
        s->pid_kd = value;
    else
        return false;

    return true;
}

static bool parse_event(const char *line, Scenario *s)
{
    char name[32];
    unsigned tick;
    int used = 0;

    if (s->event_count >= SCENARIO_MAX_EVENTS)
        return false;

    if (sscanf(line, "at %u %31s%n", &tick, name, &used) != 2)
        return false;

    const char *args = line + used;

    for (size_t i = 0; i < sizeof(event_specs) / sizeof(event_specs[0]); i++)
    {
        const EventSpec *spec = &event_specs[i];

        if (strcmp(name, spec->name) != 0)
            continue;

        ScenarioEvent event = {.tick = tick, .type = spec->type};

        if (spec->type == EV_V2V)
        {
            if (sscanf(args, "%31s", event.text) != 1)
                return false;
        }
        else if (spec->numbers > 0)
        {
            if (sscanf(args, "%f %f", &event.a, &event.b) < spec->numbers)
                return false;

            if (!in_range(event.a, spec->min, spec->max) ||
                (spec->numbers == 2 &&
                 !in_range(event.b, spec->min, spec->max)))
                return false;
        }

        s->events[s->event_count++] = event;
        return true;
    }

    return false;
}

bool scenario_load(const char *path, Scenario *scenario)
{
    FILE *file = fopen(path, "r");

    if (file == NULL)
    {
        perror(path);
        return false;
    }

    /* Defaults used when the file does not set a value. */
    *scenario = (Scenario){.duration = 70, .initial_soc = 80, .v2v_port = 0,
                           .pid_kp = 4.0f, .pid_ki = 0.8f, .pid_kd = 0.5f};

    char line[160];
    unsigned number = 0;
    bool ok = true;

    while (ok && fgets(line, sizeof(line), file) != NULL)
    {
        number++;
        line[strcspn(line, "#\r\n")] = '\0'; /* strip comment and newline */

        const char *start = line + strspn(line, " \t");

        if (*start == '\0')
            continue;

        if (strncmp(start, "set ", 4) == 0)
            ok = parse_setting(start, scenario);
        else
            ok = parse_event(start, scenario);

        if (!ok)
            fprintf(stderr, "%s:%u: invalid line: %s\n", path, number, start);
    }

    if (ferror(file))
    {
        perror(path);
        ok = false;
    }

    fclose(file);
    return ok;
}
