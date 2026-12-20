#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "scenario.h"
#include "sensor.h"

#define MAX_WORDS 5 /* longest valid line: at TICK road_closed ROW COLUMN */

typedef struct
{
    const char *name;
    EventType type;
    bool text;    /* the first argument is a word */
    int numbers;  /* numeric arguments after it */
    bool whole;   /* only whole numbers */
    float min;
    float max;

} EventSpec;

static const EventSpec event_specs[] =
{
    {"driver_speed",     EV_DRIVER_SPEED,     false, 1, true,  0, 120},
    {"media",            EV_MEDIA,            false, 1, true,  0, 1},
    {"lidar",            EV_LIDAR,            false, 1, false, 0, 200},
    {"camera",           EV_CAMERA,           false, 1, false, 0, 200},
    {"closing",          EV_CLOSING,          false, 1, false, 0, 100},
    {"obstacle_clear",   EV_OBSTACLE_CLEAR,   false, 0, false, 0, 0},
    {"road_closed",      EV_ROAD_CLOSED,      false, 2, true,  0, 255},
    {"v2v",              EV_V2V,              true,  0, false, 0, 0},
    {"coolant",          EV_COOLANT,          false, 1, false, 0, 255},
    {"battery_temp",     EV_BATTERY_TEMP,     false, 1, false, 0, 255},
    {"obd_read",         EV_OBD_READ,         false, 0, false, 0, 0},
    {"obd_clear",        EV_OBD_CLEAR,        false, 0, false, 0, 0},
    {"attack_unknown",   EV_ATTACK_UNKNOWN,   false, 0, false, 0, 0},
    {"attack_length",    EV_ATTACK_LENGTH,    false, 0, false, 0, 0},
    {"attack_flood",     EV_ATTACK_FLOOD,     false, 1, true,  1, 200},
    {"attack_checksum",  EV_ATTACK_CHECKSUM,  false, 0, false, 0, 0},
    {"attack_replay",    EV_ATTACK_REPLAY,    false, 0, false, 0, 0},
    {"attack_duplicate", EV_ATTACK_DUPLICATE, false, 0, false, 0, 0},
    {"spoof_speed",      EV_SPOOF_SPEED,      false, 1, true,  0, 255},
    {"v2v_forged",       EV_V2V_FORGED,       true,  0, false, 0, 0},
    {"v2v_unknown",      EV_V2V_UNKNOWN,      true,  0, false, 0, 0},
    {"v2v_replay",       EV_V2V_REPLAY,       false, 0, false, 0, 0},
    {"faulty_speed",     EV_FAULTY_SPEED,     false, 1, true,  0, 255},
    {"faulty_driver",    EV_FAULTY_DRIVER,    false, 1, true,  121, 255},
    {"drop",             EV_DROP,             true,  1, true,  1, 255},
    {"sim_delay",        EV_SIM_DELAY,        false, 1, true,  1, 60000},
    {"sim_exit",         EV_SIM_EXIT,         false, 0, false, 0, 0}
};

/* Convert a complete word. Refuses "12abc", "nan", and values out of range. */
static bool parse_number(const char *word, bool whole, float min, float max,
                         float *value)
{
    char *end;

    *value = strtof(word, &end);

    return end != word && *end == '\0' && *value >= min && *value <= max &&
           (!whole || (float)(long)*value == *value);
}

static bool parse_setting(char *const words[], int count, Scenario *s)
{
    float value;

    if (count != 3)
        return false;

    const char *key = words[1];
    const char *text = words[2];

    if (strcmp(key, "duration") == 0 &&
        parse_number(text, true, 1, SCENARIO_MAX_TICK, &value))
        s->duration = (uint32_t)value;
    else if (strcmp(key, "initial_soc") == 0 &&
             parse_number(text, true, 0, 100, &value))
        s->initial_soc = (uint8_t)value;
    else if (strcmp(key, "v2v_port") == 0 &&
             parse_number(text, true, 0, 65535, &value))
        s->v2v_port = (uint16_t)value;
    else if (strcmp(key, "ipc_timeout_ms") == 0 &&
             parse_number(text, true, 10, 10000, &value))
        s->ipc_timeout_ms = (int)value;
    else if (strcmp(key, "pid_kp") == 0 &&
             parse_number(text, false, 0, 1000, &value))
        s->pid_kp = value;
    else if (strcmp(key, "pid_ki") == 0 &&
             parse_number(text, false, 0, 1000, &value))
        s->pid_ki = value;
    else if (strcmp(key, "pid_kd") == 0 &&
             parse_number(text, false, 0, 1000, &value))
        s->pid_kd = value;
    else
        return false;

    return true;
}

static const EventSpec *find_event(const char *name)
{
    for (size_t i = 0; i < sizeof(event_specs) / sizeof(event_specs[0]); i++)
    {
        if (strcmp(name, event_specs[i].name) == 0)
            return &event_specs[i];
    }

    return NULL;
}

static bool is_sensor(const char *name)
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (strcmp(name, sensor_name((SensorId)i)) == 0)
            return true;
    }

    return false;
}

static bool parse_event(char *const words[], int count, Scenario *s)
{
    float tick;

    if (count < 3 || s->event_count >= SCENARIO_MAX_EVENTS ||
        !parse_number(words[1], true, 0, SCENARIO_MAX_TICK, &tick))
        return false;

    const EventSpec *spec = find_event(words[2]);

    /* The number of words must fit exactly: nothing missing, nothing extra. */
    if (spec == NULL || count != 3 + (spec->text ? 1 : 0) + spec->numbers)
        return false;

    ScenarioEvent event = {.tick = (uint32_t)tick, .type = spec->type};
    char *const *argument = words + 3;

    if (spec->text)
    {
        if (strlen(*argument) >= sizeof(event.text) ||
            (spec->type == EV_DROP && !is_sensor(*argument)))
            return false;

        strcpy(event.text, *argument);
        argument++;
    }

    float *const targets[] = {&event.a, &event.b};

    for (int i = 0; i < spec->numbers; i++)
    {
        if (!parse_number(argument[i], spec->whole, spec->min, spec->max,
                          targets[i]))
            return false;
    }

    s->events[s->event_count++] = event;
    return true;
}

/* Cut a line into words. Returns their number, or -1 if there are too many. */
static int split_words(char *line, char *words[MAX_WORDS])
{
    int count = 0;

    for (char *word = strtok(line, " \t"); word != NULL;
         word = strtok(NULL, " \t"))
    {
        if (count == MAX_WORDS)
            return -1;

        words[count++] = word;
    }

    return count;
}

static bool parse_line(char *line, Scenario *scenario)
{
    char *words[MAX_WORDS];
    int count = split_words(line, words);

    if (count == 0)
        return true; /* empty line or comment */

    if (count > 0 && strcmp(words[0], "set") == 0)
        return parse_setting(words, count, scenario);

    if (count > 0 && strcmp(words[0], "at") == 0)
        return parse_event(words, count, scenario);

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
                           .ipc_timeout_ms = 500,
                           .pid_kp = 4.0f, .pid_ki = 0.8f, .pid_kd = 0.5f};

    char line[160];
    unsigned number = 0;
    bool ok = true;

    while (ok && fgets(line, sizeof(line), file) != NULL)
    {
        number++;

        /* A line that does not fit would otherwise be read as two lines. */
        if (strchr(line, '\n') == NULL && !feof(file))
        {
            fprintf(stderr, "%s:%u: line is too long\n", path, number);
            ok = false;
            break;
        }

        line[strcspn(line, "#\r\n")] = '\0'; /* strip comment and newline */

        char copy[sizeof(line)]; /* splitting changes the text */

        strcpy(copy, line);
        ok = parse_line(copy, scenario);

        if (!ok)
            fprintf(stderr, "%s:%u: invalid line: %s\n", path, number, line);
    }

    if (ferror(file))
    {
        perror(path);
        ok = false;
    }

    fclose(file);

    /* Checked last, because "set duration" may follow the events. */
    for (uint32_t i = 0; ok && i < scenario->event_count; i++)
    {
        if (scenario->events[i].tick > scenario->duration)
        {
            fprintf(stderr, "%s: event at %u is after the end (%u)\n", path,
                    (unsigned)scenario->events[i].tick,
                    (unsigned)scenario->duration);
            ok = false;
        }
    }

    return ok;
}
