/*
 * SmartEV Command Centre: ncurses terminal dashboard.
 *
 * A presentation layer only. It starts the unchanged ./smartev program as a
 * child process and reads two pipes:
 *
 *   fd 3 of the child  ->  telemetry CSV, one row per tick (smartev -t)
 *   stdout and stderr  ->  the normal log, shown as the event log
 *
 * Nothing is ever sent back, so the dashboard cannot influence the vehicle
 * controller. The simulation computes the whole drive in a fraction of a
 * second; the dashboard shows the received ticks at a chosen pace.
 * With -f it replays an existing telemetry file instead.
 */
#define _POSIX_C_SOURCE 200809L

#include <curses.h>
#include <errno.h>
#include <fcntl.h>
#include <locale.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "telemetry.h"
#include "vehicle.h"

#define MAX_TICKS    300   /* scenarios end at tick 255 at the latest */
#define MAX_COLUMNS  64
#define MAX_EVENTS   600
#define LINE_SIZE    1024
#define MIN_COLS     80
#define MIN_LINES    24
#define UNTIMED_LINES 8

enum { C_LABEL = 1, C_VALUE, C_OK, C_WARN, C_BAD, C_HEAD, C_FRAME, C_DIM };

typedef struct
{
    char *text;                 /* the split line */
    char *field[MAX_COLUMNS];
    int count;

} Row;

typedef struct
{
    int tick;                   /* -1: not tied to a tick, always shown */
    int colour;
    char text[160];

} Event;

typedef struct
{
    int fd;
    char buffer[8192];
    size_t used;

} LineReader;

typedef struct
{
    /* Data received so far. */
    char *header[MAX_COLUMNS];
    char *header_text;
    int columns;
    Row rows[MAX_TICKS];
    int row_count;
    Event events[MAX_EVENTS];
    int event_count;
    bool have_log;
    char untimed[UNTIMED_LINES][160];       /* last lines without a time stamp */
    int untimed_count;

    /* Sources. */
    pid_t child;
    int child_status;           /* valid once child == -1 after a run */
    bool child_done;
    bool live;
    LineReader telemetry;
    LineReader log;
    FILE *log_copy;             /* -l: the run log is also saved here */
    FILE *csv_copy;             /* -o: the telemetry is also saved here */
    char error[200];

    /* Replay. */
    int shown;                  /* index into rows[] */
    bool paused;
    int rate;                   /* ticks per second */
    double next_step;

    /* Event log view. Only the view moves: no event is ever dropped because
       it is scrolled out of sight. */
    bool follow;                /* keep the newest event in view */
    int log_top;                /* first line shown when not following */

} Dashboard;

static volatile sig_atomic_t stop_requested = 0;

static void on_signal(int signal_number)
{
    (void)signal_number;
    stop_requested = 1;
}

static double now_seconds(void)
{
    struct timespec t;

    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

/* ---------- Reading data ---------- */

static int column_index(const Dashboard *d, const char *name)
{
    for (int i = 0; i < d->columns; i++)
    {
        if (strcmp(d->header[i], name) == 0)
            return i;
    }

    return -1;
}

/* Value of a column in a row: NULL if the column does not exist, "" if the
   engine did not know the value. */
static const char *get(const Dashboard *d, const Row *row, const char *name)
{
    int i = column_index(d, name);

    return i < 0 || i >= row->count ? NULL : row->field[i];
}

static bool known(const char *value)
{
    return value != NULL && value[0] != '\0';
}

static void add_event(Dashboard *d, int tick, int colour, const char *text)
{
    if (d->event_count == MAX_EVENTS)
    {
        memmove(d->events, d->events + 1,
                sizeof(d->events[0]) * (MAX_EVENTS - 1));
        d->event_count--;
        if (d->log_top > 0)
            d->log_top--;       /* the lines on screen stay in place */
    }

    Event *e = &d->events[d->event_count++];

    e->tick = tick;
    e->colour = colour;
    snprintf(e->text, sizeof(e->text), "%s", text);
}

static void add_csv_line(Dashboard *d, const char *line)
{
    if (d->csv_copy != NULL)
        fprintf(d->csv_copy, "%s\n", line);

    if (d->header_text == NULL)
    {
        d->header_text = strdup(line);
        d->columns = d->header_text == NULL ? -1 :
            telemetry_split_line(d->header_text, d->header, MAX_COLUMNS);

        if (d->columns < 1 || strcmp(d->header[0], "time") != 0)
        {
            snprintf(d->error, sizeof(d->error),
                     "Not a SmartEV telemetry file: the header must start "
                     "with 'time'");
            d->columns = 0;
        }

        return;
    }

    if (d->columns == 0 || d->row_count == MAX_TICKS)
        return;

    Row *row = &d->rows[d->row_count];

    row->text = strdup(line);
    row->count = row->text == NULL ? -1 :
        telemetry_split_line(row->text, row->field, MAX_COLUMNS);

    if (row->count != d->columns)
    {
        snprintf(d->error, sizeof(d->error),
                 "Telemetry row %d has %d fields, expected %d: ignored",
                 d->row_count + 1, row->count, d->columns);
        free(row->text);
        return;
    }

    /* Without a run log, state changes are the only events we can show. */
    if (!d->have_log && d->row_count > 0)
    {
        const Row *before = &d->rows[d->row_count - 1];
        const char *state = get(d, row, "state");
        const char *reason = get(d, row, "reason");

        if (state && reason &&
            (strcmp(state, get(d, before, "state")) != 0 ||
             strcmp(reason, get(d, before, "reason")) != 0))
        {
            char text[160];

            snprintf(text, sizeof(text), "State %s (%s)", state, reason);
            add_event(d, atoi(row->field[0]), C_WARN, text);
        }
    }

    d->row_count++;
}

/* Keep the log lines that tell the story of the drive. */
static void add_log_line(Dashboard *d, const char *line)
{
    static const struct { const char *tag; int colour; } tags[] =
    {
        {"[SECURITY]", C_BAD},   {"[ATTACKER]", C_BAD}, {"[FAULT]", C_BAD},
        {"[DIAG]", C_BAD},       {"[CONTROLLER]", C_LABEL},
        {"[NAV]", C_LABEL},      {"[V2V]", C_WARN},     {"[THERMAL]", C_WARN},
        {"[HEALTH]", C_WARN},    {"[BATTERY]", C_WARN}, {"[OBD]", C_WARN},
        {"[PLAUSIBILITY]", C_WARN}, {"[SAFETY] Trigger", C_WARN},
        {"[SAFETY] FAIL-SAFE", C_BAD}
    };
    int tick;
    int offset = 0;

    if (d->log_copy != NULL)
        fprintf(d->log_copy, "%s\n", line);

    if (sscanf(line, "[t=%d] %n", &tick, &offset) != 1 || offset == 0)
    {
        /* Untimed lines: the summary, or the reason for a failure. They are
           kept and shown only if the simulation fails. */
        if (line[0] != '\0')
        {
            int slot = d->untimed_count++ % UNTIMED_LINES;

            snprintf(d->untimed[slot], sizeof(d->untimed[slot]), "%s", line);
        }
        return;
    }

    for (size_t i = 0; i < sizeof(tags) / sizeof(tags[0]); i++)
    {
        if (strncmp(line + offset, tags[i].tag, strlen(tags[i].tag)) == 0)
        {
            if (strstr(line, "Regenerative braking"))
                return; /* every braking second: too much detail */

            add_event(d, tick, tags[i].colour, line + offset);
            return;
        }
    }
}

/* Read what is available and hand over complete lines. */
static bool read_lines(Dashboard *d, LineReader *r, bool csv)
{
    ssize_t n = read(r->fd, r->buffer + r->used,
                     sizeof(r->buffer) - 1 - r->used);

    if (n < 0 && (errno == EAGAIN || errno == EINTR))
        return true;

    if (n <= 0)
    {
        if (r->used > 0) /* a last line without line end */
        {
            r->buffer[r->used] = '\0';
            csv ? add_csv_line(d, r->buffer) : add_log_line(d, r->buffer);
            r->used = 0;
        }

        close(r->fd);
        r->fd = -1;
        return false;
    }

    r->used += (size_t)n;
    r->buffer[r->used] = '\0';

    char *start = r->buffer;
    char *end;

    while ((end = memchr(start, '\n', r->used - (size_t)(start - r->buffer)))
           != NULL)
    {
        *end = '\0';
        csv ? add_csv_line(d, start) : add_log_line(d, start);
        start = end + 1;
    }

    r->used -= (size_t)(start - r->buffer);
    memmove(r->buffer, start, r->used);

    if (r->used == sizeof(r->buffer) - 1) /* a line longer than the buffer */
        r->used = 0;

    return true;
}

static bool load_file(Dashboard *d, const char *path, bool csv)
{
    FILE *file = fopen(path, "r");
    char line[LINE_SIZE];

    if (file == NULL)
    {
        snprintf(d->error, sizeof(d->error), "%s: %s", path, strerror(errno));
        return false;
    }

    while (fgets(line, sizeof(line), file) != NULL)
    {
        line[strcspn(line, "\r\n")] = '\0';
        csv ? add_csv_line(d, line) : add_log_line(d, line);
    }

    fclose(file);
    return true;
}

/* Start smartev with its telemetry on fd 3 and its log on a pipe. */
static bool start_simulation(Dashboard *d, const char *program, int argc,
                             char *argv[])
{
    int tele[2];
    int log[2];

    if (pipe(tele) < 0 || pipe(log) < 0)
    {
        perror("pipe");
        return false;
    }

    char **args = calloc((size_t)argc + 4, sizeof(char *));

    if (args == NULL)
        return false;

    args[0] = (char *)program;
    args[1] = "-t";
    args[2] = "/dev/fd/3";

    for (int i = 0; i < argc; i++)
        args[3 + i] = argv[i];

    fflush(NULL);
    d->child = fork();

    if (d->child < 0)
    {
        perror("fork");
        free(args);
        return false;
    }

    if (d->child == 0)
    {
        /* Own process group, so that quitting can stop smartev and the
           sensor process it starts. */
        setpgid(0, 0);

        int null = open("/dev/null", O_RDONLY);

        dup2(null, STDIN_FILENO);
        dup2(log[1], STDOUT_FILENO);
        dup2(log[1], STDERR_FILENO);
        dup2(tele[1], 3);

        for (int fd = 4; fd < 64; fd++)
            close(fd);

        execv(program, args);
        fprintf(stderr, "Cannot start %s: %s (error)\n", program,
                strerror(errno));
        _exit(127);
    }

    free(args);
    close(tele[1]);
    close(log[1]);
    d->telemetry.fd = tele[0];
    d->log.fd = log[0];
    fcntl(tele[0], F_SETFL, O_NONBLOCK);
    fcntl(log[0], F_SETFL, O_NONBLOCK);
    d->live = true;
    d->have_log = true;
    return true;
}

static void check_child(Dashboard *d)
{
    if (d->child > 0 && waitpid(d->child, &d->child_status, WNOHANG) ==
        d->child)
    {
        d->child = -1;
        d->child_done = true;

        if (WIFEXITED(d->child_status) && WEXITSTATUS(d->child_status) == 0)
            return;

        /* Explain the failure with the program's last messages. */
        int first = d->untimed_count > UNTIMED_LINES
                        ? d->untimed_count - UNTIMED_LINES : 0;

        for (int i = first; i < d->untimed_count; i++)
            add_event(d, -1, C_BAD, d->untimed[i % UNTIMED_LINES]);
    }
}

static void stop_child(Dashboard *d)
{
    if (d->child <= 0)
        return;

    kill(-d->child, SIGTERM);

    while (waitpid(d->child, &d->child_status, 0) < 0 && errno == EINTR)
        ;

    d->child = -1;
    d->child_done = true;
}

/* ---------- Drawing ---------- */

static void frame(int y, int x, int h, int w, const char *title)
{
    attron(COLOR_PAIR(C_FRAME));
    mvhline(y, x + 1, ACS_HLINE, w - 2);
    mvhline(y + h - 1, x + 1, ACS_HLINE, w - 2);
    mvvline(y + 1, x, ACS_VLINE, h - 2);
    mvvline(y + 1, x + w - 1, ACS_VLINE, h - 2);
    mvaddch(y, x, ACS_ULCORNER);
    mvaddch(y, x + w - 1, ACS_URCORNER);
    mvaddch(y + h - 1, x, ACS_LLCORNER);
    mvaddch(y + h - 1, x + w - 1, ACS_LRCORNER);
    attroff(COLOR_PAIR(C_FRAME));
    attron(COLOR_PAIR(C_LABEL) | A_BOLD);
    mvprintw(y, x + 2, " %s ", title);
    attroff(COLOR_PAIR(C_LABEL) | A_BOLD);
}

/* "label    value" inside a panel. A missing value is shown as N/A. */
static void field(int y, int x, int w, const char *label, const char *value,
                  const char *unit, int colour)
{
    attron(COLOR_PAIR(C_DIM));
    mvprintw(y, x, "%-14s", label);
    attroff(COLOR_PAIR(C_DIM));

    if (!known(value))
    {
        attron(COLOR_PAIR(C_DIM));
        printw("N/A");
        attroff(COLOR_PAIR(C_DIM));
        return;
    }

    attron(COLOR_PAIR(colour) | A_BOLD);
    printw("%.*s", w - 15, value);
    attroff(COLOR_PAIR(colour) | A_BOLD);

    if (unit != NULL)
        printw(" %s", unit);
}

static void bar(int y, int x, int w, double value, double maximum, int colour)
{
    int filled = maximum > 0 ? (int)(value / maximum * w + 0.5) : 0;

    if (filled < 0)
        filled = 0;
    if (filled > w)
        filled = w;

    attron(COLOR_PAIR(colour) | A_REVERSE);
    mvhline(y, x, ' ', filled);
    attroff(COLOR_PAIR(colour) | A_REVERSE);
    attron(COLOR_PAIR(C_DIM));
    mvhline(y, x + filled, ACS_BULLET, w - filled);
    attroff(COLOR_PAIR(C_DIM));
}

static int health_colour(const char *h)
{
    if (!known(h))
        return C_DIM;
    if (strcmp(h, "NORMAL") == 0)
        return C_OK;
    return strcmp(h, "DEGRADED") == 0 ? C_WARN : C_BAD;
}

static int state_colour(const char *s)
{
    if (!known(s))
        return C_DIM;
    if (strcmp(s, "CRUISE") == 0)
        return C_OK;
    return strcmp(s, "SLOW") == 0 ? C_WARN : C_BAD;
}

static unsigned warnings_of(const Dashboard *d, const Row *row)
{
    const char *w = get(d, row, "warnings");

    return known(w) ? (unsigned)strtoul(w, NULL, 16) : 0;
}

static void draw_header(const Dashboard *d, const Row *row)
{
    char status[80];

    if (!d->live)
        snprintf(status, sizeof(status), "replay of a telemetry file");
    else if (!d->child_done)
        snprintf(status, sizeof(status), "simulation running");
    else if (WIFEXITED(d->child_status) &&
             WEXITSTATUS(d->child_status) == 0)
        snprintf(status, sizeof(status), "simulation finished (exit 0)");
    else
        snprintf(status, sizeof(status), "simulation FAILED");

    attron(COLOR_PAIR(C_HEAD) | A_BOLD);
    mvhline(0, 0, ' ', COLS);
    mvprintw(0, 1, "SmartEV Command Centre");
    attroff(A_BOLD);

    if (row != NULL)
        printw("   t = %3s s / %d", row->field[0],
               atoi(d->rows[d->row_count - 1].field[0]));

    printw("   %s x%d   %s", d->paused ? "PAUSED " : "PLAYING", d->rate,
           status);
    attroff(COLOR_PAIR(C_HEAD));
}

static void draw_panels(const Dashboard *d, const Row *r, int top, int h)
{
    int w = COLS / 3;
    int x2 = w;
    int x3 = 2 * w;
    int w3 = COLS - x3;
    int vh = h / 2;
    unsigned warn = warnings_of(d, r);
    char text[64];

    /* A. Vehicle */
    frame(top, 0, vh, w, "Vehicle");
    const char *speed = get(d, r, "speed_kmh");
    field(top + 1, 2, w - 3, "Speed", speed, "km/h", C_VALUE);
    if (known(speed))
        bar(top + 2, 2, w - 4, atof(speed), 130.0,
            (warn & WARN_OVERSPEED) ? C_WARN : C_OK);
    field(top + 3, 2, w - 3, "Target", get(d, r, "target_kmh"), "km/h",
          C_VALUE);
    field(top + 4, 2, w - 3, "Driver asks", get(d, r, "driver_kmh"), "km/h",
          C_VALUE);
    field(top + 5, 2, w - 3, "PWM duty", get(d, r, "pwm_percent"), "%",
          C_VALUE);
    if (vh > 8)
        field(top + 6, 2, w - 3, "Brake", get(d, r, "brake_kmh_per_s"),
              "km/h/s", C_VALUE);
    field(top + vh - 2, 2, w - 3, "State", get(d, r, "state"), NULL,
          state_colour(get(d, r, "state")));

    /* C. Battery */
    int by = top + vh;
    int bh = h - vh;
    frame(by, 0, bh, w, "Battery & cooling");
    const char *soc = get(d, r, "soc_percent");
    field(by + 1, 2, w - 3, "Charge", soc, "%",
          (warn & WARN_LOW_BATTERY) ? C_WARN : C_VALUE);
    if (known(soc))
        bar(by + 2, 2, w - 4, atof(soc), 100.0,
            (warn & (WARN_LOW_BATTERY | WARN_BATTERY_EMPTY)) ? C_BAD : C_OK);
    field(by + 3, 2, w - 3, "Battery temp", get(d, r, "battery_temp_c"), "C",
          (warn & WARN_BATTERY_HOT) ? C_BAD : C_VALUE);
    field(by + 4, 2, w - 3, "Coolant temp", get(d, r, "coolant_temp_c"), "C",
          (warn & WARN_COOLANT_HOT) ? C_WARN : C_VALUE);
    const char *fan = get(d, r, "fan");
    field(by + 5, 2, w - 3, "Fan", known(fan) ? (atoi(fan) ? "ON" : "off")
          : NULL, NULL, C_VALUE);
    if (warn & WARN_BATTERY_EMPTY)
        snprintf(text, sizeof(text), "EMPTY");
    else if (warn & WARN_BATTERY_HOT)
        snprintf(text, sizeof(text), "OVERHEATED");
    else if (warn & WARN_LOW_BATTERY)
        snprintf(text, sizeof(text), "LOW");
    else
        snprintf(text, sizeof(text), "ok");
    if (bh > 7)
        field(by + 6, 2, w - 3, "Battery", text, NULL,
              strcmp(text, "ok") ? C_BAD : C_OK);

    /* D. Sensor health */
    static const char *const sensors[][2] =
    {
        {"speed", "Speed"}, {"lidar", "LiDAR"}, {"camera", "Camera"},
        {"closing", "Closing speed"}, {"battery_temp", "Battery temp"},
        {"coolant", "Coolant"}
    };
    int sh = 9;
    frame(top, x2, sh, w, "Sensor health");
    for (int i = 0; i < 6; i++)
    {
        const char *v = get(d, r, sensors[i][0]);
        field(top + 1 + i, x2 + 2, w - 3, sensors[i][1], v, NULL,
              health_colour(v));
    }
    field(top + 7, x2 + 2, w - 3, "Overall", get(d, r, "health"), NULL,
          health_colour(get(d, r, "health")));

    /* E. Safety supervisor */
    int sy = top + sh;
    frame(sy, x2, h - sh, w, "Safety supervisor");
    field(sy + 1, x2 + 2, w - 3, "Mode", get(d, r, "state"), NULL,
          state_colour(get(d, r, "state")));
    field(sy + 2, x2 + 2, w - 3, "Reason", get(d, r, "reason"), NULL,
          C_VALUE);
    field(sy + 3, x2 + 2, w - 3, "Priority", get(d, r, "priority"),
          "of 5", C_VALUE);
    const char *dist = get(d, r, "distance_m");
    const char *ttc = get(d, r, "ttc_s");
    if (h - sh > 5)
        field(sy + 4, x2 + 2, w - 3, "Obstacle", dist, "m", C_VALUE);
    if (h - sh > 6)
        field(sy + 5, x2 + 2, w - 3, "TTC",
              known(ttc) && strcmp(ttc, "inf") == 0 ? "none closing" : ttc,
              known(ttc) && strcmp(ttc, "inf") ? "s" : NULL,
              (warn & WARN_OBSTACLE) ? C_BAD : C_VALUE);

    /* F. Communication and security */
    frame(top, x3, h, w3, "Network & security");
    field(top + 1, x3 + 2, w3 - 3, "CAN accepted", get(d, r, "can_accepted"),
          NULL, C_VALUE);
    field(top + 2, x3 + 2, w3 - 3, "CAN rejected", get(d, r, "can_rejected"),
          NULL, C_VALUE);
    field(top + 3, x3 + 2, w3 - 3, " forged", get(d, r, "can_not_authentic"),
          NULL, C_VALUE);
    field(top + 4, x3 + 2, w3 - 3, " old/copy", NULL, NULL, C_VALUE);
    const char *stale = get(d, r, "can_stale");
    const char *dup = get(d, r, "can_duplicate");
    if (known(stale) && known(dup))
    {
        snprintf(text, sizeof(text), "%s / %s", stale, dup);
        field(top + 4, x3 + 2, w3 - 3, " old/copy", text, NULL, C_VALUE);
    }
    field(top + 5, x3 + 2, w3 - 3, " flooded", get(d, r, "can_flooded"),
          NULL, C_VALUE);
    field(top + 6, x3 + 2, w3 - 3, "Implausible", get(d, r,
          "speed_implausible"), NULL, C_VALUE);
    const char *v2v = get(d, r, "v2v_active");
    field(top + 7, x3 + 2, w3 - 3, "V2V limit", known(v2v) ?
          (atoi(v2v) ? "ACTIVE 20 km/h" : "none") : NULL, NULL,
          known(v2v) && atoi(v2v) ? C_WARN : C_VALUE);
    field(top + 8, x3 + 2, w3 - 3, "V2V dropped", get(d, r, "v2v_dropped"),
          NULL, C_VALUE);
    field(top + 9, x3 + 2, w3 - 3, "Security", (warn & WARN_SECURITY) ?
          "INCIDENT" : "quiet", NULL, (warn & WARN_SECURITY) ? C_BAD : C_OK);
    const char *dtc = get(d, r, "dtc_codes");
    const char *dtcs = get(d, r, "dtc_count");
    field(top + 10, x3 + 2, w3 - 3, "Fault codes", dtcs == NULL ? NULL :
          (known(dtc) ? dtc : "none"), NULL, known(dtc) ? C_BAD : C_OK);
    snprintf(text, sizeof(text), "row %s, col %s", get(d, r, "row"),
             get(d, r, "column"));
    if (h > 12)
        field(top + 11, x3 + 2, w3 - 3, "Position", text, NULL, C_VALUE);
    const char *left = get(d, r, "route_moves_left");
    const char *arrived = get(d, r, "arrived");
    if (h > 13 && known(left))
    {
        if (known(arrived) && atoi(arrived))
            snprintf(text, sizeof(text), "destination reached");
        else
            snprintf(text, sizeof(text), "%s moves to go", left);
        field(top + 12, x3 + 2, w3 - 3, "Route", text, NULL, C_VALUE);
    }
}

/* Height of the upper panels; the event log takes the rest. */
static int panel_height(void)
{
    return LINES >= 32 ? 16 : 14;
}

/* Number of event lines that fit inside the event log frame. */
static int log_lines(void)
{
    int lines = LINES - 2 - panel_height() - 2;

    return lines > 1 ? lines : 1;
}

/* Events that have happened by the second on screen (timed events come in
   time order, so these are the first ones; untimed ones are always shown).
   Their indexes go into list, which may be NULL. */
static int log_events(const Dashboard *d, int list[])
{
    int tick = d->row_count > 0 ? atoi(d->rows[d->shown].field[0]) : -1;
    int n = 0;

    for (int i = 0; i < d->event_count; i++)
    {
        if (d->events[i].tick <= tick)
        {
            if (list != NULL)
                list[n] = i;
            n++;
        }
    }

    return n;
}

/* First line in view: the newest page when following, otherwise the line
   the user scrolled to, kept inside the list. */
static int log_first(const Dashboard *d, int n, int lines)
{
    int last_page = n > lines ? n - lines : 0;

    if (d->follow || d->log_top > last_page)
        return last_page;

    return d->log_top < 0 ? 0 : d->log_top;
}

/* Up/Down/PgUp/PgDn/Home/End. Changes the view only, never the replay. */
static void scroll_log(Dashboard *d, int key)
{
    int n = log_events(d, NULL);
    int lines = log_lines();
    int last_page = n > lines ? n - lines : 0;
    int first = log_first(d, n, lines);
    int target = first;

    switch (key)
    {
        case KEY_UP:    target = first - 1; break;
        case KEY_DOWN:  target = first + 1; break;
        case KEY_PPAGE: target = first - lines; break;
        case KEY_NPAGE: target = first + lines; break;
        case KEY_HOME:  target = 0; break;
        case KEY_END:   d->follow = true; return;
        default: return;
    }

    if (target < 0)
        target = 0;
    if (target > last_page)
        target = last_page;

    /* Scrolling up stops following; only End starts it again. Moving down
       while following changes nothing: the view is already at the end. */
    if (d->follow && target >= first)
        return;

    d->follow = false;
    d->log_top = target;
}

static void draw_events(const Dashboard *d, int top, int h)
{
    static int list[MAX_EVENTS];   /* static: no 2 kB on the stack per draw */
    int n = log_events(d, list);
    int lines = h - 2;
    int first = log_first(d, n, lines);
    int shown = n - first < lines ? n - first : lines;
    char title[96];

    if (n == 0)
        snprintf(title, sizeof(title), "Event log (none yet)");
    else
        snprintf(title, sizeof(title), "Event log (%d-%d of %d)%s",
                 first + 1, first + shown, n,
                 d->have_log ? "" : ", state changes only");

    frame(top, 0, h, COLS, title);

    /* Right side of the frame: following or not, and what is out of view. */
    const char *mode = d->follow ? " following " : " scrolled - End to follow ";
    int mode_colour = d->follow ? C_DIM : C_WARN;

    attron(COLOR_PAIR(mode_colour) | (d->follow ? 0 : A_BOLD));
    mvprintw(top, COLS - 2 - (int)strlen(mode), "%s", mode);
    attroff(COLOR_PAIR(mode_colour) | A_BOLD);

    attron(COLOR_PAIR(C_WARN) | A_BOLD);
    if (first > 0)
    {
        mvaddch(top + 1, COLS - 1, ACS_UARROW);
        mvprintw(top + h - 1, 2, " ");
        addch(ACS_UARROW);
        printw(" %d older ", first);
    }
    if (first + shown < n)
    {
        mvaddch(top + h - 2, COLS - 1, ACS_DARROW);
        mvprintw(top + h - 1, COLS - 16, " ");
        addch(ACS_DARROW);
        printw(" %d newer ", n - first - shown);
    }
    attroff(COLOR_PAIR(C_WARN) | A_BOLD);

    attron(COLOR_PAIR(C_DIM));
    mvprintw(top + h - 1, COLS / 2 - 16, " Up Dn PgUp PgDn Home End ");
    attroff(COLOR_PAIR(C_DIM));

    for (int k = first; k < first + shown; k++)
    {
        const Event *e = &d->events[list[k]];
        int y = top + 1 + (k - first);

        attron(COLOR_PAIR(C_DIM));
        if (e->tick >= 0)
            mvprintw(y, 2, "t=%03d ", e->tick);
        else
            mvprintw(y, 2, "      ");
        attroff(COLOR_PAIR(C_DIM));
        attron(COLOR_PAIR(e->colour));
        printw("%.*s", COLS - 10, e->text);
        attroff(COLOR_PAIR(e->colour));
    }
}

static void draw(const Dashboard *d)
{
    erase(); /* only the changes reach the terminal at refresh(): no flicker */

    if (COLS < MIN_COLS || LINES < MIN_LINES)
    {
        attron(COLOR_PAIR(C_WARN) | A_BOLD);
        mvprintw(LINES / 2, 1, "Terminal too small: %dx%d, need %dx%d",
                 COLS, LINES, MIN_COLS, MIN_LINES);
        attroff(COLOR_PAIR(C_WARN) | A_BOLD);
        refresh();
        return;
    }

    const Row *r = d->row_count > 0 ? &d->rows[d->shown] : NULL;

    draw_header(d, r);

    int panels = panel_height();

    if (r != NULL)
        draw_panels(d, r, 1, panels);
    else
        mvprintw(3, 2, "%s", d->error[0] ? d->error :
                 "Waiting for telemetry ...");

    draw_events(d, 1 + panels, LINES - 2 - panels);

    attron(COLOR_PAIR(C_DIM));
    mvhline(LINES - 1, 0, ' ', COLS);
    mvprintw(LINES - 1, 1, "space play/pause  <- -> step  r restart  e end  "
             "+ - speed  q quit");
    if (d->error[0] && r != NULL)
    {
        attron(COLOR_PAIR(C_BAD));
        printw("   %.*s", COLS - 80 > 0 ? COLS - 80 : 0, d->error);
    }
    attroff(COLOR_PAIR(C_DIM) | COLOR_PAIR(C_BAD));
    refresh();
}

static void init_colours(void)
{
    if (!has_colors())
        return;

    start_color();
    init_pair(C_LABEL, COLOR_CYAN, COLOR_BLACK);
    init_pair(C_VALUE, COLOR_WHITE, COLOR_BLACK);
    init_pair(C_OK, COLOR_GREEN, COLOR_BLACK);
    init_pair(C_WARN, COLOR_YELLOW, COLOR_BLACK);
    init_pair(C_BAD, COLOR_RED, COLOR_BLACK);
    init_pair(C_HEAD, COLOR_BLACK, COLOR_CYAN);
    init_pair(C_FRAME, COLOR_BLUE, COLOR_BLACK);
    init_pair(C_DIM, COLOR_WHITE, COLOR_BLACK);
    bkgd(COLOR_PAIR(C_VALUE));
}

/* ---------- Main loop ---------- */

static bool handle_key(Dashboard *d, int key)
{
    int last = d->row_count - 1;

    switch (key)
    {
        case 'q': case 'Q': /* not Esc: it also starts every arrow key */
            return false;
        case ' ':
            d->paused = !d->paused;
            break;
        case KEY_RIGHT:
            d->paused = true;
            if (d->shown < last)
                d->shown++;
            break;
        case KEY_LEFT:
            d->paused = true;
            if (d->shown > 0)
                d->shown--;
            break;
        case 'r': case 'R':         /* restart and play */
            d->shown = 0;
            d->paused = false;
            break;
        case 'e': case 'E':         /* last second */
            d->shown = last > 0 ? last : 0;
            break;
        case KEY_UP: case KEY_DOWN: case KEY_PPAGE: case KEY_NPAGE:
        case KEY_HOME: case KEY_END:
            scroll_log(d, key);     /* the event log only */
            break;
        case '+': case '=':
            if (d->rate < 32)
                d->rate *= 2;
            break;
        case '-':
            if (d->rate > 1)
                d->rate /= 2;
            break;
        case KEY_RESIZE:
            /* ncurses has updated LINES and COLS. Some terminals clear or
               reflow the window when it is resized, so repaint everything
               once instead of only what ncurses thinks has changed. */
            clearok(curscr, TRUE);
            break;
        default:
            break;
    }

    return true;
}

static void usage(const char *name)
{
    fprintf(stderr,
            "Usage: %s [-r ticks_per_s] [-x ./smartev] [-l run.log] "
            "[-o copy.csv] [-- smartev options]\n"
            "       %s -f telemetry.csv [-L run.log] [-r ticks_per_s]\n"
            "  Runs the simulation and shows it live, or replays a file.\n"
            "  Keys: space, <- ->, r, e, + -, q; event log: Up, Down,\n"
            "  PgUp, PgDn, Home, End.\n", name, name);
}

int main(int argc, char *argv[])
{
    static Dashboard d = {.telemetry = {.fd = -1}, .log = {.fd = -1},
                          .rate = 4, .follow = true};
    const char *program = "./smartev";
    const char *replay = NULL;
    const char *replay_log = NULL;
    const char *log_path = NULL;
    const char *csv_path = NULL;
    int option;

    while ((option = getopt(argc, argv, "+r:x:f:L:l:o:h")) != -1)
    {
        switch (option)
        {
            case 'r': d.rate = atoi(optarg); break;
            case 'x': program = optarg; break;
            case 'f': replay = optarg; break;
            case 'L': replay_log = optarg; break;
            case 'l': log_path = optarg; break;
            case 'o': csv_path = optarg; break;
            default: usage(argv[0]); return 2;
        }
    }

    if (d.rate < 1 || d.rate > 32)
    {
        fprintf(stderr, "Rate must be 1..32 ticks per second\n");
        return 2;
    }

    if (replay != NULL && optind < argc)
    {
        fprintf(stderr, "Simulation options cannot be used with -f\n");
        return 2;
    }

    if (!isatty(STDIN_FILENO) || !isatty(STDOUT_FILENO))
    {
        fprintf(stderr, "The dashboard needs an interactive terminal\n");
        return 2;
    }

    if ((log_path && !(d.log_copy = fopen(log_path, "w"))) ||
        (csv_path && !(d.csv_copy = fopen(csv_path, "w"))))
    {
        perror(log_path && !d.log_copy ? log_path : csv_path);
        return 1;
    }

    if (replay != NULL)
    {
        d.have_log = replay_log != NULL;

        if (replay_log != NULL && !load_file(&d, replay_log, false))
        {
            fprintf(stderr, "%s\n", d.error);
            return 1;
        }

        if (!load_file(&d, replay, true) || d.row_count == 0)
        {
            fprintf(stderr, "%s\n", d.error[0] ? d.error :
                    "No telemetry rows found");
            return 1;
        }
    }
    else if (!start_simulation(&d, program, argc - optind, argv + optind))
    {
        return 1;
    }

    struct sigaction action = {.sa_handler = on_signal};
    sigemptyset(&action.sa_mask);
    sigaction(SIGINT, &action, NULL);
    sigaction(SIGTERM, &action, NULL);
    signal(SIGPIPE, SIG_IGN);

    setlocale(LC_ALL, "");
    initscr();
    cbreak();
    noecho();
    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);
    curs_set(0);
    init_colours();

    bool running = true;
    bool dirty = true;

    d.next_step = now_seconds() + 1.0 / d.rate;

    while (running && !stop_requested)
    {
        if (dirty)
        {
            draw(&d);
            dirty = false;
        }

        /* Sleep until a key, new data, or the next replay step. Nothing
           runs in between, so the dashboard uses almost no processor time. */
        struct pollfd fds[3] = {{STDIN_FILENO, POLLIN, 0},
                                {d.telemetry.fd, POLLIN, 0},
                                {d.log.fd, POLLIN, 0}};
        bool stepping = !d.paused && d.shown < d.row_count - 1;
        int wait_ms = 250;

        if (stepping)
        {
            double left = d.next_step - now_seconds();
            wait_ms = left <= 0 ? 0 : (int)(left * 1000) + 1;
        }

        poll(fds, 3, wait_ms);

        if (d.log.fd >= 0 && (fds[2].revents & (POLLIN | POLLHUP)))
            dirty |= read_lines(&d, &d.log, false) || true;
        if (d.telemetry.fd >= 0 && (fds[1].revents & (POLLIN | POLLHUP)))
            dirty |= read_lines(&d, &d.telemetry, true) || true;

        bool was_done = d.child_done;
        check_child(&d);
        dirty |= was_done != d.child_done;

        int key;
        while ((key = getch()) != ERR)
        {
            running = handle_key(&d, key);
            dirty = true;
            d.next_step = now_seconds() + 1.0 / d.rate;
            if (!running)
                break;
        }

        if (!d.paused && d.shown < d.row_count - 1 &&
            now_seconds() >= d.next_step)
        {
            d.shown++;
            d.next_step = now_seconds() + 1.0 / d.rate;
            dirty = true;
        }
    }

    endwin();

    bool finished = d.child_done;
    stop_child(&d); /* the user quit before the simulation ended */

    if (d.log_copy != NULL)
        fclose(d.log_copy);
    if (d.csv_copy != NULL && fclose(d.csv_copy) != 0)
        perror(csv_path);

    if (d.live)
    {
        bool ok = finished && WIFEXITED(d.child_status) &&
                  WEXITSTATUS(d.child_status) == 0;

        printf("SmartEV dashboard closed. Simulation %s.\n",
               finished ? (ok ? "finished normally" : "FAILED")
                        : "stopped by the user");
        if (log_path)
            printf("Run log: %s\n", log_path);
        if (csv_path)
            printf("Telemetry: %s\n", csv_path);
        return finished && !ok ? 1 : 0;
    }

    return 0;
}
