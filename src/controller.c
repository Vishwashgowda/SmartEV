#include <stdio.h>
#include <string.h>

#include "battery.h"
#include "can.h"
#include "controller.h"
#include "diagnostics.h"
#include "ipc.h"
#include "log.h"
#include "navigation.h"
#include "obstacle.h"
#include "pid.h"
#include "safety.h"
#include "scheduler.h"
#include "security.h"
#include "thermal.h"
#include "v2v.h"
#include "vehicle.h"

#define MAX_FRAMES_PER_TICK  256
#define OVERSPEED_KMH        80.0f
#define EMERGENCY_BRAKE_RATE 30.0f /* km/h per second, about 8.3 m/s2 */
#define SERVICE_BRAKE_RATE   15.0f
#define SERVICE_BRAKE_MARGIN 3.0f  /* brake when this far above the target */

#define REPORT_PERIOD        5     /* dashboard and GPS, seconds */

/*
 * Complete state of the controller. It is one local variable in
 * controller_run() and is passed to every task, so no globals are needed.
 */
typedef struct
{
    int frames_fd;
    int commands_fd;
    int v2v_socket;
    FILE *gps_file;

    CanFrame frames[MAX_FRAMES_PER_TICK];
    size_t frame_count;

    SensorData_t sensors;
    VehicleContext_t vehicle;
    Battery battery;
    bool battery_ready;
    PidController pid;
    Navigator nav;
    DtcList faults;
    SecurityStats security;

    ObstacleAssessment obstacle;
    uint32_t v2v_until;        /* the V2V limit applies while tick < this */
    uint32_t last_speed_tick;  /* when a speed reading was last accepted */
    float braked_kmh;          /* speed lost under braking in the last tick */
    SafetyPriority priority;   /* who is in control now */

} Controller;

/* ---------- Warning flags ---------- */

static void set_warning(Controller *c, uint16_t flag, bool active)
{
    if (active)
        c->vehicle.warnings |= flag;             /* set the bit */
    else
        c->vehicle.warnings &= (uint16_t)~flag;  /* clear the bit */
}

static void print_warnings(uint16_t warnings)
{
    static const struct
    {
        uint16_t flag;
        const char *name;

    } names[] =
    {
        {WARN_OVERSPEED, "OVERSPEED"},       {WARN_LOW_BATTERY, "LOW_BATTERY"},
        {WARN_OBSTACLE, "OBSTACLE"},         {WARN_V2V, "V2V"},
        {WARN_COOLANT_HOT, "COOLANT_HOT"},   {WARN_BATTERY_HOT, "BATTERY_HOT"},
        {WARN_FAULT_CODE, "FAULT_CODE"},     {WARN_SECURITY, "SECURITY"},
        {WARN_SENSOR, "SENSOR_MISMATCH"},    {WARN_BATTERY_EMPTY, "BATTERY_EMPTY"}
    };

    if (warnings == 0)
        printf("none ");

    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++)
    {
        if (warnings & names[i].flag)
            printf("%s ", names[i].name);
    }

    printf("(0x%03X)\n", warnings);
}

static const char *state_name(VehicleState_t state)
{
    static const char *const names[] = {"CRUISE", "SLOW", "BRAKE", "STOPPED"};

    return names[state];
}

static const char *media_name(MediaState_t media)
{
    static const char *const names[] = {"OFF", "PLAYING", "MUTED"};

    return names[media];
}

/* ---------- Scheduled tasks ---------- */

/* Sensor processing: collect all frames of this tick from the pipe. */
static bool task_receive(void *context, uint32_t tick)
{
    Controller *c = context;
    uint32_t lost = 0;

    c->frame_count = 0;

    for (;;)
    {
        CanFrame frame;

        if (ipc_read_frame(c->frames_fd, &frame) != IPC_OK)
        {
            log_msg("CONTROLLER", "Connection to sensor process lost");
            return false;
        }

        if (frame.id == CAN_ID_TICK && frame.length == 1 &&
            can_validate_frame(&frame))
        {
            if (lost > 0)
                log_msg("SECURITY", "Receive buffer full: %u frames dropped",
                        (unsigned)lost);

            if (frame.data[0] != tick)
            {
                log_msg("CONTROLLER", "Out of step with sensor process");
                return false;
            }

            return true;
        }

        if (c->frame_count < MAX_FRAMES_PER_TICK)
            c->frames[c->frame_count++] = frame;
        else
            lost++;
    }
}

static void accept_speed(Controller *c, uint32_t tick)
{
    if (!c->sensors.speed_received)
        return; /* keep the last good value */

    if (!security_speed_plausible(c->vehicle.actual_speed, c->sensors.speed,
                                  tick - c->last_speed_tick))
    {
        log_msg("SECURITY", "Speed reading REJECTED: IMPLAUSIBLE, %.0f -> "
                "%.0f km/h (limit %.0f km/h per second)",
                c->vehicle.actual_speed, c->sensors.speed, MAX_SPEED_STEP_KMH);
        c->security.implausible++;
        set_warning(c, WARN_SECURITY, true);
        return;
    }

    /* Only speed lost while the brakes were on recovers energy. */
    if (c->vehicle.brake_rate > 0.0f &&
        c->sensors.speed < c->vehicle.actual_speed)
        c->braked_kmh = c->vehicle.actual_speed - c->sensors.speed;

    c->vehicle.actual_speed = c->sensors.speed;
    c->last_speed_tick = tick;
}

/* CAN processing: reject bad frames, decode good ones, accept the speed. */
static bool task_can(void *context, uint32_t tick)
{
    Controller *c = context;

    c->sensors.speed_received = false;
    c->sensors.obd_count = 0;
    c->braked_kmh = 0.0f;

    uint32_t rejected = security_process_batch(&c->security, c->frames,
                                               c->frame_count, &c->sensors);

    set_warning(c, WARN_SECURITY, rejected > 0);
    accept_speed(c, tick);
    set_warning(c, WARN_OVERSPEED, c->vehicle.actual_speed > OVERSPEED_KMH);
    return true;
}

/* Battery management: charge used and recovered during the last second. */
static bool task_battery(void *context, uint32_t tick)
{
    Controller *c = context;
    bool was_low = c->battery.low;
    bool was_depleted = c->battery.depleted;

    (void)tick;

    if (!c->battery_ready)
    {
        if (!c->sensors.soc_received)
        {
            log_msg("BATTERY", "No state of charge received at key-on");
            return false;
        }

        /*
         * From here on the charge is tracked by coulomb counting. Later SOC
         * frames are ignored, so they cannot be used to fake the charge.
         */
        battery_init(&c->battery, c->sensors.battery_soc);
        c->battery_ready = true;
        log_msg("BATTERY", "Initial charge %.1f %%", c->battery.soc);
    }
    else
    {
        battery_update(&c->battery, c->vehicle.pwm_duty > 0.0f, c->braked_kmh);
    }

    if (c->braked_kmh > 0.0f)
        log_msg("BATTERY", "Regenerative braking: -%.0f km/h gives +%.2f %%, "
                "charge %.2f %%", c->braked_kmh,
                c->braked_kmh * BATTERY_REGEN_PER_KMH, c->battery.soc);

    if (c->battery.low && !was_low)
        log_msg("BATTERY", "Charge %.2f %% is below %.0f %%", c->battery.soc,
                BATTERY_LOW_PERCENT);

    if (c->battery.depleted && !was_depleted)
        log_msg("BATTERY", "EMPTY: no energy left for the motor");

    set_warning(c, WARN_LOW_BATTERY, c->battery.low);
    set_warning(c, WARN_BATTERY_EMPTY, c->battery.depleted);
    return true;
}

static bool task_v2v(void *context, uint32_t tick)
{
    Controller *c = context;

    if (v2v_poll(c->v2v_socket))
        c->v2v_until = tick + V2V_DURATION_SECONDS;

    set_warning(c, WARN_V2V, tick < c->v2v_until);
    return true;
}

static bool task_thermal(void *context, uint32_t tick)
{
    Controller *c = context;
    float coolant = c->sensors.coolant_temp;
    bool fan = thermal_fan_update(c->vehicle.fan_on, coolant);
    bool hot = thermal_battery_overheated(c->sensors.battery_temp);

    if (fan != c->vehicle.fan_on)
        log_msg("THERMAL", "Coolant %.0f C: fan %s", coolant,
                fan ? "ON" : "OFF");

    c->vehicle.fan_on = fan;

    if (hot && dtc_add(&c->faults, DTC_BATTERY_OVERHEAT, tick))
        log_msg("DIAG", "Fault code P0A7E stored");

    set_warning(c, WARN_COOLANT_HOT, coolant >= FAN_ON_C);
    set_warning(c, WARN_BATTERY_HOT, hot);
    return true;
}

static bool task_obstacle(void *context, uint32_t tick)
{
    Controller *c = context;
    bool agreed = c->obstacle.sensors_agree;

    c->obstacle = obstacle_assess(c->sensors.lidar_m, c->sensors.camera_m,
                                  c->sensors.closing_mps);

    if (!c->obstacle.sensors_agree && (agreed || tick == 0))
        log_msg("PLAUSIBILITY", "LiDAR %.1f m and camera %.1f m disagree: "
                "using the nearer one", c->sensors.lidar_m,
                c->sensors.camera_m);

    set_warning(c, WARN_OBSTACLE, c->obstacle.brake_required);
    set_warning(c, WARN_SENSOR, !c->obstacle.sensors_agree);
    return true;
}

static bool task_diagnostics(void *context, uint32_t tick)
{
    Controller *c = context;
    ObdReadings readings = {c->vehicle.actual_speed, c->sensors.coolant_temp,
                            c->battery.soc, c->sensors.battery_temp};

    (void)tick;

    for (uint8_t i = 0; i < c->sensors.obd_count; i++)
    {
        CanFrame response = diagnostics_handle(c->sensors.obd[i], &readings,
                                               &c->faults);

        printf("        response 0x%03X:", response.id);

        for (uint8_t b = 0; b < response.length; b++)
            printf(" %02X", response.data[b]);

        putchar('\n');
    }

    set_warning(c, WARN_FAULT_CODE, dtc_count(&c->faults) > 0);
    return true;
}

/* Explain why control passed to a different request. */
static void log_decision(const Controller *c, const SafetyDecision *d,
                         const SafetyRequests *r)
{
    switch (d->priority)
    {
        case PRIORITY_BATTERY_FAULT:
            log_msg("SAFETY", "Trigger: battery temperature %.0f C",
                    c->sensors.battery_temp);
            log_msg("SAFETY", "Threshold: %.0f C, fault code P0A7E",
                    BATTERY_MAX_TEMP_C);
            break;

        case PRIORITY_OBSTACLE:
            log_msg("SAFETY", "Trigger: obstacle, LiDAR %.1f m, camera %.1f m, "
                    "fused %.2f m, closing %.1f m/s", c->sensors.lidar_m,
                    c->sensors.camera_m, c->obstacle.distance_m,
                    c->sensors.closing_mps);
            log_msg("SAFETY", "Threshold: TTC %.2f s is below %.2f s",
                    c->obstacle.ttc_s, TTC_BRAKE_S);
            break;

        case PRIORITY_V2V:
            log_msg("SAFETY", "Trigger: V2V BRAKE warning, limit %.0f km/h "
                    "for %d s", V2V_SPEED_KMH, V2V_DURATION_SECONDS);
            break;

        case PRIORITY_LOW_BATTERY:
            log_msg("SAFETY", "Trigger: battery charge %.2f %%",
                    c->battery.soc);

            if (r->battery_empty)
                log_msg("SAFETY", "Battery was fully discharged: stopped "
                        "until recharged");
            else
                log_msg("SAFETY", "Threshold: %.0f %% (released at %.0f %%)",
                        BATTERY_LOW_PERCENT, BATTERY_LOW_RELEASE);
            break;

        case PRIORITY_DRIVER:
            log_msg("SAFETY", "No safety restriction active");
            break;
    }

    log_msg("SAFETY", "Priority: %d (%s)", (int)d->priority,
            safety_priority_name(d->priority));

    /* Active requests that lost the arbitration. */
    if (r->obstacle && d->priority < PRIORITY_OBSTACLE)
        log_msg("SAFETY", "Overridden: OBSTACLE");
    if (r->v2v_warning && d->priority < PRIORITY_V2V)
        log_msg("SAFETY", "Overridden: V2V WARNING");
    if (r->low_battery && d->priority < PRIORITY_LOW_BATTERY)
        log_msg("SAFETY", "Overridden: LOW BATTERY");
}

/* Safety supervisor: collect all requests and apply the arbitration result. */
static bool task_safety(void *context, uint32_t tick)
{
    Controller *c = context;
    VehicleContext_t *v = &c->vehicle;
    bool trip_over = nav_arrived(&c->nav) || c->nav.route_length == 0;

    SafetyRequests requests =
    {
        /* The fault stays active until its code has been cleared. */
        .battery_fault = dtc_contains(&c->faults, DTC_BATTERY_OVERHEAT),
        .obstacle = c->obstacle.brake_required,
        .v2v_warning = tick < c->v2v_until,
        .low_battery = c->battery.low,
        .battery_empty = c->battery.depleted,
        .driver_speed = trip_over ? 0.0f : c->sensors.driver_speed
    };

    SafetyDecision decision = safety_arbitrate(&requests);

    if (decision.priority != c->priority || decision.state != v->state)
    {
        log_decision(c, &decision, &requests);
        log_msg("CONTROLLER", "State: %s -> %s, target %.0f km/h",
                state_name(v->state), state_name(decision.state),
                decision.target_speed);
    }

    c->priority = decision.priority;
    v->state = decision.state;
    v->target_speed = decision.target_speed;

    /* Quiet cabin while the car is stopping or held by a safety function. */
    MediaState_t media = MEDIA_OFF;

    if (c->sensors.media_on)
        media = (v->state == BRAKE || v->state == STOPPED) ? MEDIA_MUTED
                                                           : MEDIA_PLAYING;

    if (media != v->media)
        log_msg("MEDIA", "Music %s", media_name(media));

    v->media = media;
    return true;
}

/* Speed control: brakes when stopping or far too fast, otherwise PID. */
static bool task_speed_control(void *context, uint32_t tick)
{
    Controller *c = context;
    VehicleContext_t *v = &c->vehicle;
    float excess = v->actual_speed - v->target_speed;

    (void)tick;
    v->brake_rate = 0.0f;
    v->pwm_duty = 0.0f;

    if (v->state == BRAKE || v->state == STOPPED)
        v->brake_rate = EMERGENCY_BRAKE_RATE;
    else if (excess > SERVICE_BRAKE_MARGIN)
        v->brake_rate = excess < SERVICE_BRAKE_RATE ? excess
                                                    : SERVICE_BRAKE_RATE;

    if (v->brake_rate > 0.0f || c->battery.depleted)
        pid_reset(&c->pid, v->actual_speed); /* motor off */
    else
        v->pwm_duty = pid_update(&c->pid, v->target_speed, v->actual_speed,
                                 TICK_SECONDS);

    /*
     * Motor and brake commands travel as whole numbers. Store the rounded
     * values so the controller and the simulated car agree exactly.
     */
    uint8_t command[] = {(uint8_t)(v->pwm_duty + 0.5f),
                         (uint8_t)(v->brake_rate + 0.5f)};

    v->pwm_duty = command[0];
    v->brake_rate = command[1];
    return true;
}

static bool task_navigation(void *context, uint32_t tick)
{
    Controller *c = context;

    if (tick == 0)
        nav_log_route(&c->nav, "Initial route");

    if (c->sensors.road_closed)
    {
        uint8_t row = c->sensors.closed_row;
        uint8_t col = c->sensors.closed_col;

        c->sensors.road_closed = false;

        if (nav_close_road(&c->nav, row, col))
        {
            log_msg("NAV", "Road closed at (%u,%u), replanning from (%u,%u)",
                    row, col, c->nav.position.row, c->nav.position.col);
            nav_log_route(&c->nav, "New route");
        }
        else
        {
            log_msg("NAV", "Road closure ignored: (%u,%u) is off the map",
                    row, col);
        }
    }

    if (nav_update(&c->nav, c->vehicle.actual_speed > 0.0f))
    {
        log_msg("NAV", "Entered cell (%u,%u)", c->nav.position.row,
                c->nav.position.col);

        if (nav_arrived(&c->nav))
            log_msg("NAV", "Destination reached");
    }

    return true;
}

static bool task_dashboard(void *context, uint32_t tick)
{
    Controller *c = context;
    const VehicleContext_t *v = &c->vehicle;

    printf("+---------------- SmartEV  t = %3u s ----------------\n",
           (unsigned)tick);
    printf("| Speed    : %5.1f km/h  (target %.0f)\n", v->actual_speed,
           v->target_speed);
    printf("| PWM duty : %5.1f %%     (brake %s)\n", v->pwm_duty,
           v->brake_rate > 0.0f ? "ON" : "off");
    printf("| Battery  : %5.1f %%     (%.0f C)\n", c->battery.soc,
           c->sensors.battery_temp);
    printf("| State    : %s  (%s)\n", state_name(v->state),
           safety_priority_name(c->priority));
    printf("| Media    : %s\n", media_name(v->media));
    printf("| Coolant  : %.0f C, fan %s\n", c->sensors.coolant_temp,
           v->fan_on ? "ON" : "off");
    printf("| Position : row %u, column %u\n", c->nav.position.row,
           c->nav.position.col);
    printf("| Warnings : ");
    print_warnings(v->warnings);
    printf("+----------------------------------------------------\n");
    return true;
}

static bool task_gps(void *context, uint32_t tick)
{
    Controller *c = context;
    Cell cell = c->nav.position;

    if (fprintf(c->gps_file, "%u,%u,%u,%.4f,%.4f\n", (unsigned)tick, cell.row,
                cell.col, nav_latitude(cell), nav_longitude(cell)) < 0)
    {
        perror("GPS log");
        return false;
    }

    return true;
}

/* Send the command. This also tells the simulator that the tick is done. */
static bool task_actuate(void *context, uint32_t tick)
{
    Controller *c = context;
    uint8_t data[] = {(uint8_t)c->vehicle.pwm_duty,
                      (uint8_t)c->vehicle.brake_rate};
    CanFrame frame = can_make_frame(CAN_ID_ACTUATOR, data, sizeof(data));

    (void)tick;
    fflush(stdout); /* keeps the two processes' log lines in order */
    return ipc_write_frame(c->commands_fd, &frame);
}

/* ---------- Start-up and main loop ---------- */

static void print_summary(const Controller *c)
{
    const SecurityStats *s = &c->security;

    printf("\n===== Drive summary =====\n");
    printf("Final charge     : %.2f %%\n", c->battery.soc);
    printf("Final position   : row %u, column %u (%s)\n", c->nav.position.row,
           c->nav.position.col,
           nav_arrived(&c->nav) ? "destination reached" : "still on the way");
    printf("Stored faults    : %u\n", dtc_count(&c->faults));
    printf("CAN accepted     : %u\n", (unsigned)s->accepted);
    printf("CAN rejected     : %u (unknown ID %u, length %u, checksum %u, "
           "flood %u, implausible %u)\n",
           (unsigned)security_total_rejected(s), (unsigned)s->unknown_id,
           (unsigned)s->wrong_length, (unsigned)s->bad_checksum,
           (unsigned)s->flooded, (unsigned)s->implausible);
}

bool controller_run(int frames_fd, int commands_fd, int v2v_socket,
                    const Scenario *scenario, const char *gps_path)
{
    /*
     * Cooperative scheduler table. Tasks run in this order within a tick:
     * inputs first, then the decision, then outputs.
     */
    Task tasks[] =
    {
        {"sensor receive", 1,             task_receive,       0},
        {"CAN processing", 1,             task_can,           0},
        {"battery",        1,             task_battery,       0},
        {"V2V",            1,             task_v2v,           0},
        {"thermal",        1,             task_thermal,       0},
        {"obstacle",       1,             task_obstacle,      0},
        {"diagnostics",    1,             task_diagnostics,   0},
        {"safety",         1,             task_safety,        0},
        {"speed control",  1,             task_speed_control, 0},
        {"navigation",     1,             task_navigation,    0},
        {"dashboard",      REPORT_PERIOD, task_dashboard,     0},
        {"GPS log",        REPORT_PERIOD, task_gps,           0},
        {"actuate",        1,             task_actuate,       0}
    };

    Controller c = {.frames_fd = frames_fd, .commands_fd = commands_fd,
                    .v2v_socket = v2v_socket,
                    .vehicle = {.state = STOPPED},
                    .obstacle = {.sensors_agree = true},
                    .priority = PRIORITY_DRIVER};

    c.gps_file = fopen(gps_path, "w");

    if (c.gps_file == NULL)
    {
        perror(gps_path);
        return false;
    }

    fprintf(c.gps_file, "time,row,column,latitude,longitude\n");

    pid_init(&c.pid, scenario->pid_kp, scenario->pid_ki, scenario->pid_kd,
             0.0f, 100.0f);

    bool ok = nav_init(&c.nav); /* plans the initial route */

    for (uint32_t tick = 0; ok && tick <= scenario->duration; tick++)
    {
        log_set_tick(tick);
        ok = scheduler_run_tick(tasks, sizeof(tasks) / sizeof(tasks[0]), tick,
                                &c);
    }

    if (ok)
        print_summary(&c);

    dtc_clear_all(&c.faults);

    if (fclose(c.gps_file) != 0)
    {
        perror(gps_path);
        ok = false;
    }

    return ok;
}
