#include <stdio.h>
#include <string.h>

#include "battery.h"
#include "can.h"
#include "controller.h"
#include "diagnostics.h"
#include "health.h"
#include "ipc.h"
#include "log.h"
#include "navigation.h"
#include "obstacle.h"
#include "pid.h"
#include "safety.h"
#include "scheduler.h"
#include "security.h"
#include "telemetry.h"
#include "thermal.h"
#include "v2v.h"
#include "vehicle.h"
#include "vehicle_model.h"

#define MAX_FRAMES_PER_TICK  256
#define MAX_LOST_FRAMES      4096  /* then the connection is given up */
#define IPC_ATTEMPTS         3
#define V2V_WAIT_MS          200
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
    int ipc_timeout_ms;
    FILE *gps_file;
    FILE *telemetry_file;

    CanFrame frames[MAX_FRAMES_PER_TICK];
    size_t frame_count;
    CanSession can_session;

    SensorData_t sensors;
    HealthMonitor health;
    VehicleContext_t vehicle;
    Battery battery;
    bool battery_ready;
    PidController pid;
    Navigator nav;
    DtcList faults;
    SecurityStats security;

    ObstacleAssessment obstacle;
    V2vReceiver v2v;
    unsigned v2v_expected;      /* UDP packets sent to us in this tick */
    uint32_t v2v_until;         /* the V2V limit applies while tick < this */
    uint32_t security_until;    /* the same for the security warning */
    uint32_t speed_rejections;  /* implausible speed readings in a row */
    float braked_kmh;           /* speed lost under braking in the last tick */
    bool battery_fault;         /* overheated and not cleared yet */
    SafetyReason reason;        /* who is in control now */
    SafetyPriority priority;    /* its level, 1..5 */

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
        {WARN_SENSOR, "SENSOR_MISMATCH"},    {WARN_BATTERY_EMPTY, "BATTERY_EMPTY"},
        {WARN_SENSOR_LOST, "SENSOR_LOST"}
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

/* ---------- Health ---------- */

/* Update one sensor and explain every change of its state. */
static void update_health(Controller *c, SensorId id, bool valid,
                          uint32_t tick)
{
    const SensorHealth *sensor = &c->health.sensor[id];
    HealthState before = sensor->state;
    HealthState after = health_update(&c->health, id, valid, tick);

    if (after == before || tick == 0)
        return;

    if (after == HEALTH_NORMAL)
        log_msg("HEALTH", "Sensor '%s': %s -> NORMAL", sensor_name(id),
                health_name(before));
    else
        log_msg("HEALTH", "Sensor '%s': %s -> %s, last valid reading %u s ago",
                sensor_name(id), health_name(before), health_name(after),
                (unsigned)(tick - sensor->last_valid_tick));
}

static HealthState battery_health(const Controller *c)
{
    if (c->battery_fault || c->battery.depleted)
        return HEALTH_FAULT;

    return c->battery.low ? HEALTH_DEGRADED : HEALTH_NORMAL;
}

static HealthState network_health(const Controller *c)
{
    return (c->vehicle.warnings & WARN_SECURITY) ? HEALTH_DEGRADED
                                                 : HEALTH_NORMAL;
}

static HealthState vehicle_health(const Controller *c)
{
    return health_worst(health_all_sensors(&c->health),
                        health_worst(battery_health(c), network_health(c)));
}

/* ---------- Scheduled tasks ---------- */

static bool task_actuate(void *context, uint32_t tick);

/*
 * The sensor process does not answer. Without it the controller is blind, so
 * the last command is "motor off, full brake". Then the drive is ended.
 */
static void enter_failsafe(Controller *c, uint32_t tick, bool reachable)
{
    c->vehicle.state = STOPPED;
    c->vehicle.target_speed = 0.0f;
    c->vehicle.pwm_duty = 0.0f;
    c->vehicle.brake_rate = EMERGENCY_BRAKE_RATE;

    log_msg("SAFETY", "FAIL-SAFE: no sensor data, motor off, full brake, "
            "state STOPPED");

    if (reachable) /* a closed pipe has no reader for the command */
        task_actuate(c, tick);
}

/* Read one frame. Late answers are accepted, endless waiting is not. */
static bool read_frame(Controller *c, CanFrame *frame, uint32_t tick)
{
    for (int attempt = 1; attempt <= IPC_ATTEMPTS; attempt++)
    {
        IpcStatus status = ipc_read_frame(c->frames_fd, frame,
                                          c->ipc_timeout_ms);

        if (status == IPC_OK)
            return true;

        if (status != IPC_TIMEOUT)
        {
            log_msg("CONTROLLER", "Connection to sensor process lost");
            enter_failsafe(c, tick, false);
            return false;
        }

        log_msg("CONTROLLER", "No data for %d ms (attempt %d of %d)",
                c->ipc_timeout_ms, attempt, IPC_ATTEMPTS);
        fflush(stdout);
    }

    enter_failsafe(c, tick, true);
    return false;
}

/* Sensor processing: collect all frames of this tick from the pipe. */
static bool task_receive(void *context, uint32_t tick)
{
    Controller *c = context;
    uint32_t lost = 0;

    c->frame_count = 0;

    for (;;)
    {
        CanFrame frame;

        if (!read_frame(c, &frame, tick))
            return false;

        /* A forged or old marker is kept and later rejected like any frame. */
        if (frame.id == CAN_ID_TICK &&
            can_check_protected(&frame, 2, tick) == CAN_OK)
        {
            c->v2v_expected = frame.data[1];

            if (lost > 0)
                log_msg("SECURITY", "Receive buffer full: %u frames dropped",
                        (unsigned)lost);

            return true;
        }

        if (c->frame_count < MAX_FRAMES_PER_TICK)
        {
            c->frames[c->frame_count++] = frame;
        }
        else if (++lost > MAX_LOST_FRAMES)
        {
            log_msg("SECURITY", "Endless stream of frames: giving up");
            enter_failsafe(c, tick, true);
            return false;
        }
    }
}

/* CAN processing: reject bad frames, decode good ones. */
static bool task_can(void *context, uint32_t tick)
{
    Controller *c = context;

    for (int i = 0; i < SENSOR_COUNT; i++)
        c->sensors.received[i] = false;

    c->sensors.closure_count = 0;
    c->sensors.obd_count = 0;
    can_session_start(&c->can_session, tick);

    if (security_process_batch(&c->security, c->frames, c->frame_count,
                               &c->can_session, &c->sensors) > 0)
        c->security_until = tick + SECURITY_WARNING_SECONDS;

    return true;
}

/*
 * Decide which speed to believe. The last motor and brake command tells what
 * the speed should be now. A reading that does not fit is rejected, and the
 * prediction is used until the sensor is declared lost. The comparison is
 * always made with a current prediction, so waiting does not help an attacker.
 */
static bool update_speed(Controller *c, uint32_t tick)
{
    VehicleContext_t *v = &c->vehicle;
    float predicted = vehicle_model_step(v->actual_speed, v->pwm_duty,
                                         v->brake_rate, TICK_SECONDS);
    float speed = predicted;
    bool valid = c->sensors.received[SENSOR_SPEED];

    if (valid && !security_speed_plausible(predicted, c->sensors.speed))
    {
        valid = false;
        c->speed_rejections++;
        c->security.implausible++;
        c->security_until = tick + SECURITY_WARNING_SECONDS;
        log_msg("SECURITY", "Speed reading REJECTED: IMPLAUSIBLE, %.0f km/h, "
                "expected %.0f +/- %.0f (%u in a row)", c->sensors.speed,
                predicted, SPEED_TOLERANCE_KMH, (unsigned)c->speed_rejections);
    }

    if (valid)
    {
        speed = c->sensors.speed;
        c->speed_rejections = 0;
    }

    /* Only speed lost while the brakes were on recovers energy. */
    c->braked_kmh = 0.0f;

    if (v->brake_rate > 0.0f && speed < v->actual_speed)
        c->braked_kmh = v->actual_speed - speed;

    v->actual_speed = speed;
    return valid;
}

/* Sensor health: which values are new, held for a moment, or lost? */
static bool task_health(void *context, uint32_t tick)
{
    Controller *c = context;

    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        bool valid = i == SENSOR_SPEED ? update_speed(c, tick)
                                       : c->sensors.received[i];

        update_health(c, (SensorId)i, valid, tick);
    }

    set_warning(c, WARN_SECURITY, tick < c->security_until);
    set_warning(c, WARN_OVERSPEED, c->vehicle.actual_speed > OVERSPEED_KMH);
    set_warning(c, WARN_SENSOR_LOST,
                health_all_sensors(&c->health) == HEALTH_FAULT);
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

    if (v2v_receive(&c->v2v, tick, c->v2v_expected, V2V_WAIT_MS))
        c->v2v_until = tick + V2V_DURATION_SECONDS;

    set_warning(c, WARN_V2V, tick < c->v2v_until);
    return true;
}

static bool task_thermal(void *context, uint32_t tick)
{
    Controller *c = context;
    float coolant = c->sensors.coolant_temp;
    bool coolant_known = health_usable(&c->health, SENSOR_COOLANT_TEMP);

    /* Unknown temperature: cooling too much is harmless, too little is not. */
    bool fan = !coolant_known ||
               thermal_fan_update(c->vehicle.fan_on, coolant);
    bool hot = health_usable(&c->health, SENSOR_BATTERY_TEMP) &&
               thermal_battery_overheated(c->sensors.battery_temp);

    if (fan != c->vehicle.fan_on)
    {
        if (coolant_known)
            log_msg("THERMAL", "Coolant %.0f C: fan %s", coolant,
                    fan ? "ON" : "OFF");
        else
            log_msg("THERMAL", "Coolant temperature unknown: fan ON");
    }

    c->vehicle.fan_on = fan;

    if (hot)
    {
        /*
         * The stop depends on battery_fault alone. Storing the fault code is
         * only documentation and may fail when no memory is left.
         */
        if (dtc_add(&c->faults, DTC_BATTERY_OVERHEAT, tick))
            log_msg("DIAG", "Fault code P0A7E stored");
        else if (!c->battery_fault)
            log_msg("DIAG", "Fault code P0A7E could NOT be stored, stopping "
                    "anyway");

        c->battery_fault = true;
    }

    set_warning(c, WARN_COOLANT_HOT, coolant_known && coolant >= FAN_ON_C);
    set_warning(c, WARN_BATTERY_HOT, hot);
    return true;
}

static bool task_obstacle(void *context, uint32_t tick)
{
    Controller *c = context;
    bool agreed = c->obstacle.sensors_agree;

    RangeInputs in =
    {
        .lidar_m = c->sensors.lidar_m,
        .camera_m = c->sensors.camera_m,
        .closing_mps = c->sensors.closing_mps,
        .own_speed_kmh = c->vehicle.actual_speed,
        .lidar_ok = health_usable(&c->health, SENSOR_LIDAR),
        .camera_ok = health_usable(&c->health, SENSOR_CAMERA),
        .closing_ok = health_usable(&c->health, SENSOR_CLOSING)
    };

    c->obstacle = obstacle_assess_inputs(&in);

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
                            c->battery.soc, c->sensors.battery_temp,
                            health_usable(&c->health, SENSOR_BATTERY_TEMP)};

    (void)tick;

    for (uint8_t i = 0; i < c->sensors.obd_count; i++)
    {
        CanFrame response = diagnostics_handle(c->sensors.obd[i], &readings,
                                               &c->faults);

        /* A positive answer to "clear codes" also ends the stop. */
        if (response.data[0] == OBD_MODE_CLEAR_DTC + OBD_POSITIVE)
            c->battery_fault = false;

        printf("        response 0x%03X:", response.id);

        for (uint8_t b = 0; b < response.length; b++)
            printf(" %02X", response.data[b]);

        putchar('\n');
    }

    set_warning(c, WARN_FAULT_CODE,
                c->battery_fault || dtc_count(&c->faults) > 0);
    return true;
}

/* Explain why control passed to a different request. */
static void log_decision(const Controller *c, const SafetyDecision *d,
                         const SafetyRequests *r)
{
    switch (d->reason)
    {
        case REASON_BATTERY_FAULT:
            log_msg("SAFETY", "Trigger: battery temperature %.0f C",
                    c->sensors.battery_temp);
            log_msg("SAFETY", "Threshold: %.0f C, fault code P0A7E",
                    BATTERY_MAX_TEMP_C);
            break;

        case REASON_SPEED_LOST:
        case REASON_BATTERY_TEMP_LOST:
        case REASON_RANGE_LOST:
        case REASON_SENSOR_DEGRADED:
            log_msg("SAFETY", "Trigger: no trustworthy data from a sensor");
            log_msg("SAFETY", "Recovery: %d valid readings in a row",
                    HEALTH_RECOVERY_READINGS);
            break;

        case REASON_BATTERY_EMPTY:
            log_msg("SAFETY", "Trigger: battery fully discharged");
            log_msg("SAFETY", "Recovery: none, the car must be recharged");
            break;

        case REASON_OBSTACLE:
            log_msg("SAFETY", "Trigger: obstacle, LiDAR %.1f m, camera %.1f m, "
                    "fused %.2f m, closing %.1f m/s", c->sensors.lidar_m,
                    c->sensors.camera_m, c->obstacle.distance_m,
                    c->sensors.closing_mps);
            log_msg("SAFETY", "Threshold: TTC %.2f s is below %.2f s",
                    c->obstacle.ttc_s, TTC_BRAKE_S);
            break;

        case REASON_V2V:
            log_msg("SAFETY", "Trigger: V2V BRAKE warning, limit %.0f km/h "
                    "for %d s", V2V_SPEED_KMH, V2V_DURATION_SECONDS);
            break;

        case REASON_LOW_BATTERY:
            log_msg("SAFETY", "Trigger: battery charge %.2f %%",
                    c->battery.soc);
            log_msg("SAFETY", "Threshold: %.0f %% (released at %.0f %%)",
                    BATTERY_LOW_PERCENT, BATTERY_LOW_RELEASE);
            break;

        case REASON_DRIVER:
        case REASON_COUNT:
            log_msg("SAFETY", "No safety restriction active");
            break;
    }

    log_msg("SAFETY", "Priority: %d (%s)", (int)d->priority,
            safety_reason_name(d->reason));

    /* Active requests that lost the arbitration. */
    for (int i = (int)d->reason + 1; i < REASON_DRIVER; i++)
    {
        if (r->active[i])
            log_msg("SAFETY", "Overridden: %s",
                    safety_reason_name((SafetyReason)i));
    }
}

/* Safety supervisor: collect all requests and apply the arbitration result. */
static bool task_safety(void *context, uint32_t tick)
{
    Controller *c = context;
    VehicleContext_t *v = &c->vehicle;
    const HealthMonitor *health = &c->health;
    bool trip_over = nav_arrived(&c->nav) || c->nav.route_length == 0;
    bool range_degraded = !health_usable(health, SENSOR_LIDAR) ||
                          !health_usable(health, SENSOR_CAMERA) ||
                          !health_usable(health, SENSOR_CLOSING);

    SafetyRequests requests =
    {
        .active =
        {
            /* Stays active until a successful "clear fault codes". */
            [REASON_BATTERY_FAULT] = c->battery_fault,
            [REASON_SPEED_LOST] = !health_usable(health, SENSOR_SPEED),
            [REASON_BATTERY_TEMP_LOST] =
                !health_usable(health, SENSOR_BATTERY_TEMP),
            [REASON_BATTERY_EMPTY] = c->battery.depleted,
            [REASON_OBSTACLE] = c->obstacle.brake_required,
            [REASON_RANGE_LOST] = c->obstacle.range_lost,
            [REASON_V2V] = tick < c->v2v_until,
            [REASON_LOW_BATTERY] = c->battery.low,
            [REASON_SENSOR_DEGRADED] = range_degraded
        },
        .driver_speed = trip_over ? 0.0f : c->sensors.driver_speed
    };

    SafetyDecision decision = safety_arbitrate(&requests);

    if (decision.reason != c->reason || decision.state != v->state)
    {
        log_decision(c, &decision, &requests);
        log_msg("CONTROLLER", "State: %s -> %s, target %.0f km/h",
                state_name(v->state), state_name(decision.state),
                decision.target_speed);
    }

    c->reason = decision.reason;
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

    /* Braking comes first and never depends on the state of the battery. */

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

    bool replan = false;

    /* Mark all closures of this tick first, then plan once. */
    for (uint8_t i = 0; i < c->sensors.closure_count; i++)
    {
        RoadClosure closed = c->sensors.closures[i];

        if (nav_block_cell(&c->nav, closed.row, closed.col))
        {
            log_msg("NAV", "Road closed at (%u,%u), replanning from (%u,%u)",
                    closed.row, closed.col, c->nav.position.row,
                    c->nav.position.col);
            replan = true;
        }
        else
        {
            log_msg("NAV", "Road closure ignored: (%u,%u) is off the map",
                    closed.row, closed.col);
        }
    }

    if (replan)
    {
        nav_replan(&c->nav);
        nav_log_route(&c->nav, "New route");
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
    printf("| Speed    : %5.1f km/h  (target %.0f)%s\n", v->actual_speed,
           v->target_speed,
           c->sensors.received[SENSOR_SPEED] && c->speed_rejections == 0
               ? "" : " predicted");
    printf("| PWM duty : %5.1f %%     (brake %s)\n", v->pwm_duty,
           v->brake_rate > 0.0f ? "ON" : "off");
    printf("| Battery  : %5.1f %%     (%.0f C%s)\n", c->battery.soc,
           c->sensors.battery_temp,
           health_usable(&c->health, SENSOR_BATTERY_TEMP) ? "" : " old");
    printf("| State    : %s  (%s)\n", state_name(v->state),
           safety_reason_name(c->reason));
    printf("| Media    : %s\n", media_name(v->media));
    printf("| Coolant  : %.0f C%s, fan %s\n", c->sensors.coolant_temp,
           health_usable(&c->health, SENSOR_COOLANT_TEMP) ? "" : " (old)",
           v->fan_on ? "ON" : "off");
    printf("| Position : row %u, column %u\n", c->nav.position.row,
           c->nav.position.col);
    printf("| Health   : %s  (sensors %s, battery %s, network %s)\n",
           health_name(vehicle_health(c)),
           health_name(health_all_sensors(&c->health)),
           health_name(battery_health(c)), health_name(network_health(c)));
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

/* Collect the values every interface needs into one snapshot. */
static void fill_snapshot(const Controller *c, uint32_t tick,
                          TelemetrySnapshot *t)
{
    const VehicleContext_t *v = &c->vehicle;
    const SecurityStats *s = &c->security;
    const Navigator *nav = &c->nav;

    *t = (TelemetrySnapshot)
    {
        .tick = tick,
        .state = state_name(v->state),
        .reason = safety_reason_name(c->reason),
        .speed_kmh = v->actual_speed,
        .target_kmh = v->target_speed,
        .pwm_percent = v->pwm_duty,
        .brake_kmh_per_s = v->brake_rate,
        .soc_percent = c->battery.soc,
        .battery_temp_known = health_usable(&c->health, SENSOR_BATTERY_TEMP),
        .battery_temp_c = c->sensors.battery_temp,
        .coolant_temp_known = health_usable(&c->health, SENSOR_COOLANT_TEMP),
        .coolant_temp_c = c->sensors.coolant_temp,
        .fan_on = v->fan_on,
        .warnings = v->warnings,
        .row = nav->position.row,
        .col = nav->position.col,
        .health = health_name(vehicle_health(c)),
        .media = media_name(v->media),
        .priority = (int)c->priority,
        .driver_kmh = c->sensors.driver_speed,
        .distance_known = !c->obstacle.range_lost,
        .distance_m = c->obstacle.distance_m,
        .ttc_s = c->obstacle.ttc_s,
        .v2v_active = tick < c->v2v_until,
        .can_accepted = s->accepted,
        .can_rejected = security_total_rejected(s),
        .can_not_authentic = s->not_authentic,
        .can_stale = s->stale,
        .can_duplicate = s->duplicate,
        .can_flooded = s->flooded,
        .speed_implausible = s->implausible,
        .v2v_dropped = c->v2v.dropped,
        .dtc_count = dtc_count(&c->faults),
        .route_exists = nav->route_length > 0,
        .route_moves_left = nav->route_length > 0
            ? (unsigned)(nav->route_length - 1 - nav->route_index) : 0,
        .arrived = nav_arrived(nav)
    };

    for (int i = 0; i < SENSOR_COUNT; i++)
        t->sensor_health[i] = health_name(c->health.sensor[i].state);

    size_t used = 0;

    for (const DtcNode *n = c->faults.head; n != NULL; n = n->next)
    {
        char code[6];

        dtc_format(n->code, code);

        if (used + strlen(code) + 2 > sizeof(t->dtc_codes))
            break; /* the count is still complete */

        used += (size_t)snprintf(t->dtc_codes + used,
                                 sizeof(t->dtc_codes) - used, "%s%s",
                                 used ? " " : "", code);
    }
}

/* One CSV row per second, for spreadsheets, plots and the dashboards. */
static bool task_telemetry(void *context, uint32_t tick)
{
    Controller *c = context;
    TelemetrySnapshot snapshot;

    fill_snapshot(c, tick, &snapshot);

    /* Flushed every second, so that a live dashboard sees each row at once. */
    if (!telemetry_write_row(c->telemetry_file, &snapshot) ||
        fflush(c->telemetry_file) != 0)
    {
        perror("Telemetry log");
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
    CanFrame frame = can_make_protected(CAN_ID_ACTUATOR, data, sizeof(data),
                                        tick, 0);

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
           "flood %u,\n", (unsigned)security_total_rejected(s),
           (unsigned)s->unknown_id, (unsigned)s->wrong_length,
           (unsigned)s->bad_checksum, (unsigned)s->flooded);
    printf("                   not authentic %u, old %u, duplicate %u, "
           "invalid value %u, implausible %u)\n", (unsigned)s->not_authentic,
           (unsigned)s->stale, (unsigned)s->duplicate,
           (unsigned)s->invalid_value, (unsigned)s->implausible);
    printf("V2V dropped      : %u\n", (unsigned)c->v2v.dropped);
}

/* Open an output file and write its header line. */
static FILE *open_csv(const char *path, const char *header)
{
    FILE *file = fopen(path, "w");

    if (file == NULL)
        perror(path);
    else
        fprintf(file, "%s\n", header);

    return file;
}

/* Buffered data may fail to be written only now, so check the result. */
static bool close_csv(FILE *file, const char *path)
{
    if (file == NULL)
        return false;

    if (fclose(file) != 0)
    {
        perror(path);
        return false;
    }

    return true;
}

bool controller_run(const ControllerSetup *setup)
{
    /*
     * Cooperative scheduler table. Tasks run in this order within a tick:
     * inputs first, then the decision, then outputs.
     */
    Task tasks[] =
    {
        {"sensor receive", 1,             task_receive,       0},
        {"CAN processing", 1,             task_can,           0},
        {"sensor health",  1,             task_health,        0},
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
        {"telemetry",      1,             task_telemetry,     0},
        {"actuate",        1,             task_actuate,       0}
    };

    const Scenario *scenario = setup->scenario;

    Controller c = {.frames_fd = setup->frames_fd,
                    .commands_fd = setup->commands_fd,
                    .ipc_timeout_ms = scenario->ipc_timeout_ms,
                    .v2v = setup->v2v,
                    .vehicle = {.state = STOPPED},
                    .obstacle = {.sensors_agree = true},
                    .reason = REASON_DRIVER,
                    .priority = PRIORITY_DRIVER};

    health_init(&c.health);
    pid_init(&c.pid, scenario->pid_kp, scenario->pid_ki, scenario->pid_kd,
             0.0f, 100.0f);

    c.gps_file = open_csv(setup->gps_path,
                          "time,row,column,latitude,longitude");
    c.telemetry_file = fopen(setup->telemetry_path, "w");

    if (c.telemetry_file == NULL)
        perror(setup->telemetry_path);
    else if (!telemetry_write_header(c.telemetry_file))
        perror(setup->telemetry_path);

    /* nav_init() plans the initial route. */
    bool ok = c.gps_file != NULL && c.telemetry_file != NULL &&
              nav_init(&c.nav);

    for (uint32_t tick = 0; ok && tick <= scenario->duration; tick++)
    {
        log_set_tick(tick);
        ok = scheduler_run_tick(tasks, sizeof(tasks) / sizeof(tasks[0]), tick,
                                &c);
    }

    if (ok)
        print_summary(&c);

    dtc_clear_all(&c.faults);

    bool gps_ok = close_csv(c.gps_file, setup->gps_path);
    bool telemetry_ok = close_csv(c.telemetry_file, setup->telemetry_path);

    return ok && gps_ok && telemetry_ok;
}
