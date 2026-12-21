#include <math.h>
#include <poll.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "auth.h"
#include "battery.h"
#include "check.h"
#include "diagnostics.h"
#include "health.h"
#include "ipc.h"
#include "navigation.h"
#include "obstacle.h"
#include "pid.h"
#include "safety.h"
#include "scheduler.h"
#include "security.h"
#include "telemetry.h"
#include "thermal.h"
#include "v2v.h"
#include "vehicle_model.h"

static bool near(double value, double expected, double tolerance)
{
    double difference = value - expected;

    return difference <= tolerance && difference >= -tolerance;
}

static void test_pid(void)
{
    PidController pid;
    float speed = 0.0f;
    float highest = 0.0f;
    bool in_range = true;

    printf("\nPID\n");
    pid_init(&pid, 4.0f, 0.8f, 0.5f, 0.0f, 100.0f);

    for (int second = 0; second < 60; second++)
    {
        float duty = pid_update(&pid, 90.0f, speed, 1.0f);

        in_range = in_range && duty >= 0.0f && duty <= 100.0f;
        speed = vehicle_model_step(speed, duty, 0.0f, 1.0f);
        highest = speed > highest ? speed : highest;
    }

    CHECK(in_range, "PWM stays within 0..100 %");
    CHECK(near(speed, 90, 0.5), "settles at 90 km/h");
    CHECK(highest < 95.0f, "overshoot below 5 km/h");
    CHECK(pid_update(&pid, 0.0f, 90.0f, 1.0f) == 0.0f,
          "output is 0 % when far too fast");
}

static void test_battery(void)
{
    Battery b;

    printf("\nBattery\n");
    CHECK(near(battery_discharge_percent(100, 10), 0.5556, 0.0001),
          "100 A for 10 s uses 0.556 % of 50 Ah");

    battery_init(&b, 21);
    battery_update(&b, true, 0);
    CHECK(near(b.soc, 20.444, 0.001) && !b.low, "21 %: not low after 1 tick");
    battery_update(&b, true, 0);
    CHECK(near(b.soc, 19.889, 0.001) && b.low, "21 %: low after 2 ticks");
    battery_update(&b, false, 30);
    CHECK(near(b.soc, 20.489, 0.001) && b.low,
          "regeneration adds 0.02 % per km/h, limit stays latched");

    battery_init(&b, 20);
    CHECK(!b.low, "exactly 20 % is not low");
    battery_init(&b, 99.9f);
    battery_update(&b, false, 90);
    CHECK(b.soc == 100.0f, "charge is capped at 100 %");
    battery_init(&b, 0.3f);
    battery_update(&b, true, 0);
    CHECK(b.soc == 0.0f && b.depleted, "charge never goes below 0 %");
}

static void test_obstacle(void)
{
    printf("\nObstacle\n");
    ObstacleAssessment a = obstacle_assess(18, 19, 10);

    CHECK(near(a.distance_m, 18.2, 0.001), "fused distance is 18.2 m");
    CHECK(near(a.ttc_s, 1.82, 0.001), "TTC is 1.82 s");
    CHECK(a.brake_required, "brakes below 2 s");
    CHECK(!obstacle_assess(20, 20, 10).brake_required,
          "does not brake at exactly 2 s");
    CHECK(isinf(time_to_collision(18, 0)), "no closing speed: TTC infinite");

    a = obstacle_assess(18, 60, 10);
    CHECK(!a.sensors_agree && a.distance_m == 18 && a.brake_required,
          "disagreeing sensors: nearer one is used");

    RangeInputs in = {.lidar_m = 18, .camera_m = 200, .closing_mps = 10,
                      .own_speed_kmh = 90, .lidar_ok = true,
                      .camera_ok = false, .closing_ok = true};
    a = obstacle_assess_inputs(&in);
    CHECK(near(a.distance_m, 18, 0.001) && a.brake_required && a.sensors_agree,
          "camera lost: LiDAR alone is used");
    in = (RangeInputs){.lidar_m = 200, .camera_m = 18, .closing_mps = 10,
                       .camera_ok = true, .closing_ok = true};
    CHECK(obstacle_assess_inputs(&in).brake_required,
          "LiDAR lost: camera alone is used");
    in.camera_ok = false;
    CHECK(obstacle_assess_inputs(&in).range_lost, "both lost is reported");
    in = (RangeInputs){.lidar_m = 40, .camera_m = 40, .closing_mps = 0,
                       .own_speed_kmh = 90, .lidar_ok = true,
                       .camera_ok = true};
    CHECK(near(obstacle_assess_inputs(&in).ttc_s, 1.6, 0.001),
          "closing speed lost: own speed is assumed (40 m / 25 m/s)");
    in.own_speed_kmh = 0;
    in.lidar_m = in.camera_m = 18;
    CHECK(obstacle_assess_inputs(&in).brake_required,
          "closing speed lost: keeps waiting in front of the obstacle");
}

static void test_navigation(void)
{
    Navigator nav;

    printf("\nNavigation\n");
    CHECK(nav_init(&nav) && nav.route_length == 15,
          "initial route has 14 moves");

    bool uses_closed_cell = false;

    for (int i = 0; i < nav.route_length; i++)
        uses_closed_cell |= nav.route[i].row == 4 && nav.route[i].col == 7;

    CHECK(uses_closed_cell, "initial route uses cell (4,7)");

    for (int i = 0; i < 20; i++)
        nav_update(&nav, true);

    CHECK(nav.position.row == 0 && nav.position.col == 4,
          "20 s of driving is 4 cells");
    CHECK(!nav_update(&nav, false), "a stopped car does not change cell");

    CHECK(nav_block_cell(&nav, 4, 7) && nav_replan(&nav) &&
          nav.route_length == 19 &&
          nav.route[0].row == 0 && nav.route[0].col == 4,
          "replanned from the current cell, 18 moves");

    bool valid = true;

    for (int i = 0; i < nav.route_length; i++)
    {
        Cell cell = nav.route[i];

        valid = valid && !nav.blocked[cell.row][cell.col];

        if (i > 0)
        {
            int step = (cell.row - nav.route[i - 1].row) *
                       (cell.row - nav.route[i - 1].row) +
                       (cell.col - nav.route[i - 1].col) *
                       (cell.col - nav.route[i - 1].col);
            valid = valid && step == 1;
        }
    }

    CHECK(valid, "new route has single steps through open cells only");
    CHECK(!nav_block_cell(&nav, 8, 0), "closure outside the map is refused");

    for (int i = 0; i < 18 * SECONDS_PER_CELL; i++)
        nav_update(&nav, true);

    CHECK(nav_arrived(&nav), "following the new route reaches (7,7)");

    nav_init(&nav);
    nav_block_cell(&nav, 0, 1);
    nav_block_cell(&nav, 1, 0);
    CHECK(!nav_replan(&nav) && nav.route_length == 0, "no route when the start is enclosed");
    CHECK(near(nav_latitude((Cell){7, 7}), 12.9375, 1e-9) &&
          near(nav_longitude((Cell){7, 7}), 77.5375, 1e-9), "GPS formulas");
}

static void test_thermal_and_diagnostics(void)
{
    printf("\nThermal and diagnostics\n");
    CHECK(!thermal_fan_update(false, 85), "fan stays off at 85 C going up");
    CHECK(thermal_fan_update(false, 90), "fan on at 90 C");
    CHECK(thermal_fan_update(true, 85), "fan stays on at 85 C going down");
    CHECK(!thermal_fan_update(true, 80), "fan off at 80 C");
    CHECK(!thermal_battery_overheated(60) && thermal_battery_overheated(61),
          "battery fault only above 60 C");

    DtcList list = {NULL};
    char text[6];

    CHECK(dtc_add(&list, DTC_BATTERY_OVERHEAT, 55) &&
          !dtc_add(&list, DTC_BATTERY_OVERHEAT, 56) && dtc_count(&list) == 1,
          "a fault code is stored only once");
    dtc_add(&list, 0xC100, 57);
    CHECK(dtc_count(&list) == 2 && dtc_contains(&list, DTC_BATTERY_OVERHEAT),
          "the list holds several codes");
    dtc_format(DTC_BATTERY_OVERHEAT, text);
    CHECK(strcmp(text, "P0A7E") == 0, "0x0A7E is shown as P0A7E");

    ObdReadings readings = {53, 78, 60, 65, true};
    CanFrame r = diagnostics_handle((ObdRequest){0x01, 0x0D}, &readings, &list);
    CHECK(r.id == 0x7E8 && r.data[0] == 0x41 && r.data[2] == 53,
          "PID 0x0D returns the speed");
    r = diagnostics_handle((ObdRequest){0x01, 0x05}, &readings, &list);
    CHECK(r.data[2] == 78 + 40, "PID 0x05 returns coolant + 40");
    r = diagnostics_handle((ObdRequest){0x01, 0x5B}, &readings, &list);
    CHECK(r.data[2] == 153, "PID 0x5B returns charge x 255 / 100");

    readings.coolant_temp = 220;
    r = diagnostics_handle((ObdRequest){0x01, 0x05}, &readings, &list);
    CHECK(r.data[2] == 255, "coolant of 220 C is limited to the largest byte");
    r = diagnostics_handle((ObdRequest){0x01, 0x99}, &readings, &list);
    CHECK(r.data[0] == 0x7F && r.data[2] == 0x12, "unknown PID refused");
    r = diagnostics_handle((ObdRequest){0x09, 0}, &readings, &list);
    CHECK(r.data[0] == 0x7F && r.data[2] == 0x12, "unknown mode refused");

    readings.battery_temp = 30;
    readings.battery_temp_ok = false;
    r = diagnostics_handle((ObdRequest){0x04, 0}, &readings, &list);
    CHECK(r.data[0] == 0x7F && dtc_count(&list) == 2,
          "clearing refused while the battery temperature is unknown");

    CHECK(!diagnostics_try_clear(&list, 61) && dtc_count(&list) == 2,
          "clearing refused above 60 C");
    CHECK(diagnostics_try_clear(&list, 60) && list.head == NULL,
          "clearing allowed at 60 C");
}

static void test_safety(void)
{
    static const struct
    {
        SafetyReason reason;
        SafetyPriority priority;
        VehicleState_t state;
        float target;
        const char *name;

    } expected[] =
    {
        {REASON_BATTERY_FAULT, PRIORITY_BATTERY_FAULT, STOPPED, 0,
         "1. battery fault: STOPPED"},
        {REASON_SPEED_LOST, PRIORITY_BATTERY_FAULT, STOPPED, 0,
         "1. speed sensor lost: STOPPED"},
        {REASON_BATTERY_TEMP_LOST, PRIORITY_BATTERY_FAULT, STOPPED, 0,
         "1. battery temperature unknown: STOPPED"},
        {REASON_BATTERY_EMPTY, PRIORITY_BATTERY_FAULT, STOPPED, 0,
         "1. battery empty: STOPPED"},
        {REASON_OBSTACLE, PRIORITY_OBSTACLE, BRAKE, 0, "2. obstacle: BRAKE"},
        {REASON_RANGE_LOST, PRIORITY_OBSTACLE, BRAKE, 0,
         "2. both distance sensors lost: BRAKE"},
        {REASON_V2V, PRIORITY_V2V, SLOW, 20, "3. V2V warning: SLOW, 20 km/h"},
        {REASON_LOW_BATTERY, PRIORITY_LOW_BATTERY, SLOW, 30,
         "4. low battery: SLOW, 30 km/h"},
        {REASON_SENSOR_DEGRADED, PRIORITY_LOW_BATTERY, SLOW, 50,
         "4. one distance sensor lost: SLOW, 50 km/h"},
        {REASON_DRIVER, PRIORITY_DRIVER, CRUISE, 90,
         "5. driver request: CRUISE, 90 km/h"}
    };

    printf("\nSafety arbitration\n");

    /* Start with everything active, then remove the winner each time. */
    SafetyRequests r = {.driver_speed = 90};

    for (int i = 0; i < REASON_COUNT; i++)
        r.active[i] = true;

    for (int i = 0; i < REASON_COUNT; i++)
    {
        SafetyDecision d = safety_arbitrate(&r);

        CHECK(d.reason == expected[i].reason &&
              d.priority == expected[i].priority &&
              d.state == expected[i].state &&
              d.target_speed == expected[i].target, expected[i].name);
        r.active[expected[i].reason] = false;
    }

    r.active[REASON_V2V] = true;
    r.driver_speed = 10;
    CHECK(safety_arbitrate(&r).target_speed == 10,
          "a limit never raises the driver's speed");
}

static void test_health(void)
{
    HealthMonitor m;
    HealthState s;

    printf("\nSensor health\n");
    health_init(&m);
    CHECK(!health_usable(&m, SENSOR_LIDAR), "never received is not usable");
    CHECK(health_update(&m, SENSOR_LIDAR, true, 5) == HEALTH_NORMAL,
          "first valid reading: NORMAL");
    CHECK(health_update(&m, SENSOR_LIDAR, false, 6) == HEALTH_DEGRADED &&
          health_usable(&m, SENSOR_LIDAR), "1 missing: DEGRADED, still used");
    CHECK(health_update(&m, SENSOR_LIDAR, false, 7) == HEALTH_FAULT,
          "2 missing: FAULT");
    health_update(&m, SENSOR_LIDAR, true, 8);
    s = health_update(&m, SENSOR_LIDAR, true, 9);
    CHECK(s == HEALTH_FAULT, "2 valid readings do not end the fault");
    CHECK(health_update(&m, SENSOR_LIDAR, true, 10) == HEALTH_NORMAL,
          "3 valid readings in a row end the fault");
    CHECK(health_all_sensors(&m) == HEALTH_FAULT,
          "the worst sensor decides the overall state");
}

static void test_auth(void)
{
    uint8_t key[16];
    uint8_t data[15];

    printf("\nAuthentication\n");

    for (uint8_t i = 0; i < 16; i++)
        key[i] = i;
    for (uint8_t i = 0; i < 15; i++)
        data[i] = i;

    /* Example from the SipHash paper, Appendix A. */
    CHECK(auth_siphash(key, data, 15) == 0xa129ca6149be45e5u,
          "SipHash-2-4 matches the published example");
    CHECK(auth_tag(AUTH_KEY_CAN, data, 15) != auth_tag(AUTH_KEY_V2V, data, 15),
          "different keys give different tags");
}

static void test_ipc(void)
{
    int fd[2];
    uint8_t value = 7;
    CanFrame sent = can_make_frame(0x100, &value, 1);
    CanFrame got = {0};

    printf("\nPipe with time limit\n");
    CHECK(pipe(fd) == 0, "pipe created");
    CHECK(ipc_read_frame(fd[0], &got, 20) == IPC_TIMEOUT,
          "nothing sent: timeout instead of endless waiting");
    CHECK(ipc_write_frame(fd[1], &sent) &&
          ipc_read_frame(fd[0], &got, 20) == IPC_OK && got.data[0] == 7,
          "a frame arrives unchanged");
    CHECK(write(fd[1], &sent, 5) == 5 &&
          ipc_read_frame(fd[0], &got, 20) == IPC_ERROR,
          "half a frame is an error");
    close(fd[1]);
    CHECK(ipc_read_frame(fd[0], &got, 20) == IPC_CLOSED,
          "closed pipe is recognised");
    close(fd[0]);
}

static int task_runs;

static bool count_run(void *context, uint32_t tick)
{
    (void)context;
    (void)tick;
    task_runs++;
    return true;
}

static void test_scheduler_and_plausibility(void)
{
    Task tasks[] = {{"every 5", 5, count_run, 0}};

    printf("\nScheduler and speed plausibility\n");

    for (uint32_t tick = 0; tick <= 70; tick++)
        scheduler_run_tick(tasks, 1, tick, NULL);

    CHECK(task_runs == 15, "period 5 runs 15 times in 0..70 s");
    CHECK(security_speed_plausible(vehicle_model_step(90, 0, 30, 1), 55),
          "emergency braking plausible");
    CHECK(!security_speed_plausible(40, 200), "40 -> 200 not plausible");
    CHECK(security_speed_plausible(50, 60) && !security_speed_plausible(50, 61),
          "tolerance is exactly 10 km/h");
}

/* Build a packet and check it, as if it had just been received. */
static V2vStatus check_packet(V2vReceiver *rx, uint16_t sender,
                              uint16_t sequence, uint32_t sent,
                              const char *text, uint32_t now)
{
    uint8_t packet[V2V_MAX_PACKET];
    size_t size = v2v_build_packet(packet, sender, sequence, sent, text);

    return v2v_check_packet(rx, packet, size, now);
}

static void test_v2v(void)
{
    uint16_t port = 0;
    V2vReceiver rx;
    uint8_t packet[V2V_MAX_PACKET];

    printf("\nV2V over UDP\n");
    CHECK(v2v_open(&rx, &port) && port != 0, "socket bound to 127.0.0.1");
    CHECK(!v2v_receive(&rx, 10, 0, 0), "no packet: no warning and no blocking");
    CHECK(!v2v_receive(&rx, 10, 1, 20), "missing packet: waiting is limited");

    static const char *const others[] = {"BRAKE!", "brake", "GO"};

    for (uint16_t i = 0; i < 3; i++)
        v2v_send(port, packet, v2v_build_packet(packet, V2V_TRUSTED_SENDER,
                                                (uint16_t)(i + 1), 10,
                                                others[i]));

    v2v_send(port, (const uint8_t *)"BRAKE", 5);
    CHECK(!v2v_receive(&rx, 10, 4, 200) && rx.dropped == 4,
          "other packets dropped, also BRAKE without protection");

    size_t size = v2v_build_packet(packet, V2V_TRUSTED_SENDER, 4, 10, "BRAKE");

    v2v_send(port, packet, size);
    CHECK(v2v_receive(&rx, 10, 1, 200), "BRAKE accepted");
    CHECK(v2v_check_packet(&rx, packet, size, 10) == V2V_ERR_REPEATED,
          "repeated packet refused");
    packet[size - 1] ^= 1;
    CHECK(v2v_check_packet(&rx, packet, size, 10) == V2V_ERR_AUTH,
          "changed packet refused");
    CHECK(check_packet(&rx, 0x0BAD, 5, 10, "BRAKE", 10) == V2V_ERR_SENDER,
          "unknown sender refused");
    CHECK(check_packet(&rx, V2V_TRUSTED_SENDER, 5, 8, "BRAKE", 10) ==
          V2V_ERR_OLD, "packet older than 1 s refused");
    CHECK(check_packet(&rx, V2V_TRUSTED_SENDER, 5, 11, "BRAKE", 10) ==
          V2V_ERR_OLD, "packet from the future refused");
    CHECK(check_packet(&rx, V2V_TRUSTED_SENDER, 5, 9, "BRAKE", 10) == V2V_OK,
          "packet that is 1 s old accepted");

    /* The sensor process announces a packet that is still on its way. */
    size = v2v_build_packet(packet, V2V_TRUSTED_SENDER, 6, 10, "BRAKE");
    pid_t sender = fork();

    if (sender == 0)
    {
        poll(NULL, 0, 50);
        _exit(v2v_send(port, packet, size) ? 0 : 1);
    }

    CHECK(sender > 0 && v2v_receive(&rx, 10, 1, 2000),
          "announced packet that arrives 50 ms late is still used");
    waitpid(sender, NULL, 0);
    close(rx.socket_fd);
}

static void test_telemetry(void)
{
    printf("\n-- Telemetry CSV --\n");

    CHECK(telemetry_column_count() == 40 &&
          strcmp(telemetry_column_name(0), "time") == 0 &&
          strcmp(telemetry_column_name(20), "coolant") == 0 &&
          strcmp(telemetry_column_name(39), "arrived") == 0 &&
          telemetry_column_name(40) == NULL,
          "40 columns, the first 21 as before");

    TelemetrySnapshot s = {
        .tick = 7, .state = "BRAKE", .reason = "OBSTACLE",
        .speed_kmh = 42.25f, .target_kmh = 0, .pwm_percent = 0,
        .brake_kmh_per_s = 30, .soc_percent = 75.5f,
        .battery_temp_known = false, .coolant_temp_known = true,
        .coolant_temp_c = 80, .warnings = 0x004, .row = 0, .col = 2,
        .health = "NORMAL", .media = "MUTED", .priority = 2,
        .driver_kmh = 90, .distance_known = true, .distance_m = 18.2f,
        .ttc_s = 1.82f, .dtc_codes = "P0A7E, \"x\""
    };
    for (int i = 0; i < SENSOR_COUNT; i++)
        s.sensor_health[i] = "NORMAL";

    FILE *file = tmpfile();
    char line[512] = "";
    char *fields[64];

    CHECK(file != NULL && telemetry_write_header(file) &&
          telemetry_write_row(file, &s), "header and row written");

    s.distance_known = false;           /* both distance sensors lost */
    telemetry_write_row(file, &s);
    s.distance_known = true;
    s.ttc_s = INFINITY;                 /* nothing approaching */
    telemetry_write_row(file, &s);

    rewind(file);
    CHECK(fgets(line, sizeof(line), file) != NULL &&
          telemetry_split_line(line, fields, 64) == 40,
          "header splits into 40 fields");

    CHECK(fgets(line, sizeof(line), file) != NULL &&
          strstr(line, "7,BRAKE,OBSTACLE,42.2,0,0,30,75.50,,80.00,") == line,
          "row starts as before; unknown battery temperature is empty");
    CHECK(strstr(line, ",\"P0A7E, \"\"x\"\"\",") != NULL,
          "text with a comma and quotes is quoted and escaped");

    int count = telemetry_split_line(line, fields, 64);
    CHECK(count == 40 && strcmp(fields[36], "P0A7E, \"x\"") == 0 &&
          strcmp(fields[24], "18.20") == 0 && strcmp(fields[25], "1.82") == 0,
          "row splits back into the same 40 values");

    CHECK(fgets(line, sizeof(line), file) != NULL &&
          telemetry_split_line(line, fields, 64) == 40 &&
          fields[24][0] == '\0' && fields[25][0] == '\0',
          "lost distance: distance and TTC are empty, not zero");
    CHECK(fgets(line, sizeof(line), file) != NULL &&
          telemetry_split_line(line, fields, 64) == 40 &&
          strcmp(fields[25], "inf") == 0, "no approaching object: TTC inf");

    char unclosed[] = "1,\"abc\n";
    char after[] = "1,\"a\"b,2\n";
    char inside[] = "1,a\"b\n";
    char many[] = "1,2,3,4\n";
    CHECK(telemetry_split_line(unclosed, fields, 64) == -1 &&
          telemetry_split_line(after, fields, 64) == -1 &&
          telemetry_split_line(inside, fields, 64) == -1 &&
          telemetry_split_line(many, fields, 3) == -1,
          "malformed lines and too many fields are refused");

    if (file != NULL)
        fclose(file);
}

int main(void)
{
    printf("\n===== SmartEV MODULE TESTS =====\n");
    test_pid();
    test_battery();
    test_obstacle();
    test_navigation();
    test_thermal_and_diagnostics();
    test_safety();
    test_health();
    test_auth();
    test_ipc();
    test_scheduler_and_plausibility();
    test_v2v();
    test_telemetry();
    printf("\n");
    return check_result();
}
