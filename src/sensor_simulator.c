#include <stdio.h>

#include "can.h"
#include "diagnostics.h"
#include "ipc.h"
#include "log.h"
#include "sensor_simulator.h"
#include "v2v.h"
#include "vehicle.h"
#include "vehicle_model.h"

#define NO_ECHO_M 200.0f /* range reported when the road is clear */

/* The true state of the simulated world. */
typedef struct
{
    float speed;
    float coolant_temp;
    float battery_temp;
    float lidar_m;
    float camera_m;
    float closing_mps;

} World;

static bool send_bytes(int fd, uint16_t id, const uint8_t *data,
                       uint8_t length)
{
    CanFrame frame = can_make_frame(id, data, length);

    return ipc_write_frame(fd, &frame);
}

static bool send_u8(int fd, uint16_t id, float value)
{
    uint8_t data = (uint8_t)(value + 0.5f);

    return send_bytes(fd, id, &data, 1);
}

/* Two bytes, most significant first, in hundredths of a unit. */
static bool send_hundredths(int fd, uint16_t id, float value)
{
    uint16_t raw = (uint16_t)(value * 100.0f + 0.5f);
    uint8_t data[] = {(uint8_t)(raw >> 8), (uint8_t)(raw & 0xFF)};

    return send_bytes(fd, id, data, sizeof(data));
}

static bool send_sensors(int fd, const World *world)
{
    return send_u8(fd, CAN_ID_SPEED, world->speed) &&
           send_u8(fd, CAN_ID_BATTERY_TEMP, world->battery_temp) &&
           send_u8(fd, CAN_ID_COOLANT_TEMP, world->coolant_temp) &&
           send_hundredths(fd, CAN_ID_LIDAR, world->lidar_m) &&
           send_hundredths(fd, CAN_ID_CAMERA, world->camera_m) &&
           send_hundredths(fd, CAN_ID_CLOSING, world->closing_mps);
}

/* Valid checksum, but an ID that does not exist in this car. */
static bool attack_unknown_id(int fd)
{
    uint8_t data[] = {0xDE, 0xAD};

    log_msg("ATTACKER", "Sending unknown ID 0x666");
    return send_bytes(fd, 0x666, data, sizeof(data));
}

/* Valid checksum, but a speed frame must have one data byte, not two. */
static bool attack_wrong_length(int fd)
{
    uint8_t data[] = {0, 0};

    log_msg("ATTACKER", "Sending speed frame with wrong length 2");
    return send_bytes(fd, CAN_ID_SPEED, data, sizeof(data));
}

/* The genuine speed frame was already sent, so add total - 1 forged ones. */
static bool attack_flood(int fd, unsigned total)
{
    log_msg("ATTACKER", "Flooding: %u speed frames in one tick", total);

    for (unsigned i = 1; i < total; i++)
    {
        if (!send_u8(fd, CAN_ID_SPEED, 0))
            return false;
    }

    return true;
}

/* Tries to make the car accelerate to 120 km/h. */
static bool attack_bad_checksum(int fd)
{
    uint8_t speed = 120;
    CanFrame frame = can_make_frame(CAN_ID_DRIVER_SPEED, &speed, 1);

    log_msg("ATTACKER", "Sending driver request 120 km/h, bad checksum");
    frame.checksum ^= 0xFF;
    return ipc_write_frame(fd, &frame);
}

static bool send_obd(int fd, uint8_t mode, uint8_t pid)
{
    uint8_t data[] = {mode, pid};

    return send_bytes(fd, CAN_ID_OBD_REQUEST, data, sizeof(data));
}

/* Events that change sensor values: applied before the sensors are sent. */
static void apply_world_event(World *world, const ScenarioEvent *event)
{
    switch (event->type)
    {
        case EV_LIDAR:        world->lidar_m = event->a;      break;
        case EV_CAMERA:       world->camera_m = event->a;     break;
        case EV_CLOSING:      world->closing_mps = event->a;  break;
        case EV_COOLANT:      world->coolant_temp = event->a; break;
        case EV_BATTERY_TEMP: world->battery_temp = event->a; break;

        case EV_OBSTACLE_CLEAR:
            world->lidar_m = NO_ECHO_M;
            world->camera_m = NO_ECHO_M;
            world->closing_mps = 0.0f;
            break;

        default:
            break; /* handled by send_event() */
    }
}

/* Events that are messages: sent after the genuine sensor frames. */
static bool send_event(int fd, const ScenarioEvent *event, uint16_t v2v_port)
{
    switch (event->type)
    {
        case EV_DRIVER_SPEED:
            log_msg("DRIVER", "Requests %.0f km/h", event->a);
            return send_u8(fd, CAN_ID_DRIVER_SPEED, event->a);

        case EV_MEDIA:
            log_msg("DRIVER", "Music %s", event->a > 0 ? "on" : "off");
            return send_u8(fd, CAN_ID_MEDIA, event->a);

        case EV_ROAD_CLOSED:
        {
            uint8_t cell[] = {(uint8_t)event->a, (uint8_t)event->b};
            return send_bytes(fd, CAN_ID_ROAD_CLOSED, cell, sizeof(cell));
        }

        case EV_V2V:
            log_msg("OTHER CAR", "Sends UDP packet \"%s\"", event->text);
            return v2v_send(v2v_port, event->text);

        case EV_ATTACK_UNKNOWN:  return attack_unknown_id(fd);
        case EV_ATTACK_LENGTH:   return attack_wrong_length(fd);
        case EV_ATTACK_FLOOD:    return attack_flood(fd, (unsigned)event->a);
        case EV_ATTACK_CHECKSUM: return attack_bad_checksum(fd);

        case EV_SPOOF_SPEED:
            log_msg("ATTACKER", "Sending well-formed speed frame: %.0f km/h",
                    event->a);
            return send_u8(fd, CAN_ID_SPEED, event->a);

        case EV_OBD_READ:
            return send_obd(fd, OBD_MODE_LIVE_DATA, OBD_PID_SPEED) &&
                   send_obd(fd, OBD_MODE_LIVE_DATA, OBD_PID_COOLANT) &&
                   send_obd(fd, OBD_MODE_LIVE_DATA, OBD_PID_BATTERY) &&
                   send_obd(fd, OBD_MODE_READ_DTC, 0);

        case EV_OBD_CLEAR:
            return send_obd(fd, OBD_MODE_CLEAR_DTC, 0);

        default:
            return true; /* handled by apply_world_event() */
    }
}

static bool send_tick(int fd, uint32_t tick, World *world,
                      const Scenario *scenario, uint16_t v2v_port)
{
    for (uint32_t i = 0; i < scenario->event_count; i++)
    {
        if (scenario->events[i].tick == tick)
            apply_world_event(world, &scenario->events[i]);
    }

    /* The battery reports its charge once, when the car is switched on. */
    if (tick == 0 &&
        !send_u8(fd, CAN_ID_BATTERY_SOC, scenario->initial_soc))
        return false;

    if (!send_sensors(fd, world))
        return false;

    for (uint32_t i = 0; i < scenario->event_count; i++)
    {
        if (scenario->events[i].tick == tick &&
            !send_event(fd, &scenario->events[i], v2v_port))
            return false;
    }

    /* Print our log lines before the controller starts printing its own. */
    fflush(stdout);
    return send_u8(fd, CAN_ID_TICK, (float)tick);
}

bool sensor_simulator(int frames_fd, int commands_fd, const Scenario *scenario,
                      uint16_t v2v_port)
{
    World world = {.coolant_temp = 25.0f, .battery_temp = 25.0f,
                   .lidar_m = NO_ECHO_M, .camera_m = NO_ECHO_M};

    for (uint32_t tick = 0; tick <= scenario->duration; tick++)
    {
        CanFrame command;

        log_set_tick(tick);

        if (!send_tick(frames_fd, tick, &world, scenario, v2v_port))
            return false;

        /* Blocks until the controller has finished this tick (lockstep). */
        if (ipc_read_frame(commands_fd, &command) != IPC_OK ||
            !can_validate_frame(&command) ||
            command.id != CAN_ID_ACTUATOR || command.length != 2)
        {
            fprintf(stderr, "[SENSOR] No valid command from controller\n");
            return false;
        }

        world.speed = vehicle_model_step(world.speed, command.data[0],
                                         command.data[1], TICK_SECONDS);
    }

    return true;
}
