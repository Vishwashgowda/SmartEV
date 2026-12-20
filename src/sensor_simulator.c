#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "can.h"
#include "diagnostics.h"
#include "ipc.h"
#include "log.h"
#include "sensor_simulator.h"
#include "v2v.h"
#include "vehicle.h"
#include "vehicle_model.h"

#define NO_ECHO_M 200.0f /* range reported when the road is clear */

/* The controller gives up long before this, so it always reports first. */
#define COMMAND_TIMEOUT_FACTOR 10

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

typedef struct
{
    int fd;                /* frames to the controller */
    uint16_t v2v_port;
    uint32_t tick;
    World world;

    /* Protected frames sent in this tick: the number per ID is the sequence. */
    uint16_t sent_ids[64];
    size_t sent_count;

    /* Recorded by the attacker. */
    CanFrame speed_frame;
    CanFrame previous_speed_frame;
    uint8_t v2v_packet[V2V_MAX_PACKET];
    size_t v2v_packet_size;

    uint16_t v2v_sequence;
    uint8_t v2v_sent;      /* UDP packets sent in this tick */

    /* Faults. */
    uint32_t silent_until[SENSOR_COUNT]; /* no frames while tick < this */
    bool speed_faulty;
    float faulty_speed;
    long delay_ms;
    bool exit_now;

} Simulator;

static uint8_t to_byte(float value)
{
    if (value <= 0.0f)
        return 0;

    return value >= 255.0f ? 255 : (uint8_t)(value + 0.5f);
}

/* Send a genuine, protected frame. */
static bool send_bytes(Simulator *s, uint16_t id, const uint8_t *data,
                       uint8_t length)
{
    uint8_t sequence = 0;

    for (size_t i = 0; i < s->sent_count; i++)
    {
        if (s->sent_ids[i] == id)
            sequence++;
    }

    if (s->sent_count < sizeof(s->sent_ids) / sizeof(s->sent_ids[0]))
        s->sent_ids[s->sent_count++] = id;

    CanFrame frame = can_make_protected(id, data, length, s->tick, sequence);

    if (id == CAN_ID_SPEED)
        s->speed_frame = frame;

    return ipc_write_frame(s->fd, &frame);
}

static bool send_u8(Simulator *s, uint16_t id, float value)
{
    uint8_t data = to_byte(value);

    return send_bytes(s, id, &data, 1);
}

/* Two bytes, most significant first, in hundredths of a unit. */
static bool send_hundredths(Simulator *s, uint16_t id, float value)
{
    uint16_t raw = (uint16_t)(value * 100.0f + 0.5f);
    uint8_t data[] = {(uint8_t)(raw >> 8), (uint8_t)(raw & 0xFF)};

    return send_bytes(s, id, data, sizeof(data));
}

static bool is_silent(const Simulator *s, SensorId id)
{
    return s->tick < s->silent_until[id];
}

static bool send_sensors(Simulator *s)
{
    const World *w = &s->world;
    float speed = s->speed_faulty ? s->faulty_speed : w->speed;

    return (is_silent(s, SENSOR_SPEED) ||
            send_u8(s, CAN_ID_SPEED, speed)) &&
           (is_silent(s, SENSOR_BATTERY_TEMP) ||
            send_u8(s, CAN_ID_BATTERY_TEMP, w->battery_temp)) &&
           (is_silent(s, SENSOR_COOLANT_TEMP) ||
            send_u8(s, CAN_ID_COOLANT_TEMP, w->coolant_temp)) &&
           (is_silent(s, SENSOR_LIDAR) ||
            send_hundredths(s, CAN_ID_LIDAR, w->lidar_m)) &&
           (is_silent(s, SENSOR_CAMERA) ||
            send_hundredths(s, CAN_ID_CAMERA, w->camera_m)) &&
           (is_silent(s, SENSOR_CLOSING) ||
            send_hundredths(s, CAN_ID_CLOSING, w->closing_mps));
}

/*
 * The attacker knows the layout and the checksum, but not the key. Everything
 * in this frame is right except the tag.
 */
static CanFrame forge_frame(uint16_t id, uint8_t value, uint32_t tick)
{
    CanFrame frame = can_make_protected(id, &value, 1, tick, 1);

    frame.data[frame.length - 1] ^= 0xFF;
    frame.checksum = can_calculate_checksum(&frame);
    return frame;
}

/* Valid checksum, but an ID that does not exist in this car. */
static bool attack_unknown_id(Simulator *s)
{
    uint8_t data[] = {0xDE, 0xAD};
    CanFrame frame = can_make_frame(0x666, data, sizeof(data));

    log_msg("ATTACKER", "Sending unknown ID 0x666");
    return ipc_write_frame(s->fd, &frame);
}

/* Valid checksum, but the length does not belong to a speed frame. */
static bool attack_wrong_length(Simulator *s)
{
    uint8_t data[] = {0, 0};
    CanFrame frame = can_make_frame(CAN_ID_SPEED, data, sizeof(data));

    log_msg("ATTACKER", "Sending speed frame with wrong length 2");
    return ipc_write_frame(s->fd, &frame);
}

/* The genuine speed frame was already sent, so add total - 1 forged ones. */
static bool attack_flood(Simulator *s, unsigned total)
{
    CanFrame frame = forge_frame(CAN_ID_SPEED, 0, s->tick);

    log_msg("ATTACKER", "Flooding: %u speed frames in one tick", total);

    for (unsigned i = 1; i < total; i++)
    {
        if (!ipc_write_frame(s->fd, &frame))
            return false;
    }

    return true;
}

/* Tries to make the car accelerate to 120 km/h. */
static bool attack_bad_checksum(Simulator *s)
{
    CanFrame frame = forge_frame(CAN_ID_DRIVER_SPEED, 120, s->tick);

    log_msg("ATTACKER", "Sending driver request 120 km/h, bad checksum");
    frame.checksum ^= 0xFF;
    return ipc_write_frame(s->fd, &frame);
}

static bool attack_spoof_speed(Simulator *s, float speed)
{
    CanFrame frame = forge_frame(CAN_ID_SPEED, to_byte(speed), s->tick);

    log_msg("ATTACKER", "Sending well-formed speed frame: %.0f km/h", speed);
    return ipc_write_frame(s->fd, &frame);
}

/* Genuine frames, recorded on the bus and sent again unchanged. */
static bool attack_resend(Simulator *s, const CanFrame *frame,
                          const char *what)
{
    log_msg("ATTACKER", "Repeating the recorded speed frame of %s", what);
    return ipc_write_frame(s->fd, frame);
}

static bool send_obd(Simulator *s, uint8_t mode, uint8_t pid)
{
    uint8_t data[] = {mode, pid};

    return send_bytes(s, CAN_ID_OBD_REQUEST, data, sizeof(data));
}

static bool send_v2v_packet(Simulator *s, const uint8_t *packet, size_t size)
{
    if (!v2v_send(s->v2v_port, packet, size))
        return false;

    s->v2v_sent++;
    return true;
}

static bool send_v2v_event(Simulator *s, const ScenarioEvent *event)
{
    uint8_t packet[V2V_MAX_PACKET];

    if (event->type == EV_V2V_REPLAY)
    {
        log_msg("ATTACKER", "Repeating the recorded V2V packet");
        return s->v2v_packet_size == 0 ||
               send_v2v_packet(s, s->v2v_packet, s->v2v_packet_size);
    }

    uint16_t sender = event->type == EV_V2V_UNKNOWN ? 0x0BAD
                                                    : V2V_TRUSTED_SENDER;
    size_t size = v2v_build_packet(packet, sender,
                                   (uint16_t)(s->v2v_sequence + 1), s->tick,
                                   event->text);

    if (event->type == EV_V2V)
    {
        log_msg("OTHER CAR", "Sends UDP packet \"%s\"", event->text);
        s->v2v_sequence++;
        memcpy(s->v2v_packet, packet, size);
        s->v2v_packet_size = size;
    }
    else
    {
        log_msg("ATTACKER", "Sends UDP packet \"%s\" with %s", event->text,
                event->type == EV_V2V_FORGED ? "a wrong tag"
                                             : "an unknown sender");
    }

    if (event->type == EV_V2V_FORGED)
        packet[V2V_HEADER_SIZE - 1] ^= 0xFF;

    return send_v2v_packet(s, packet, size);
}

/* Find the sensor of a "drop" event. The scenario reader checked the name. */
static void silence_sensor(Simulator *s, const ScenarioEvent *event)
{
    for (int i = 0; i < SENSOR_COUNT; i++)
    {
        if (strcmp(event->text, sensor_name((SensorId)i)) == 0)
            s->silent_until[i] = s->tick + (uint32_t)event->a;
    }

    log_msg("FAULT", "Sensor '%s' sends nothing for %.0f s", event->text,
            event->a);
}

/* Events that change the world or its sensors: before the sensors are sent. */
static void apply_world_event(Simulator *s, const ScenarioEvent *event)
{
    World *world = &s->world;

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

        case EV_DROP:
            silence_sensor(s, event);
            break;

        case EV_FAULTY_SPEED:
            log_msg("FAULT", "Speed sensor reports %.0f km/h", event->a);
            s->speed_faulty = true;
            s->faulty_speed = event->a;
            break;

        case EV_SIM_DELAY:
            s->delay_ms = (long)event->a;
            break;

        case EV_SIM_EXIT:
            s->exit_now = true;
            break;

        default:
            break; /* handled by send_event() */
    }
}

/* Events that are messages: sent after the genuine sensor frames. */
static bool send_event(Simulator *s, const ScenarioEvent *event)
{
    switch (event->type)
    {
        case EV_DRIVER_SPEED:
        case EV_FAULTY_DRIVER:
            log_msg("DRIVER", "Requests %.0f km/h", event->a);
            return send_u8(s, CAN_ID_DRIVER_SPEED, event->a);

        case EV_MEDIA:
            log_msg("DRIVER", "Music %s", event->a > 0 ? "on" : "off");
            return send_u8(s, CAN_ID_MEDIA, event->a);

        case EV_ROAD_CLOSED:
        {
            uint8_t cell[] = {(uint8_t)event->a, (uint8_t)event->b};
            return send_bytes(s, CAN_ID_ROAD_CLOSED, cell, sizeof(cell));
        }

        case EV_V2V:
        case EV_V2V_FORGED:
        case EV_V2V_UNKNOWN:
        case EV_V2V_REPLAY:
            return send_v2v_event(s, event);

        case EV_ATTACK_UNKNOWN:  return attack_unknown_id(s);
        case EV_ATTACK_LENGTH:   return attack_wrong_length(s);
        case EV_ATTACK_FLOOD:    return attack_flood(s, (unsigned)event->a);
        case EV_ATTACK_CHECKSUM: return attack_bad_checksum(s);
        case EV_SPOOF_SPEED:     return attack_spoof_speed(s, event->a);

        case EV_ATTACK_REPLAY:
            return attack_resend(s, &s->previous_speed_frame,
                                 "the previous second");
        case EV_ATTACK_DUPLICATE:
            return attack_resend(s, &s->speed_frame, "this second");

        case EV_OBD_READ:
            return send_obd(s, OBD_MODE_LIVE_DATA, OBD_PID_SPEED) &&
                   send_obd(s, OBD_MODE_LIVE_DATA, OBD_PID_COOLANT) &&
                   send_obd(s, OBD_MODE_LIVE_DATA, OBD_PID_BATTERY) &&
                   send_obd(s, OBD_MODE_READ_DTC, 0);

        case EV_OBD_CLEAR:
            return send_obd(s, OBD_MODE_CLEAR_DTC, 0);

        default:
            return true; /* handled by apply_world_event() */
    }
}

/* Prepare for a new tick: forget everything that lasts one tick only. */
static void begin_tick(Simulator *s, uint32_t tick)
{
    s->tick = tick;
    s->sent_count = 0;
    s->v2v_sent = 0;
    s->speed_faulty = false;
    s->delay_ms = 0;
    s->previous_speed_frame = s->speed_frame;
}

static bool send_tick(Simulator *s, const Scenario *scenario)
{
    for (uint32_t i = 0; i < scenario->event_count; i++)
    {
        if (scenario->events[i].tick == s->tick)
            apply_world_event(s, &scenario->events[i]);
    }

    if (s->exit_now)
    {
        log_msg("FAULT", "Sensor process ends unexpectedly");
        return false;
    }

    if (s->delay_ms > 0)
    {
        struct timespec pause = {s->delay_ms / 1000,
                                 (s->delay_ms % 1000) * 1000000L};

        log_msg("FAULT", "Sensor process is %ld ms late", s->delay_ms);
        fflush(stdout);
        nanosleep(&pause, NULL);
    }

    /* The battery reports its charge once, when the car is switched on. */
    if (s->tick == 0 && !send_u8(s, CAN_ID_BATTERY_SOC, scenario->initial_soc))
        return false;

    if (!send_sensors(s))
        return false;

    for (uint32_t i = 0; i < scenario->event_count; i++)
    {
        if (scenario->events[i].tick == s->tick &&
            !send_event(s, &scenario->events[i]))
            return false;
    }

    /* Print our log lines before the controller starts printing its own. */
    fflush(stdout);

    /*
     * End of tick. The number of UDP packets lets the controller wait for
     * them, so the result does not depend on how fast UDP is. A real car has
     * no such information: this only keeps the simulation repeatable.
     */
    uint8_t marker[] = {(uint8_t)s->tick, s->v2v_sent};

    return send_bytes(s, CAN_ID_TICK, marker, sizeof(marker));
}

bool sensor_simulator(int frames_fd, int commands_fd, const Scenario *scenario,
                      uint16_t v2v_port)
{
    Simulator s = {.fd = frames_fd, .v2v_port = v2v_port,
                   .world = {.coolant_temp = 25.0f, .battery_temp = 25.0f,
                             .lidar_m = NO_ECHO_M, .camera_m = NO_ECHO_M}};

    for (uint32_t tick = 0; tick <= scenario->duration; tick++)
    {
        CanFrame command;

        log_set_tick(tick);
        begin_tick(&s, tick);

        if (!send_tick(&s, scenario))
            return false;

        /* Wait until the controller has finished this tick (lockstep). */
        if (ipc_read_frame(commands_fd, &command, scenario->ipc_timeout_ms *
                           COMMAND_TIMEOUT_FACTOR) != IPC_OK ||
            command.id != CAN_ID_ACTUATOR ||
            can_check_protected(&command, 2, tick) != CAN_OK)
        {
            fprintf(stderr, "[SENSOR] No valid command from controller\n");
            return false;
        }

        s.world.speed = vehicle_model_step(s.world.speed, command.data[0],
                                           command.data[1], TICK_SECONDS);
    }

    return true;
}
