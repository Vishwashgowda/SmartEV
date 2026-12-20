#include <stddef.h>
#include <string.h>

#include "can.h"
#include "check.h"
#include "security.h"

#define TICK 10

static CanFrame speed_frame(uint8_t speed, uint32_t tick, uint8_t sequence)
{
    return can_make_protected(CAN_ID_SPEED, &speed, 1, tick, sequence);
}

/* Dispatch one frame as the first one of a new tick. */
static CanStatus dispatch(const CanFrame *frame, SensorData_t *data)
{
    CanSession session;

    can_session_start(&session, TICK);
    return can_dispatch_frame(frame, &session, data);
}

int main(void)
{
    SensorData_t data = {0};
    CanFrame frame = {0};

    printf("\n===== SmartEV CAN TEST =====\n");

    /* Test 1: Valid speed frame */
    frame.id = 0x100;
    frame.length = 1;
    frame.data[0] = 60;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(frame.checksum == (0x01 ^ 0x00 ^ 0x01 ^ 60), "checksum formula");
    frame = speed_frame(60, TICK, 0);
    CHECK(dispatch(&frame, &data) == CAN_OK && data.speed == 60,
          "valid speed frame updates the speed");

    /* From here on nothing may change the stored data. */
    const SensorData_t before = data;

    /* Test 2: Unknown ID */
    frame.id = 0x666;
    frame.data[0] = 99;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(dispatch(&frame, &data) == CAN_ERR_UNKNOWN_ID,
          "unknown ID 0x666 rejected");

    /* Test 3: Wrong length */
    frame.id = 0x100;
    frame.length = 2;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(dispatch(&frame, &data) == CAN_ERR_LENGTH,
          "wrong length for a known ID rejected");

    frame.length = 200;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(dispatch(&frame, &data) == CAN_ERR_LENGTH,
          "length above 8 rejected without reading past the data");

    /* Test 4: Invalid checksum */
    frame = speed_frame(99, TICK, 0);
    frame.checksum = (uint8_t)~can_calculate_checksum(&frame);
    CHECK(dispatch(&frame, &data) == CAN_ERR_CHECKSUM,
          "invalid checksum rejected");
    CHECK(dispatch(NULL, &data) == CAN_ERR_NULL,
          "missing frame rejected");
    CHECK(memcmp(&before, &data, sizeof(data)) == 0,
          "rejected frames changed no data");

    /* Test 5: Authentication, freshness, duplicates, range */
    const uint8_t last = 6; /* last tag byte of a 7-byte frame */

    frame = speed_frame(99, TICK, 0);
    frame.data[last] ^= 1;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(dispatch(&frame, &data) == CAN_ERR_AUTH, "wrong tag rejected");
    frame = speed_frame(60, TICK, 0);
    frame.data[0] = 99; /* genuine frame, value changed on the way */
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(dispatch(&frame, &data) == CAN_ERR_AUTH,
          "changed value rejected although the checksum is correct");
    frame = speed_frame(99, TICK - 1, 0);
    CHECK(dispatch(&frame, &data) == CAN_ERR_STALE, "old frame rejected");
    frame = speed_frame(251, TICK, 0);
    CHECK(dispatch(&frame, &data) == CAN_ERR_VALUE,
          "speed outside the sensor range rejected");

    uint8_t request = 121;
    frame = can_make_protected(CAN_ID_DRIVER_SPEED, &request, 1, TICK, 0);
    CHECK(dispatch(&frame, &data) == CAN_ERR_VALUE &&
          data.driver_speed == before.driver_speed,
          "driver request of 121 km/h rejected, old request kept");
    request = 120;
    frame = can_make_protected(CAN_ID_DRIVER_SPEED, &request, 1, TICK, 0);
    CHECK(dispatch(&frame, &data) == CAN_OK && data.driver_speed == 120,
          "driver request of 120 km/h accepted");

    CanSession session;

    can_session_start(&session, TICK);
    frame = speed_frame(61, TICK, 0);
    CHECK(can_dispatch_frame(&frame, &session, &data) == CAN_OK,
          "first speed frame of a tick accepted");
    CHECK(can_dispatch_frame(&frame, &session, &data) == CAN_ERR_DUPLICATE,
          "repeated frame rejected");
    frame = speed_frame(99, TICK, 1);
    CHECK(can_dispatch_frame(&frame, &session, &data) == CAN_ERR_DUPLICATE &&
          data.speed == 61, "second speed reading in one tick rejected");

    uint8_t cell[] = {4, 7};
    bool both = true;

    for (uint8_t i = 0; i < 2; i++)
    {
        cell[0] = (uint8_t)(4 + i);
        frame = can_make_protected(CAN_ID_ROAD_CLOSED, cell, 2, TICK, i);
        both = both &&
               can_dispatch_frame(&frame, &session, &data) == CAN_OK;
    }

    CHECK(both && data.closure_count == 2 && data.closures[0].row == 4 &&
          data.closures[1].row == 5, "two closures in one tick are both kept");
    data.speed = 60;

    /* Test 6: Flooding */
    CanFrame batch[9];
    SecurityStats stats = {0};
    uint8_t temperature = 33;

    for (int i = 0; i < 8; i++)
        batch[i] = speed_frame(99, TICK, (uint8_t)i);

    batch[8] = can_make_protected(CAN_ID_BATTERY_TEMP, &temperature, 1,
                                  TICK, 0);

    can_session_start(&session, TICK);
    CHECK(security_process_batch(&stats, batch, 9, &session, &data) == 8 &&
          stats.flood_events == 1, "8 frames of one ID are one flood");
    CHECK(data.speed == 60, "flooded frames did not change the speed");
    CHECK(data.battery_temp == 33, "other IDs still work during a flood");

    /* Closures may be repeated, so they show the exact flood limit. */
    for (uint8_t i = 0; i < 6; i++)
        batch[i] = can_make_protected(CAN_ID_ROAD_CLOSED, cell, 2, TICK, i);

    data.closure_count = 0;
    can_session_start(&session, TICK);
    CHECK(security_process_batch(&stats, batch, 5, &session, &data) == 0,
          "5 frames are still allowed");
    can_session_start(&session, TICK);
    CHECK(security_process_batch(&stats, batch, 6, &session, &data) == 6,
          "6 frames are a flood");

    return check_result();
}
