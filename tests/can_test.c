#include <stddef.h>
#include <string.h>

#include "can.h"
#include "check.h"
#include "security.h"

static CanFrame speed_frame(uint8_t speed)
{
    return can_make_frame(CAN_ID_SPEED, &speed, 1);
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
    CHECK(can_dispatch_frame(&frame, &data) == CAN_OK && data.speed == 60,
          "valid speed frame updates the speed");

    /* From here on nothing may change the stored data. */
    const SensorData_t before = data;

    /* Test 2: Unknown ID */
    frame.id = 0x666;
    frame.data[0] = 99;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(can_dispatch_frame(&frame, &data) == CAN_ERR_UNKNOWN_ID,
          "unknown ID 0x666 rejected");

    /* Test 3: Wrong length */
    frame.id = 0x100;
    frame.length = 2;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(can_dispatch_frame(&frame, &data) == CAN_ERR_LENGTH,
          "wrong length for a known ID rejected");

    frame.length = 200;
    frame.checksum = can_calculate_checksum(&frame);
    CHECK(can_dispatch_frame(&frame, &data) == CAN_ERR_LENGTH,
          "length above 8 rejected without reading past the data");

    /* Test 4: Invalid checksum */
    frame.length = 1;
    frame.checksum = (uint8_t)~can_calculate_checksum(&frame);
    CHECK(can_dispatch_frame(&frame, &data) == CAN_ERR_CHECKSUM,
          "invalid checksum rejected");
    CHECK(can_dispatch_frame(NULL, &data) == CAN_ERR_NULL,
          "missing frame rejected");
    CHECK(memcmp(&before, &data, sizeof(data)) == 0,
          "rejected frames changed no data");

    /* Test 5: Flooding */
    CanFrame batch[9];
    SecurityStats stats = {0};
    uint8_t temperature = 33;

    for (int i = 0; i < 8; i++)
        batch[i] = speed_frame(99);

    batch[8] = can_make_frame(CAN_ID_BATTERY_TEMP, &temperature, 1);

    CHECK(security_process_batch(&stats, batch, 9, &data) == 8 &&
          stats.flood_events == 1, "8 frames of one ID are one flood");
    CHECK(data.speed == 60, "flooded frames did not change the speed");
    CHECK(data.battery_temp == 33, "other IDs still work during a flood");

    CHECK(security_process_batch(&stats, batch, 5, &data) == 0,
          "5 frames are still allowed");
    CHECK(security_process_batch(&stats, batch, 6, &data) == 6,
          "6 frames are a flood");

    return check_result();
}
