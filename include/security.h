#ifndef SECURITY_H
#define SECURITY_H

#include <stddef.h>
#include <stdint.h>

#include "can.h"

/* More than this many frames of one ID in one tick is a flood. */
#define FLOOD_LIMIT 5

/*
 * Largest believable difference between the measured speed and the speed
 * predicted from the last motor and brake command. The limit is fixed: it does
 * not grow while readings are rejected, so it cannot be waited out.
 */
#define SPEED_TOLERANCE_KMH 10.0f

/* A security warning stays visible this long after the last incident. */
#define SECURITY_WARNING_SECONDS 10

typedef struct
{
    uint32_t accepted;
    uint32_t unknown_id;
    uint32_t wrong_length;
    uint32_t bad_checksum;
    uint32_t flooded;       /* frames dropped because of a flood */
    uint32_t flood_events;
    uint32_t not_authentic;
    uint32_t stale;
    uint32_t duplicate;
    uint32_t invalid_value;
    uint32_t implausible;

} SecurityStats;

/*
 * Screen all frames received in one tick and dispatch the good ones. The whole
 * batch is counted first, so no frame of a flooded ID reaches its handler.
 * Returns the number of rejected frames.
 */
uint32_t security_process_batch(SecurityStats *stats, const CanFrame *frames,
                                size_t count, CanSession *session,
                                SensorData_t *out);

/* Original enhancement: does the reading fit the predicted speed? */
bool security_speed_plausible(float predicted, float measured);

uint32_t security_total_rejected(const SecurityStats *stats);

#endif
