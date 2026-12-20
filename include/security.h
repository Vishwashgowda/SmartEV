#ifndef SECURITY_H
#define SECURITY_H

#include <stddef.h>
#include <stdint.h>

#include "can.h"

/* More than this many frames of one ID in one tick is a flood. */
#define FLOOD_LIMIT 5

/* Largest believable speed change per second (full brake is 30 plus drag). */
#define MAX_SPEED_STEP_KMH 40.0f

typedef struct
{
    uint32_t accepted;
    uint32_t unknown_id;
    uint32_t wrong_length;
    uint32_t bad_checksum;
    uint32_t flooded;       /* frames dropped because of a flood */
    uint32_t flood_events;
    uint32_t implausible;

} SecurityStats;

/*
 * Screen all frames received in one tick and dispatch the good ones. The whole
 * batch is counted first, so no frame of a flooded ID reaches its handler.
 * Returns the number of rejected frames.
 */
uint32_t security_process_batch(SecurityStats *stats, const CanFrame *frames,
                                size_t count, SensorData_t *out);

/* Original enhancement: can a car really change speed by this much? */
bool security_speed_plausible(float previous, float current,
                              uint32_t elapsed_seconds);

uint32_t security_total_rejected(const SecurityStats *stats);

#endif
