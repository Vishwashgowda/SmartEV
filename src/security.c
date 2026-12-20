#include "log.h"
#include "security.h"

static size_t count_id(const CanFrame *frames, size_t count, uint16_t id)
{
    size_t matches = 0;

    for (size_t i = 0; i < count; i++)
    {
        if (frames[i].id == id)
            matches++;
    }

    return matches;
}

static void record_rejection(SecurityStats *stats, const CanFrame *frame,
                             CanStatus status)
{
    switch (status)
    {
        case CAN_ERR_UNKNOWN_ID: stats->unknown_id++;   break;
        case CAN_ERR_CHECKSUM:   stats->bad_checksum++; break;
        case CAN_ERR_AUTH:       stats->not_authentic++; break;
        case CAN_ERR_STALE:      stats->stale++;        break;
        case CAN_ERR_DUPLICATE:  stats->duplicate++;    break;
        case CAN_ERR_VALUE:      stats->invalid_value++; break;
        default:                 stats->wrong_length++; break;
    }

    log_msg("SECURITY", "Frame REJECTED: %s (ID 0x%03X, length %u, "
            "checksum 0x%02X)", can_status_text(status), frame->id,
            frame->length, frame->checksum);
}

uint32_t security_process_batch(SecurityStats *stats, const CanFrame *frames,
                                size_t count, CanSession *session,
                                SensorData_t *out)
{
    uint32_t rejected = 0;

    for (size_t i = 0; i < count; i++)
    {
        const CanFrame *frame = &frames[i];
        size_t same_id = count_id(frames, count, frame->id);

        if (same_id > FLOOD_LIMIT)
        {
            /* Report the flood once, at the first frame of this ID. */
            if (count_id(frames, i, frame->id) == 0)
            {
                stats->flood_events++;
                log_msg("SECURITY", "FLOOD detected: %zu frames of ID 0x%03X "
                        "in one tick (limit %d), all rejected",
                        same_id, frame->id, FLOOD_LIMIT);
            }

            stats->flooded++;
            rejected++;
            continue;
        }

        CanStatus status = can_dispatch_frame(frame, session, out);

        if (status == CAN_OK)
        {
            stats->accepted++;
        }
        else
        {
            record_rejection(stats, frame, status);
            rejected++;
        }
    }

    return rejected;
}

bool security_speed_plausible(float predicted, float measured)
{
    float difference = measured - predicted;

    return difference <= SPEED_TOLERANCE_KMH &&
           difference >= -SPEED_TOLERANCE_KMH;
}

uint32_t security_total_rejected(const SecurityStats *stats)
{
    return stats->unknown_id + stats->wrong_length + stats->bad_checksum +
           stats->flooded + stats->not_authentic + stats->stale +
           stats->duplicate + stats->invalid_value + stats->implausible;
}
