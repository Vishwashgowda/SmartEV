#include <math.h>

#include "obstacle.h"

float fuse_distance(float a, float var_a, float b, float var_b)
{
    float weight_a = 1.0f / var_a;
    float weight_b = 1.0f / var_b;

    return (a * weight_a + b * weight_b) / (weight_a + weight_b);
}

float time_to_collision(float distance_m, float closing_mps)
{
    if (closing_mps <= 0.0f)
        return INFINITY;

    return distance_m / closing_mps;
}

ObstacleAssessment obstacle_assess(float lidar_m, float camera_m,
                                   float closing_mps)
{
    ObstacleAssessment result;
    float difference = lidar_m - camera_m;

    result.range_lost = false;

    result.sensors_agree = difference <= RANGE_MISMATCH_M &&
                           difference >= -RANGE_MISMATCH_M;

    if (result.sensors_agree)
        result.distance_m = fuse_distance(lidar_m, LIDAR_VARIANCE,
                                          camera_m, CAMERA_VARIANCE);
    else
        result.distance_m = lidar_m < camera_m ? lidar_m : camera_m;

    result.ttc_s = time_to_collision(result.distance_m, closing_mps);
    result.brake_required = result.ttc_s < TTC_BRAKE_S;

    return result;
}

ObstacleAssessment obstacle_assess_inputs(const RangeInputs *in)
{
    if (!in->lidar_ok && !in->camera_ok)
        return (ObstacleAssessment){.ttc_s = INFINITY, .sensors_agree = true,
                                    .range_lost = true};

    float lidar = in->lidar_ok ? in->lidar_m : in->camera_m;
    float camera = in->camera_ok ? in->camera_m : in->lidar_m;
    float closing = in->closing_mps;

    if (!in->closing_ok)
    {
        /*
         * Worst case: a standing obstacle approaches at our own speed. The
         * minimum keeps the car waiting in front of it after it has stopped.
         */
        closing = in->own_speed_kmh / 3.6f;

        if (closing < CLOSING_FALLBACK_MPS)
            closing = CLOSING_FALLBACK_MPS;
    }

    return obstacle_assess(lidar, camera, closing);
}
