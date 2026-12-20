#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdbool.h>

#define LIDAR_VARIANCE  0.04f
#define CAMERA_VARIANCE 0.16f
#define TTC_BRAKE_S     2.0f

/* Plausibility: largest believable LiDAR/camera disagreement. */
#define RANGE_MISMATCH_M 5.0f

typedef struct
{
    float distance_m;
    float ttc_s;          /* INFINITY when nothing is approaching */
    bool brake_required;
    bool sensors_agree;

} ObstacleAssessment;

/* Inverse-variance weighted average: the less noisy sensor counts more. */
float fuse_distance(float a, float var_a, float b, float var_b);

/* Seconds until impact, or INFINITY if the gap is not closing. */
float time_to_collision(float distance_m, float closing_mps);

/*
 * Plausibility check, fusion, TTC and braking decision. If the sensors
 * disagree too much, averaging is meaningless, so the nearer one is used.
 */
ObstacleAssessment obstacle_assess(float lidar_m, float camera_m,
                                   float closing_mps);

#endif
