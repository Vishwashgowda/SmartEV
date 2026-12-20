#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <stdbool.h>

#define LIDAR_VARIANCE  0.04f
#define CAMERA_VARIANCE 0.16f
#define TTC_BRAKE_S     2.0f

/* Plausibility: largest believable LiDAR/camera disagreement. */
#define RANGE_MISMATCH_M 5.0f

/* Assumed when the closing speed is unknown, unless the car is faster. */
#define CLOSING_FALLBACK_MPS 10.0f

typedef struct
{
    float distance_m;
    float ttc_s;          /* INFINITY when nothing is approaching */
    bool brake_required;
    bool sensors_agree;
    bool range_lost;      /* neither LiDAR nor camera can be used */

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

typedef struct
{
    float lidar_m;
    float camera_m;
    float closing_mps;
    float own_speed_kmh;
    bool lidar_ok;
    bool camera_ok;
    bool closing_ok;

} RangeInputs;

/*
 * The same decision when sensors may have failed:
 *   one distance missing      -> use the other one
 *   both distances missing    -> range_lost: an obstacle cannot be ruled out
 *   closing speed missing     -> assume the obstacle stands still
 */
ObstacleAssessment obstacle_assess_inputs(const RangeInputs *in);

#endif
