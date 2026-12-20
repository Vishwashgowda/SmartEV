#include "vehicle_model.h"

float vehicle_model_step(float speed, float pwm_duty, float brake_rate,
                         float dt)
{
    float acceleration = MODEL_FULL_POWER_ACCEL * pwm_duty / 100.0f
                         - MODEL_DRAG_PER_KMH * speed
                         - brake_rate;

    speed += acceleration * dt;
    return speed > 0.0f ? speed : 0.0f;
}
