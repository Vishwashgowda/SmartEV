#include "pid.h"

static float clamp(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

void pid_init(PidController *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    *pid = (PidController){.kp = kp, .ki = ki, .kd = kd,
                           .out_min = out_min, .out_max = out_max};
}

void pid_reset(PidController *pid, float input)
{
    pid->integral = 0.0f;
    pid->previous_input = input;
}

float pid_update(PidController *pid, float target, float input, float dt)
{
    float error = target - input;

    /*
     * The derivative uses the measured speed, not the error, so that a sudden
     * change of target does not cause a spike ("derivative kick").
     */
    float derivative = -(input - pid->previous_input) / dt;
    float new_integral = pid->integral + error * dt;
    float output = pid->kp * error + pid->ki * new_integral +
                   pid->kd * derivative;

    /*
     * Anti-windup: while the output is saturated, only accept integral changes
     * that move it back towards the usable range.
     */
    if ((output > pid->out_max && error > 0.0f) ||
        (output < pid->out_min && error < 0.0f))
    {
        output = pid->kp * error + pid->ki * pid->integral +
                 pid->kd * derivative;
    }
    else
    {
        pid->integral = new_integral;
    }

    pid->previous_input = input;
    return clamp(output, pid->out_min, pid->out_max);
}
