#ifndef PID_H
#define PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
    float integral;       /* sum of error x time */
    float previous_input;

} PidController;

void pid_init(PidController *pid, float kp, float ki, float kd,
              float out_min, float out_max);

/* Forget history, e.g. after a brake intervention. */
void pid_reset(PidController *pid, float input);

/* One control step. The result is always within out_min..out_max. */
float pid_update(PidController *pid, float target, float input, float dt);

#endif
