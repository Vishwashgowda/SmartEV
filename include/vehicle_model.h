#ifndef VEHICLE_MODEL_H
#define VEHICLE_MODEL_H

/*
 * Simplified physics of the car, used by the sensor simulator to turn motor
 * and brake commands into a wheel speed. All rates are in km/h per second.
 */
#define MODEL_FULL_POWER_ACCEL 12.0f /* at 100 % PWM, about 3.3 m/s2 */
#define MODEL_DRAG_PER_KMH     0.06f /* speed-proportional resistance */

/* Speed after dt seconds. Never negative. */
float vehicle_model_step(float speed, float pwm_duty, float brake_rate,
                         float dt);

#endif
