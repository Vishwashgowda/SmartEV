#ifndef SENSOR_SIMULATOR_H
#define SENSOR_SIMULATOR_H

#include <stdbool.h>
#include <stdint.h>

#include "scenario.h"

/*
 * Child process: the world outside the controller. Every tick it sends sensor
 * frames (and attacks) to frames_fd, ends them with a tick marker, then waits
 * on commands_fd for the motor and brake command.
 */
bool sensor_simulator(int frames_fd, int commands_fd, const Scenario *scenario,
                      uint16_t v2v_port);

#endif
