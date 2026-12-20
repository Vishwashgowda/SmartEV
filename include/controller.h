#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdbool.h>

#include "scenario.h"

/*
 * Parent process: run the vehicle controller for the whole scenario.
 * Returns false if communication or file output failed.
 */
bool controller_run(int frames_fd, int commands_fd, int v2v_socket,
                    const Scenario *scenario, const char *gps_path);

#endif
