#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdbool.h>

#include "scenario.h"
#include "v2v.h"

/* Everything main() prepares for the controller. */
typedef struct
{
    int frames_fd;
    int commands_fd;
    V2vReceiver v2v;
    const Scenario *scenario;
    const char *gps_path;
    const char *telemetry_path;

} ControllerSetup;

/*
 * Parent process: run the vehicle controller for the whole scenario.
 * Returns false if communication or file output failed.
 */
bool controller_run(const ControllerSetup *setup);

#endif
