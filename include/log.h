#ifndef LOG_H
#define LOG_H

#include <stdint.h>

/* Set the simulation time printed in front of every log line. */
void log_set_tick(uint32_t tick);

/* Prints: [t=020] [TAG] message */
void log_msg(const char *tag, const char *format, ...)
    __attribute__((format(printf, 2, 3)));

#endif
