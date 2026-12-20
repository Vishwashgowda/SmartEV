#include <stdarg.h>
#include <stdio.h>

#include "log.h"

/* File-scope state, private to this module: time is the same for all logs. */
static uint32_t current_tick = 0;

void log_set_tick(uint32_t tick)
{
    current_tick = tick;
}

void log_msg(const char *tag, const char *format, ...)
{
    va_list args;

    printf("[t=%03u] [%s] ", (unsigned)current_tick, tag);
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
    putchar('\n');
}
