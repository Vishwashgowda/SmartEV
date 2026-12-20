#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* A task runs to completion. Returning false aborts the simulation. */
typedef bool (*TaskFunction)(void *context, uint32_t tick);

typedef struct
{
    const char *name;
    uint32_t period; /* run every this many ticks */
    TaskFunction run;
    uint32_t next_due;

} Task;

/* Run every task that is due at this tick, in table order. */
bool scheduler_run_tick(Task *tasks, size_t count, uint32_t tick,
                        void *context);

#endif
