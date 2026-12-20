#include "log.h"
#include "scheduler.h"

bool scheduler_run_tick(Task *tasks, size_t count, uint32_t tick,
                        void *context)
{
    for (size_t i = 0; i < count; i++)
    {
        Task *task = &tasks[i];

        if (tick < task->next_due)
            continue;

        task->next_due = tick + task->period;

        if (!task->run(context, tick))
        {
            log_msg("SCHED", "Task '%s' failed", task->name);
            return false;
        }
    }

    return true;
}
