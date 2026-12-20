#ifndef CHECK_H
#define CHECK_H

#include <stdio.h>

/* A very small test helper: each check prints PASS or FAIL and is counted. */
static int checks_failed = 0;
static int checks_run = 0;

#define CHECK(condition, name)                                        \
    do                                                                \
    {                                                                 \
        checks_run++;                                                 \
        if (condition)                                                \
        {                                                             \
            printf("  PASS  %s\n", name);                             \
        }                                                             \
        else                                                          \
        {                                                             \
            checks_failed++;                                          \
            printf("  FAIL  %s (%s:%d)\n", name, __FILE__, __LINE__); \
        }                                                             \
    } while (0)

static int check_result(void)
{
    printf("%d checks, %d failed\n", checks_run, checks_failed);
    return checks_failed == 0 ? 0 : 1;
}

#endif
