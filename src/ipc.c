#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <poll.h>
#include <stddef.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#include "ipc.h"

bool ipc_write_frame(int fd, const CanFrame *frame)
{
    const uint8_t *bytes = (const uint8_t *)frame;
    size_t done = 0;

    while (done < sizeof(*frame))
    {
        ssize_t n = write(fd, bytes + done, sizeof(*frame) - done);

        if (n < 0)
        {
            if (errno == EINTR)
                continue;

            perror("pipe write");
            return false;
        }

        done += (size_t)n;
    }

    return true;
}

/* Milliseconds from a clock that never jumps, unlike the time of day. */
static long long now_ms(void)
{
    struct timespec now;

    clock_gettime(CLOCK_MONOTONIC, &now);
    return (long long)now.tv_sec * 1000 + now.tv_nsec / 1000000;
}

IpcStatus ipc_read_frame(int fd, CanFrame *frame, int timeout_ms)
{
    uint8_t *bytes = (uint8_t *)frame;
    size_t done = 0;
    long long deadline = now_ms() + timeout_ms;

    while (done < sizeof(*frame))
    {
        struct pollfd wait_for = {.fd = fd, .events = POLLIN};
        long long remaining = deadline - now_ms();
        int ready = poll(&wait_for, 1, remaining > 0 ? (int)remaining : 0);

        if (ready == 0)
            return done == 0 ? IPC_TIMEOUT : IPC_ERROR;

        /* poll() has reported data or a closed pipe: read() cannot block. */
        ssize_t n = ready < 0 ? -1 : read(fd, bytes + done,
                                          sizeof(*frame) - done);

        if (n < 0)
        {
            if (errno == EINTR)
                continue;

            perror("pipe read");
            return IPC_ERROR;
        }

        if (n == 0)
            return done == 0 ? IPC_CLOSED : IPC_ERROR;

        done += (size_t)n;
    }

    return IPC_OK;
}
