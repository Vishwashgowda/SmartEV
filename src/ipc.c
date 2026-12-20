#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <stddef.h>
#include <stdio.h>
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

IpcStatus ipc_read_frame(int fd, CanFrame *frame)
{
    uint8_t *bytes = (uint8_t *)frame;
    size_t done = 0;

    while (done < sizeof(*frame))
    {
        ssize_t n = read(fd, bytes + done, sizeof(*frame) - done);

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
