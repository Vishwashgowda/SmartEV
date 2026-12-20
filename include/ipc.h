#ifndef IPC_H
#define IPC_H

#include <stdbool.h>

#include "can.h"

typedef enum
{
    IPC_OK,
    IPC_CLOSED,  /* the other process closed its end of the pipe */
    IPC_TIMEOUT, /* nothing arrived in time; reading again is allowed */
    IPC_ERROR

} IpcStatus;

/* Handles EINTR and partial transfers. */
bool ipc_write_frame(int fd, const CanFrame *frame);

/* Wait at most timeout_ms milliseconds for one complete frame. */
IpcStatus ipc_read_frame(int fd, CanFrame *frame, int timeout_ms);

#endif
