#ifndef IPC_H
#define IPC_H

#include <stdbool.h>

#include "can.h"

typedef enum
{
    IPC_OK,
    IPC_CLOSED, /* the other process closed its end of the pipe */
    IPC_ERROR

} IpcStatus;

/* Both handle EINTR and partial transfers. */
bool ipc_write_frame(int fd, const CanFrame *frame);
IpcStatus ipc_read_frame(int fd, CanFrame *frame);

#endif
