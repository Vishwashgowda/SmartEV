#ifndef V2V_H
#define V2V_H

#include <stdbool.h>
#include <stdint.h>

#define V2V_SPEED_KMH        20.0f
#define V2V_DURATION_SECONDS 5

/*
 * Open a non-blocking UDP socket bound to 127.0.0.1. *port is the wanted port
 * and is set to the one actually used; if it is taken, a free one is chosen.
 * Returns the socket, or -1 on error.
 */
int v2v_open(uint16_t *port);

/* Read every waiting packet. True if one was a valid BRAKE warning. */
bool v2v_poll(int socket_fd);

/* Sender side: used by the simulated "other vehicle". */
bool v2v_send(uint16_t port, const char *message);

#endif
