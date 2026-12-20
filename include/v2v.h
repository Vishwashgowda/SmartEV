#ifndef V2V_H
#define V2V_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "auth.h"

#define V2V_SPEED_KMH        20.0f
#define V2V_DURATION_SECONDS 5

/*
 * Packet: [sender: 2] [sequence: 2] [tick: 1] [tag: 4] [text, e.g. BRAKE]
 * Numbers are sent most significant byte first. The tag covers all the rest.
 */
#define V2V_HEADER_SIZE    (5 + AUTH_TAG_SIZE)
#define V2V_MAX_TEXT       31
#define V2V_MAX_PACKET     (V2V_HEADER_SIZE + V2V_MAX_TEXT)
#define V2V_TRUSTED_SENDER 0x0101 /* the car ahead */
#define V2V_MAX_AGE_TICKS  1
#define V2V_MAX_PER_TICK   32     /* limits the work in one tick */

typedef enum
{
    V2V_OK,
    V2V_ERR_FORMAT,
    V2V_ERR_AUTH,
    V2V_ERR_SENDER,
    V2V_ERR_OLD,
    V2V_ERR_REPEATED,
    V2V_ERR_NOT_BRAKE

} V2vStatus;

typedef struct
{
    int socket_fd;
    bool heard;             /* a packet has been accepted before */
    uint16_t last_sequence;
    uint32_t dropped;

} V2vReceiver;

/*
 * Open a non-blocking UDP socket bound to 127.0.0.1. *port is the wanted port
 * and is set to the one actually used; if it is taken, a free one is chosen.
 */
bool v2v_open(V2vReceiver *receiver, uint16_t *port);

/* Check one packet. Accepting it updates the sequence number. */
V2vStatus v2v_check_packet(V2vReceiver *receiver, const uint8_t *packet,
                           size_t size, uint32_t tick);

/*
 * Read all waiting packets. If "expected" packets are known to be on their
 * way, wait for them up to timeout_ms. True if a BRAKE warning was accepted.
 */
bool v2v_receive(V2vReceiver *receiver, uint32_t tick, unsigned expected,
                 int timeout_ms);

/* Sender side: used by the simulated other vehicle. */
size_t v2v_build_packet(uint8_t packet[V2V_MAX_PACKET], uint16_t sender,
                        uint16_t sequence, uint32_t tick, const char *text);
bool v2v_send(uint16_t port, const uint8_t *packet, size_t size);

#endif
