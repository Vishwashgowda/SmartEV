#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "log.h"
#include "v2v.h"

#define V2V_BRAKE "BRAKE"

static struct sockaddr_in loopback_address(uint16_t port)
{
    struct sockaddr_in address;

    memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK); /* 127.0.0.1 */
    return address;
}

bool v2v_open(V2vReceiver *receiver, uint16_t *port)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);

    if (fd < 0)
    {
        perror("V2V socket");
        return false;
    }

    struct sockaddr_in address = loopback_address(*port);
    int result = bind(fd, (struct sockaddr *)&address, sizeof(address));

    if (result < 0 && errno == EADDRINUSE)
    {
        fprintf(stderr, "V2V port %u is in use, choosing a free one\n",
                (unsigned)*port);
        address = loopback_address(0);
        result = bind(fd, (struct sockaddr *)&address, sizeof(address));
    }

    socklen_t length = sizeof(address);
    int flags = fcntl(fd, F_GETFL, 0);

    if (result < 0 || flags < 0 ||
        fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0 ||
        getsockname(fd, (struct sockaddr *)&address, &length) < 0)
    {
        perror("V2V socket setup");
        close(fd);
        return false;
    }

    *port = ntohs(address.sin_port);
    *receiver = (V2vReceiver){.socket_fd = fd};
    return true;
}

/* The tag covers the whole packet except the tag itself. */
static uint32_t calculate_tag(const uint8_t *packet, size_t size)
{
    uint8_t input[V2V_MAX_PACKET];
    size_t text_size = size - V2V_HEADER_SIZE;

    memcpy(input, packet, 5);
    memcpy(input + 5, packet + V2V_HEADER_SIZE, text_size);
    return auth_tag(AUTH_KEY_V2V, input, 5 + text_size);
}

size_t v2v_build_packet(uint8_t packet[V2V_MAX_PACKET], uint16_t sender,
                        uint16_t sequence, uint32_t tick, const char *text)
{
    size_t text_size = strlen(text);

    if (text_size > V2V_MAX_TEXT)
        text_size = V2V_MAX_TEXT;

    packet[0] = (uint8_t)(sender >> 8);
    packet[1] = (uint8_t)(sender & 0xFF);
    packet[2] = (uint8_t)(sequence >> 8);
    packet[3] = (uint8_t)(sequence & 0xFF);
    packet[4] = (uint8_t)tick;
    memcpy(packet + V2V_HEADER_SIZE, text, text_size);

    size_t size = V2V_HEADER_SIZE + text_size;

    auth_write_tag(packet + 5, calculate_tag(packet, size));
    return size;
}

V2vStatus v2v_check_packet(V2vReceiver *receiver, const uint8_t *packet,
                           size_t size, uint32_t tick)
{
    if (size <= V2V_HEADER_SIZE || size > V2V_MAX_PACKET)
        return V2V_ERR_FORMAT;

    if (auth_read_tag(packet + 5) != calculate_tag(packet, size))
        return V2V_ERR_AUTH;

    uint16_t sender = (uint16_t)((packet[0] << 8) | packet[1]);
    uint16_t sequence = (uint16_t)((packet[2] << 8) | packet[3]);

    if (sender != V2V_TRUSTED_SENDER)
        return V2V_ERR_SENDER;

    /* A packet from the future is as wrong as an old one. */
    if (packet[4] > tick || tick - packet[4] > V2V_MAX_AGE_TICKS)
        return V2V_ERR_OLD;

    if (receiver->heard && sequence <= receiver->last_sequence)
        return V2V_ERR_REPEATED;

    receiver->heard = true;
    receiver->last_sequence = sequence;

    /* Exact match only. UDP data is not a string: never use strcmp(). */
    if (size - V2V_HEADER_SIZE != strlen(V2V_BRAKE) ||
        memcmp(packet + V2V_HEADER_SIZE, V2V_BRAKE, strlen(V2V_BRAKE)) != 0)
        return V2V_ERR_NOT_BRAKE;

    return V2V_OK;
}

static const char *status_text(V2vStatus status)
{
    static const char *const texts[] =
        {"accepted", "bad format", "not authentic", "unknown sender",
         "too old", "repeated", "not a BRAKE warning"};

    return texts[status];
}

bool v2v_receive(V2vReceiver *receiver, uint32_t tick, unsigned expected,
                 int timeout_ms)
{
    bool brake = false;
    unsigned received = 0;

    while (received < V2V_MAX_PER_TICK)
    {
        /* One byte more than allowed, so that oversized packets are noticed. */
        uint8_t packet[V2V_MAX_PACKET + 1];
        ssize_t size = recv(receiver->socket_fd, packet, sizeof(packet), 0);

        if (size < 0)
        {
            if (errno == EINTR)
                continue;

            if (errno != EAGAIN && errno != EWOULDBLOCK)
            {
                perror("V2V recv");
                break;
            }

            if (received >= expected)
                break;

            struct pollfd wait_for = {.fd = receiver->socket_fd,
                                      .events = POLLIN};
            int ready = poll(&wait_for, 1, timeout_ms);

            if (ready > 0 || (ready < 0 && errno == EINTR))
                continue;

            log_msg("V2V", "A packet was sent but did not arrive");
            break;
        }

        received++;

        V2vStatus status = v2v_check_packet(receiver, packet, (size_t)size,
                                            tick);

        if (status == V2V_OK)
        {
            log_msg("V2V", "Warning received over UDP: BRAKE (sender 0x%04X, "
                    "sequence %u)", V2V_TRUSTED_SENDER,
                    receiver->last_sequence);
            brake = true;
        }
        else
        {
            /* Do not print the content: it is untrusted. */
            receiver->dropped++;
            log_msg("V2V", "Packet dropped: %zd bytes, %s", size,
                    status_text(status));
        }
    }

    return brake;
}

bool v2v_send(uint16_t port, const uint8_t *packet, size_t size)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);

    if (fd < 0)
    {
        perror("V2V sender socket");
        return false;
    }

    struct sockaddr_in address = loopback_address(port);
    ssize_t sent = sendto(fd, packet, size, 0,
                          (struct sockaddr *)&address, sizeof(address));

    if (sent < 0)
        perror("V2V sendto");

    close(fd);
    return sent == (ssize_t)size;
}
