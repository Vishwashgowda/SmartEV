#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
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

int v2v_open(uint16_t *port)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);

    if (fd < 0)
    {
        perror("V2V socket");
        return -1;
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
        return -1;
    }

    *port = ntohs(address.sin_port);
    return fd;
}

bool v2v_poll(int socket_fd)
{
    bool brake = false;

    for (;;)
    {
        char packet[64];
        ssize_t size = recv(socket_fd, packet, sizeof(packet), 0);

        if (size < 0)
        {
            if (errno == EINTR)
                continue;

            if (errno != EAGAIN && errno != EWOULDBLOCK)
                perror("V2V recv");

            return brake; /* no more packets waiting */
        }

        /* Exact match only. UDP data is not a string: never use strcmp(). */
        if ((size_t)size == strlen(V2V_BRAKE) &&
            memcmp(packet, V2V_BRAKE, (size_t)size) == 0)
        {
            log_msg("V2V", "Warning received over UDP: BRAKE");
            brake = true;
        }
        else
        {
            /* Do not print the content: it is untrusted. */
            log_msg("V2V", "Packet dropped: %zd bytes, not a BRAKE warning",
                    size);
        }
    }
}

bool v2v_send(uint16_t port, const char *message)
{
    int fd = socket(AF_INET, SOCK_DGRAM, 0);

    if (fd < 0)
    {
        perror("V2V sender socket");
        return false;
    }

    struct sockaddr_in address = loopback_address(port);
    ssize_t sent = sendto(fd, message, strlen(message), 0,
                          (struct sockaddr *)&address, sizeof(address));

    if (sent < 0)
        perror("V2V sendto");

    close(fd);
    return sent == (ssize_t)strlen(message);
}
