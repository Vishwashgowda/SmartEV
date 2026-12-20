#include "auth.h"

/* Demonstration keys. A real unit keeps its keys in protected hardware. */
static const uint8_t keys[][16] =
{
    [AUTH_KEY_CAN] = {0x53, 0x6D, 0x61, 0x72, 0x74, 0x45, 0x56, 0x2D,
                      0x43, 0x41, 0x4E, 0x2D, 0x6B, 0x65, 0x79, 0x31},
    [AUTH_KEY_V2V] = {0x53, 0x6D, 0x61, 0x72, 0x74, 0x45, 0x56, 0x2D,
                      0x56, 0x32, 0x56, 0x2D, 0x6B, 0x65, 0x79, 0x32}
};

static uint64_t rotate_left(uint64_t value, unsigned bits)
{
    return (value << bits) | (value >> (64 - bits));
}

/* Up to eight bytes, least significant first, as SipHash defines. */
static uint64_t read_little_endian(const uint8_t *bytes, size_t count)
{
    uint64_t value = 0;

    for (size_t i = 0; i < count; i++)
        value |= (uint64_t)bytes[i] << (8 * i);

    return value;
}

/* The mixing step of SipHash: additions, rotations and XORs. */
static void sip_rounds(uint64_t v[4], int rounds)
{
    for (int i = 0; i < rounds; i++)
    {
        v[0] += v[1];
        v[1] = rotate_left(v[1], 13) ^ v[0];
        v[0] = rotate_left(v[0], 32);
        v[2] += v[3];
        v[3] = rotate_left(v[3], 16) ^ v[2];
        v[0] += v[3];
        v[3] = rotate_left(v[3], 21) ^ v[0];
        v[2] += v[1];
        v[1] = rotate_left(v[1], 17) ^ v[2];
        v[2] = rotate_left(v[2], 32);
    }
}

uint64_t auth_siphash(const uint8_t key[16], const uint8_t *data, size_t size)
{
    uint64_t k0 = read_little_endian(key, 8);
    uint64_t k1 = read_little_endian(key + 8, 8);
    uint64_t v[4] = {k0 ^ 0x736f6d6570736575u, k1 ^ 0x646f72616e646f6du,
                     k0 ^ 0x6c7967656e657261u, k1 ^ 0x7465646279746573u};
    size_t done = 0;

    for (; size - done >= 8; done += 8)
    {
        uint64_t block = read_little_endian(data + done, 8);

        v[3] ^= block;
        sip_rounds(v, 2);
        v[0] ^= block;
    }

    /* The last block holds the remaining bytes and the total length. */
    uint64_t last = read_little_endian(data + done, size - done) |
                    ((uint64_t)(size & 0xFF) << 56);

    v[3] ^= last;
    sip_rounds(v, 2);
    v[0] ^= last;

    v[2] ^= 0xFF;
    sip_rounds(v, 4);
    return v[0] ^ v[1] ^ v[2] ^ v[3];
}

uint32_t auth_tag(AuthKey key, const uint8_t *data, size_t size)
{
    return (uint32_t)auth_siphash(keys[key], data, size);
}

void auth_write_tag(uint8_t out[AUTH_TAG_SIZE], uint32_t tag)
{
    for (int i = 0; i < AUTH_TAG_SIZE; i++)
        out[i] = (uint8_t)(tag >> (24 - 8 * i));
}

uint32_t auth_read_tag(const uint8_t in[AUTH_TAG_SIZE])
{
    uint32_t tag = 0;

    for (int i = 0; i < AUTH_TAG_SIZE; i++)
        tag = (tag << 8) | in[i];

    return tag;
}
