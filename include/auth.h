#ifndef AUTH_H
#define AUTH_H

#include <stddef.h>
#include <stdint.h>

/*
 * Message authentication for the SIMULATION. The algorithm (SipHash-2-4) is a
 * real keyed hash, but the keys are constants in the source code and the tag
 * is shortened to 32 bits. This shows the principle only. It is not AUTOSAR
 * SecOC and offers no production security.
 */
#define AUTH_TAG_SIZE 4

typedef enum
{
    AUTH_KEY_CAN, /* shared by the car's own control units */
    AUTH_KEY_V2V  /* shared by the vehicles */

} AuthKey;

/* Complete 64-bit SipHash-2-4, public so that it can be tested. */
uint64_t auth_siphash(const uint8_t key[16], const uint8_t *data, size_t size);

/* 32-bit tag over data. Without the key it cannot be calculated. */
uint32_t auth_tag(AuthKey key, const uint8_t *data, size_t size);

/* Store and load a tag as four bytes, most significant first. */
void auth_write_tag(uint8_t out[AUTH_TAG_SIZE], uint32_t tag);
uint32_t auth_read_tag(const uint8_t in[AUTH_TAG_SIZE]);

#endif
