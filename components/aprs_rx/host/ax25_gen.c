/* ax25_gen - build AX.25 UI frames and HDLC bit streams for the host tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <string.h>

#include "ax25_gen.h"

static size_t enc_addr(uint8_t *out, const char *call, int last)
{
    char name[6];
    unsigned ssid = 0;
    int repeated = 0;

    memset(name, ' ', sizeof(name));
    for (size_t i = 0; i < 6u && *call != '\0' && *call != '-' && *call != '*'; i++)
        name[i] = *call++;

    if (*call == '-') {
        call++;
        while (*call >= '0' && *call <= '9')
            ssid = ssid * 10u + (unsigned)(*call++ - '0');
    }
    if (*call == '*')
        repeated = 1;

    for (size_t i = 0; i < 6u; i++)
        out[i] = (uint8_t)((uint8_t)name[i] << 1);
    out[6] = (uint8_t)(0x60u | ((ssid & 0x0fu) << 1)
                       | (repeated ? 0x80u : 0u) | (last ? 1u : 0u));
    return 7u;
}

size_t ax25_gen_ui(uint8_t *out, size_t cap, const char *dst, const char *src,
                   const char *const *digis, int n_digis,
                   const char *info, size_t info_len)
{
    size_t pos = 0;
    size_t need = 7u * (size_t)(2 + n_digis) + 2u + info_len + 2u;

    if (need > cap)
        return 0;

    pos += enc_addr(&out[pos], dst, 0);
    pos += enc_addr(&out[pos], src, n_digis == 0);
    for (int i = 0; i < n_digis; i++)
        pos += enc_addr(&out[pos], digis[i], i == n_digis - 1);

    out[pos++] = 0x03; /* UI, poll bit clear */
    out[pos++] = 0xf0; /* no layer 3 */

    if (info_len > 0u) {
        memcpy(&out[pos], info, info_len);
        pos += info_len;
    }

    /* FCS-16, low byte first */
    uint16_t crc = 0xffffu;
    for (size_t i = 0; i < pos; i++) {
        crc ^= out[i];
        for (unsigned bit = 0; bit < 8u; bit++)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u)
                             : (uint16_t)(crc >> 1);
    }
    crc = (uint16_t)(crc ^ 0xffffu);
    out[pos++] = (uint8_t)(crc & 0xffu);
    out[pos++] = (uint8_t)(crc >> 8);
    return pos;
}

static size_t put_bit(uint8_t *bits, size_t cap, size_t pos, int bit,
                      unsigned *ones)
{
    if (pos >= cap)
        return 0;
    bits[pos++] = (uint8_t)(bit ? 1u : 0u);
    if (bit) {
        if (++(*ones) == 5u) {
            if (pos >= cap)
                return 0;
            bits[pos++] = 0u;
            *ones = 0;
        }
    } else {
        *ones = 0;
    }
    return pos;
}

static size_t put_flag(uint8_t *bits, size_t cap, size_t pos)
{
    for (int i = 0; i < 8; i++) {
        if (pos >= cap)
            return 0;
        bits[pos++] = (uint8_t)((0x7eu >> i) & 1u);
    }
    return pos;
}

size_t ax25_gen_bits(uint8_t *bits, size_t cap, size_t pos,
                     const uint8_t *frame, size_t len,
                     int pre_flags, int post_flags)
{
    unsigned ones = 0;

    for (int i = 0; i < pre_flags; i++) {
        pos = put_flag(bits, cap, pos);
        if (pos == 0u)
            return 0;
    }

    for (size_t i = 0; i < len; i++) {
        for (unsigned b = 0; b < 8u; b++) {
            pos = put_bit(bits, cap, pos, (frame[i] >> b) & 1u, &ones);
            if (pos == 0u)
                return 0;
        }
    }

    for (int i = 0; i < post_flags; i++) {
        pos = put_flag(bits, cap, pos);
        if (pos == 0u)
            return 0;
        ones = 0;
    }
    return pos;
}
