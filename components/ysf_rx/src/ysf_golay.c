/*
 * ysf_golay.c - extended Golay(24,12) decoder.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Extended Golay(24,12): 12 information bits, 11 parity bits from the
 * generator polynomial 0xC75, and one overall parity bit last.  The (23,12)
 * core is perfect, so every syndrome belongs to exactly one correctable
 * pattern of at most three bits.
 *
 * The reference implementation (OpenRTX lib/dmr_vocoder, MMDVMHost) carries a
 * 2 KiB syndrome-to-pattern table plus a second table of high syndromes.  This
 * one computes the syndrome of each single-bit pattern when a word is in
 * error (23 entries, 46 bytes of stack) and searches the cosets of weight one,
 * two and three.  A clean word -- the normal case, five of them per frame --
 * costs one syndrome computation and nothing else.
 */

#include "ysf_golay.h"

#include <stddef.h>

#define GOLAY_POLY 0xC75u

/** Remainder of a 23-bit word modulo the generator polynomial. */
static uint16_t golay_syndrome(uint32_t w)
{
    for (int i = 22; i >= 11; i--)
        if (w & (1u << i))
            w ^= GOLAY_POLY << (i - 11);

    return (uint16_t)(w & 0x7FFu);
}

/** Weight of a 23-bit word. */
static int popcount23(uint32_t v)
{
    int n = 0;

    while (v != 0)
    {
        n += (int)(v & 1u);
        v >>= 1;
    }

    return n;
}

int ysf_golay24_correct(uint32_t w24, uint16_t *info12)
{
    uint32_t a23 = (w24 >> 1) & 0x7FFFFFu;
    uint16_t s = golay_syndrome(a23);
    uint32_t e = 0;

    if (s != 0)
    {
        uint16_t syn[23];
        int found = 0;

        for (int i = 0; i < 23; i++)
            syn[i] = golay_syndrome(1u << i);

        /* Weight 1 */
        for (int i = 0; (i < 23) && !found; i++)
        {
            if (syn[i] == s)
            {
                e = 1u << i;
                found = 1;
            }
        }

        /* Weight 2 */
        for (int i = 0; (i < 23) && !found; i++)
        {
            for (int j = i + 1; j < 23; j++)
            {
                if ((uint16_t)(s ^ syn[i]) == syn[j])
                {
                    e = (1u << i) | (1u << j);
                    found = 1;
                    break;
                }
            }
        }

        /* Weight 3 */
        for (int i = 0; (i < 23) && !found; i++)
        {
            for (int j = i + 1; (j < 23) && !found; j++)
            {
                for (int k = j + 1; k < 23; k++)
                {
                    if ((uint16_t)(s ^ syn[i] ^ syn[j]) == syn[k])
                    {
                        e = (1u << i) | (1u << j) | (1u << k);
                        found = 1;
                        break;
                    }
                }
            }
        }

        if (!found)
            return -1;
    }

    uint32_t corrected = a23 ^ e;
    int weight = popcount23(e) +
                 (((popcount23(corrected) & 1) != (int)(w24 & 1u)) ? 1 : 0);

    if (weight > 3)
        return -1;

    if (info12 != NULL)
        *info12 = (uint16_t)((corrected >> 11) & 0xFFFu);

    return weight;
}
