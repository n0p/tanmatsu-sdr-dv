/*
 * Synthetic NXDN48 transmitter for the host tests.  See nxdn_gen.h.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "nxdn_gen.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "protocols/NXDN/NxdnDefs.h"
#include "protocols/NXDN/NxdnFec.h"

#define GEN_PI 3.14159265358979f

/** Symbols of lead-in / tail silence around a rendered stream. */
#define GEN_LEAD 0
#define GEN_TAIL 48

/** Preamble before a burst: TS 1-A 4.4.3, the 0x5775FD pattern (+3 +3 -3 -3). */
#define GEN_PREAMBLE 40

/* ------------------------------------------------------------------ */
/* Channel coding                                                     */
/* ------------------------------------------------------------------ */

static void pack_payload(const gen_frame_t *f, uint8_t *dibits)
{
    if (f->usc == 1u) { /* UDCH: the 348 raw bits, MSB first */
        for (int i = 0; i < 174; i++) {
            const uint8_t *d = &f->data[0];
            const int b0 = 2 * i;
            const int b1 = 2 * i + 1;
            const uint8_t v0 = (uint8_t)((d[b0 >> 3] >> (7 - (b0 & 7))) & 1u);
            const uint8_t v1 = (uint8_t)((d[b1 >> 3] >> (7 - (b1 & 7))) & 1u);

            dibits[8 + i] = (uint8_t)((v0 << 1) | v1);
        }
        return;
    }

    for (int v = 0; v < 4; v++) {
        uint8_t *ch = &dibits[38 + 36 * v];

        if ((f->usc == 0u) || (f->usc == 2u))
            nxdnFecVchFromAmbe(f->ambe[v], ch);
        else
            memset(ch, 0, 36);
    }
}

void gen_frame_dibits(const gen_frame_t *f, uint8_t dibits[GEN_FRAME_DIBITS])
{
    uint8_t info[26];
    uint8_t bits[NXDN_SACCH_BITS];
    const uint8_t control = (uint8_t)((f->rfch << 5) | (f->usc << 3)
                                      | (f->steal << 1) | f->direction);

    for (int i = 0; i < 8; i++)
        info[i] = (uint8_t)((f->sr >> (7 - i)) & 1u);
    for (int i = 0; i < 18; i++)
        info[8 + i] = (uint8_t)(f->l3[i] & 1u);

    nxdnFecLichEncode(control, &dibits[0]);

    nxdnFecSacchEncode(info, bits);
    for (int i = 0; i < 30; i++)
        dibits[8 + i] = (uint8_t)((bits[2 * i] << 1) | bits[2 * i + 1]);

    pack_payload(f, dibits);

    nxdnFecScramble(dibits, false);

    /* Applied after scrambling so the receiver sees exactly this bit. */
    if (f->break_lich != 0u)
        dibits[0] ^= 0x02u;
}

void gen_dibits_to_symbols(const uint8_t dibits[GEN_FRAME_DIBITS],
                           int8_t sym[GEN_FRAME_SYMBOLS])
{
    static const int8_t level[4] = { +1, +3, -1, -3 }; /* 00, 01, 10, 11 */

    memcpy(sym, nxdnFsw, NXDN_FSW_SYMBOLS);

    for (int i = 0; i < GEN_FRAME_DIBITS; i++)
        sym[NXDN_FSW_SYMBOLS + i] = level[dibits[i] & 3u];
}

void gen_frame_air_dibits(const gen_frame_t *f,
                          uint8_t out[GEN_FRAME_DIBITS])
{
    gen_frame_dibits(f, out);
    nxdnFecScramble(out, false);
}

void gen_frame_symbols(const gen_frame_t *f, int8_t sym[GEN_FRAME_SYMBOLS])
{
    uint8_t dibits[GEN_FRAME_DIBITS];

    gen_frame_dibits(f, dibits);
    gen_dibits_to_symbols(dibits, sym);
}

/* ------------------------------------------------------------------ */
/* Pulse shaping                                                      */
/* ------------------------------------------------------------------ */

/** Root raised cosine, alpha = 0.2, t in symbol periods, h(0) = 1. */
static float rrc(float t)
{
    const float a = 0.2f;
    const float x = 2.0f * a * t;
    const float d = 1.0f - x * x;

    if (fabsf(d) < 1e-4f)
        return 0.1f; /* limit at t = +-1 / (2 alpha) */

    float s;

    if (fabsf(t) < 1e-6f)
        s = 1.0f;
    else
        s = sinf(GEN_PI * t) / (GEN_PI * t);

    return s * cosf(0.5f * GEN_PI * x) / d;
}

static float next_uniform(uint32_t *state)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;

    return (float)(x >> 8) * (1.0f / 8388608.0f) - 1.0f; /* [-1, 1) */
}

size_t gen_stream_samples(size_t n)
{
    return (n * GEN_FRAME_SYMBOLS + GEN_PREAMBLE + GEN_LEAD + GEN_TAIL
            + 2 * GEN_SPAN) * GEN_SPS;
}

size_t gen_render(const int8_t *sym, size_t n_sym, const gen_channel_t *ch,
                  int16_t *out)
{
    const size_t n_out = (n_sym + 2 * (size_t)GEN_SPAN) * GEN_SPS;
    const float sps = (float)GEN_SPS * (1.0f + ch->ppm * 1e-6f);
    const float scale = ch->outer / 3.0f;
    const float noise = 1.7320508f * ch->noise; /* uniform, RMS = noise */
    uint32_t seed = (ch->seed != 0u) ? ch->seed : 0x1234567u;

    for (size_t n = 0; n < n_out; n++) {
        const float t = ((float)n + ch->frac) / sps - (float)GEN_SPAN;
        const long k0 = (long)floorf(t) - GEN_SPAN;
        float acc = 0.0f;

        for (long k = k0; k <= (k0 + 2 * GEN_SPAN); k++) {
            if ((k < 0) || (k >= (long)n_sym))
                continue;
            acc += (float)sym[k] * rrc(t - (float)k);
        }

        float v = acc * scale + ch->dc + noise * next_uniform(&seed);

        if (ch->invert)
            v = -v;

        if (v > 32767.0f)
            v = 32767.0f;
        else if (v < -32767.0f)
            v = -32767.0f;

        out[n] = (int16_t)lrintf(v);
    }

    return n_out;
}

size_t gen_stream(const gen_frame_t *frames, size_t n, const gen_channel_t *ch,
                  int16_t *out)
{
    const size_t n_sym = n * GEN_FRAME_SYMBOLS + GEN_PREAMBLE + GEN_LEAD + GEN_TAIL;
    int8_t *sym = (int8_t *)malloc(n_sym);
    size_t written = 0;

    if (sym == NULL)
        return 0;

    memset(sym, 0, GEN_LEAD);

    static const int8_t preamble[4] = { +3, +3, -3, -3 };

    for (size_t i = 0; i < GEN_PREAMBLE; i++)
        sym[GEN_LEAD + i] = preamble[i & 3u];

    for (size_t i = 0; i < n; i++)
        gen_frame_symbols(&frames[i],
                          &sym[GEN_LEAD + GEN_PREAMBLE + i * GEN_FRAME_SYMBOLS]);
    memset(&sym[GEN_LEAD + GEN_PREAMBLE + n * GEN_FRAME_SYMBOLS], 0, GEN_TAIL);

    written = gen_render(sym, n_sym, ch, out);

    free(sym);

    return written;
}
