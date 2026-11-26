/*
 * ysf_gen.c - transmitter-side reference for the host tests, see ysf_gen.h.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "ysf_gen.h"

#include <math.h>
#include <string.h>

static const uint8_t sync_dibits[YSF_RX_SYNC_SYMBOLS] = {
    3, 1, 1, 0, 1, 3, 0, 1, 3, 0, 2, 1, 1, 2, 0, 3, 1, 0, 3, 1
};

static const float gen_pi = 3.14159265358979f;

/* ------------------------------------------------------------------ */
/* Reference encoders                                                 */
/* ------------------------------------------------------------------ */

static void put(uint8_t *bits, int offset, int length, uint32_t value)
{
    for (int i = 0; i < length; i++)
        bits[offset + i] = (uint8_t)((value >> (length - 1 - i)) & 1u);
}

uint16_t ysf_gen_crc16(const uint8_t *bits, int len)
{
    uint32_t crc = 0;

    for (int i = 0; i < len; i++)
    {
        crc = ((crc << 1) | (bits[i] & 1u)) & 0x1FFFFu;
        if (crc & 0x10000u)
            crc = (crc & 0xFFFFu) ^ 0x1021u;
    }

    return (uint16_t)((crc ^ 0xFFFFu) & 0xFFFFu);
}

/** Systematic extended Golay(24,12): 12 data, 11 remainder, 1 parity. */
uint32_t ysf_gen_golay24(uint32_t m)
{
    uint32_t cw = (m & 0xFFFu) << 11;

    for (int i = 22; i >= 11; i--)
        if (cw & (1u << i))
            cw ^= 0xC75u << (i - 11);

    uint32_t word = ((m & 0xFFFu) << 11) | (cw & 0x7FFu);
    int ones = 0;

    for (uint32_t v = word; v != 0; v >>= 1)
        ones += (int)(v & 1u);

    return (word << 1) | (uint32_t)(ones & 1);
}

/** Parity of a 5-bit window. */
static unsigned parity5(unsigned v)
{
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;

    return v & 1u;
}

/** Rate 1/2 K=5: one input bit, one dibit (0o31 / 0o27). */
void ysf_gen_conv(const uint8_t *bits, int steps, uint8_t *dibits)
{
    unsigned reg = 0;

    for (int i = 0; i < steps; i++)
    {
        reg = ((reg << 1) | (bits[i] & 1u)) & 0x1Fu;

        unsigned o0 = parity5(reg & 0x19u);
        unsigned o1 = parity5(reg & 0x17u);

        dibits[i] = (uint8_t)((o0 << 1) | o1);
    }
}

/** Write rows, read columns: out[i + j * rows] = in[j + i * cols]. */
void ysf_gen_interleave(const uint8_t *in, int rows, int cols, uint8_t *out)
{
    for (int i = 0; i < rows; i++)
        for (int j = 0; j < cols; j++)
            out[i + j * rows] = in[j + i * cols];
}

/** PN(9,5) whitening, the same LFSR the receiver undoes. */
static void whiten(uint8_t *bits, int n)
{
    uint16_t reg = 0x1C9;

    for (int i = 0; i < n; i++)
    {
        uint8_t bit = (uint8_t)(reg & 1u);
        uint8_t feedback = (uint8_t)(((reg >> 4) ^ reg) & 1u);

        reg = (uint16_t)((reg >> 1) | ((uint16_t)feedback << 8));
        bits[i] ^= bit;
    }
}

/* ------------------------------------------------------------------ */
/* Blocks                                                             */
/* ------------------------------------------------------------------ */

/** FICH: 32 information bits in, 100 interleaved dibits out. */
static void build_fich(const struct ysf_gen_fich *f, uint8_t *dibits)
{
    uint8_t info[48];
    uint8_t coded[96];
    uint8_t payload[100];
    uint8_t air[100];

    memset(info, 0, sizeof(info));
    put(info, 0, 2, f->fi);
    put(info, 2, 2, f->cs);
    put(info, 4, 2, f->cm);
    put(info, 6, 2, f->bn);
    put(info, 8, 2, f->bt);
    put(info, 10, 3, f->fn);
    put(info, 13, 3, f->ft);
    put(info, 16, 1, f->reserved);
    put(info, 17, 1, f->narrow);
    put(info, 18, 3, f->mr);
    put(info, 21, 1, f->voip);
    put(info, 22, 2, f->dt);
    put(info, 24, 1, f->st);
    put(info, 25, 7, f->sc);

    uint16_t crc = ysf_gen_crc16(info, 48); /* 32 bits and 16 zeros */

    put(info, 32, 16, crc);

    for (int g = 0; g < 4; g++)
    {
        uint32_t m = 0;

        for (int i = 0; i < 12; i++)
            m = (m << 1) | (info[g * 12 + i] & 1u);

        uint32_t w = ysf_gen_golay24(m);

        for (int i = 0; i < 24; i++)
            coded[g * 24 + i] = (uint8_t)((w >> (23 - i)) & 1u);
    }

    for (int i = 0; i < 96; i++)
        payload[i] = coded[i];
    for (int i = 96; i < 100; i++)
        payload[i] = 0;

    ysf_gen_conv(payload, 100, air);
    ysf_gen_interleave(air, 20, 5, dibits);
}

/** Data channel: nbytes characters in, rows*cols interleaved dibits out. */
static void build_dch(const uint8_t *bytes, int nbytes, uint8_t *dibits)
{
    uint8_t info[192];
    uint8_t payload[192];
    int nbits = nbytes * 8;

    memset(info, 0, sizeof(info));

    for (int i = 0; i < nbits; i++)
        info[i] = (uint8_t)((bytes[i >> 3] >> (7 - (i & 7))) & 1u);

    whiten(info, nbits);

    uint16_t crc = ysf_gen_crc16(info, nbits + 16);
    put(info, nbits, 16, crc);

    for (int i = 0; i < nbits + 16; i++)
        payload[i] = info[i];

    int steps = nbits + 16 + 4;
    for (int i = nbits + 16; i < steps; i++)
        payload[i] = 0;

    ysf_gen_conv(payload, steps, dibits);

    if (steps == 100)
        ysf_gen_interleave(dibits, 20, 5, payload);
    else
        ysf_gen_interleave(dibits, 20, 9, payload);

    memcpy(dibits, payload, (size_t)steps);
}

/** V/D mode 2 voice: 49 bits -> 27 triplets, 22 singles, one fixed zero. */
static void voice49_dibits(const uint8_t *bits, uint8_t *dibits)
{
    uint8_t ordered[104];
    uint8_t air[104];

    for (int j = 0; j < 27; j++)
        ordered[3 * j] = ordered[3 * j + 1] = ordered[3 * j + 2] = bits[j];

    for (int j = 0; j < 22; j++)
        ordered[81 + j] = bits[27 + j];

    ordered[103] = 0;

    whiten(ordered, 104);

    /* air[t] carries ordered[(t / 4) + (t % 4) * 26] */
    for (int t = 0; t < 104; t++)
        air[t] = ordered[(t / 4) + (t % 4) * 26];

    for (int i = 0; i < 52; i++)
        dibits[i] = (uint8_t)((air[2 * i] << 1) | air[2 * i + 1]);
}

static void voice49_dibits(const uint8_t *bits, uint8_t *dibits);
static void voice72_dibits(const uint8_t *bits, uint8_t *dibits);

/** Deterministic 49-bit voice for a slot, for payloads the test does not check. */
static void voice49_auto(uint8_t *dibits, uint32_t seed)
{
    uint8_t bits[49];
    uint32_t s = seed;

    for (int i = 0; i < 49; i++)
    {
        s = s * 1664525u + 1013904223u;
        bits[i] = (uint8_t)((s >> 16) & 1u);
    }

    voice49_dibits(bits, dibits);
}

/** Deterministic 72-bit voice for a slot. */
static void voice72_auto(uint8_t *dibits, uint32_t seed)
{
    uint8_t bits[72];
    uint32_t s = seed;

    for (int i = 0; i < 72; i++)
    {
        s = s * 1664525u + 1013904223u;
        bits[i] = (uint8_t)((s >> 16) & 1u);
    }

    voice72_dibits(bits, dibits);
}

/** V/D mode 1 voice: 72 bits, no whitening, 36 dibits. */
static void voice72_dibits(const uint8_t *bits, uint8_t *dibits)
{
    for (int i = 0; i < 36; i++)
        dibits[i] = (uint8_t)((bits[2 * i] << 1) | bits[2 * i + 1]);
}

/* ------------------------------------------------------------------ */
/* Frames                                                             */
/* ------------------------------------------------------------------ */

void ysf_gen_build(struct ysf_gen_frame *f, const struct ysf_gen_fich *fich,
                   const uint8_t *payload450)
{
    memset(f, 0, sizeof(*f));
    f->fich = *fich;

    memcpy(f->dibits, sync_dibits, sizeof(sync_dibits));
    build_fich(fich, &f->dibits[YSF_RX_SYNC_SYMBOLS]);
    memcpy(&f->dibits[YSF_RX_SYNC_SYMBOLS + 100], payload450,
           YSF_RX_FRAME_DIBITS - YSF_RX_SYNC_SYMBOLS - 100);
}

void ysf_gen_vd2_payload(uint8_t payload450[450], const uint8_t dch[10],
                         const uint8_t voice49[5][49])
{
    uint8_t block[100];

    build_dch(dch, 10, block);

    for (int i = 0; i < YSF_RX_VOICE_SLOTS; i++)
    {
        memcpy(&payload450[i * 72], &block[i * 20], 20);

        if (voice49 != NULL)
            voice49_dibits(voice49[i], &payload450[i * 72 + 20]);
        else
            /* Real voice bits are compressed and near 50/50; an all-zero
             * slot would bias the frame's DC estimate. */
            voice49_auto(&payload450[i * 72 + 20], 0x1000u + (uint32_t)i);
    }
}

void ysf_gen_vd1_payload(uint8_t payload450[450], const uint8_t csd[20],
                         const uint8_t voice72[5][72])
{
    uint8_t block[180];

    build_dch(csd, 20, block);

    for (int i = 0; i < YSF_RX_VOICE_SLOTS; i++)
    {
        memcpy(&payload450[i * 72], &block[i * 36], 36);

        if (voice72 != NULL)
            voice72_dibits(voice72[i], &payload450[i * 72 + 36]);
        else
            voice72_auto(&payload450[i * 72 + 36], 0x2000u + (uint32_t)i);
    }
}

void ysf_gen_dt1_payload(uint8_t payload450[450], const uint8_t blocks[2][20])
{
    uint8_t block[2][180];

    build_dch(blocks[0], 20, block[0]);
    build_dch(blocks[1], 20, block[1]);

    for (int b = 0; b < 2; b++)
        for (int i = 0; i < 5; i++)
            memcpy(&payload450[(i * 2 + b) * 36], &block[b][i * 36], 36);
}

/* ------------------------------------------------------------------ */
/* C4FM modulator                                                     */
/* ------------------------------------------------------------------ */

void ysf_gen_mod_init(struct ysf_gen_mod *m)
{
    m->amplitude = 0.3f;
    m->dc = 0.0f;
    m->rate = 10.0f;
    m->noise = 0.0f;
    m->seed = 0x12345678u;
    m->alpha = 0.2f;
}

/** Root raised cosine, unit peak; `t` in symbols. */
static float rrc(float t, float a)
{
    if (fabsf(t) < 1.0e-4f)
        return 1.0f;

    float x = 4.0f * a * t;
    float den = 1.0f - x * x;

    if (fabsf(den) < 1.0e-3f)
    {
        /* t = +-1/(4 alpha): the analytic limit */
        float y = gen_pi / (4.0f * a);

        return (a / sqrtf(2.0f)) *
               ((1.0f + 2.0f / gen_pi) * sinf(y) +
                (1.0f - 2.0f / gen_pi) * cosf(y));
    }

    return (sinf(gen_pi * t * (1.0f - a)) + x * cosf(gen_pi * t * (1.0f + a))) /
           (gen_pi * t * den);
}

/** Symbol value of a dibit: 0 -> +1, 1 -> +3, 2 -> -1, 3 -> -3. */
static float symbol(uint8_t dibit)
{
    switch (dibit)
    {
        case 0: return 1.0f;
        case 1: return 3.0f;
        case 2: return -1.0f;
        default: return -3.0f;
    }
}

/** One standard normal sample, Box-Muller, from the LCG in `m`. */
static float gauss(struct ysf_gen_mod *m)
{
    m->seed = m->seed * 1664525u + 1013904223u;
    float u1 = ((float)(m->seed >> 8) + 0.5f) / 16777216.0f;

    m->seed = m->seed * 1664525u + 1013904223u;
    float u2 = ((float)(m->seed >> 8) + 0.5f) / 16777216.0f;

    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * gen_pi * u2);
}

size_t ysf_gen_modulate(struct ysf_gen_mod *m, const uint8_t *dibits,
                        size_t count, float *out, size_t max)
{
    const int span = YSF_GEN_SPAN;
    size_t n = (size_t)((float)(count + (size_t)span) * m->rate);

    if (n > max)
        return 0;

    for (size_t i = 0; i < n; i++)
    {
        /* Start span symbols early: the leading tails make the waveform
         * continuous from zero instead of stepping at the first dibit. */
        float t = (float)i / m->rate - (float)span;
        int centre = (int)floorf(t);
        float acc = 0.0f;

        for (int k = centre - span; k <= centre + span; k++)
        {
            if ((k < 0) || (k >= (int)count))
                continue;

            acc += symbol(dibits[k]) * rrc(t - (float)k, m->alpha);
        }

        out[i] = m->dc + m->amplitude * acc;

        if (m->noise > 0.0f)
            out[i] += m->noise * gauss(m);
    }

    return n;
}
