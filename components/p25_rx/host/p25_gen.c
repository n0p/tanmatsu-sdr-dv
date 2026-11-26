/*
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file p25_gen.c
 * @brief C4FM modulator and frame builders for the host tests.
 *
 * The modulator is the one of the OpenRTX host prototype (tests/unit/p25_phy.cpp):
 * the dibits of the frame are turned into the four C4FM levels, shaped with a
 * root-raised-cosine alpha 0.2 filter at ten samples per symbol, put at an
 * arbitrary sub-sample phase, given a residual carrier as DC and the amplitude
 * of a real discriminator.  The frame builders are the inverse of the receiver:
 * every field goes where P25Tables.c says the receiver reads it.
 */

#include "p25_gen.h"

#include <math.h>
#include <string.h>

/* ---- modulator --------------------------------------------------------- */

#define SPAN 10                     /* RRC length in symbols each side */
#define TAPS (2 * SPAN * P25_GEN_SPS + 1)
#define ALPHA 0.2
#define PI 3.14159265358979323846

static double rrc[TAPS];
static bool rrc_ready;

static void rrc_taps(void)
{
    if (rrc_ready)
        return;

    double e = 0.0;
    for (int i = 0; i < TAPS; i++)
    {
        int n = i - SPAN * P25_GEN_SPS;
        double t = (double)n / P25_GEN_SPS;
        double v;
        if (fabs(t) < 1e-9)
            v = 1.0 - ALPHA + 4.0 * ALPHA / PI;
        else
        {
            double a = PI * t * (1.0 - ALPHA);
            double b = 4.0 * ALPHA * t * cos(PI * t * (1.0 + ALPHA));
            double c = PI * t * (1.0 - (4.0 * ALPHA * t) * (4.0 * ALPHA * t));
            v = (sin(a) + b) / c;
        }
        rrc[i] = v;
        e += v * v;
    }
    e = sqrt(e);
    for (int i = 0; i < TAPS; i++)
        rrc[i] /= e;
    rrc_ready = true;
}

/** C4FM level of a dibit: 01 = +1800 Hz, 00 = +600, 10 = -600, 11 = -1800. */
static double level(uint8_t d)
{
    switch (d & 3u)
    {
        case 1:  return 1.0;
        case 0:  return 1.0 / 3.0;
        case 2:  return -1.0 / 3.0;
        default: return -1.0;
    }
}

void p25_gen_defaults(p25_gen_opts_t *o)
{
    o->outer = 6000.0f;
    o->dc = 0.15f;
    o->lead = 1000;
    o->noise = 0;
    o->seed = 1;
}

size_t p25_gen_c4fm(const uint8_t bits[P25_FRAME_BITS], double sym_phase,
                    bool invert, const p25_gen_opts_t *o, int16_t *dst,
                    size_t cap)
{
    rrc_taps();

    const size_t n = (size_t)o->lead + P25_FRAME_SYMBOLS * P25_GEN_SPS +
                     SPAN * P25_GEN_SPS + 1;
    if (n > cap)
        return 0;

    /* double accumulator: 201 taps per symbol, no need to be clever */
    static double base[P25_GEN_MAX_SAMPLES];
    memset(base, 0, n * sizeof(double));

    const double pol = invert ? -1.0 : 1.0;
    const double amp = (double)o->outer * pol;

    for (int k = 0; k < P25_FRAME_SYMBOLS; k++)
    {
        uint8_t d = (uint8_t)((bits[2 * k] << 1) | bits[2 * k + 1]);
        double t0 = (double)o->lead + sym_phase + (double)k * P25_GEN_SPS;
        for (int j = 0; j < TAPS; j++)
        {
            double t = t0 + (double)(j - SPAN * P25_GEN_SPS);
            long idx = lround(t);
            if (idx >= 0 && idx < (long)n)
                base[(size_t)idx] += amp * level(d) * rrc[j];
        }
    }

    uint32_t s = o->seed;
    for (size_t i = 0; i < n; i++)
    {
        double v = base[i] + (double)o->dc * amp;
        if (o->noise > 0)
        {
            s = s * 1664525u + 1013904223u;
            v += (double)o->noise *
                 (((double)((s >> 16) & 0x7FFFu) / 32767.0) * 2.0 - 1.0);
        }
        if (v > 32767.0)
            v = 32767.0;
        if (v < -32768.0)
            v = -32768.0;
        dst[i] = (int16_t)lround(v);
    }
    return n;
}

/* ---- frame builders ---------------------------------------------------- */

void p25_gen_filler(uint8_t bits[P25_FRAME_BITS], uint32_t seed)
{
    uint32_t s = seed | 1u;
    for (int i = 0; i < P25_FRAME_BITS; i++)
    {
        s = s * 1664525u + 1013904223u;
        bits[i] = (uint8_t)((s >> 16) & 1u);
    }
}

void p25_gen_sync(uint8_t bits[P25_FRAME_BITS])
{
    for (int i = 0; i < P25_SYNC_BITS; i++)
        bits[i] = (uint8_t)((P25_SYNC_WORD >> (P25_SYNC_BITS - 1 - i)) & 1u);
}

void p25_gen_status(uint8_t bits[P25_FRAME_BITS], uint32_t seed)
{
    uint32_t s = seed | 1u;
    for (int i = 0; i < 2 * P25_STATUS_SYMBOLS; i++)
    {
        s = s * 1664525u + 1013904223u;
        bits[p25_status_bits[i]] = (uint8_t)((s >> 16) & 1u);
    }
}

bool p25_gen_nid(uint8_t bits[P25_FRAME_BITS], uint16_t nac, enum p25Duid duid)
{
    int parity;
    switch (duid)
    {
        case P25_DUID_LDU1:
        case P25_DUID_LDU2:
            parity = 1;
            break;
        case P25_DUID_HDU:
        case P25_DUID_TDU:
        case P25_DUID_TSBK:
        case P25_DUID_PDU:
        case P25_DUID_TDU15:
            parity = 0;
            break;
        default:
            return false;
    }

    uint16_t info = (uint16_t)(((nac & 0xFFFu) << 4) | ((uint8_t)duid & 0xFu));
    uint64_t cw = p25Fec_bchEncode(info);          /* bit 62 = first on air */
    uint64_t nid = (cw << 1) | (uint64_t)parity;   /* 64 bits, MSB first    */

    for (int i = 0; i < P25_NID_BITS; i++)
        bits[p25_imbe_nid_bits[i]] =
            (uint8_t)((nid >> (P25_NID_BITS - 1 - i)) & 1u);
    return true;
}

void p25_gen_imbe(const uint8_t params[P25_IMBE_BYTES],
                  uint8_t cw[P25_IMBE_BITS])
{
    /* Unpack the 88 bits: four 12-bit words, three 11-bit, seven raw. */
    uint32_t u[8];
    int p = 0;
    for (int i = 0; i < 4; i++)
    {
        u[i] = 0;
        for (int b = 0; b < 12; b++)
        {
            u[i] = (u[i] << 1) |
                   ((uint32_t)(params[p >> 3] >> (7 - (p & 7))) & 1u);
            p++;
        }
    }
    for (int i = 4; i <= 6; i++)
    {
        u[i] = 0;
        for (int b = 0; b < 11; b++)
        {
            u[i] = (u[i] << 1) |
                   ((uint32_t)(params[p >> 3] >> (7 - (p & 7))) & 1u);
            p++;
        }
    }
    u[7] = 0;
    for (int b = 0; b < 7; b++)
    {
        u[7] = (u[7] << 1) |
               ((uint32_t)(params[p >> 3] >> (7 - (p & 7))) & 1u);
        p++;
    }

    /* Four Golay words and three Hamming words, scrambled by the PN sequence
     * the first Golay word seeds (TIA-102.BABA-A, see decodeImbe()). */
    uint32_t w[8];
    w[0] = p25Fec_golayEncode(u[0]);
    uint32_t pn = u[0] << 4;

    for (int i = 1; i <= 3; i++)
    {
        uint32_t m = 0;
        for (int b = 22; b >= 0; b--)
        {
            pn = (173u * pn + 13849u) & 0xFFFFu;
            if (pn & 0x8000u)
                m |= 1u << b;
        }
        w[i] = p25Fec_golayEncode(u[i]) ^ m;
    }
    for (int i = 4; i <= 6; i++)
    {
        uint32_t m = 0;
        for (int b = 14; b >= 0; b--)
        {
            pn = (173u * pn + 13849u) & 0xFFFFu;
            if (pn & 0x8000u)
                m |= 1u << b;
        }
        w[i] = (uint32_t)p25Fec_hamEncode((uint16_t)u[i]) ^ m;
    }

    for (int i = 0; i < 23; i++)
        cw[i] = (uint8_t)((w[0] >> (22 - i)) & 1u);
    for (int i = 0; i < 23; i++)
        cw[23 + i] = (uint8_t)((w[1] >> (22 - i)) & 1u);
    for (int i = 0; i < 23; i++)
        cw[46 + i] = (uint8_t)((w[2] >> (22 - i)) & 1u);
    for (int i = 0; i < 23; i++)
        cw[69 + i] = (uint8_t)((w[3] >> (22 - i)) & 1u);
    for (int i = 0; i < 15; i++)
        cw[92 + i] = (uint8_t)((w[4] >> (14 - i)) & 1u);
    for (int i = 0; i < 15; i++)
        cw[107 + i] = (uint8_t)((w[5] >> (14 - i)) & 1u);
    for (int i = 0; i < 15; i++)
        cw[122 + i] = (uint8_t)((w[6] >> (14 - i)) & 1u);
    for (int i = 0; i < 7; i++)
        cw[137 + i] = (uint8_t)((u[7] >> (6 - i)) & 1u);
}

void p25_gen_lc(const uint8_t lc[P25_RX_LC_BYTES], uint8_t hb[12])
{
    for (int k = 0; k < 3; k++)
    {
        const uint8_t *b = &lc[3 * k];
        uint8_t *h = &hb[4 * k];
        h[0] = (uint8_t)(b[0] >> 2);
        h[1] = (uint8_t)(((b[0] & 0x3u) << 4) | (b[1] >> 4));
        h[2] = (uint8_t)(((b[1] & 0xFu) << 2) | (b[2] >> 6));
        h[3] = (uint8_t)(b[2] & 0x3Fu);
    }
}

static void put_voice(uint8_t bits[P25_FRAME_BITS], int n,
                      const uint8_t cw[P25_IMBE_BITS])
{
    for (int i = 0; i < P25_IMBE_BITS; i++)
        bits[p25_voice_bits[n][i]] = cw[i];
}

bool p25_gen_ldu(uint8_t bits[P25_FRAME_BITS], uint16_t nac, enum p25Duid duid,
                 const uint8_t lc[P25_RX_LC_BYTES],
                 const uint8_t voice[P25_IMBE_PER_LDU][P25_IMBE_BYTES])
{
    if (duid != P25_DUID_LDU1 && duid != P25_DUID_LDU2)
        return false;

    p25_gen_filler(bits, 0x1234u + (uint32_t)duid);
    p25_gen_sync(bits);
    p25_gen_status(bits, 0x5678u);
    if (!p25_gen_nid(bits, nac, duid))
        return false;

    for (int n = 0; n < P25_IMBE_PER_LDU; n++)
    {
        uint8_t cw[P25_IMBE_BITS];
        p25_gen_imbe(voice[n], cw);
        put_voice(bits, n, cw);
    }

    if (duid == P25_DUID_LDU1)
    {
        uint8_t info[12], hb[P25_LC_HEXBITS];
        p25_gen_lc(lc, info);
        p25Fec_rsEncode(info, 12, hb, P25_LC_HEXBITS);
        for (int i = 0; i < P25_LC_HEXBITS; i++)
        {
            uint16_t w = p25Fec_ham10Encode(hb[i]);
            for (int j = 0; j < 10; j++)
                bits[p25_ldu_ls_bits[10 * i + j]] =
                    (uint8_t)((w >> (9 - j)) & 1u);
        }
    }
    return true;
}

void p25_gen_crc(uint8_t blk[P25_TSBK_BYTES])
{
    const uint32_t poly = (1u << 12) | (1u << 5) | 1u;
    uint32_t crc = 0;

    /* The first ten bytes, then sixteen zero bits: the remainder of the
     * message times x^16, which is what the receiver's LFSR reduces. */
    for (int i = 0; i < P25_TSBK_BYTES - 2; i++)
        for (int j = 0; j < 8; j++)
        {
            crc = ((crc << 1) | ((blk[i] >> (7 - j)) & 1u)) & 0x1FFFFu;
            if (crc & 0x10000u)
                crc = (crc & 0xFFFFu) ^ poly;
        }
    for (int j = 0; j < 16; j++)
    {
        crc = (crc << 1) & 0x1FFFFu;
        if (crc & 0x10000u)
            crc = (crc & 0xFFFFu) ^ poly;
    }

    /* p25Fec_crc16() over the whole block returns 0 when the remainder of the
     * twelve bytes is 0xFFFF, so the appended value is the complement. */
    uint16_t app = (uint16_t)((crc ^ 0xFFFFu) & 0xFFFFu);
    blk[P25_TSBK_BYTES - 2] = (uint8_t)(app >> 8);
    blk[P25_TSBK_BYTES - 1] = (uint8_t)(app & 0xFFu);
}

bool p25_gen_tsbk(uint8_t bits[P25_FRAME_BITS], uint16_t nac,
                  uint8_t blk[3][P25_TSBK_BYTES], bool fix_crc)
{
    p25_gen_filler(bits, 0x9ABCu);
    p25_gen_sync(bits);
    p25_gen_status(bits, 0xDEF0u);
    if (!p25_gen_nid(bits, nac, P25_DUID_TSBK))
        return false;

    for (int b = 0; b < 3; b++)
    {
        uint8_t air[P25_TSBK_BITS];
        if (fix_crc)
            p25_gen_crc(blk[b]);
        p25Fec_trellisEncode(blk[b], air);

        /* The slot the receiver reads: 101 symbols from symbol 57 + 101 b,
         * less the status symbols. */
        int n = 0;
        for (int s = 0; s < 101 && n < P25_TSBK_BITS; s++)
        {
            int sym = 57 + 101 * b + s;
            if (sym >= P25_FRAME_SYMBOLS)
                break;
            if ((sym % 36) == 35)
                continue;
            bits[2 * sym] = air[n++];
            if (n < P25_TSBK_BITS)
                bits[2 * sym + 1] = air[n++];
        }
        if (n < P25_TSBK_BITS)
            return false;
    }
    return true;
}

void p25_gen_flip(uint8_t bits[P25_FRAME_BITS], const uint16_t *pos, int n)
{
    for (int i = 0; i < n; i++)
        bits[pos[i]] ^= 1u;
}

void p25_gen_unpack(const uint8_t bytes[P25_FRAME_BITS / 8],
                    uint8_t bits[P25_FRAME_BITS])
{
    for (int i = 0; i < P25_FRAME_BITS; i++)
        bits[i] = (uint8_t)((bytes[i >> 3] >> (7 - (i & 7))) & 1u);
}

/* One real LDU1, captured from samples/P25-C4FM-VC_AF.wav and sliced by the
 * OpenRTX host prototype: sync at symbol 24747, NAC 0x293, talkgroup 1, source
 * 1, nine IMBE codewords with no corrected bit.  From
 * OpenRTX tests/unit/p25_frame_bits.h (GPL-3.0-or-later). */
const uint8_t p25_gen_real_ldu1[P25_FRAME_BITS / 8] =
{
    0x55, 0x75, 0xF5, 0xFF, 0x77, 0xFF, 0x29, 0x35, 0x54, 0x7B, 0xCB, 0x19,
    0x4D, 0x0D, 0xDB, 0x10, 0xBA, 0x14, 0xDE, 0x2E, 0x82, 0x69, 0x36, 0x3D,
    0x98, 0x1F, 0x98, 0xF8, 0x8E, 0xC6, 0x2B, 0x80, 0x11, 0xB1, 0x0B, 0xA0,
    0x5D, 0xE2, 0xE8, 0x26, 0x93, 0x63, 0xD9, 0x81, 0xF8, 0x6F, 0x88, 0xEC,
    0x62, 0xB8, 0x01, 0x80, 0x00, 0x00, 0x00, 0x00, 0x06, 0xC4, 0x2E, 0x85,
    0xDE, 0x2E, 0x80, 0x9A, 0x4D, 0x8F, 0x66, 0x07, 0xE6, 0xF8, 0x8E, 0xC4,
    0x8A, 0xE0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x1C, 0x6C, 0x10, 0xBA, 0x17,
    0x78, 0xBA, 0x09, 0xA4, 0xD8, 0xF4, 0x98, 0x1F, 0x9B, 0xE2, 0x3B, 0x18,
    0xAE, 0x00, 0x60, 0x00, 0x00, 0x00, 0x00, 0x71, 0xB1, 0x0B, 0xA1, 0x74,
    0xE2, 0xE8, 0x26, 0x93, 0x63, 0xD9, 0x81, 0xF9, 0xBC, 0x88, 0xEC, 0x62,
    0xB8, 0x01, 0x2D, 0xE5, 0xD5, 0x48, 0xAD, 0xE6, 0xC4, 0x2E, 0x85, 0xDE,
    0x2E, 0x82, 0x68, 0x4D, 0x8F, 0x66, 0x07, 0xE6, 0xF8, 0x8E, 0xC6, 0x28,
    0xE0, 0x06, 0xA1, 0x41, 0xC2, 0xD2, 0xBA, 0x6C, 0x40, 0xBA, 0x17, 0x78,
    0xBA, 0x09, 0xA4, 0xD8, 0xF6, 0x60, 0x1F, 0x9B, 0xE2, 0x3B, 0x18, 0xAE,
    0x00, 0x44, 0xC8, 0xFB, 0x02, 0x35, 0xA5, 0xB1, 0x0B, 0xA1, 0x77, 0x88,
    0xE8, 0x26, 0x93, 0x63, 0xD9, 0x81, 0xF9, 0xBE, 0x20, 0xEC, 0x62, 0xB8,
    0x01, 0xA0, 0x8F, 0x22, 0x2F, 0xD8, 0xC4, 0x2E, 0x85, 0xDE, 0x2E, 0x82,
    0x69, 0x36, 0x3C, 0x66, 0x07, 0xE6, 0xF8, 0x8E, 0xC6, 0x2B, 0x80, 0x10,
};
