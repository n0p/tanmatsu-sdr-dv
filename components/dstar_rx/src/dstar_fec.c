/*
 * D-STAR radio header coding, see dstar_fec.h and JARL STD-7 Ap1/Ap2.
 *
 * Ported from OpenRTX branch c62/mega,
 * openrtx/src/protocols/DSTAR/DStarFec.c.  The algorithms are unchanged; the
 * per-call work buffers were reduced so the decoder fits a small task stack:
 * the 660-bit interleaver map, the scrambled soft-bit copy and the PN bit
 * array are generated on the fly, and only the Viterbi path memory lives in
 * the receiver instance.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Chain, in the order STD-7 defines it:
 *
 *   41 bytes -> 328 bits (LSB first) -> +2 zero flush bits = 330
 *     -> rate 1/2, K=3 convolutional code (g1 = 7 = b^d1^d2, g0 = 5 = b^d2)
 *     -> 660 coded bits into a 24-column matrix, read column-major
 *     -> XOR with the PN sequence S(x) = x^7 + x^4 + 1, all-ones seed
 */

#include "dstar_fec.h"

#include <string.h>

const uint8_t dstarEndPattern[DSTAR_END_BYTES] = {0x55, 0x55, 0x55, 0x55,
                                                  0xC8, 0x7A};

/* PN bits 0..23 packed LSB first: 0x70, 0x4F, 0x93. */
const uint8_t dstarSlowScrambler[3] = {0x70, 0x4F, 0x93};

/* Null voice frame of an idle D-STAR transmitter (MMDVM/mbelib air order). */
const uint8_t dstarNullVoice[DSTAR_VOICE_BYTES] = {
    0x9E, 0x8D, 0x32, 0x88, 0x26, 0x1A, 0x3F, 0x61, 0xE8};

/* ------------------------------------------------------------------ CRC --- */

uint16_t dstar_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408)
                            : (uint16_t)(crc >> 1);
    }
    return (uint16_t)(crc ^ 0xFFFF);
}

/* --------------------------------------------------------------- header --- */

static void putField(uint8_t *dst, const char *src, size_t width)
{
    for (size_t i = 0; i < width; i++) {
        char c = src[i];
        if (c == '\0') {
            for (; i < width; i++)
                dst[i] = ' ';
            return;
        }
        if (c >= 'a' && c <= 'z')
            c = (char)(c - 'a' + 'A');
        dst[i] = (uint8_t)c;
    }
}

static void getField(const uint8_t *src, char *dst, size_t width)
{
    size_t n = width;

    while (n > 0 && (src[n - 1] == ' ' || src[n - 1] == '\0'))
        n--;
    for (size_t i = 0; i < n; i++) {
        uint8_t c = src[i];
        dst[i] = (c >= 32 && c < 127) ? (char)c : '?';
    }
    dst[n] = '\0';
}

void dstar_header_pack(const struct dstar_header *hdr,
                       uint8_t out[DSTAR_HEADER_BYTES])
{
    memset(out, 0, DSTAR_HEADER_BYTES);
    out[DSTAR_HDR_FLAGS + 0] = hdr->flags[0];
    out[DSTAR_HDR_FLAGS + 1] = hdr->flags[1];
    out[DSTAR_HDR_FLAGS + 2] = hdr->flags[2];
    putField(out + DSTAR_HDR_RPT2, hdr->rpt2, DSTAR_CALL_LEN);
    putField(out + DSTAR_HDR_RPT1, hdr->rpt1, DSTAR_CALL_LEN);
    putField(out + DSTAR_HDR_UR, hdr->ur, DSTAR_CALL_LEN);
    putField(out + DSTAR_HDR_MY, hdr->my, DSTAR_CALL_LEN);
    putField(out + DSTAR_HDR_SFX, hdr->sfx, DSTAR_SUFFIX_LEN);

    uint16_t crc = dstar_crc16(out, DSTAR_HDR_CRC);
    out[DSTAR_HDR_CRC] = (uint8_t)(crc & 0xFF);
    out[DSTAR_HDR_CRC + 1] = (uint8_t)(crc >> 8);
}

void dstar_header_unpack(const uint8_t in[DSTAR_HEADER_BYTES],
                         struct dstar_header *hdr)
{
    hdr->flags[0] = in[DSTAR_HDR_FLAGS + 0];
    hdr->flags[1] = in[DSTAR_HDR_FLAGS + 1];
    hdr->flags[2] = in[DSTAR_HDR_FLAGS + 2];
    getField(in + DSTAR_HDR_RPT2, hdr->rpt2, DSTAR_CALL_LEN);
    getField(in + DSTAR_HDR_RPT1, hdr->rpt1, DSTAR_CALL_LEN);
    getField(in + DSTAR_HDR_UR, hdr->ur, DSTAR_CALL_LEN);
    getField(in + DSTAR_HDR_MY, hdr->my, DSTAR_CALL_LEN);
    getField(in + DSTAR_HDR_SFX, hdr->sfx, DSTAR_SUFFIX_LEN);
    hdr->crcOk = dstar_header_check(in);
    hdr->viterbi = 0;
}

bool dstar_header_check(const uint8_t in[DSTAR_HEADER_BYTES])
{
    uint16_t crc = dstar_crc16(in, DSTAR_HDR_CRC);
    uint16_t got = (uint16_t)(in[DSTAR_HDR_CRC] |
                              ((uint16_t)in[DSTAR_HDR_CRC + 1] << 8));
    return crc == got;
}

/* ---------------------------------------------------------- scrambler --- */

void dstar_pn_bits(uint8_t *out, size_t len)
{
    uint8_t s = 0x7F;

    for (size_t i = 0; i < len; i++) {
        uint8_t fb = (uint8_t)(((s >> 3) ^ (s >> 6)) & 1u);
        out[i] = fb;
        s = (uint8_t)(((s << 1) | fb) & 0x7F);
    }
}

/* Packed PN sequence, 660 bits, LSB first per byte. */
#define PN_BYTES ((DSTAR_CODED_BITS + 7) / 8)

static void pnPack(uint8_t pn[PN_BYTES])
{
    memset(pn, 0, PN_BYTES);

    uint8_t s = 0x7F;
    for (int i = 0; i < DSTAR_CODED_BITS; i++) {
        uint8_t fb = (uint8_t)(((s >> 3) ^ (s >> 6)) & 1u);
        pn[i >> 3] = (uint8_t)(pn[i >> 3] | (uint8_t)(fb << (i & 7)));
        s = (uint8_t)(((s << 1) | fb) & 0x7F);
    }
}

static inline uint8_t pnBit(const uint8_t pn[PN_BYTES], uint16_t k)
{
    return (uint8_t)((pn[k >> 3] >> (k & 7)) & 1u);
}

/* -------------------------------------------------------------- coder --- */

/*
 * The 24-column interleaver (STD-7 Ap2.2).  Stepping nextSlot() from 0 gives,
 * for the j-th bit on air, the position of that bit in the coded (convolution
 * output) order: air bit j carries coded bit slot_j.  The port had it the
 * other way round (coded bit j sent at air position slot_j) in both the
 * encoder and the decoder, so its own round trip worked and no header from a
 * real radio ever passed the CRC.  Checked on a header an MMDVM hotspot sent
 * (test_dstar_rx.c, testAirHeader).
 */
static inline uint16_t nextSlot(uint16_t k)
{
    k = (uint16_t)(k + 24);
    if (k >= 672)
        k = (uint16_t)(k - 671);
    else if (k >= 660)
        k = (uint16_t)(k - 647);
    return k;
}

void dstar_header_encode(const uint8_t hdr[DSTAR_HEADER_BYTES],
                         uint8_t bits[DSTAR_CODED_BITS])
{
    uint8_t pn[PN_BYTES];

    pnPack(pn);

    uint8_t coded[DSTAR_CODED_BITS];
    uint8_t d1 = 0;
    uint8_t d2 = 0;

    for (uint16_t i = 0; i < DSTAR_HEADER_INFO_BITS + 2; i++) {
        uint8_t b = (i < DSTAR_HEADER_INFO_BITS)
                        ? (uint8_t)((hdr[i >> 3] >> (i & 7)) & 1u)
                        : 0u;
        coded[2 * i] = (uint8_t)(b ^ d1 ^ d2); /* generator 7 */
        coded[2 * i + 1] = (uint8_t)(b ^ d2);  /* generator 5 */
        d2 = d1;
        d1 = b;
    }

    uint16_t k = 0;
    for (uint16_t j = 0; j < DSTAR_CODED_BITS; j++) {
        bits[j] = (uint8_t)(coded[k] ^ pnBit(pn, j));
        k = nextSlot(k);
    }
}

void dstar_fec_init(struct dstar_fec *fec)
{
    memset(fec->path, 0, sizeof(fec->path));
}

bool dstar_header_decode(struct dstar_fec *fec,
                         const int8_t soft[DSTAR_CODED_BITS],
                         struct dstar_header *hdr)
{
    uint8_t pn[PN_BYTES];
    uint8_t out[DSTAR_HEADER_INFO_BITS + 2];
    uint8_t byte[DSTAR_HEADER_BYTES];
    int32_t metric[4];
    int32_t next[4];

    pnPack(pn);

    /* Descramble on air positions, then put each bit at its coded position. */
    int8_t coded[DSTAR_CODED_BITS];
    {
        uint16_t slot = 0;
        for (uint16_t j = 0; j < DSTAR_CODED_BITS; j++) {
            int8_t v = soft[j];
            if (pnBit(pn, j))
                v = (int8_t)(-v);
            coded[slot] = v;
            slot = nextSlot(slot);
        }
    }

    metric[0] = 0;
    metric[1] = -1000000;
    metric[2] = -1000000;
    metric[3] = -1000000;

    for (int i = 0; i < DSTAR_HEADER_INFO_BITS + 2; i++) {
        int32_t a = coded[2 * i];
        int32_t b = coded[2 * i + 1];

        next[0] = next[1] = next[2] = next[3] = -1000000;

        for (int s = 0; s < 4; s++) {
            int d1 = s & 1;
            int d2 = (s >> 1) & 1;
            for (int bit = 0; bit < 2; bit++) {
                int g1 = bit ^ d1 ^ d2;
                int g0 = bit ^ d2;
                int32_t v = metric[s] + (g1 ? a : -a) + (g0 ? b : -b);
                int ns = bit | (d1 << 1);
                if (v > next[ns]) {
                    next[ns] = v;
                    fec->path[i][ns] = (uint8_t)s;
                }
            }
        }
        for (int s = 0; s < 4; s++)
            metric[s] = next[s];
    }

    /* The flush bits put the coder back in state 0, so trace back from there. */
    int s = 0;
    for (int i = DSTAR_HEADER_INFO_BITS + 1; i >= 0; i--) {
        out[i] = (uint8_t)(s & 1);
        s = fec->path[i][s];
    }

    memset(byte, 0, sizeof(byte));
    for (int i = 0; i < DSTAR_HEADER_INFO_BITS; i++)
        byte[i >> 3] = (uint8_t)(byte[i >> 3] |
                                 (uint8_t)(out[i] << (i & 7)));

    /* Count channel bits the decoder had to flip, as a quality hint. */
    int errs = 0;
    {
        uint8_t d1 = 0;
        uint8_t d2 = 0;
        for (int i = 0; i < DSTAR_HEADER_INFO_BITS + 2; i++) {
            int32_t a = coded[2 * i];
            int32_t b = coded[2 * i + 1];

            uint8_t bit = out[i];
            int g1 = bit ^ d1 ^ d2;
            int g0 = bit ^ d2;
            if ((a > 0) != (g1 != 0))
                errs++;
            if ((b > 0) != (g0 != 0))
                errs++;
            d2 = d1;
            d1 = bit;
        }
    }

    dstar_header_unpack(byte, hdr);
    hdr->viterbi = (int16_t)errs;
    return hdr->crcOk;
}
