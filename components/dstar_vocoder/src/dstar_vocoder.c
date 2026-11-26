/*
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The firmware's one AMBE 3600x2400 decoder instance. The frame path is the
 * air-bit map and Golay/PN front end of OpenRTX's DStarVocoder.c, followed by
 * the decoder core in dstar_decoder.c (a C port of mbelib-neo, GPL-2.0+).
 */

#include "dstar_vocoder.h"

#include <string.h>

#include "dmr_golay.h"
#include "dstar_decoder.h"

static dstar_decoder_t decoder;

/* Air bit i (0..71, LSB first inside each byte) belongs to bit plane
 * (value >> 5) at column (value & 31): mbelib's dstar_dW/dstar_dX. */
static const uint8_t air_map[72] = {
    0x0A, 0x16, 0x6B, 0x49, 0x2A, 0x36, 0x0B, 0x17, 0x28, 0x34, 0x09, 0x15,
    0x6A, 0x48, 0x29, 0x35, 0x68, 0x46, 0x27, 0x33, 0x08, 0x14, 0x69, 0x47,
    0x06, 0x12, 0x67, 0x45, 0x26, 0x32, 0x07, 0x13, 0x24, 0x30, 0x05, 0x11,
    0x66, 0x44, 0x25, 0x31, 0x64, 0x42, 0x23, 0x2F, 0x04, 0x10, 0x65, 0x43,
    0x02, 0x0E, 0x63, 0x41, 0x22, 0x2E, 0x03, 0x0F, 0x20, 0x2C, 0x01, 0x0D,
    0x62, 0x40, 0x21, 0x2D, 0x60, 0x6C, 0x4A, 0x2B, 0x00, 0x0C, 0x61, 0x6D,
};

static int popcount12(uint32_t x) {
    int n = 0;
    while (x != 0) {
        x &= x - 1;
        n++;
    }
    return n;
}

/* mbelib keeps the first bit of a plane slice as the most significant bit,
 * while dmr_golay23127_decode() takes the check bits at the bottom. */
static uint32_t plane_word(const uint8_t fr[4][24], int row, int first, int last) {
    uint32_t v = 0;
    for (int j = last; j >= first; j--) v = (v << 1) | (fr[row][j] & 1u);
    return v;
}

/* Map the 72 air bits to the four bit planes, undo the Golay/PN protection and
 * pack the 49 parameter bits exactly as mbelib's mbe_decodeAmbe3600x2400Frame. */
static void dstar_params(const uint8_t air[DSTAR_VOCODER_FRAME_BYTES], uint8_t params[49],
                         int* c0_errors, int* protected_errors) {
    uint8_t fr[4][24];
    int     errs = 0;

    memset(fr, 0, sizeof(fr));
    for (int i = 0; i < 72; i++) {
        uint8_t m          = air_map[i];
        fr[m >> 5][m & 31] = (uint8_t)((air[i >> 3] >> (i & 7)) & 1u);
    }

    /* c0: the parity bit is fr[0][0], the codeword fr[0][1..23]. */
    uint32_t c0_code = plane_word(fr, 0, 1, 23);
    uint16_t c0      = dmr_golay23127_decode(c0_code);
    errs             = popcount12(((c0_code >> 11) & 0xFFFu) ^ c0);

    /* Overall (24,12) parity: when the Golay word needed no correction, the
     * extra parity bit must make the 24 bits even; if not, it is wrong. */
    if (errs == 0) {
        int ones = fr[0][0] & 1;
        for (int j = 1; j < 24; j++) ones += fr[0][j] & 1;
        if ((ones & 1) != 0) {
            fr[0][0] ^= 1;
            errs++;
        }
    }
    const int c0_total = errs;

    /* c1: XOR the LCG sequence seeded with 16 * c0, bit 23 down to 1. */
    uint16_t pr = (uint16_t)(16u * c0);
    for (int j = 22; j >= 0; j--) {
        pr = (uint16_t)((173u * pr + 13849u) & 0xFFFFu);
        if ((pr >> 15) & 1u) fr[1][j] ^= 1u;
    }

    uint32_t c1_code = plane_word(fr, 1, 0, 22);
    uint16_t c1      = dmr_golay23127_decode(c1_code);
    const int c1_total = popcount12(((c1_code >> 11) & 0xFFFu) ^ c1);

    for (int i = 0; i < 12; i++) params[i] = (uint8_t)((c0 >> (11 - i)) & 1u);
    for (int i = 0; i < 12; i++) params[12 + i] = (uint8_t)((c1 >> (11 - i)) & 1u);
    for (int i = 0; i < 11; i++) params[24 + i] = (uint8_t)(fr[2][10 - i] & 1u);
    for (int i = 0; i < 14; i++) params[35 + i] = (uint8_t)(fr[3][13 - i] & 1u);

    if (c0_errors != NULL) *c0_errors = c0_total;
    if (protected_errors != NULL) *protected_errors = c1_total;
}

int dstar_vocoder_decode(const uint8_t air[DSTAR_VOCODER_FRAME_BYTES],
                         int16_t       pcm[DSTAR_VOCODER_PCM_SAMPLES]) {
    if (air == NULL || pcm == NULL) return -1;

    uint8_t params[49];
    int     c0_errors = 0, protected_errors = 0;
    dstar_params(air, params, &c0_errors, &protected_errors);
    dstar_decoder_frame(&decoder, params, c0_errors, protected_errors, pcm);
    return 0;
}

void dstar_vocoder_reset(void) {
    dstar_decoder_init(&decoder);
}

bool dstar_vocoder_available(void) {
    return true;
}

size_t dstar_vocoder_state_bytes(void) {
    return dstar_decoder_state_size();
}
