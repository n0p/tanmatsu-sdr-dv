/*
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file p25_gen.h
 * @brief Host-side P25 Phase 1 transmitter: frame builders and a C4FM
 * modulator, for the component's tests.
 *
 * Nothing here is part of the receiver: the tests use it to synthesize the
 * signal a radio would hand to p25_rx_process_*(), the way the OpenRTX host
 * prototype does (tests/host/p25_phy_host and tests/unit/p25_phy.cpp).
 */

#ifndef P25_GEN_H
#define P25_GEN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "P25Defs.h"
#include "p25_rx.h"
#include "P25Fec.h"

/** 48 kHz / 4800 symbol/s. */
#define P25_GEN_SPS 10

/** Enough for the longest buffer the tests build. */
#define P25_GEN_MAX_SAMPLES (2000 + P25_FRAME_SYMBOLS * P25_GEN_SPS + 400)

typedef struct
{
    float outer;    /**< Outer level of the eye, int16 units (6000)      */
    float dc;       /**< Residual carrier, fraction of the outer level   */
    int lead;       /**< Silence before the first symbol, samples       */
    int noise;      /**< Peak of the uniform noise added, int16 units   */
    uint32_t seed;  /**< Noise generator state                          */
} p25_gen_opts_t;

/** The defaults of the reference capture: 6000 outer, 15 % carrier, no noise. */
void p25_gen_defaults(p25_gen_opts_t *o);

/**
 * Modulate one frame.
 *
 * @param bits: 1728 bits, two per symbol, MSB of the dibit first.
 * @param sym_phase: sub-sample position of the first symbol, in samples.
 * @param invert: flip the discriminator polarity.
 * @param o: levels and impairments.
 * @param dst: destination, at least P25_GEN_MAX_SAMPLES long.
 * @param cap: capacity of dst.
 * @return the number of samples written, 0 if dst is too small.
 */
size_t p25_gen_c4fm(const uint8_t bits[P25_FRAME_BITS], double sym_phase,
                    bool invert, const p25_gen_opts_t *o, int16_t *dst,
                    size_t cap);

/* ---- frame builders ---------------------------------------------------- */

/** Fill the 48-bit frame sync (bits 0..47) from P25_SYNC_WORD. */
void p25_gen_sync(uint8_t bits[P25_FRAME_BITS]);

/**
 * Build the NID at its place in the frame: NAC, DUID, BCH(63,16) and the
 * per-DUID parity bit.
 *
 * @return false if the DUID has no defined parity (the builder refuses).
 */
bool p25_gen_nid(uint8_t bits[P25_FRAME_BITS], uint16_t nac, enum p25Duid duid);

/** Fill the frame with a pseudo-random pattern, to prove nothing reads it. */
void p25_gen_filler(uint8_t bits[P25_FRAME_BITS], uint32_t seed);

/** Fill the 24 status symbols (one every 36 symbols) with a pattern. */
void p25_gen_status(uint8_t bits[P25_FRAME_BITS], uint32_t seed);

/** Encode 88 IMBE parameter bits into the 144 bits of one voice codeword. */
void p25_gen_imbe(const uint8_t params[P25_IMBE_BYTES],
                  uint8_t cw[P25_IMBE_BITS]);

/** Encode nine link control bytes into the twelve RS(24,12) information
 *  symbols. */
void p25_gen_lc(const uint8_t lc[P25_RX_LC_BYTES], uint8_t hb[12]);

/**
 * Build a complete LDU1 or LDU2: sync, NID, nine IMBE codewords and, for an
 * LDU1, the link control.  Bits outside those fields are left as filler.
 *
 * @param voice: nine 88-bit frames, already packed (p25_gen_imbe applies).
 */
bool p25_gen_ldu(uint8_t bits[P25_FRAME_BITS], uint16_t nac, enum p25Duid duid,
                 const uint8_t lc[P25_RX_LC_BYTES],
                 const uint8_t voice[P25_IMBE_PER_LDU][P25_IMBE_BYTES]);

/**
 * Build a TSBK frame: sync, NID and three 196-bit trellis blocks.
 *
 * @param blk: twelve bytes per block, the last two of them the CRC.
 * @param fix_crc: compute and append the CRC of each block; false sends the
 *                 bytes as they are, stale CRC included (the bad-CRC test).
 */
bool p25_gen_tsbk(uint8_t bits[P25_FRAME_BITS], uint16_t nac,
                  uint8_t blk[3][P25_TSBK_BYTES], bool fix_crc);

/** Compute the CRC-16 of a block and append it so that p25Fec_crc16() is 0. */
void p25_gen_crc(uint8_t blk[P25_TSBK_BYTES]);

/** Flip @p n frame bits at the given positions. */
void p25_gen_flip(uint8_t bits[P25_FRAME_BITS], const uint16_t *pos, int n);

/** One real LDU1 captured off the air (OpenRTX tests/unit/p25_frame_bits.h). */
extern const uint8_t p25_gen_real_ldu1[P25_FRAME_BITS / 8];

/** Unpack 216 bytes, MSB first, into 1728 bits. */
void p25_gen_unpack(const uint8_t bytes[P25_FRAME_BITS / 8],
                    uint8_t bits[P25_FRAME_BITS]);

#endif /* P25_GEN_H */
