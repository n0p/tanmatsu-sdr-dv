/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file p25_internal.h
 * @brief Receiver state and the private PHY entry points.
 *
 * P25Phy.c of OpenRTX keeps its demodulator state in a file-static struct
 * plus three file-static buffers.  Here that state is a member of the single
 * allocation p25_rx_create() makes, so a receiver is an object: two of them
 * can coexist and the caller decides where the 38 kB live (internal RAM or
 * PSRAM, through p25_rx_config_t::alloc).
 */

#ifndef P25_INTERNAL_H
#define P25_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "p25_rx.h"
#include "P25Fec.h"

/* ---- demodulator geometry (unchanged from OpenRTX P25Phy.c) ------------- */

/** Matched filter: RRC, alpha 0.2, 8 symbols either side, 10 samples/symbol. */
#define P25_MF_TAPS 81
#define P25_MF_CENTER 40

/** The radio hands over 48 kHz; the symbol clock runs at 5 samples/symbol. */
#define P25_DECIM 2
#define P25_SPS 5.0f
#define P25_DECIM_RATE 24000

/** A frame this recent keeps the synchronisation indicator on. */
#define P25_SYNC_HOLD_MS 300

/**
 * Ring of matched-filter output at 24 kHz (5 samples per symbol).  It holds
 * more than one frame, so a frame that does not start where the grid
 * predicted it is still in the ring when the search comes back for it.
 * A power of two on purpose: the index wraps with a mask instead of a 64-bit
 * modulo, which on the M33 is a libgcc division the interpolator paid four
 * times per symbol.
 */
#define P25_RING_LEN 16384u
#define P25_RING_MASK (P25_RING_LEN - 1u)

/**
 * The matched filter of a full-scale signal peaks around 1.6 times the sample
 * scale, so the ring keeps half of it in an int16 without clipping: half the
 * size for the same window, and the quantisation step is 1/16000 of a level,
 * far below the eye.
 */
#define P25_RING_SCALE 0.5f

struct p25_rx
{
    /* Matched filter at 48 kHz: touched once per input sample */
    float inHist[2 * P25_MF_TAPS]; /**< Input samples, written twice: no wrap */
    unsigned inPos;                /**< Write position in inHist            */
    int decim;                     /**< Decimation phase                    */

    /* Frame search */
    long ringCount;                /**< Samples written since the reset     */
    long search;                   /**< Ring index to try next              */
    long rescan;                   /**< Where to restart when the grid fails*/
    long lastFineAt;               /**< Sample of the sync of the last frame */
    long lastFrameAt;              /**< Sample count of the last frame      */
    bool haveGrid;                 /**< A frame decoded, the next is known  */
    int8_t syncPat[P25_SYNC_SYMBOLS]; /**< The sync as +-1                  */

    /* Configuration */
    p25_rx_frame_cb handler;       /**< Frame callback                      */
    void *user;                    /**< Opaque pointer for the callback     */
    void (*free_fn)(void *);       /**< Pair of the allocator used by create*/

    /* Results */
    p25_rx_status_t st;            /**< Counters and last-frame fields      */

    /* Buffers.  The OpenRTX build puts these in PSRAM through a linker
     * section.  The ring (32 kB) is its own block when the caller hands in a
     * ring allocator, so the rest (inHist above all, read 81 times a sample)
     * can stay in fast internal RAM; otherwise it follows the instance in the
     * same allocation. */
    int16_t *ring;                 /**< Matched-filter output at 24 kHz     */
    void (*ring_free)(void *);     /**< NULL: the ring is part of the instance */
    uint8_t bits[P25_FRAME_BITS];  /**< The frame being decoded, bit/byte   */
    float symBuf[P25_FRAME_SYMBOLS]; /**< Symbols of one sliced frame       */
};

/** Bind the sync pattern and zero everything (p25_rx_reset calls this). */
void p25_phy_init(struct p25_rx *rx);

/** Zero the demodulator state and every counter, keeping the callback. */
void p25_phy_reset(struct p25_rx *rx);

/** Feed int16-domain discriminator audio (full scale 32768). */
void p25_phy_push_s16(struct p25_rx *rx, const int16_t *samples, size_t count);

/** Feed float discriminator audio in the int16 domain (1.0 = 32768). */
void p25_phy_push_f32(struct p25_rx *rx, const float *samples, size_t count);

#endif /* P25_INTERNAL_H */
