/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file p25_rx.c
 * @brief Public API of the P25 Phase 1 receiver: one allocation, one task.
 *
 * The demodulator, the frame decode and the FEC are the OpenRTX code
 * (P25Phy.c, P25Fec.c, P25Defs.c, P25Tables.c); this file only owns the
 * instance: the allocator pair, the callback binding and the status copy.
 */

#include "p25_internal.h"

#include <stdlib.h>
#include <string.h>

_Static_assert(P25_IMBE_PARAMS == P25_RX_IMBE_BITS, "IMBE frame size");
_Static_assert(P25_IMBE_BYTES == P25_RX_IMBE_BYTES, "IMBE frame size");
_Static_assert(P25_IMBE_PER_LDU == P25_RX_IMBE_PER_LDU, "IMBE frames per LDU");
_Static_assert(P25_TSBK_BYTES == P25_RX_TSBK_BYTES, "TSBK block size");
_Static_assert(P25_SYNC_BITS == 48, "sync word size");
_Static_assert(P25_SYNC_SYMBOLS == 24, "sync word size");
_Static_assert(P25_FRAME_BITS == 1728, "frame size");
_Static_assert(P25_FRAME_SYMBOLS == 864, "frame size");
_Static_assert(P25_SYMBOL_RATE == 4800, "symbol rate");

p25_rx_t *p25_rx_create(const p25_rx_config_t *cfg)
{
    void *(*alloc_fn)(size_t) = malloc;
    void (*free_fn)(void *) = free;

    if (cfg != NULL)
    {
        if (cfg->alloc != NULL)
            alloc_fn = cfg->alloc;
        if (cfg->free != NULL)
            free_fn = cfg->free;
    }

    /* Mixed allocator pairs are how a PSRAM allocation ends up released to the
     * internal heap: take both from the caller or neither. */
    if (cfg != NULL && ((cfg->alloc == NULL) != (cfg->free == NULL)))
        return NULL;

    const size_t ringBytes = P25_RING_LEN * sizeof(int16_t);
    const bool split = (cfg != NULL) && (cfg->ring_alloc != NULL) && (cfg->ring_free != NULL);
    p25_rx_t *rx = alloc_fn(sizeof(struct p25_rx) + (split ? 0 : ringBytes));
    if (rx == NULL)
        return NULL;

    memset(rx, 0, sizeof(*rx));
    if (split)
    {
        rx->ring = cfg->ring_alloc(ringBytes);
        if (rx->ring == NULL)
        {
            free_fn(rx);
            return NULL;
        }
        rx->ring_free = cfg->ring_free;
    }
    else
    {
        /* struct p25_rx ends with a float array: the ring that follows it is
         * aligned for int16_t. */
        rx->ring = (int16_t *)(void *)(rx + 1);
    }
    rx->handler = (cfg != NULL) ? cfg->frame_cb : NULL;
    rx->user = (cfg != NULL) ? cfg->user : NULL;
    rx->free_fn = free_fn;
    p25_phy_init(rx);

    return rx;
}

void p25_rx_destroy(p25_rx_t *rx)
{
    if (rx == NULL)
        return;

    void (*free_fn)(void *) = rx->free_fn;
    if (free_fn == NULL)
        free_fn = free;
    if (rx->ring_free != NULL)
        rx->ring_free(rx->ring);
    free_fn(rx);
}

void p25_rx_reset(p25_rx_t *rx)
{
    if (rx != NULL)
        p25_phy_reset(rx);
}

void p25_rx_process_f32(p25_rx_t *rx, const float *audio, size_t n)
{
    if (rx == NULL || audio == NULL || n == 0)
        return;

    p25_phy_push_f32(rx, audio, n);
}

void p25_rx_process_s16(p25_rx_t *rx, const int16_t *audio, size_t n)
{
    if (rx == NULL || audio == NULL || n == 0)
        return;

    p25_phy_push_s16(rx, audio, n);
}

void p25_rx_get_status(const p25_rx_t *rx, p25_rx_status_t *st)
{
    if (st == NULL)
        return;

    if (rx == NULL)
    {
        memset(st, 0, sizeof(*st));
        return;
    }

    *st = rx->st;
    /* ringCount counts the 24 kHz samples after the decimator, one every two
     * input samples. */
    st->samples = (uint64_t)rx->ringCount * (uint64_t)P25_DECIM;
    /* OpenRTX's p25Phy_synced() compares against a zeroed lastFrameAt, which
     * reads as "synced" before the first frame: require one frame first. */
    st->synced = (rx->st.frames > 0) &&
                 (rx->ringCount - rx->lastFrameAt) <
                     (long)P25_DECIM_RATE * P25_SYNC_HOLD_MS / 1000;
}

size_t p25_rx_instance_size(void)
{
    return sizeof(struct p25_rx) + P25_RING_LEN * sizeof(int16_t);
}

const char *p25_rx_version(void)
{
    return "p25_rx 1.0.0";
}
