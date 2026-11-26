/*
 * dstar_rx - public API and glue for the D-STAR DV receiver.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * One allocation in dstar_rx_create(); no allocation, no locks and no ESP
 * headers anywhere in the processing path.  The PHY callbacks run in the task
 * that pushes samples, so the application callbacks must be short.
 */

#include "dstar_rx.h"

#include <stdlib.h>
#include <string.h>

#include "dstar_fec.h"
#include "dstar_phy.h"
#include "dstar_slowdata.h"

/** Conversion block for float input; keeps process_f32() stack small. */
#define F32_BLOCK 128

struct dstar_rx {
    struct dstar_phy phy;
    struct dstar_slow slow;
    dstar_rx_config_t cfg;
    struct dstar_phy_callbacks phyCb;

    uint32_t samples;
    uint32_t slowBlocks;
    uint32_t texts;
    uint32_t sentences;
    uint32_t headerCopies;
    bool headerCopyDone;
};

/* ------------------------------------------------------------ helpers --- */

static void copyHeader(const struct dstar_header *in, dstar_rx_header_t *out,
                       int syncErrors)
{
    memset(out, 0, sizeof(*out));
    out->flags[0] = in->flags[0];
    out->flags[1] = in->flags[1];
    out->flags[2] = in->flags[2];
    memcpy(out->rpt2, in->rpt2, sizeof(out->rpt2));
    memcpy(out->rpt1, in->rpt1, sizeof(out->rpt1));
    memcpy(out->ur, in->ur, sizeof(out->ur));
    memcpy(out->my, in->my, sizeof(out->my));
    memcpy(out->sfx, in->sfx, sizeof(out->sfx));
    out->crc_ok = in->crcOk;
    out->viterbi_errors = in->viterbi;
    out->sync_errors = syncErrors;
}

/* ---------------------------------------------------------- callbacks --- */

static void phyOnHeader(void *user, const struct dstar_header *hdr,
                        int syncErrors)
{
    struct dstar_rx *rx = (struct dstar_rx *)user;

    /* A new transmission: the slow-data blocks start from a fresh state. */
    dstar_slow_reset(&rx->slow);
    rx->headerCopyDone = false;

    if (rx->cfg.on_header != NULL) {
        dstar_rx_header_t out;
        copyHeader(hdr, &out, syncErrors);
        rx->cfg.on_header(rx->cfg.user, &out);
    }
}

static void emitSlow(struct dstar_rx *rx)
{
    dstar_rx_slow_t ev;

    memset(&ev, 0, sizeof(ev));
    memcpy(ev.block, rx->slow.last, sizeof(ev.block));
    ev.type = (uint8_t)(ev.block[0] & 0xF0u);
    ev.len = (uint8_t)(ev.block[0] & 0x0Fu);
    ev.block_count = rx->slow.blocks;

    const char *text = dstar_slow_text(&rx->slow);
    if (text != NULL) {
        ev.text = text;
        rx->texts++;
    }

    const char *sentence = dstar_slow_sentence(&rx->slow);
    if (sentence != NULL) {
        ev.sentence = sentence;
        rx->sentences++;
    }

    /* The repeated header is 41 bytes in 5-byte blocks.  It has no sequence
     * number, so a lost block shifts it and the CRC catches that; retry on the
     * next pass of the repeated stream. */
    if (!rx->headerCopyDone && rx->slow.hdrLen >= 41u) {
        ev.header_copy_ready = true;
        if (dstar_header_check(rx->slow.hdr)) {
            struct dstar_header copy;
            dstar_header_unpack(rx->slow.hdr, &copy);
            copyHeader(&copy, &ev.header, 0);
            ev.header_copy_crc_ok = true;
            rx->headerCopyDone = true;
            rx->headerCopies++;
        } else if (rx->slow.hdrLen >= sizeof(rx->slow.hdr)) {
            rx->slow.hdrLen = 0;
        }
    }

    if (rx->cfg.on_slow != NULL)
        rx->cfg.on_slow(rx->cfg.user, &ev);
}

static void phyOnFrameChecked(void *user, const struct dstar_phy_frame *frame)
{
    struct dstar_rx *rx = (struct dstar_rx *)user;
    bool block = false;

    if (frame->sync) {
        rx->slow.half = 0;
    } else {
        block = dstar_slow_push(&rx->slow, frame->slow);
        if (block)
            rx->slowBlocks++;
    }

    if (rx->cfg.on_frame != NULL) {
        dstar_rx_frame_t out;
        memset(&out, 0, sizeof(out));
        out.index = frame->index;
        out.sync = frame->sync;
        memcpy(out.voice, frame->voice, sizeof(out.voice));
        memcpy(out.slow, frame->slow, sizeof(out.slow));
        out.level = frame->level;
        rx->cfg.on_frame(rx->cfg.user, &out);
    }

    if (block)
        emitSlow(rx);
}

static void phyOnEot(void *user)
{
    struct dstar_rx *rx = (struct dstar_rx *)user;

    if (rx->cfg.on_eot != NULL)
        rx->cfg.on_eot(rx->cfg.user);

    dstar_slow_reset(&rx->slow);
    rx->headerCopyDone = false;
}

/* ------------------------------------------------------------ public --- */

dstar_rx_t *dstar_rx_create(const dstar_rx_config_t *cfg)
{
    dstar_rx_config_t c;

    if (cfg != NULL)
        c = *cfg;
    else
        memset(&c, 0, sizeof(c));

    /* A mismatched allocator pair is ignored in favour of the system pair. */
    if ((c.alloc == NULL) != (c.free == NULL)) {
        c.alloc = NULL;
        c.free = NULL;
    }

    void *mem = (c.alloc != NULL)
                    ? c.alloc(sizeof(struct dstar_rx), c.user)
                    : malloc(sizeof(struct dstar_rx));
    if (mem == NULL)
        return NULL;

    struct dstar_rx *rx = (struct dstar_rx *)mem;
    memset(rx, 0, sizeof(*rx));
    rx->cfg = c;

    rx->phyCb.on_header = phyOnHeader;
    rx->phyCb.on_frame = phyOnFrameChecked;
    rx->phyCb.on_eot = phyOnEot;
    rx->phyCb.user = rx;

    dstar_phy_init(&rx->phy);
    dstar_slow_reset(&rx->slow);
    rx->headerCopyDone = false;

    return rx;
}

void dstar_rx_destroy(dstar_rx_t *rx)
{
    if (rx == NULL)
        return;

    dstar_rx_free_t freeFn = rx->cfg.free;
    void *user = rx->cfg.user;

    if (freeFn != NULL)
        freeFn(rx, user);
    else
        free(rx);
}

void dstar_rx_reset(dstar_rx_t *rx)
{
    if (rx == NULL)
        return;

    dstar_phy_reset(&rx->phy);
    dstar_slow_reset(&rx->slow);
    rx->headerCopyDone = false;
    rx->samples = 0;
    rx->slowBlocks = 0;
    rx->texts = 0;
    rx->sentences = 0;
    rx->headerCopies = 0;
}

void dstar_rx_process_f32(dstar_rx_t *rx, const float *samples, size_t count)
{
    int16_t block[F32_BLOCK];

    if (rx == NULL || samples == NULL || count == 0u)
        return;

    rx->samples += (uint32_t)count;

    while (count > 0u) {
        size_t n = (count < F32_BLOCK) ? count : F32_BLOCK;

        for (size_t i = 0; i < n; i++) {
            float v = samples[i];
            /* The first test also catches NaN and -inf; the conversion below
             * would be undefined for a NaN. */
            if (!(v >= -1.0f))
                v = -1.0f;
            if (v > 1.0f)
                v = 1.0f;
            block[i] = (int16_t)(v * 32767.0f);
        }

        dstar_phy_push(&rx->phy, block, n, &rx->phyCb);
        samples += n;
        count -= n;
    }
}

void dstar_rx_process_s16(dstar_rx_t *rx, const int16_t *samples, size_t count)
{
    if (rx == NULL || samples == NULL || count == 0u)
        return;

    rx->samples += (uint32_t)count;
    dstar_phy_push(&rx->phy, samples, count, &rx->phyCb);
}

void dstar_rx_get_status(const dstar_rx_t *rx, dstar_rx_status_t *status)
{
    if (rx == NULL || status == NULL)
        return;

    memset(status, 0, sizeof(*status));
    status->state = (dstar_rx_state_t)rx->phy.state;
    status->synced = (rx->phy.state == DSTAR_PHY_DATA);
    status->polarity = rx->phy.polarity;
    status->samples = rx->samples;
    status->bits = rx->phy.totalBits;
    status->frames = rx->phy.frames;
    status->frames_this_tx = rx->phy.framesThisTx;
    status->headers = rx->phy.headers;
    status->header_crc_fail = rx->phy.headerCrcFail;
    status->resyncs = rx->phy.resyncs;
    status->eot = rx->phy.eot;
    status->slow_blocks = rx->slowBlocks;
    status->texts = rx->texts;
    status->sentences = rx->sentences;
    status->header_copies = rx->headerCopies;
    status->last_sync_errors = rx->phy.lastSyncErrors;
    status->last_level = rx->phy.lastLevel;
}

size_t dstar_rx_instance_size(void)
{
    return sizeof(struct dstar_rx);
}
