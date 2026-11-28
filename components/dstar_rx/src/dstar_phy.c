/*
 * D-STAR DV receive PHY, see dstar_phy.h.
 *
 * Ported from OpenRTX branch c62/mega,
 * openrtx/src/protocols/DSTAR/DStarPhy.c.  The demodulator, timing search,
 * sync hunt and frame state machine are unchanged; only the state storage
 * moved from file-scope objects into struct dstar_phy.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * JARL STD-7 fixes the waveform (GMSK, BT 0.5, h 0.5, 4800 bit/s, "1" is a
 * positive frequency deviation) but not the receiver:
 *
 *  - Gaussian matched filter, BT 0.5, decimated 2:1 to 24 kHz (5 samples per
 *    symbol).  The transmit pulse is Gaussian and the modulation is MSK, so
 *    the same Gaussian is the matched filter;
 *  - symbol timing in blocks of 64 symbols: 3 integer phases x 3 quarter
 *    sample offsets around the previous choice, widest eye wins;
 *  - hard bits for the sync hunt, soft values (normalised to +-96) for the
 *    header Viterbi;
 *  - a frame state machine that counts 96 bits per frame, recognises the
 *    resync word in the slow field of every 21st frame and the end pattern.
 *
 * Polarity: an inverted discriminator is detected on the first header (the
 * header is decoded in both polarities and the CRC decides).
 */

#include "dstar_phy.h"

#include <string.h>

/* Gaussian pulse, BT 0.5, 5 samples/symbol, +-2 symbols, Q15, sum 32768. */
static const int16_t gauss5[21] = {
    0, 0, 0, 0, 0, 8, 104, 760, 3158, 7421, 9866,
    7421, 3158, 760, 104, 8, 0, 0, 0, 0, 0};

#define SPS 5            /* samples per symbol at 24 kHz */
#define BLOCK_SYMBOLS 64 /* symbols per timing block */
#define FILT_TAPS 21     /* gauss5 length */

/* The bit sync is 1010...10; the 16 bits of it right before the frame sync. */
#define DSTAR_PREAMBLE16 0xAAAAu

/* Blocks over which the DC estimate settles inside a transmission (~200 ms). */
#define DC_SLOW_BLOCKS 16

/* ------------------------------------------------------------------ FIR --- */

/**
 * @brief Decimate 2:1 through the Gaussian matched filter.
 *
 * @return true and the filtered sample when a new 24 kHz sample is available.
 */
static bool decimate(struct dstar_phy *p, int16_t sample, int16_t *out)
{
    p->inRing[p->inPos] = sample;
    p->inPos = (p->inPos + 1) & 63u;
    if (p->inCount < 64u)
        p->inCount++;
    p->decPhase ^= 1u;
    if (p->decPhase != 0u || p->inCount < (unsigned)(FILT_TAPS * 2))
        return false;

    int32_t acc = 0;
    unsigned idx = p->inPos;
    for (int k = 0; k < FILT_TAPS; k++) {
        idx -= 2u;
        acc += (int32_t)gauss5[k] * p->inRing[idx & 63u];
    }
    *out = (int16_t)(acc >> 15);
    return true;
}

/* --------------------------------------------------------- interpolator --- */

/* Cubic Lagrange interpolation of y at sample (i + mu/256). */
static inline int32_t interpAt(const struct dstar_phy *p, uint32_t i, int32_t mu)
{
    int32_t y0 = p->yRing[(i - 1u) & 511u];
    int32_t y1 = p->yRing[i & 511u];
    int32_t y2 = p->yRing[(i + 1u) & 511u];
    int32_t y3 = p->yRing[(i + 2u) & 511u];

    int32_t c0 = y1;
    int32_t c1 = (y2 - y0) / 2;
    int32_t c2 = y0 - (5 * y1) / 2 + 2 * y2 - y3 / 2;
    int32_t c3 = (3 * (y1 - y2)) / 2 + (y3 - y0) / 2;

    int32_t r = c0;
    /* The mu powers overflow int32 for noisy inputs (c2 can reach ~2e5). */
    r += (int32_t)(((int64_t)c1 * mu) >> 8);
    r += (int32_t)(((int64_t)c2 * mu * mu) >> 16);
    r += (int32_t)(((int64_t)c3 * mu * mu * mu) >> 24);
    return r;
}

/* ------------------------------------------------------------ services --- */

static inline int popcount32(uint32_t v)
{
    int n = 0;

    while (v) {
        v &= v - 1;
        n++;
    }
    return n;
}

static void resetFrame(struct dstar_phy *p)
{
    p->frameBit = 0;
    p->levelSum = 0;
    p->levelCount = 0;
    memset(p->frameVoice, 0, sizeof(p->frameVoice));
    memset(p->frameSlow, 0, sizeof(p->frameSlow));
}

static void deliverFrame(struct dstar_phy *p,
                         const struct dstar_phy_callbacks *cb)
{
    struct dstar_phy_frame f;

    memset(&f, 0, sizeof(f));
    f.index = p->frameIndex;

    bool resync = false;
    if ((p->frameIndex % DSTAR_SUPERFRAME) == 0u) {
        uint32_t got = ((uint32_t)p->frameSlow[0]) |
                       ((uint32_t)p->frameSlow[1] << 8) |
                       ((uint32_t)p->frameSlow[2] << 16);
        int errs = popcount32((got ^ (uint32_t)DSTAR_DATA_SYNC_LE) & 0xFFFFFFu);
        resync = (errs <= 2);
        p->framesSinceSync = resync ? 0u : p->framesSinceSync + 1u;
        if (resync)
            p->resyncs++;
    }

    if (!resync) {
        for (int i = 0; i < DSTAR_SLOW_BYTES; i++)
            f.slow[i] = (uint8_t)(p->frameSlow[i] ^ dstarSlowScrambler[i]);
    }
    memcpy(f.voice, p->frameVoice, DSTAR_VOICE_BYTES);
    f.sync = resync;

    int32_t level = (p->levelCount > 0)
                        ? p->levelSum / (int32_t)p->levelCount
                        : 0;
    if (level > 127)
        level = 127;
    if (level < 0)
        level = 0;
    f.level = (int8_t)level;
    p->lastLevel = f.level;

    p->frames++;
    p->framesThisTx++;

    if (cb != NULL && cb->on_frame != NULL)
        cb->on_frame(cb->user, &f);
}

/* Feed one bit (hard decision + soft value, already polarity corrected). */
static void bitIn(struct dstar_phy *p, uint8_t bit, int8_t soft,
                  const struct dstar_phy_callbacks *cb)
{
    p->bitHist = (p->bitHist << 1) | bit;
    p->totalBits++;

    switch (p->state) {
    case DSTAR_PHY_SEARCH: {
        /* 15-bit frame sync 111011001010000 (STD-7 4.1.1 b), MSB first, and
         * the last 16 bits of the 1010 bit sync in front of it.  Both
         * polarities are accepted; a false lock is thrown away by the header
         * CRC.  The sync alone, with two errors allowed, matches noise about
         * 35 times a second, and every false lock then spends the 137 ms of
         * a header out of the hunt: on an open channel most real headers
         * were missed.  With the bit sync the rate is one every minute. */
        uint32_t want = (DSTAR_PREAMBLE16 << DSTAR_FRAME_SYNC_BITS)
                        | ((uint32_t)DSTAR_FRAME_SYNC & 0x7FFFu);
        uint32_t hist = (uint32_t)p->bitHist & 0x7FFFFFFFu;
        int errsN = popcount32(hist ^ want);
        int errsI = popcount32(hist ^ (want ^ 0x7FFFFFFFu));
        if (errsN <= 3 || errsI <= 3) {
            p->state = DSTAR_PHY_HEADER;
            p->headerBit = 0;
            p->lastSyncErrors = (errsN < errsI) ? errsN : errsI;
            break;
        }

        /* Late entry: the data sync word that replaces the slow data of
         * every 21st frame.  Without it a missed header (tuned in during
         * the call, or one bit error too many) costs the whole transmission.
         * The word has to be exact: a false entry plays noise through the
         * vocoder until the next resync is missed. */
        const uint32_t got = (uint32_t)p->bitHist & 0xFFFFFFu;
        const uint32_t ds = (uint32_t)DSTAR_DATA_SYNC & 0xFFFFFFu;
        bool flip = false;
        if (got != ds) {
            if ((got ^ 0xFFFFFFu) != ds)
                break;
            flip = true;
        }
        if (flip) {
            /* bitHist already holds the corrected bits of the old sign */
            p->polarity ^= 1u;
            p->bitHist = ~p->bitHist;
        }
        p->state = DSTAR_PHY_DATA;
        p->lateEntry = true;
        p->frameIndex = 1; /* the word closed frame 0 of a superframe */
        p->framesSinceSync = 0;
        p->framesThisTx = 0;
        p->resyncs++;
        resetFrame(p);
        break;
    }

    case DSTAR_PHY_HEADER:
        p->headerSoft[p->headerBit++] = soft;
        if (p->headerBit >= DSTAR_CODED_BITS) {
            struct dstar_header hdr;
            bool ok = dstar_header_decode(&p->fec, p->headerSoft, &hdr);
            if (!ok) {
                /* One polarity retry: an inverted discriminator complements
                 * the whole header. */
                for (int i = 0; i < DSTAR_CODED_BITS; i++)
                    p->headerSoft[i] = (int8_t)(-p->headerSoft[i]);
                ok = dstar_header_decode(&p->fec, p->headerSoft, &hdr);
                if (ok) {
                    p->polarity ^= 1u;
                    p->state = DSTAR_PHY_DATA;
                    p->lateEntry = false;
                    p->frameIndex = 0;
                    p->framesSinceSync = 0;
                    p->framesThisTx = 0;
                    resetFrame(p);
                    p->headers++;
                    if (cb != NULL && cb->on_header != NULL)
                        cb->on_header(cb->user, &hdr, p->lastSyncErrors);
                } else {
                    p->headerCrcFail++;
                    p->state = DSTAR_PHY_SEARCH;
                }
            } else {
                p->state = DSTAR_PHY_DATA;
                p->lateEntry = false;
                p->frameIndex = 0;
                p->framesSinceSync = 0;
                p->framesThisTx = 0;
                resetFrame(p);
                p->headers++;
                if (cb != NULL && cb->on_header != NULL)
                    cb->on_header(cb->user, &hdr, p->lastSyncErrors);
            }
        }
        break;

    case DSTAR_PHY_DATA: {
        /* The end pattern is 32 alternating bits then 0001001101011110
         * (STD-7 4.1.2 h).  All 48 are required: 16 bits alone would fire on
         * noise a few times a second and cut the call short. */
        if ((p->bitHist & 0xFFFFFFFFFFFFull) == 0xAAAAAAAA135Eull) {
            p->state = DSTAR_PHY_SEARCH;
            resetFrame(p);
            p->eot++;
            if (cb != NULL && cb->on_eot != NULL)
                cb->on_eot(cb->user);
            break;
        }

        /* Mean |soft| of the frame, as a rough SNR proxy. */
        p->levelSum += (soft < 0) ? -soft : soft;
        p->levelCount++;

        if (p->frameBit < DSTAR_VOICE_BITS) {
            p->frameVoice[p->frameBit >> 3] = (uint8_t)(
                p->frameVoice[p->frameBit >> 3] |
                (uint8_t)(bit << (p->frameBit & 7)));
        } else {
            uint16_t k = (uint16_t)(p->frameBit - DSTAR_VOICE_BITS);
            p->frameSlow[k >> 3] = (uint8_t)(
                p->frameSlow[k >> 3] | (uint8_t)(bit << (k & 7)));
        }

        if (++p->frameBit >= DSTAR_FRAME_BITS) {
            deliverFrame(p, cb);
            p->frameIndex++;
            resetFrame(p);

            /* framesSinceSync counts the superframes whose resync word was
             * missed (see deliverFrame).  Two in a row (840 ms) and the
             * carrier is gone without an end pattern; the old test, more
             * than 42 of them, kept feeding noise to the vocoder for 17 s.
             * A late entry has not been confirmed by a header: one missed
             * resync and it was noise after all. */
            if (p->framesSinceSync >= 2u
                || (p->lateEntry && p->framesSinceSync > 0u)) {
                p->state = DSTAR_PHY_SEARCH;
                p->eot++;
                if (cb != NULL && cb->on_eot != NULL)
                    cb->on_eot(cb->user);
            }
        }
        break;
    }

    default:
        p->state = DSTAR_PHY_SEARCH;
        break;
    }
}

/* -------------------------------------------------------------- timing --- */

/**
 * @brief Keep the absolute Q8 positions inside int32.
 *
 * symPosQ8 and yTotal grow with every sample.  Rebasing both by a multiple of
 * the 512-sample ring leaves every ring index and the distance between the two
 * unchanged, but keeps a multi-hour receive from overflowing.  The 512-sample
 * margin preserves the four-point interpolation window of the next block.
 */
static void rebasePositions(struct dstar_phy *p)
{
    if (p->symPosQ8 < 0x40000000)
        return;

    uint32_t base = ((uint32_t)(p->symPosQ8 >> 8) & ~511u) - 512u;
    p->symPosQ8 -= (int32_t)(base * 256u);
    p->yTotal -= base;
}

/**
 * @brief Extract one block of BLOCK_SYMBOLS symbols at the best timing.
 */
static void runBlock(struct dstar_phy *p,
                     const struct dstar_phy_callbacks *cb)
{
    rebasePositions(p);

    int32_t bestMetric = -1;
    int32_t bestPos = p->symPosQ8;
    uint32_t bestI = 0;
    int32_t bestMu = 0;

    for (int dp = -1; dp <= 1; dp++) {
        for (int df = -1; df <= 1; df++) {
            int32_t p0 = p->symPosQ8 + (int32_t)dp * 256 + (int32_t)df * 64;
            if (p0 < 256)
                continue;
            uint32_t i0 = (uint32_t)(p0 >> 8);
            int32_t mu = p0 & 255;
            if (i0 < 2u || (i0 + BLOCK_SYMBOLS * SPS + 2u) > p->yTotal)
                continue;

            int32_t acc = 0;
            for (int s = 0; s < BLOCK_SYMBOLS; s++) {
                int32_t y = interpAt(p, i0 + (uint32_t)(s * SPS), mu) - p->dc;
                acc += (y < 0) ? -y : y;
            }
            if (acc > bestMetric) {
                bestMetric = acc;
                bestPos = p0;
                bestI = i0;
                bestMu = mu;
            }
        }
    }

    if (bestMetric < 0)
        return;

    /*
     * Carrier offset.  A receiver that is not exactly on frequency adds a DC
     * term to the discriminator, and 500 Hz of it is already 40 % of the
     * 1.2 kHz deviation: slicing at zero then fails.  While hunting, every
     * block takes its own mean, which during the 1010 bit sync is exactly the
     * offset; inside a transmission the estimate only follows slowly, so the
     * data cannot pull it.
     */
    int32_t sum = 0;
    for (int s = 0; s < BLOCK_SYMBOLS; s++)
        sum += interpAt(p, bestI + (uint32_t)(s * SPS), bestMu);
    const int32_t mean = sum / BLOCK_SYMBOLS;
    if (p->state == DSTAR_PHY_SEARCH)
        p->dc = mean;
    else
        p->dc += (mean - p->dc) / DC_SLOW_BLOCKS;

    int32_t level = 0;
    for (int s = 0; s < BLOCK_SYMBOLS; s++) {
        int32_t y = interpAt(p, bestI + (uint32_t)(s * SPS), bestMu) - p->dc;
        level += (y < 0) ? -y : y;
    }
    level /= BLOCK_SYMBOLS;
    if (level < 1)
        level = 1;

    for (int s = 0; s < BLOCK_SYMBOLS; s++) {
        int32_t y = interpAt(p, bestI + (uint32_t)(s * SPS), bestMu) - p->dc;
        int32_t sc = (y * 96) / level;
        if (sc > 127)
            sc = 127;
        if (sc < -127)
            sc = -127;

        /* STD-7 Ap1.5: positive deviation is a 1.  The discriminator sign
         * depends on the receiver, hence the polarity flag. */
        uint8_t bit = (uint8_t)((y > 0) ? 1u : 0u);
        int8_t soft = (int8_t)sc;
        if (p->polarity) {
            bit ^= 1u;
            soft = (int8_t)(-soft);
        }
        bitIn(p, bit, soft, cb);
    }

    p->symPosQ8 = bestPos + (int32_t)(BLOCK_SYMBOLS * SPS) * 256;
}

/* -------------------------------------------------------------- public --- */

void dstar_phy_init(struct dstar_phy *p)
{
    dstar_fec_init(&p->fec);
    dstar_phy_reset(p);
}

void dstar_phy_reset(struct dstar_phy *p)
{
    memset(p->inRing, 0, sizeof(p->inRing));
    memset(p->yRing, 0, sizeof(p->yRing));
    p->inPos = 0;
    p->inCount = 0;
    p->decPhase = 0;
    p->yTotal = 0;
    p->symPosQ8 = 3 * 256;
    p->dc = 0;
    p->state = DSTAR_PHY_SEARCH;
    p->bitHist = 0;
    p->headerBit = 0;
    p->frameIndex = 0;
    p->framesSinceSync = 0;
    p->polarity = 0;
    p->lateEntry = false;
    p->lastSyncErrors = 0;
    p->totalBits = 0;
    p->lastLevel = 0;
    p->frames = 0;
    p->framesThisTx = 0;
    p->headers = 0;
    p->headerCrcFail = 0;
    p->resyncs = 0;
    p->eot = 0;
    resetFrame(p);
}

void dstar_phy_push(struct dstar_phy *p, const int16_t *samples, size_t count,
                    const struct dstar_phy_callbacks *cb)
{
    if (p == NULL || samples == NULL)
        return;

    for (size_t n = 0; n < count; n++) {
        int16_t y;
        if (!decimate(p, samples[n], &y))
            continue;

        p->yRing[p->yTotal & 511u] = y;
        p->yTotal++;

        /* Enough for a block (plus the interpolator margin) and the ring has
         * not wrapped past the symbol we are about to read? */
        if (((uint32_t)((p->symPosQ8 >> 8) + BLOCK_SYMBOLS * SPS + 3) <=
             p->yTotal) &&
            ((p->yTotal - (uint32_t)(p->symPosQ8 >> 8)) < 512u - 16u)) {
            runBlock(p, cb);
        }
    }
}

bool dstar_phy_synced(const struct dstar_phy *p)
{
    return p->state == DSTAR_PHY_DATA;
}

int dstar_phy_state(const struct dstar_phy *p)
{
    return (int)p->state;
}
