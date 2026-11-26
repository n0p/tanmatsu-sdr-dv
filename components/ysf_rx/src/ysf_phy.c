/*
 * ysf_phy.c - System Fusion receive PHY: C4FM demodulation, sync, frame clock.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Port of openrtx/src/protocols/YSF/YsfPhy.c (branch c62/mega) for
 * components/ysf_rx.  The demodulation, the sync search, the level estimation
 * and the frame clock are OpenRTX's; this port changes four things, all of
 * them plumbing:
 *
 *   - the file-static `phy` and `ring` became struct ysf_phy, so a receiver is
 *     an object and two can coexist;
 *   - the sample position is Q16.16 in an int64 instead of a float.  At 48 kHz
 *     a float holds a whole-sample position exactly for only 2^24 samples
 *     (5.8 minutes) and the fractional part is gone after that; a receiver
 *     that stays on a channel for hours needs the integer form.  The
 *     arithmetic of the search and of the 4-point interpolator is unchanged;
 *   - the ring is addressed from the write pointer instead of with a modulo,
 *     which keeps the per-sample cost 32 bit on riscv32;
 *   - YSF_EXT_RAM is empty (see ysf_mem.h) and the frame carries the absolute
 *     sample index of its start.
 *
 * Verified against the sigidwiki System Fusion recording (9.3 s, 83 frames)
 * and against synthetic C4FM frames in host/test_rx.c.
 */

#include "ysf_phy.h"

#include <string.h>

#include "ysf_mem.h"

/** Position of one sample in the Q16.16 domain used for `pos`. */
#define QSHIFT 16
/* Shifting a negative value left is undefined in C; multiply instead. */
#define QONE ((int64_t)1 << QSHIFT)

/** Sync allowed to lose this many of its 20 symbols. */
#define SYNC_MAX_ERRORS 3

/** Frames a coasted timing estimate is allowed to carry the receiver. */
#define MAX_COAST 3

/** Frames without a sync before the receiver hunts again (1 s). */
#define SYNC_TIMEOUT_FRAMES 10

/** Coarse hunt step, in samples: a quarter of a symbol. */
#define HUNT_STEP 5

/** Timing refinement: +-8 samples around the expected position, one by one. */
#define TRACK_SPAN 8

/**
 * Sign of every sync symbol, 1 for a negative deviation: dibits
 * 3,1,1,0,1,3,0,1,3,0,2,1,1,2,0,3,1,0,3,1 with 0/1 positive and 2/3 negative.
 */
static const int8_t syncSign[YSF_RX_SYNC_SYMBOLS] = {
    -1, +1, +1, +1, +1, -1, +1, +1, -1, +1,
    -1, +1, +1, -1, +1, -1, +1, +1, -1, +1
};

/** Dibits of the 20 sync symbols: 0xD471C9634D, two bits per symbol. */
static const uint8_t syncDibits[YSF_RX_SYNC_SYMBOLS] = {
    3, 1, 1, 0, 1, 3, 0, 1, 3, 0, 2, 1, 1, 2, 0, 3, 1, 0, 3, 1
};

/* ------------------------------------------------------------------ */
/* Reading the ring                                                    */
/* ------------------------------------------------------------------ */

/**
 * Ring slot of an absolute sample position.  Only called for positions the
 * guard in sample_at() has already accepted, so the distance to ringIndex is
 * in (-RING_LEN, 0) and one wrap is enough.
 */
static inline unsigned ring_slot(const struct ysf_phy *p, int64_t i)
{
    int32_t d = (int32_t)(i - p->ringIndex);
    unsigned s = (unsigned)((int32_t)p->write + d + YSF_PHY_RING_LEN);

    return (s >= YSF_PHY_RING_LEN) ? (s - YSF_PHY_RING_LEN) : s;
}

/** Sample at a fractional position, 4-point Lagrange. */
static float sample_at(const struct ysf_phy *p, int64_t at)
{
    int64_t i = at >> QSHIFT;
    float f = (float)(at & (QONE - 1)) * (1.0f / 65536.0f);

    if ((i < p->ringIndex - YSF_PHY_RING_LEN + 3) || (i > p->ringIndex - 3))
        return 0.0f;

    float xm1 = p->ring[ring_slot(p, i - 1)];
    float x0 = p->ring[ring_slot(p, i)];
    float x1 = p->ring[ring_slot(p, i + 1)];
    float x2 = p->ring[ring_slot(p, i + 2)];

    if (f == 0.0f)
        return x0;

    /* Lagrange through f = -1, 0, 1, 2, in Horner form */
    float a = (-xm1 + 3.0f * x0 - 3.0f * x1 + x2) * (1.0f / 6.0f);
    float b = (xm1 - 2.0f * x0 + x1) * 0.5f;
    float c = (-2.0f * xm1 - 3.0f * x0 + 6.0f * x1 - x2) * (1.0f / 6.0f);

    return ((a * f + b) * f + c) * f + x0;
}

/**
 * Sync score at a frame start: how many of the 20 sync symbols carry the
 * expected sign.  Comparing signs makes the search independent of level,
 * deviation and channel gain, which is what lets it run before any level
 * estimate exists.
 */
static int sync_score(const struct ysf_phy *p, int64_t start)
{
    int good = 0;

    for (int i = 0; i < YSF_RX_SYNC_SYMBOLS; i++)
    {
        float y = sample_at(p, start + ((int64_t)(i * YSF_PHY_SPS) << QSHIFT));

        if (y * (float)syncSign[i] > 0.0f)
            good++;
    }

    return good;
}

/**
 * Full sync check: slice the 20 sync symbols against levels taken from the
 * sync itself and compare the 40 bits with the expected pattern.
 *
 * The sign-only score above is fine for tracking but far too weak to acquire
 * on: at 9600 candidate positions per second a 17-of-20 sign match happens by
 * chance often enough to lock onto noise, and a false lock then wanders for
 * about a second before the receiver finds the real carrier (measured: the
 * first 13 frames of the reference capture decoded nowhere).  Forty bits make
 * a false alarm essentially impossible.  The levels come from the sync symbols
 * themselves, so the check works before any frame-wide estimate exists.
 *
 * Two estimates have to be right for the forty bits to mean anything, and the
 * obvious ones for both are wrong on this pattern:
 *
 *   - the DC reference is the midpoint of the sync's extremes, not the median
 *     of its values.  The sync is 13 outer symbols to 7 inner ones, so the
 *     median lands on the inner level; using it as zero makes every inner
 *     positive symbol (dibit 0) read as an inner negative one (dibit 2), which
 *     is 8 of the 40 bits wrong on a perfect signal -- and it rejected every
 *     real sync, so the receiver only ever acquired on a chance 5-of-40
 *     candidate, six frames into the call.
 *   - the split between the inner and the outer cluster is the largest gap in
 *     the sorted magnitudes, not their median, for the same 13/7 reason.
 *
 * @return the number of differing bits (0..40), or -1 if the levels cannot be
 *         separated (not a 4-level signal).
 */
static int sync_verify(const struct ysf_phy *p, int64_t start)
{
    float y[YSF_RX_SYNC_SYMBOLS];
    float mag[YSF_RX_SYNC_SYMBOLS];
    float v[YSF_RX_SYNC_SYMBOLS];

    for (int i = 0; i < YSF_RX_SYNC_SYMBOLS; i++)
        y[i] = sample_at(p, start + ((int64_t)(i * YSF_PHY_SPS) << QSHIFT));

    /* Carrier offset: the sync has both outer levels, so the extremes are a
     * symmetric pair and their midpoint is the zero of the discriminator. */
    float lo = y[0], hi = y[0];

    for (int i = 1; i < YSF_RX_SYNC_SYMBOLS; i++)
    {
        if (y[i] < lo)
            lo = y[i];
        if (y[i] > hi)
            hi = y[i];
    }

    float centre = 0.5f * (lo + hi);

    for (int i = 0; i < YSF_RX_SYNC_SYMBOLS; i++)
        mag[i] = (y[i] < centre) ? (centre - y[i]) : (y[i] - centre);

    /* Largest gap of the sorted magnitudes separates the two clusters. */
    memcpy(v, mag, sizeof(v));

    for (int i = 1; i < YSF_RX_SYNC_SYMBOLS; i++)
    {
        float key = v[i];
        int j = i - 1;

        while ((j >= 0) && (v[j] > key))
        {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = key;
    }

    int at = 0;
    float gap = 0.0f;

    for (int i = 1; i < YSF_RX_SYNC_SYMBOLS; i++)
    {
        if ((v[i] - v[i - 1]) > gap)
        {
            gap = v[i] - v[i - 1];
            at = i;
        }
    }

    if ((at == 0) || (at == YSF_RX_SYNC_SYMBOLS))
        return -1;

    float split = 0.5f * (v[at - 1] + v[at]);

    float sumInner = 0.0f, sumOuter = 0.0f;
    int nInner = 0, nOuter = 0;

    for (int i = 0; i < YSF_RX_SYNC_SYMBOLS; i++)
    {
        if (mag[i] > split)
        {
            sumOuter += mag[i];
            nOuter++;
        }
        else
        {
            sumInner += mag[i];
            nInner++;
        }
    }

    if ((nInner == 0) || (nOuter == 0))
        return -1;

    float inner = sumInner / (float)nInner;
    float outer = sumOuter / (float)nOuter;

    if ((inner <= 0.0f) || (outer < 1.5f * inner))
        return -1;

    float threshold = 0.5f * (inner + outer);
    int errors = 0;

    for (int i = 0; i < YSF_RX_SYNC_SYMBOLS; i++)
    {
        float d = y[i] - centre;
        float a = (d < 0.0f) ? -d : d;
        uint8_t high = (a > threshold);
        uint8_t got = (d >= 0.0f) ? (high ? 1 : 0) : (high ? 3 : 2);

        errors += ((got >> 1) != ((syncDibits[i] >> 1) & 1));
        errors += ((got & 1) != (syncDibits[i] & 1));
    }

    return errors;
}

/** Histogram median of |x| over n values, in the sample domain. */
static float magnitude_median(const float *x, int n)
{
    float peak = 0.0f;

    for (int i = 0; i < n; i++)
    {
        float a = (x[i] < 0.0f) ? -x[i] : x[i];

        if (a > peak)
            peak = a;
    }

    if (peak <= 0.0f)
        return 0.0f;

    /* 64 bins, two passes: count, then find the bin holding the middle */
    uint16_t bins[64];

    memset(bins, 0, sizeof(bins));
    float scale = 64.0f / peak;

    for (int i = 0; i < n; i++)
    {
        float a = (x[i] < 0.0f) ? -x[i] : x[i];
        unsigned bin = (unsigned)(a * scale);

        if (bin > 63)
            bin = 63;
        bins[bin]++;
    }

    unsigned half = (unsigned)n / 2;
    unsigned acc = 0;
    unsigned bin = 0;

    for (bin = 0; bin < 64; bin++)
    {
        if (acc + bins[bin] >= half)
            break;
        acc += bins[bin];
    }

    return ((float)bin + 0.5f) / scale;
}

/** Mean of |x| over the values on one side of a threshold. */
static float magnitude_mean(const float *x, int n, float threshold, int above,
                            float fallback)
{
    float sum = 0.0f;
    int count = 0;

    for (int i = 0; i < n; i++)
    {
        float a = (x[i] < 0.0f) ? -x[i] : x[i];

        if ((above && (a > threshold)) || (!above && (a <= threshold)))
        {
            sum += a;
            count++;
        }
    }

    return (count > 0) ? (sum / (float)count) : fallback;
}

/* ------------------------------------------------------------------ */
/* Frame emission                                                      */
/* ------------------------------------------------------------------ */

static void emit(struct ysf_phy *p, int64_t start, uint8_t syncErrors,
                 ysf_phy_handler handler, void *user)
{
    float sym[YSF_RX_FRAME_SYMBOLS];
    float dc = 0.0f;
    float inner, outer;
    float mid, outerGate;
    float error = 0.0f;
    int outerCount = 0;

    for (int i = 0; i < YSF_RX_FRAME_SYMBOLS; i++)
        sym[i] = sample_at(p, start + ((int64_t)(i * YSF_PHY_SPS) << QSHIFT));

    /* DC is the carrier offset seen by the discriminator */
    for (int i = 0; i < YSF_RX_FRAME_SYMBOLS; i++)
        dc += sym[i];
    dc /= (float)YSF_RX_FRAME_SYMBOLS;

    for (int i = 0; i < YSF_RX_FRAME_SYMBOLS; i++)
        sym[i] -= dc;

    /*
     * The frame is a near 50/50 mix of inner and outer symbols, so the median
     * of the magnitude sits between the two levels: split there, and each side
     * gives the level of its cluster.
     */
    float median = magnitude_median(sym, YSF_RX_FRAME_SYMBOLS);

    inner = magnitude_mean(sym, YSF_RX_FRAME_SYMBOLS, median, 0, 0.0f);
    outer = magnitude_mean(sym, YSF_RX_FRAME_SYMBOLS, median, 1, inner * 3.0f);

    if ((inner <= 0.0f) || (outer <= inner))
    {
        inner = (inner > 0.0f) ? inner : 1.0f;
        outer = inner * 3.0f;
    }

    mid = 0.5f * (inner + outer);
    outerGate = mid;

    p->frame.syncErrors = syncErrors;
    p->frame.sampleIndex = (uint64_t)(start >> QSHIFT);

    for (int i = 0; i < YSF_RX_FRAME_SYMBOLS; i++)
    {
        float y = sym[i];
        float a = (y < 0.0f) ? -y : y;
        bool high = (a > outerGate);
        float nominal = high ? outer : inner;
        uint8_t dibit;

        /* 0/1 are the positive deviations, 2/3 the negative ones */
        dibit = (y >= 0.0f) ? (high ? 1 : 0) : (high ? 3 : 2);

        p->frame.dibits[i] = dibit;

        if (i >= YSF_RX_SYNC_SYMBOLS)
        {
            float want = (y >= 0.0f) ? nominal : -nominal;

            error += (y - want) * (y - want);
            outerCount++;
        }
    }

    if (outerCount > 0)
    {
        /* EVM relative to the nominal level of each symbol, in percent */
        float rms = error / (float)outerCount;
        float reference = 0.5f * (inner + outer);

        if (reference <= 0.0f)
            reference = 1.0f;
        rms /= (reference * reference);
        p->frame.evm = (rms >= 1.0f) ? 100 : (uint8_t)(100.0f * rms + 0.5f);
    }
    else
    {
        p->frame.evm = 100;
    }

    if (handler != NULL)
        handler(&p->frame, user);
}

/* ------------------------------------------------------------------ */
/* Hunt and track                                                      */
/* ------------------------------------------------------------------ */

/**
 * While hunting: find the best sync in the samples now in the ring, starting
 * HUNT_STEP samples after the last position tried, and refine it sample by
 * sample.  On success the lock is taken and the frame that starts there is
 * emitted by the track path once its last symbol is in.
 */
static void hunt(struct ysf_phy *p)
{
    int64_t limit = p->ringIndex - YSF_PHY_FRAME_SAMPLES;

    while ((p->pos >> QSHIFT) <= limit)
    {
        int score = sync_score(p, p->pos);

        if (score >= (YSF_RX_SYNC_SYMBOLS - SYNC_MAX_ERRORS))
        {
            int64_t best = p->pos;
            int bestScore = score;

            for (int d = -TRACK_SPAN; d <= TRACK_SPAN; d++)
            {
                int s = sync_score(p, p->pos + ((int64_t)d * QONE));

                if (s > bestScore)
                {
                    bestScore = s;
                    best = p->pos + ((int64_t)d * QONE);
                }
            }

            if (sync_verify(p, best) > (2 * SYNC_MAX_ERRORS))
            {
                /* Signs matched but the levels or the bits did not: noise. */
                p->pos += ((int64_t)HUNT_STEP * QONE);
                continue;
            }

            p->pos = best;
            p->hunt = 0;
            p->coast = 0;
            p->lastSync = best >> QSHIFT;
            return;
        }

        p->pos += ((int64_t)HUNT_STEP * QONE);
    }
}

/** While locked: correlate the next sync around its expected position. */
static void track(struct ysf_phy *p, ysf_phy_handler handler, void *user)
{
    int64_t expected = p->pos;
    int64_t best = expected;
    int bestScore = sync_score(p, expected);

    for (int d = -TRACK_SPAN; d <= TRACK_SPAN; d++)
    {
        int s = sync_score(p, expected + ((int64_t)d * QONE));

        if (s > bestScore)
        {
            bestScore = s;
            best = expected + ((int64_t)d * QONE);
        }
    }

    if (bestScore >= (YSF_RX_SYNC_SYMBOLS - SYNC_MAX_ERRORS))
    {
        p->coast = 0;
        p->lastSync = best >> QSHIFT;
        p->errors = (uint8_t)(YSF_RX_SYNC_SYMBOLS - bestScore);
    }
    else
    {
        /*
         * No sync where it should be.  Under a fade or noise the sign score
         * still lands around half, because the symbols are random; a carrier
         * that has gone away scores nothing at all, and the frame behind it
         * would be a certain-garbage 100 ms handed to the layer above (which
         * only throws it away after the FICH fails).  Go back to hunting
         * instead of emitting it.
         */
        if (bestScore < (YSF_RX_SYNC_SYMBOLS / 4))
        {
            p->hunt = 1;
            p->pos = p->ringIndex << QSHIFT;
            p->coast = 0;
            return;
        }

        /* Coast on the frame cadence for a while */
        p->coast++;
        best = expected;
        p->errors = (uint8_t)(YSF_RX_SYNC_SYMBOLS - bestScore);
    }

    emit(p, best, p->errors, handler, user);
    p->pos = best + ((int64_t)YSF_PHY_FRAME_SAMPLES << QSHIFT);

    if ((p->coast > MAX_COAST) ||
        ((p->ringIndex - p->lastSync) > (int64_t)(SYNC_TIMEOUT_FRAMES * YSF_PHY_FRAME_SAMPLES)))
    {
        /*
         * Drop the lock and hunt forward from here, never backwards: rewinding
         * to the last good sync would re-emit frames that are already out.
         */
        p->hunt = 1;
        p->pos = p->ringIndex << QSHIFT;
    }
}

/* ------------------------------------------------------------------ */
/* Public                                                              */
/* ------------------------------------------------------------------ */

void ysf_phy_init(struct ysf_phy *p)
{
    memset(p, 0, sizeof(*p));
    p->hunt = 1;
    p->lastSync = -1000000;
}

void ysf_phy_reset(struct ysf_phy *p)
{
    memset(p->ring, 0, sizeof(p->ring));
    p->ringIndex = 0;
    p->write = 0;
    p->pos = 0;
    p->hunt = 1;
    p->coast = 0;
    p->lastSync = -1000000;
    p->errors = 0;
    memset(&p->frame, 0, sizeof(p->frame));
}

bool ysf_phy_synced(const struct ysf_phy *p)
{
    return (p->hunt == 0) &&
           ((p->ringIndex - p->lastSync) < (int64_t)(2 * YSF_PHY_FRAME_SAMPLES));
}

/** Append samples to the ring. */
static void append(struct ysf_phy *p, const int16_t *samples, size_t n)
{
    unsigned w = p->write;

    for (size_t i = 0; i < n; i++)
    {
        p->ring[w] = samples[i];

        if (++w == YSF_PHY_RING_LEN)
            w = 0;
        p->ringIndex++;
    }

    p->write = w;
}

void ysf_phy_push(struct ysf_phy *p, const int16_t *samples, size_t count,
                  ysf_phy_handler handler, void *user)
{
    size_t done = 0;

    if (samples == NULL)
        return;

    /*
     * Serve the frame clock without a branch per sample: while hunting, take
     * the whole block and scan it; once locked, take exactly as many samples
     * as the current frame still needs, so track() runs the moment the frame
     * is complete -- the ring only holds one frame plus a sync of margin, and
     * a late frame would read samples that have already wrapped.
     */
    while (done < count)
    {
        if (p->hunt)
        {
            append(p, &samples[done], count - done);
            hunt(p);
            break;
        }

        int64_t want = (p->pos >> QSHIFT) + YSF_PHY_FRAME_SAMPLES - p->ringIndex;

        if (want <= 0)
        {
            track(p, handler, user);
            continue;
        }

        size_t n = ((size_t)want < (count - done)) ? (size_t)want : (count - done);

        append(p, &samples[done], n);
        done += n;

        if (p->ringIndex >= (p->pos >> QSHIFT) + YSF_PHY_FRAME_SAMPLES)
            track(p, handler, user);
    }
}
