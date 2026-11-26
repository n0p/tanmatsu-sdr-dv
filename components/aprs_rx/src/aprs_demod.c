/* aprs_demod.c - 1200 Bd AFSK (Bell 202) demodulator.
 *
 * Structure: the input is decimated to an internal rate (9600 Hz when the
 * input rate allows it) and mixed with a quadrature local oscillator at the
 * mark and at the space tone. The products are summed over a sliding one-bit
 * window; the energies of the two tones give the soft metric
 *
 *     metric = (E_mark - E_space) / (E_mark + E_space)      in [-1, +1]
 *
 * A one-bit trailing window is the matched filter of this FSK: its output
 * peaks when the window holds exactly one symbol, i.e. at the end of the bit,
 * and crosses zero half a bit later, when the window straddles a transition
 * evenly. That zero crossing is the bit clock: a DPLL steers the local bit
 * phase so the crossing lands at half a bit, and the metric integrated over
 * the last part of the bit is the bit decision (mark = 1, space = 0, which is
 * the NRZI level; the deframer turns levels into data bits).
 *
 * Normalising by the total energy makes the detector independent of the input
 * level, so there is no AGC: a signal that fades from full scale to a few
 * hundred LSB keeps the same metric. A one-pole DC blocker removes the
 * discriminator offset, which would otherwise bias both correlators.
 *
 * The technique is the classical non-coherent FSK detector plus a
 * zero-crossing bit clock; the reference receiver OpenRTX
 * (openrtx/src/protocols/APRS/afsk.c) uses the same idea and was read for
 * orientation, no code was taken from it.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <math.h>
#include <string.h>

#include "aprs_internal.h"

#define APRS_SINE_BITS 8
#define APRS_SINE_SIZE (1u << APRS_SINE_BITS)
#define APRS_SINE_MASK (APRS_SINE_SIZE - 1u)
/* cos(x) = sin(x + 90 deg) in the 32 bit phase accumulator */
#define APRS_QUARTER_TURN 0x40000000u
/* the decimating boxcar averages this many input samples down to one */
#define APRS_DECIM_TARGET 9600u

static void sine_fill(float *tab)
{
    for (uint32_t i = 0; i < APRS_SINE_SIZE; i++) {
        double a = 6.283185307179586 * (double)i / (double)APRS_SINE_SIZE;
        tab[i] = (float)sin(a);
    }
}

static inline float osc(const float *tab, uint32_t phase)
{
    return tab[(phase >> (32 - APRS_SINE_BITS)) & APRS_SINE_MASK];
}

/* Phase step for a tone, in 2^32 units per sample. */
static uint32_t phase_inc(double hz, uint32_t fs)
{
    double v = hz * 4294967296.0 / (double)fs;
    return (uint32_t)(v + 0.5);
}

bool aprs_demod_init(aprs_demod_t *d, uint32_t fs)
{
    memset(d, 0, sizeof(*d));

    if (fs < 4800u || fs > 384000u || (fs % APRS_RX_BAUD_HZ) != 0u)
        return false;

    d->fs_in = fs;
    d->decim = (fs % APRS_DECIM_TARGET == 0u) ? fs / APRS_DECIM_TARGET : 1u;
    d->fs_int = fs / d->decim;

    if ((d->fs_int % APRS_RX_BAUD_HZ) != 0u)
        return false;

    d->sps = (int)(d->fs_int / APRS_RX_BAUD_HZ);
    if (d->sps < 4 || d->sps > APRS_DEMOD_MAX_SPS)
        return false;

    sine_fill(d->sine);
    d->inc_mark = phase_inc((double)APRS_RX_MARK_HZ, d->fs_int);
    d->inc_space = phase_inc((double)APRS_RX_SPACE_HZ, d->fs_int);

    aprs_demod_reset(d);
    return true;
}

void aprs_demod_reset(aprs_demod_t *d)
{
    d->dec_count = 0;
    d->dec_acc = 0;
    d->ph_mark = 0;
    d->ph_space = 0;
    memset(d->hist, 0, sizeof(d->hist));
    d->hist_idx = 0;
    memset(d->sum, 0, sizeof(d->sum));
    d->dc_x1 = 0.0f;
    d->dc_y1 = 0.0f;
    d->metric_prev = 0.0f;
    d->armed = 0;
    d->locked = 0;
    d->ph = 0.0f;
    d->trim = 0.0f;
    d->bit_acc = 0.0f;
    d->acc_n = 0;
    d->ms = 0.0f;
}

/* One internal-rate sample. */
static void demod_sample(struct aprs_rx *rx, float x)
{
    aprs_demod_t *d = &rx->demod;
    const float sps = (float)d->sps;
    const float half_bit = 0.5f * sps;
    int i;

    /* DC blocker, corner about fs_int/628: a few Hz, well below the tones. */
    float y = x - d->dc_x1 + 0.998f * d->dc_y1;
    d->dc_x1 = x;
    d->dc_y1 = y;

    d->ph_mark += d->inc_mark;
    d->ph_space += d->inc_space;

    float p0 = y * osc(d->sine, d->ph_mark);
    float p1 = y * osc(d->sine, d->ph_mark + APRS_QUARTER_TURN);
    float p2 = y * osc(d->sine, d->ph_space);
    float p3 = y * osc(d->sine, d->ph_space + APRS_QUARTER_TURN);

    /* Sliding one-bit window: add the new product, drop the oldest one. */
    i = d->hist_idx;
    d->sum[0] += p0 - d->hist[0][i];
    d->sum[1] += p1 - d->hist[1][i];
    d->sum[2] += p2 - d->hist[2][i];
    d->sum[3] += p3 - d->hist[3][i];
    d->hist[0][i] = p0;
    d->hist[1][i] = p1;
    d->hist[2][i] = p2;
    d->hist[3][i] = p3;
    if (++i == d->sps)
        i = 0;
    d->hist_idx = i;

    float e_mark = d->sum[0] * d->sum[0] + d->sum[1] * d->sum[1];
    float e_space = d->sum[2] * d->sum[2] + d->sum[3] * d->sum[3];
    float total = e_mark + e_space;
    float metric = (total > 1e-20f) ? (e_mark - e_space) / total : 0.0f;

    /* input level: mean square over roughly 100 ms */
    d->ms += 0.001f * (x * x - d->ms);

    /*
     * Bit clock. A sign change of the metric is the middle of a transition;
     * ph counts samples since the last bit decision, so the crossing has to
     * happen at half a bit. The excursion must have been real (armed), which
     * keeps noise dither around zero from generating corrections.
     */
    if (fabsf(metric) > 0.30f)
        d->armed = 1;

    if (d->armed && ((metric > 0.0f) != (d->metric_prev > 0.0f))) {
        float err = d->ph - half_bit;

        while (err >= half_bit)
            err -= sps;
        while (err < -half_bit)
            err += sps;
        /* a large error is a wrong bit, not a clock offset */
        if (err > 0.25f * sps)
            err = 0.25f * sps;
        if (err < -0.25f * sps)
            err = -0.25f * sps;

        if (!d->locked) {
            d->ph = half_bit;   /* anchor on the first real crossing */
            d->locked = 1;
        } else {
            /* proportional: move the phase, integral: trim the bit rate */
            d->ph -= 0.45f * err;
            d->trim -= 0.02f * err / sps;
            if (d->trim > 0.08f)
                d->trim = 0.08f;
            if (d->trim < -0.08f)
                d->trim = -0.08f;
        }
        d->armed = 0;
    }
    d->metric_prev = metric;

    /*
     * Decision window: the last 40 % of the bit, where the trailing window is
     * mostly filled with the symbol that is about to end. Summing it is the
     * integrate-and-dump of the matched filter output.
     */
    if (d->ph >= 0.60f * sps) {
        d->bit_acc += metric;
        d->acc_n++;
    }

    d->ph += 1.0f + d->trim;
    if (d->ph < 0.0f)
        d->ph = 0.0f;

    if (d->ph >= sps) {
        d->ph -= sps;
        uint8_t level = (d->acc_n > 0u) ? (d->bit_acc > 0.0f) : (metric > 0.0f);
        d->bit_acc = 0.0f;
        d->acc_n = 0;
        aprs_hdlc_level(rx, level);
    }
}

void aprs_demod_s16(struct aprs_rx *rx, const int16_t *audio, int n)
{
    aprs_demod_t *d = &rx->demod;

    for (int k = 0; k < n; k++) {
        int32_t s = audio[k];

        if (d->decim > 1u) {
            d->dec_acc += s;
            if (++d->dec_count < d->decim)
                continue;
            s = d->dec_acc / (int32_t)d->decim;
            d->dec_acc = 0;
            d->dec_count = 0;
        }
        demod_sample(rx, (float)s * (1.0f / 32768.0f));
    }
}

void aprs_demod_f32(struct aprs_rx *rx, const float *audio, int n)
{
    aprs_demod_t *d = &rx->demod;

    for (int k = 0; k < n; k++) {
        float x = audio[k];

        if (d->decim > 1u) {
            d->dec_acc += (int32_t)(x * 32768.0f);
            if (++d->dec_count < d->decim)
                continue;
            x = (float)d->dec_acc * (1.0f / (32768.0f * (float)d->decim));
            d->dec_acc = 0;
            d->dec_count = 0;
        }
        demod_sample(rx, x);
    }
}
