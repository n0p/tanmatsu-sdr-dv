/*
 * m17_tx.c - test transmitter and FM channel, see m17_tx.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include "m17_tx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FS 48000.0
#define RS 4800.0
#define SPAN 4      /* pulse truncated to +-4 symbols (spec: >= 8 symbols) */
#define CHAN_TAPS 129

void m17_chan_default(m17_chan_t *c)
{
    memset(c, 0, sizeof(*c));
    c->cnr_db = 100.0;
    c->dev_scale = 1.0;
    c->seed = 1;
}

/* Root raised cosine, alpha 0.5, symbol period 1, unit area. */
static double rrc(double t)
{
    const double a = 0.5;
    if (fabs(t) < 1e-9)
        return 1.0 - a + 4.0 * a / M_PI;
    if (fabs(fabs(t) - 1.0 / (4.0 * a)) < 1e-9)
        return a / sqrt(2.0) * ((1.0 + 2.0 / M_PI) * sin(M_PI / (4.0 * a))
                                + (1.0 - 2.0 / M_PI) * cos(M_PI / (4.0 * a)));
    return (sin(M_PI * t * (1.0 - a)) + 4.0 * a * t * cos(M_PI * t * (1.0 + a)))
           / (M_PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t)));
}

/* xorshift + Box-Muller, deterministic per seed */
static uint32_t rng_state;
static double urand(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return ((double)rng_state + 1.0) / 4294967297.0;
}
static double grand(void)
{
    return sqrt(-2.0 * log(urand())) * cos(2.0 * M_PI * urand());
}

size_t m17_tx_render(const int8_t *sym, size_t nsym, const m17_chan_t *ch,
                     size_t lead, size_t tail, float *out, size_t max)
{
    rng_state = ch->seed ? ch->seed : 1;

    /* receiver sample period, in symbols */
    const double step = RS / (FS * (1.0 + ch->clock_ppm * 1e-6));
    const size_t nsig = (size_t)((double)nsym / step);
    const size_t total = lead + nsig + tail;

    /* noise: CNR is measured in 12.5 kHz, the noise is white over 48 kHz */
    double sigma = 0.0;
    if (ch->cnr_db < 99.0) {
        const double n125 = pow(10.0, -ch->cnr_db / 10.0);   /* power in 12.5k */
        sigma = sqrt(n125 * FS / 12500.0 / 2.0);             /* per component */
    }

    /* channel filter: windowed sinc, real taps, complex signal */
    double taps[CHAN_TAPS];
    const int useFilt = ch->chan_half_hz > 0.0;
    if (useFilt) {
        double s = 0.0;
        for (int i = 0; i < CHAN_TAPS; i++) {
            const double m = i - (CHAN_TAPS - 1) / 2.0;
            const double fc = ch->chan_half_hz / FS;
            const double x = (fabs(m) < 1e-9) ? 2.0 * fc : sin(2.0 * M_PI * fc * m) / (M_PI * m);
            const double w = 0.42 - 0.5 * cos(2.0 * M_PI * i / (CHAN_TAPS - 1))
                             + 0.08 * cos(4.0 * M_PI * i / (CHAN_TAPS - 1));
            taps[i] = x * w;
            s += taps[i];
        }
        for (int i = 0; i < CHAN_TAPS; i++)
            taps[i] /= s;
    }
    double hi[CHAN_TAPS] = { 0 }, hq[CHAN_TAPS] = { 0 };
    int hp = 0;

    double phase = 0.0, pi_ = 1.0, pq = 0.0;
    size_t w = 0;
    const double devUnit = 800.0 * ch->dev_scale; /* Hz per symbol unit */

    for (size_t n = 0; n < total + (useFilt ? CHAN_TAPS / 2 : 0); n++) {
        double i_ = 0.0, q_ = 0.0;
        if (n >= lead && n < lead + nsig) {
            const double t = (double)(n - lead) * step; /* symbols */
            const long k0 = (long)floor(t);
            double dev = 0.0;
            for (long k = k0 - SPAN; k <= k0 + SPAN + 1; k++) {
                if (k < 0 || k >= (long)nsym)
                    continue;
                const double dt = t - (double)k;
                if (fabs(dt) > SPAN)
                    continue;
                dev += sym[k] * rrc(dt);
            }
            phase += 2.0 * M_PI * (dev * devUnit + ch->foff_hz) / FS;
            if (phase > M_PI)
                phase -= 2.0 * M_PI;
            if (phase < -M_PI)
                phase += 2.0 * M_PI;
            i_ = cos(phase);
            q_ = sin(phase);
        }
        if (sigma > 0.0) {
            i_ += sigma * grand();
            q_ += sigma * grand();
        }
        if (ch->iq != NULL) {
            /* complex baseband for the caller's own channel filter */
            if (n >= total)
                break;
            if (w < max) {
                ch->iq[2 * w] = (float)i_;
                ch->iq[2 * w + 1] = (float)q_;
                w++;
            }
            continue;
        }
        if (useFilt) {
            hi[hp] = i_;
            hq[hp] = q_;
            hp = (hp + 1) % CHAN_TAPS;
            double a = 0.0, b = 0.0;
            for (int t = 0; t < CHAN_TAPS; t++) {
                const int j = (hp + t) % CHAN_TAPS;
                a += hi[j] * taps[t];
                b += hq[j] * taps[t];
            }
            i_ = a;
            q_ = b;
            if (n < (size_t)(CHAN_TAPS / 2))
                continue; /* group delay */
        }
        /* discriminator: arg(z[n] * conj(z[n-1])) */
        const double re = i_ * pi_ + q_ * pq;
        const double im = q_ * pi_ - i_ * pq;
        pi_ = i_;
        pq = q_;
        double d = atan2(im, re);
        if (ch->invert)
            d = -d;
        if (w < max)
            out[w++] = (float)d;
    }
    return w;
}

/* ---- symbol builders ---- */

void m17_tx_preamble(int8_t *sym, size_t *n)
{
    uint32_t c = 0;
    gen_preamble_i8(&sym[*n], &c, PREAM_LSF);
    *n += c;
}

void m17_tx_eot(int8_t *sym, size_t *n)
{
    uint32_t c = 0;
    gen_eot_i8(&sym[*n], &c);
    *n += c;
}

void m17_tx_lsf(int8_t *sym, size_t *n, const lsf_t *lsf)
{
    gen_frame_i8(&sym[*n], NULL, FRAME_LSF, lsf, 0, 0);
    *n += SYM_PER_FRA;
}

void m17_tx_stream(int8_t *sym, size_t *n, const lsf_t *lsf, uint8_t lich_cnt,
                   uint16_t fn, const uint8_t payload[16])
{
    gen_frame_i8(&sym[*n], payload, FRAME_STR, lsf, lich_cnt, fn);
    *n += SYM_PER_FRA;
}

void m17_tx_packet(int8_t *sym, size_t *n, const uint8_t chunk[25], int eof,
                   uint8_t cnt)
{
    uint8_t d[26];
    memcpy(d, chunk, 25);
    d[25] = (uint8_t)(((eof ? 1u : 0u) << 7) | ((cnt & 0x1Fu) << 2));
    gen_frame_i8(&sym[*n], d, FRAME_PKT, NULL, 0, 0);
    *n += SYM_PER_FRA;
}
