// SPDX-License-Identifier: AGPL-3.0-only
// Synthetic WFM multiplex generator for the host tests.  See mpx_gen.h.

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "mpx_gen.h"

#define GEN_PI 3.14159265358979323846
#define PULSE_HALF 192
#define MAX_BITS 40000

#define OFF_A 0x0FCu
#define OFF_B 0x198u
#define OFF_C 0x168u
#define OFF_D 0x1B4u

static float pulse_tab[2 * PULSE_HALF + 1];
static float pulse_scale = 1.0f;
static int   gen_rate;

static uint8_t bits[MAX_BITS];
static int     nbits;

static uint8_t txbits[MAX_BITS];
static int     ntxbits;

// Linear interpolation of the transmit pulse table at time t (seconds).
static double pulse_at(double t) {
    double x = t * (double)gen_rate + (double)PULSE_HALF;
    if (x <= 0.0) return (double)pulse_tab[0];
    if (x >= (double)(2 * PULSE_HALF)) return (double)pulse_tab[2 * PULSE_HALF];
    int    i = (int)x;
    double f = x - (double)i;
    return (double)pulse_tab[i] * (1.0 - f) + (double)pulse_tab[i + 1] * f;
}

// EN 50067 1.7: H(f) = cos(pi f Td / 4) for |f| <= 2/Td.  Synthesised by inverse
// Fourier transform and sampled at the generator rate.
static void pulse_init(int rate) {
    const double td    = 1.0 / 1187.5;
    const double b     = 2.0 / td;  // 2375 Hz
    const int    steps = 1024;

    gen_rate = rate;
    for (int m = -PULSE_HALF; m <= PULSE_HALF; m++) {
        double t   = (double)m / (double)rate;
        double acc = 0.0;
        for (int k = 0; k < steps; k++) {
            double f = b * (double)k / (double)(steps - 1);
            acc += cos(GEN_PI * f * td / 4.0) * cos(2.0 * GEN_PI * f * t);
        }
        double df = b / (double)(steps - 1);
        pulse_tab[m + PULSE_HALF] = (float)(2.0 * acc * df);
    }

    // Normalise so that an all-zeroes data stream (a continuous 1187.5 Hz square after
    // biphase coding, the deviation reference of the standard) peaks at 1.0.
    double peak = 0.0;
    int    samples = 2 * rate / 1187;
    for (int i = 0; i < samples; i++) {
        double t   = (double)i / (double)rate;
        double acc = 0.0;
        for (int k = -400; k <= 400; k++) {
            double tau = (double)k * td * 0.5;
            double s   = (k & 1) ? 1.0 : -1.0;
            acc += s * pulse_at(t - tau);
        }
        double a = fabs(acc);
        if (a > peak) peak = a;
    }
    pulse_scale = (float)(1.0 / peak);
}

// ---- bit stream ----------------------------------------------------------------------------------

uint16_t mpx_rds_check(uint16_t data) {
    uint16_t reg = 0;
    for (int i = 15; i >= 0; i--) {
        int bit = (data >> i) & 1;
        int fb  = ((reg >> 9) & 1) ^ bit;
        reg     = (uint16_t)((reg << 1) & 0x3FF);
        if (fb) reg ^= 0x1B9;  // x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1, without x^10
    }
    return reg;
}

static void push_block(uint16_t data, uint16_t off) {
    uint32_t w = ((uint32_t)data << 10) | (uint16_t)((mpx_rds_check(data) ^ off) & 0x3FFu);
    for (int i = 25; i >= 0; i--) {
        if (nbits < MAX_BITS) bits[nbits++] = (uint8_t)((w >> i) & 1u);
    }
}

static uint16_t block_b(const rds_content_t *rc, int type, int ver, int low5) {
    return (uint16_t)(((type & 0xF) << 12) | ((ver & 1) << 11) | (rc->tp ? 0x400 : 0) |
                      ((rc->pty & 0x1F) << 5) | (low5 & 0x1F));
}

// One cycle of the programme: 4 x 0A (PS and AF), as many 2A as the text needs, 4A.
static void plan_add(const rds_content_t *rc) {
    // Method A list of 5 frequencies: header code 229 then the codes themselves.
    static const uint8_t af[8] = {229, 24, 25, 26, 27, 28, 205, 205};

    for (int seg = 0; seg < 4; seg++) {
        push_block(rc->pi, OFF_A);
        push_block(block_b(rc, 0, 0, (rc->ta ? 0x10 : 0) | 0x08 | (seg & 3)), OFF_B);
        push_block((uint16_t)(((uint16_t)af[2 * seg] << 8) | af[2 * seg + 1]), OFF_C);
        push_block((uint16_t)(((uint8_t)rc->ps[2 * seg] << 8) | (uint8_t)rc->ps[2 * seg + 1]), OFF_D);
    }

    int len  = (int)strlen(rc->rt);
    if (len > 63) len = 63;
    int segs = (len + 1 + 3) / 4;
    if (segs > 16) segs = 16;
    for (int seg = 0; seg < segs; seg++) {
        char c[4];
        for (int k = 0; k < 4; k++) {
            int idx = seg * 4 + k;
            c[k]    = (idx < len) ? rc->rt[idx] : ((idx == len) ? (char)0x0D : ' ');
        }
        push_block(rc->pi, OFF_A);
        push_block(block_b(rc, 2, 0, seg & 0xF), OFF_B);
        push_block((uint16_t)(((uint8_t)c[0] << 8) | (uint8_t)c[1]), OFF_C);
        push_block((uint16_t)(((uint8_t)c[2] << 8) | (uint8_t)c[3]), OFF_D);
    }

    int off_half = rc->off_min / 30;
    int neg      = off_half < 0;
    if (neg) off_half = -off_half;
    uint16_t b = block_b(rc, 4, 0, (rc->mjd >> 12) & 0x1F);
    uint16_t c = (uint16_t)(((uint16_t)(rc->mjd & 0xFFF) << 4) | ((rc->hour >> 1) & 0xF));
    uint16_t d = (uint16_t)(((rc->hour & 1) << 15) | ((rc->minute & 0x3F) << 9) |
                            (neg ? 0x100 : 0) | (off_half & 0x1F));
    push_block(rc->pi, OFF_A);
    push_block(b, OFF_B);
    push_block(c, OFF_C);
    push_block(d, OFF_D);
}

// ---- signal --------------------------------------------------------------------------------------

static void scatter(float *out, int n, double pos, double amp) {
    int i0 = (int)llround(pos);
    for (int m = -PULSE_HALF; m <= PULSE_HALF; m++) {
        int idx = i0 + m;
        if (idx >= 0 && idx < n) out[idx] += (float)(amp * (double)pulse_tab[m + PULSE_HALF]);
    }
}

void mpx_gen_init(int rate) {
    pulse_init(rate);
}

void mpx_gen(float *out, int n, const mpx_cfg_t *cfg, const rds_content_t *rc) {
    memset(out, 0, sizeof(float) * (size_t)n);

    const double eps = (double)cfg->ppm * 1e-6;
    const double fsx = (double)gen_rate * (1.0 + eps);
    const double td  = 1.0 / 1187.5;
    const double phi = (double)cfg->rds_phase_deg * GEN_PI / 180.0;

    if (cfg->rds_on) {
        nbits = 0;
        for (int r = 0; r < rc->reps && nbits < MAX_BITS - 200; r++) plan_add(rc);

        // Differential encoding (EN 50067 1.6), then the biphase impulse pairs of 1.7.
        const double amp = (double)cfg->rds * (double)pulse_scale;
        int          prev = 0;
        ntxbits = 0;
        for (int k = 0; k < nbits; k++) {
            int    t  = bits[k] ^ prev;
            prev      = t;
            if (ntxbits < MAX_BITS) txbits[ntxbits++] = (uint8_t)t;
            double t0 = (double)k * td;
            double s0 = t ? 1.0 : -1.0;
            scatter(out, n, t0 * fsx, s0 * amp);
            scatter(out, n, (t0 + 0.5 * td) * fsx, -s0 * amp);
        }
        // DSB-SC on 57 kHz.
        for (int i = 0; i < n; i++) {
            double t = (double)i / fsx;
            out[i]   = (float)((double)out[i] * cos(2.0 * GEN_PI * 57000.0 * t + phi));
        }
    }

    const double la     = (double)cfg->l_amp;
    const double ra     = (double)cfg->r_amp;
    const double lf     = (double)cfg->l_hz;
    const double rf     = (double)cfg->r_hz;
    const double pi_amp = (double)cfg->pilot;
    for (int i = 0; i < n; i++) {
        double t = (double)i / fsx;
        double l = la * sin(2.0 * GEN_PI * lf * t);
        double r = ra * sin(2.0 * GEN_PI * rf * t);
        double m = 0.5 * (l + r) + 0.5 * (l - r) * cos(2.0 * GEN_PI * 38000.0 * t);
        m += pi_amp * cos(2.0 * GEN_PI * 19000.0 * t);
        out[i] += (float)m;
    }
}
