// SPDX-License-Identifier: AGPL-3.0-only
// Filter design and small maths helpers for the WFM stereo/RDS decoder.
//
// Single precision only: the ESP32-P4 has no double precision FPU, and the host build
// is compiled with -Wdouble-promotion so an accidental double stands out.

#include <math.h>
#include <string.h>

#include "wr_internal.h"

// atan2, maximum error about 1e-4 rad.  The polynomial and the range reduction are the
// ones already used by the receiver (main/dsp.h); atan2f() from libm is a double
// precision call on the ESP32-P4 and this runs once per sample.
float wr_atan2f(float y, float x) {
    float ax = fabsf(x), ay = fabsf(y);
    float mx = ax > ay ? ax : ay;
    float mn = ax > ay ? ay : ax;
    if (mx <= 0.0f) return 0.0f;
    float a = mn / mx;
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = 1.57079637f - r;
    if (x < 0.0f) r = 3.14159274f - r;
    return y < 0.0f ? -r : r;
}

// Modified Bessel function of the first kind, order 0 (power series, as in main/dsp.c).
static float bessel_i0(float x) {
    float sum = 1.0f, term = 1.0f;
    float q = x * x * 0.25f;
    for (int k = 1; k < 40; k++) {
        term *= q / ((float)k * (float)k);
        sum  += term;
        if (term < sum * 1e-9f) break;
    }
    return sum;
}

void wr_fir_design(float *h, int ntaps, float fc, float atten_db) {
    float beta;
    if (atten_db > 50.0f) {
        beta = 0.1102f * (atten_db - 8.7f);
    } else if (atten_db > 21.0f) {
        beta = 0.5842f * powf(atten_db - 21.0f, 0.4f) + 0.07886f * (atten_db - 21.0f);
    } else {
        beta = 0.0f;
    }
    float i0b  = bessel_i0(beta);
    float mid  = (float)(ntaps - 1) * 0.5f;
    float sum  = 0.0f;
    for (int i = 0; i < ntaps; i++) {
        float t    = (float)i - mid;
        float sinc = (fabsf(t) < 1e-6f) ? 2.0f * fc : sinf(2.0f * WR_PI_F * fc * t) / (WR_PI_F * t);
        float r    = mid > 0.0f ? t / mid : 0.0f;
        float w    = bessel_i0(beta * sqrtf(fmaxf(0.0f, 1.0f - r * r))) / i0b;
        h[i]       = sinc * w;
        sum       += h[i];
    }
    for (int i = 0; i < ntaps; i++) h[i] /= sum;
}

void wr_rrc_design(float *h, int ntaps, float rate, float bit_rate, float atten_db) {
    // EN 50067 1.7 puts a root raised cosine on the biphase impulses:
    //   H(f) = cos(pi f Td / 4) for |f| <= 2/Td,  Td = 1/bit_rate.
    // The receiver has to apply the same shape to close the eye; an integrate and dump
    // alone leaves the eye shut because the transmit pulse is only half of the Nyquist
    // pair.  Synthesised by numerical inverse transform, exactly as the host generator
    // does, then windowed to keep the truncation sidelobes below atten_db.
    float beta;
    if (atten_db > 50.0f) {
        beta = 0.1102f * (atten_db - 8.7f);
    } else if (atten_db > 21.0f) {
        beta = 0.5842f * powf(atten_db - 21.0f, 0.4f) + 0.07886f * (atten_db - 21.0f);
    } else {
        beta = 0.0f;
    }
    float i0b = bessel_i0(beta);
    float mid = (float)(ntaps - 1) * 0.5f;
    float td  = 1.0f / bit_rate;    // one data bit
    float b   = 2.0f * bit_rate;    // 2/Td, the edge of the RDS baseband
    const int steps = 256;
    float df  = b / (float)(steps - 1);

    for (int i = 0; i < ntaps; i++) {
        float t   = ((float)i - mid) / rate;
        float acc = 0.0f;
        for (int k = 0; k < steps; k++) {
            float f = b * (float)k / (float)(steps - 1);
            acc += cosf(WR_PI_F * f * td * 0.25f) * cosf(2.0f * WR_PI_F * f * t);
        }
        float r = mid > 0.0f ? ((float)i - mid) / mid : 0.0f;
        float w = bessel_i0(beta * sqrtf(fmaxf(0.0f, 1.0f - r * r))) / i0b;
        h[i]    = 2.0f * acc * df * w;
    }
}

void wr_biquad_lowpass(wr_biquad_t *q, float fc, float fs, float qv) {
    float w0 = 2.0f * WR_PI_F * fc / fs;
    float cs = cosf(w0), al = sinf(w0) / (2.0f * qv);
    float a0 = 1.0f + al;
    q->b0    = (1.0f - cs) * 0.5f / a0;
    q->b1    = (1.0f - cs) / a0;
    q->b2    = q->b0;
    q->a1    = -2.0f * cs / a0;
    q->a2    = (1.0f - al) / a0;
    q->z1 = q->z2 = 0.0f;
}

void wr_biquad_reset(wr_biquad_t *q) {
    q->z1 = q->z2 = 0.0f;
}

void wr_fir_init(wr_fir_t *f, int ntaps, int decim, float fc, float atten_db) {
    if (ntaps > WR_FIR_MAX_TAPS) ntaps = WR_FIR_MAX_TAPS;
    f->ntaps = ntaps;
    f->decim = decim;
    wr_fir_design(f->h, ntaps, fc, atten_db);
    wr_fir_reset(f);
}

void wr_fir_reset(wr_fir_t *f) {
    // Prime with ntaps-1 zeros so that the first output lines up with input sample 0,
    // and so that the decimation grid (0, decim, 2*decim, ...) never shifts.
    f->fill = f->ntaps - 1;
    memset(f->x, 0, sizeof(float) * (size_t)f->fill);
}

void wr_fir2_init(wr_fir2_t *f, int ntaps, int decim, float fc, float atten_db) {
    if (ntaps > WR_FIR_MAX_TAPS) ntaps = WR_FIR_MAX_TAPS;
    f->ntaps = ntaps;
    f->decim = decim;
    wr_fir_design(f->h, ntaps, fc, atten_db);
    wr_fir2_reset(f);
}

// Matched filter variant: the coefficients are the EN 50067 root raised cosine instead of
// a windowed sinc.  `rate` is the input rate of the filter.
void wr_fir2_init_mf(wr_fir2_t *f, int ntaps, int decim, float rate, float bit_rate, float atten_db) {
    if (ntaps > WR_FIR_MAX_TAPS) ntaps = WR_FIR_MAX_TAPS;
    f->ntaps = ntaps;
    f->decim = decim;
    wr_rrc_design(f->h, ntaps, rate, bit_rate, atten_db);
    wr_fir2_reset(f);
}

void wr_fir2_reset(wr_fir2_t *f) {
    f->fill = f->ntaps - 1;
    memset(f->xa, 0, sizeof(float) * (size_t)f->fill);
    memset(f->xb, 0, sizeof(float) * (size_t)f->fill);
}
