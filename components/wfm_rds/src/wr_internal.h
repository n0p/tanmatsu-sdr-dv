// SPDX-License-Identifier: AGPL-3.0-only
// Internal types shared by the WFM stereo and RDS halves of the decoder.
//
// Everything here is fixed size and lives inside the one static decoder state: no
// allocation happens outside wfm_rds_init() (which allocates nothing at all).

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "wfm_rds.h"

#define WR_PI_F 3.14159265358979f

// The longest FIR in the decoder: the 15 kHz audio filter at 288 kHz needs 96 taps
// for 60 dB.  The RDS channel filter uses 64.
#define WR_FIR_MAX_TAPS 192

// ---- biquad (RBJ cookbook, direct form II transposed) --------------------------------------------

typedef struct {
    float b0, b1, b2, a1, a2;
    float z1, z2;
} wr_biquad_t;

void wr_biquad_lowpass(wr_biquad_t *q, float fc, float fs, float qv);
void wr_biquad_reset(wr_biquad_t *q);

static inline float wr_biquad_run(wr_biquad_t *q, float x) {
    float y = q->b0 * x + q->z1;
    q->z1   = q->b1 * x - q->a1 * y + q->z2;
    q->z2   = q->b2 * x - q->a2 * y;
    return y;
}

// ---- helper maths --------------------------------------------------------------------------------

// atan2 with about 1e-4 rad of error, for the PLL phase detectors.  Same polynomial as
// main/dsp.h: libm atan2f() is a double-precision function on the ESP32-P4.
float wr_atan2f(float y, float x);

// Kaiser windowed-sinc low-pass, fc normalised to the sample rate (0..0.5), taps
// normalised to unity DC gain.  Design copied from main/dsp.c.
void wr_fir_design(float *h, int ntaps, float fc, float atten_db);

// The EN 50067 1.7 root raised cosine, sampled at `rate`; the data bit rate sets both its
// width (2/bit_rate) and the cosine taper.  Not normalised: this is a matched filter, its
// absolute gain is irrelevant.
void wr_rrc_design(float *h, int ntaps, float rate, float bit_rate, float atten_db);

// ---- decimating FIR ------------------------------------------------------------------------------

typedef struct {
    float h[WR_FIR_MAX_TAPS];
    float x[WR_FIR_MAX_TAPS];  // ntaps-1 samples of history plus the samples just pushed
    int   ntaps;
    int   decim;
    int   fill;
} wr_fir_t;

void wr_fir_init(wr_fir_t *f, int ntaps, int decim, float fc, float atten_db);
void wr_fir_reset(wr_fir_t *f);

// Push one sample; returns true and writes *out once every `decim` inputs.
static inline bool wr_fir_push(wr_fir_t *f, float x, float *out) {
    f->x[f->fill++] = x;
    if (f->fill < f->ntaps) return false;
    float acc = 0.0f;
    for (int j = 0; j < f->ntaps; j++) acc += f->h[j] * f->x[j];
    *out = acc;
    for (int j = 0; j < f->ntaps - f->decim; j++) f->x[j] = f->x[j + f->decim];
    f->fill = f->ntaps - f->decim;
    return true;
}

// Two streams through the same filter, one pass over the coefficients (the stereo
// dematrix needs L+R and L-R with exactly the same phase response).
typedef struct {
    float h[WR_FIR_MAX_TAPS];
    float xa[WR_FIR_MAX_TAPS];
    float xb[WR_FIR_MAX_TAPS];
    int   ntaps;
    int   decim;
    int   fill;
} wr_fir2_t;

void wr_fir2_init(wr_fir2_t *f, int ntaps, int decim, float fc, float atten_db);
// Same, with the EN 50067 1.7 root raised cosine as the response (the RDS matched filter).
void wr_fir2_init_mf(wr_fir2_t *f, int ntaps, int decim, float rate, float bit_rate, float atten_db);
void wr_fir2_reset(wr_fir2_t *f);

static inline bool wr_fir2_push(wr_fir2_t *f, float a, float b, float *oa, float *ob) {
    f->xa[f->fill] = a;
    f->xb[f->fill] = b;
    f->fill++;
    if (f->fill < f->ntaps) return false;
    float aa = 0.0f, ab = 0.0f;
    for (int j = 0; j < f->ntaps; j++) {
        aa += f->h[j] * f->xa[j];
        ab += f->h[j] * f->xb[j];
    }
    *oa = aa;
    *ob = ab;
    for (int j = 0; j < f->ntaps - f->decim; j++) {
        f->xa[j] = f->xa[j + f->decim];
        f->xb[j] = f->xb[j + f->decim];
    }
    f->fill = f->ntaps - f->decim;
    return true;
}

// ---- RDS -----------------------------------------------------------------------------------------

// Internal RDS sample rate.  The biphase impulse rate is 2375 Hz, so 24 kHz leaves 10.1
// samples per impulse interval for the interpolating timing loop.
#define WR_RDS_RATE 24000

// Rate the matched filter runs at, before the last 2:1 decimation.
#define WR_RDS_MF_RATE 48000

typedef struct {
    wr_fir2_t fir1;  // 57 kHz mixer output -> 48 kHz, 6:1, anti-alias
    wr_fir2_t fir2;  // root raised cosine matched filter, 48 kHz -> 24 kHz, 2:1

    // block synchronisation
    uint32_t shreg;  // last 26 bits, newest in bit 0
    int      state;  // 0 search, 1 got A/wait B, 2 locked
    int      cnt;    // bits since the last block boundary
    int      pos;    // 0 A, 1 B, 2 C, 3 D
    uint8_t  mask;   // blocks of the current group that passed the CRC
    int      bad;    // consecutive bad blocks (resync when it gets large)
    bool     ver_b;  // version bit of the group in progress
    uint16_t grp[4];

    // bit recovery: the biphase stream, one correlator output per data bit at 1187.5 Hz
    float    ring[32];  // last 32 matched filter outputs, indexed by (nsmp & 31)
    uint32_t nsmp;
    float    next_t;   // sample position of the next bit instant
    float    step;     // samples per bit, nominally 24000/1187.5
    bool     locked;   // false while the eight phase acquisition is running
    float    acq[8];   // |correlator| summed for each candidate phase
    int      acq_n;    // bits probed so far
    float    mm_m;     // previous correlator output, for the M&M detector
    int      mm_a;     // and its sign
    int      prev_bit;  // last transmitted bit, for the differential decode
    float    mag;      // running mean |correlator| output, for the loop gain
    float    tint;

    // carrier recovery on the squared baseband (BPSK, so z^2 removes the data)
    float cp, sp;
    float cw;
    float cint;
    wr_biquad_t sq_i[2];
    wr_biquad_t sq_q[2];

    // group assembly
    char    ps[WFM_RDS_PS_LEN + 1];
    uint8_t ps_mask;
    char    rt[WFM_RDS_RT_LEN];
    uint64_t rt_mask;
    int     rt_term;  // index of the 0x0D terminator, -1 while none
    bool    rt_ab;
    bool    rt_ab_seen;
    uint16_t af_list[WFM_RDS_AF_MAX];
    uint8_t  af_count;
    uint8_t  af_want;
    bool     af_open;
    bool     lfmf_skip;

    int  win_total;
    int  win_bad;
    bool started;

    wfm_rds_info_t info;
} wr_rds_t;

void wr_rds_init(wr_rds_t *r, int input_rate);
void wr_rds_reset(wr_rds_t *r);
// One 288 kHz sample with the recovered 3x pilot carrier (cos/sin of 3 theta).
void wr_rds_feed(wr_rds_t *r, float x, float c3, float s3);

// CRC-10 syndrome of a 26-bit RDS block: equals the offset word of the block when the
// block is intact (EN 50067 annex B).  Also used by the host test's encoder.
uint16_t wr_rds_syndrome(uint32_t block26);
