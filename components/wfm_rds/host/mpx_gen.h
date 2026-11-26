// SPDX-License-Identifier: AGPL-3.0-only
// Synthetic WFM multiplex generator for the host tests.
//
// Produces a real 288 kHz signal exactly as EN 50067 / ITU-R BS.450 describe it:
// (L+R)/2 in baseband, (L-R)/2 double-sideband on 38 kHz, a 19 kHz pilot, and the RDS
// subcarrier on 57 kHz as shaped biphase symbols.
//
// The RDS data shaping follows EN 50067 1.7: each source bit becomes an impulse pair
// (+-1, one half bit period apart) filtered by a cosine taper H(f) = cos(pi f Td / 4)
// for |f| <= 2/Td.  The filter is synthesised here by numerical inverse transform, so
// the decoder sees a spectrum like a real transmitter's rather than a square wave.

#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pilot;          // 19 kHz pilot amplitude, fraction of full deviation (0.09 nominal)
    float rds;            // RDS peak deviation, fraction of full deviation (0.027 = 2 kHz)
    bool  rds_on;
    float rds_phase_deg;  // RDS subcarrier phase against 3x the pilot: 0 or 90
    float ppm;            // transmitter sample clock error against the receiver
    float l_amp, r_amp;   // audio amplitudes, 1.0 = full deviation
    float l_hz, r_hz;
} mpx_cfg_t;

typedef struct {
    uint16_t pi;
    int      pty;
    bool     tp;
    bool     ta;
    char     ps[9];   // 8 characters plus NUL
    char     rt[65];  // up to 64 characters plus NUL
    int      mjd, hour, minute, off_min;  // clock time, local time and offset
    int      reps;    // repetitions of the group cycle (each is 1.05 s)
} rds_content_t;

void mpx_gen_init(int rate);

// Fills out[0..n-1] with the composite signal.  The whole buffer is written.
void mpx_gen(float *out, int n, const mpx_cfg_t *cfg, const rds_content_t *rc);

// Independent implementation of the RDS check word (bit-serial LFSR form of the
// polynomial division), so that the test can cross-check the library's syndrome code.
uint16_t mpx_rds_check(uint16_t data);

// Debug aid: the transmitted bit sequence (after differential encoding), one bit per byte.
