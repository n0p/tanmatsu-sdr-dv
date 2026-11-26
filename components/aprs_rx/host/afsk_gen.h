/* afsk_gen - Bell 202 AFSK modulator used by the host tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#ifndef AFSK_GEN_H
#define AFSK_GEN_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t sample_rate; /* 48000 */
    double baud;          /* 1200; a little more or less simulates a clock error */
    double amp_start;     /* amplitude at the start, 1.0 = full scale */
    double amp_end;       /* amplitude at the end, for level ramps */
    double noise_rms;     /* white noise, RMS in full-scale units */
    double dc;            /* discriminator offset, full-scale units */
    uint32_t seed;        /* noise generator seed, 0 selects 1 */
} afsk_gen_cfg_t;

void afsk_gen_defaults(afsk_gen_cfg_t *cfg);

/* NRZI levels: a 0 bit flips the level, a 1 keeps it. levels[i] is 0 or 1. */
size_t afsk_gen_nrzi(uint8_t *levels, size_t cap, const uint8_t *bits,
                     size_t nbits, int start_level);

/* Modulate bits (already stuffed, flags included) into int16 samples.
 * Returns the number of samples written. */
size_t afsk_gen_modulate(int16_t *out, size_t cap, const uint8_t *bits,
                         size_t nbits, const afsk_gen_cfg_t *cfg);

/* White noise plus a constant, no signal: the receiver must stay quiet. */
size_t afsk_gen_noise(int16_t *out, size_t cap, double rms, double dc,
                      uint32_t seed);

#endif /* AFSK_GEN_H */
