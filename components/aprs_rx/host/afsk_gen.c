/* afsk_gen - Bell 202 AFSK modulator used by the host tests.
 *
 * Continuous phase FSK, mark 1200 Hz, space 2200 Hz, NRZI from the bit
 * stream, 40 samples per bit at 48 kHz with a fractional bit clock so that a
 * transmitter clock error can be simulated. Optional white noise, level ramp
 * and DC offset, all deterministic for a given seed.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <math.h>
#include <string.h>

#include "afsk_gen.h"

#define TWO_PI 6.283185307179586

void afsk_gen_defaults(afsk_gen_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->sample_rate = 48000u;
    cfg->baud = 1200.0;
    cfg->amp_start = 0.5;
    cfg->amp_end = 0.5;
    cfg->seed = 1u;
}

size_t afsk_gen_nrzi(uint8_t *levels, size_t cap, const uint8_t *bits,
                     size_t nbits, int start_level)
{
    int level = start_level ? 1 : 0;

    if (nbits > cap)
        return 0;
    for (size_t i = 0; i < nbits; i++) {
        if (bits[i] == 0u)
            level = !level;
        levels[i] = (uint8_t)level;
    }
    return nbits;
}

static double rnd_unit(uint32_t *state)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return (double)(x >> 8) * (1.0 / 16777216.0) + 1e-12;
}

static double rnd_gauss(uint32_t *state)
{
    double u1 = rnd_unit(state);
    double u2 = rnd_unit(state);
    return sqrt(-2.0 * log(u1)) * cos(TWO_PI * u2);
}

size_t afsk_gen_modulate(int16_t *out, size_t cap, const uint8_t *bits,
                         size_t nbits, const afsk_gen_cfg_t *cfg)
{
    const double spb = (double)cfg->sample_rate / cfg->baud;
    const double total = (double)nbits * spb;
    double phase = 0.0;
    uint32_t state = (cfg->seed == 0u) ? 1u : cfg->seed;
    uint32_t done = 0;
    uint8_t level = 1;
    size_t n = 0;

    for (size_t i = 0; i < nbits && n < cap; i++) {
        uint32_t target = (uint32_t)((double)(i + 1u) * spb + 0.5);
        uint32_t count = target - done;
        double freq;

        done = target;
        if (bits[i] == 0u)
            level = (uint8_t)!level;
        freq = level ? 1200.0 : 2200.0;

        const double inc = TWO_PI * freq / (double)cfg->sample_rate;
        for (uint32_t k = 0; k < count && n < cap; k++) {
            double frac = (total > 0.0) ? (double)n / total : 0.0;
            double amp = cfg->amp_start + (cfg->amp_end - cfg->amp_start) * frac;
            double v = amp * sin(phase) + cfg->dc
                     + cfg->noise_rms * rnd_gauss(&state);
            double s = v * 32767.0;

            if (s > 32767.0)
                s = 32767.0;
            if (s < -32768.0)
                s = -32768.0;
            out[n++] = (int16_t)((s >= 0.0) ? s + 0.5 : s - 0.5);

            phase += inc;
            if (phase > TWO_PI)
                phase -= TWO_PI;
        }
    }
    return n;
}

/* White noise plus a constant, no signal: the receiver must stay quiet. */
size_t afsk_gen_noise(int16_t *out, size_t cap, double rms, double dc,
                      uint32_t seed)
{
    uint32_t state = (seed == 0u) ? 1u : seed;
    size_t n = 0;

    while (n < cap) {
        double s = (dc + rms * rnd_gauss(&state)) * 32767.0;

        if (s > 32767.0)
            s = 32767.0;
        if (s < -32768.0)
            s = -32768.0;
        out[n++] = (int16_t)((s >= 0.0) ? s + 0.5 : s - 0.5);
    }
    return n;
}
