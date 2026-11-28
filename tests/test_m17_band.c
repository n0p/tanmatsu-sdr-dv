// SPDX-License-Identifier: AGPL-3.0-only
// Host check of the M17 channel band: the application's own channel filter (main/dsp.c cfir, 64
// taps at 48 kHz, half width from mode_band_hz()) and discriminator (fmdisc_run) in front of the
// M17 receiver, for a range of half widths, carrier offsets and noise levels. It prints the table
// the M17 band in main/radio.c was chosen from, and fails if the chosen width loses frames that a
// clean signal 2 kHz off frequency should give.
//
// Build (from the repository root; components/m17_rx/host must be built first, `make -C
// components/m17_rx/host`):
//   gcc -O2 -Imain -Icomponents/m17_rx/include -Icomponents/m17_rx/libm17 -Icomponents/m17_rx/host \
//       tests/test_m17_band.c main/dsp.c components/m17_rx/host/build/m17_tx.o \
//       components/m17_rx/host/build/libm17_rx.a -lm -o /tmp/test_m17_band && /tmp/test_m17_band

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dsp.h"
#include "m17.h"
#include "m17_rx.h"
#include "m17_tx.h"

// Must match the MODE_M17 case of mode_band_hz() in main/radio.c.
#define M17_HALF_HZ 5500.0f

#define FRAMES 50
static int good;

static void on_stream(void* u, const m17_stream_frame_t* f) {
    (void)u;
    int ok = 1;
    for (int i = 0; i < 16; i++) ok = ok && f->payload[i] == (uint8_t)(f->fn * 7 + i * 13 + 1);
    if (ok && f->good) good++;
}

static int8_t sym[192 * (FRAMES + 4)];
static float  iq[2 * 48000 * 3];
static cf32_t cin[48000 * 3], cout_[48000 * 3];
static float  disc[48000 * 3];

static int run(const int8_t* s, size_t ns, float half, double foff, double cnr, uint32_t seed) {
    m17_chan_t ch;
    m17_chan_default(&ch);
    ch.foff_hz = foff;
    ch.cnr_db  = cnr;
    ch.seed    = seed;
    ch.iq      = iq;
    size_t n   = m17_tx_render(s, ns, &ch, 4800, 4800, NULL, sizeof(cin) / sizeof(cin[0]));
    for (size_t i = 0; i < n; i++) {
        cin[i].re = iq[2 * i];
        cin[i].im = iq[2 * i + 1];
    }
    cfir_t f;
    cfir_init(&f, 64, 1, (int)n);
    cfir_design(&f, half / 48000.0f, 60.0f);
    int      m  = cfir_run(&f, cin, (int)n, cout_);
    fmdisc_t fd = {{1.0f, 0.0f}};
    for (int i = 0; i < m; i++) disc[i] = fmdisc_run(&fd, cout_[i]);

    good = 0;
    m17_rx_config_t cfg;
    m17_rx_config_default(&cfg);
    cfg.on_stream = on_stream;
    m17_rx_t* rx  = m17_rx_create(&cfg);
    m17_rx_process_f32(rx, disc, (size_t)m);
    m17_rx_destroy(rx);
    return good;
}

int main(void) {
    size_t n = 0;
    lsf_t  l;
    uint8_t meta[14] = {0};
    set_LSF(&l, "N0P", "@ALL", M17_TYPE_STREAM | M17_TYPE_VOICE, meta);
    gen_preamble_i8(sym, (uint32_t[]){0}, PREAM_LSF);
    n = 192;
    gen_frame_i8(&sym[n], NULL, FRAME_LSF, &l, 0, 0);
    n += 192;
    for (int f = 0; f < FRAMES; f++) {
        uint8_t p[16];
        for (int i = 0; i < 16; i++) p[i] = (uint8_t)(f * 7 + i * 13 + 1);
        gen_frame_i8(&sym[n], p, FRAME_STR, &l, (uint8_t)(f % 6), (uint16_t)(f | (f == FRAMES - 1 ? 0x8000 : 0)));
        n += 192;
    }
    uint32_t c = 0;
    gen_eot_i8(&sym[n], &c);
    n += c;

    static const float  halves[] = {4500, 5000, 5500, 6250, 7500};
    static const double offs[]   = {0, 1000, 2000, 2500};
    static const double cnrs[]   = {5, 8};
    const int           seeds    = 6;
    int                 fails    = 0;

    printf("M17 through the application's channel filter and discriminator: good frames, %% of %d\n",
           FRAMES * seeds);
    for (int ci = 0; ci < 2; ci++) {
        printf("CNR %.0f dB (12.5 kHz)  ", cnrs[ci]);
        for (int o = 0; o < 4; o++) printf("%7.0f Hz", offs[o]);
        printf("\n");
        for (int h = 0; h < 5; h++) {
            printf("  half %5.0f Hz%s ", (double)halves[h], halves[h] == M17_HALF_HZ ? " *" : "  ");
            for (int o = 0; o < 4; o++) {
                int g = 0;
                for (int s = 1; s <= seeds; s++) g += run(sym, n, halves[h], offs[o], cnrs[ci], (uint32_t)(s * 101 + h));
                printf("%9d%%", g * 100 / (FRAMES * seeds));
                if (halves[h] == M17_HALF_HZ && cnrs[ci] >= 8 && offs[o] <= 2000 && g < FRAMES * seeds) {
                    fails++;
                }
            }
            printf("\n");
        }
    }
    printf("%s\n", fails ? "FAIL: the chosen band loses frames at CNR 8 dB within 2 kHz" : "PASS");
    return fails ? 1 : 0;
}
