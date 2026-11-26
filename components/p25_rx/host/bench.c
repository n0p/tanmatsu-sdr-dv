/*
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file bench.c
 * @brief Throughput of the receiver on the host, and the cost of one instance.
 *
 * The number that matters is the realtime factor: the ESP32-P4 has no FPU
 * comparable to the host's, so the host figure is an upper bound and the
 * instruction count per sample (the .su files of build/host) is the number to compare
 * against the radio's budget.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "p25_gen.h"
#include "p25_rx.h"

static void on_frame(void *user, const p25_rx_frame_t *f)
{
    (void)user;
    (void)f;
}

static double now(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

int main(void)
{
    static int16_t pcm[P25_GEN_MAX_SAMPLES];
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);

    p25_gen_unpack(p25_gen_real_ldu1, bits);
    o.lead = 0;
    size_t n = p25_gen_c4fm(bits, 1.5, false, &o, pcm, sizeof(pcm) / 2);
    const size_t frame_len = (size_t)P25_FRAME_SYMBOLS * P25_GEN_SPS;
    if (n < frame_len)
    {
        fprintf(stderr, "not enough buffer\n");
        return 1;
    }

    p25_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    p25_rx_t *rx = p25_rx_create(&cfg);
    if (rx == NULL)
    {
        fprintf(stderr, "out of memory\n");
        return 1;
    }

    /* Thirty seconds of audio, fed in the 20 ms blocks of the radio.  The
     * frame is repeated on itself, so the stream is contiguous P25. */
    const size_t total = 30 * P25_RX_SAMPLE_RATE_HZ;
    const size_t block = 960;
    size_t pos = 0;
    double t0 = now();
    for (size_t fed = 0; fed < total; fed += block)
    {
        size_t left = block;
        while (left > 0)
        {
            size_t k = frame_len - pos;
            if (k > left)
                k = left;
            p25_rx_process_s16(rx, &pcm[pos], k);
            pos += k;
            left -= k;
            if (pos >= frame_len)
                pos = 0;
        }
    }
    double dt = now() - t0;

    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);

    double secs = (double)st.samples / P25_RX_SAMPLE_RATE_HZ;
    printf("instance      %zu bytes\n", p25_rx_instance_size());
    printf("audio         %.1f s in %.3f s of CPU\n", secs, dt);
    printf("throughput    %.1f x realtime, %.2f Msample/s\n", secs / dt,
           (double)st.samples / dt / 1e6);
    printf("frames        %u (%u ldu1, %u rejects)\n", st.frames, st.ldu1,
           st.nidRejects);

    p25_rx_destroy(rx);
    return 0;
}
