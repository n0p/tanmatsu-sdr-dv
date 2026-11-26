/*
 * Throughput benchmark for the NXDN48 receiver.
 *
 * Reports the state footprint and the demodulation rate on the OpenRTX air
 * capture and on a synthetic 6 frame stream, in samples/s and as a multiple
 * of real time at 48 kHz.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "nxdn_rx.h"
#include "nxdn_gen.h"

#ifndef NXDN_ASSETS
#define NXDN_ASSETS "assets"
#endif

#define REPS 50

static double now_s(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);

    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

static void sink(void *user, const nxdn_frame_t *f)
{
    (void)f;
    (*(unsigned *)user)++;
}

static void run(const char *name, const int16_t *pcm, size_t n)
{
    nxdn_rx_config_t cfg;
    unsigned frames = 0;
    double t0, dt;

    nxdn_rx_config_default(&cfg);
    cfg.on_frame = sink;
    cfg.user = &frames;

    nxdn_rx_t *rx = nxdn_rx_create(&cfg);

    if (rx == NULL) {
        printf("%-10s: out of memory\n", name);
        return;
    }

    /* Warm up the caches and the branch predictors. */
    nxdn_rx_process_s16(rx, pcm, n);
    nxdn_rx_reset(rx);
    frames = 0;

    t0 = now_s();
    for (int i = 0; i < REPS; i++) {
        nxdn_rx_reset(rx);
        nxdn_rx_process_s16(rx, pcm, n);
    }
    dt = now_s() - t0;

    const double rate = ((double)n * (double)REPS) / dt;
    const double per_frame = dt / ((double)REPS * (double)frames);

    printf("%-10s: %8.2f Msample/s  %6.1f x real time  "
           "%7.1f us per 48 kHz frame  (%u frames)\n",
           name, rate / 1e6, rate / 48000.0, per_frame * 1e6, frames);

    nxdn_rx_destroy(rx);
}

int main(void)
{
    nxdn_rx_status_t st;
    nxdn_rx_t *rx = nxdn_rx_create(NULL);

    nxdn_rx_get_status(rx, &st);
    printf("state: %zu bytes, synced %u\n", nxdn_rx_state_size(), st.synced);
    nxdn_rx_destroy(rx);

    /* Synthetic stream: 6 frames of voice. */
    {
        gen_frame_t g[6];
        gen_channel_t ch;
        const size_t n = gen_stream_samples(6);
        int16_t *pcm = (int16_t *)malloc(n * sizeof(int16_t));

        memset(&ch, 0, sizeof(ch));
        ch.outer = 2600.0f;
        ch.noise = 400.0f;
        ch.seed = 0x1234u;
        for (int i = 0; i < 6; i++) {
            memset(&g[i], 0, sizeof(g[i]));
            g[i].rfch = 2;
            g[i].usc = 2;
            g[i].steal = 3;
            g[i].sr = (uint8_t)i;
            for (int v = 0; v < 4; v++)
                for (int b = 0; b < NXDN_RX_AMBE_BYTES; b++)
                    g[i].ambe[v][b] = (uint8_t)(i * 16 + v * 4 + b);
        }
        gen_stream(g, 6, &ch, pcm);
        run("synthetic", pcm, n);
        free(pcm);
    }

    /* Air capture. */
    {
        FILE *f = fopen(NXDN_ASSETS "/nxdn_air_frame.wav", "rb");

        if (f == NULL) {
            printf("air       : capture not found\n");
        } else {
            fseek(f, 0, SEEK_END);
            const long size = ftell(f);
            const size_t n = (size_t)((size - 44) / 2);
            int16_t *pcm = (int16_t *)malloc(n * sizeof(int16_t));

            fseek(f, 44, SEEK_SET);
            if (fread(pcm, 2, n, f) == n)
                run("air", pcm, n);
            fclose(f);
            free(pcm);
        }
    }

    return 0;
}
