/* bench - throughput of the APRS receiver on one core.
 *
 * A one second burst is built once and fed to the receiver REPS times; the
 * reported real time factor is how many times faster than real time the
 * demodulator and parser run at 48 kHz.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "afsk_gen.h"
#include "aprs_rx.h"
#include "ax25_gen.h"

#define CAP 96000
#define REPS 200

static int16_t g_tx[CAP];
static unsigned long g_packets;

static void on_packet(void *user, const aprs_packet_t *pkt)
{
    (void)user;
    (void)pkt;
    g_packets++;
}

static double now_s(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1e-9;
}

int main(void)
{
    static uint8_t frame[512];
    static uint8_t bits[20000];
    static const char info[] =
        "!4026.00N/00342.00W>benchmark beacon running at 1200 baud with a "
        "reasonably long comment";
    afsk_gen_cfg_t gc;
    aprs_rx_config_t rc;
    aprs_rx_status_t st;
    aprs_rx_t *rx;
    size_t flen, nbits, n;
    double t0, t1;

    flen = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", NULL, 0,
                       info, sizeof(info) - 1u);
    if (flen == 0u) {
        fprintf(stderr, "bench: frame does not fit\n");
        return 1;
    }
    nbits = ax25_gen_bits(bits, sizeof(bits), 0, frame, flen, 16, 8);
    if (nbits == 0u) {
        fprintf(stderr, "bench: bit stream does not fit\n");
        return 1;
    }

    afsk_gen_defaults(&gc);
    gc.amp_start = 0.5;
    gc.amp_end = 0.5;
    gc.noise_rms = 0.005;
    n = afsk_gen_modulate(g_tx, CAP, bits, nbits, &gc);
    if (n == 0u) {
        fprintf(stderr, "bench: no audio\n");
        return 1;
    }

    memset(&rc, 0, sizeof(rc));
    rc.packet_cb = on_packet;
    rx = aprs_rx_create(&rc);
    if (rx == NULL) {
        fprintf(stderr, "bench: receiver allocation failed\n");
        return 1;
    }

    /* warm the caches and the bit clock before timing */
    aprs_rx_process_s16(rx, g_tx, (int)n);
    aprs_rx_reset(rx);

    t0 = now_s();
    for (int i = 0; i < REPS; i++)
        aprs_rx_process_s16(rx, g_tx, (int)n);
    t1 = now_s();

    aprs_rx_get_status(rx, &st);
    double secs = t1 - t0;
    double rate = (double)n * (double)REPS / secs;

    printf("bench: %u samples per burst, %d bursts, %.3f s\n",
           (unsigned)n, REPS, secs);
    printf("bench: %.2f Msample/s, %.0f x real time at 48 kHz, "
           "%.0f packets/s\n",
           rate / 1e6, rate / (double)APRS_RX_SAMPLE_RATE_HZ,
           (double)g_packets / secs);
    printf("bench: %u frames, %u bad FCS in the last burst\n",
           (unsigned)st.frames, (unsigned)st.bad_fcs);

    aprs_rx_destroy(rx);
    return (st.frames > 0u) ? 0 : 1;
}
