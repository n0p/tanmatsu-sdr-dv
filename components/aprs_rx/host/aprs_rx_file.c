/* aprs_rx_file - decode APRS from a raw audio file.
 *
 * Input: mono signed 16 bit little endian samples, no header. 48 kHz by
 * default, which is what main/radio.c hands to the packet demodulators.
 *
 *   ./build/aprs_rx_file capture.raw
 *   ./build/aprs_rx_file --rate 9600 capture.raw
 *   cat capture.raw | ./build/aprs_rx_file -
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aprs_rx.h"

static unsigned g_packets;

static void on_packet(void *user, const aprs_packet_t *pkt)
{
    char line[512];

    (void)user;
    aprs_format_packet(pkt, line, sizeof(line));
    printf("%s\n", line);
    fflush(stdout);
    g_packets++;
}

static int usage(const char *argv0)
{
    fprintf(stderr,
            "usage: %s [--rate HZ] [-v] FILE|-\n"
            "  raw mono signed 16 bit little endian audio, 48 kHz default\n",
            argv0);
    return 2;
}

int main(int argc, char **argv)
{
    static int16_t buf[4096];
    const char *path = NULL;
    uint32_t rate = APRS_RX_SAMPLE_RATE_HZ;
    int verbose = 0;
    aprs_rx_config_t cfg;
    aprs_rx_status_t st;
    aprs_rx_t *rx;
    FILE *f;
    size_t got;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--rate") == 0) {
            if (i + 1 >= argc)
                return usage(argv[0]);
            rate = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "-v") == 0) {
            verbose = 1;
        } else if (argv[i][0] == '-' && strcmp(argv[i], "-") != 0) {
            return usage(argv[0]);
        } else {
            path = argv[i];
        }
    }

    if (path != NULL && strcmp(path, "-") != 0) {
        f = fopen(path, "rb");
        if (f == NULL) {
            perror(path);
            return 1;
        }
    } else {
        f = stdin;
    }

    memset(&cfg, 0, sizeof(cfg));
    cfg.packet_cb = on_packet;
    cfg.sample_rate_hz = rate;
    rx = aprs_rx_create(&cfg);
    if (rx == NULL) {
        fprintf(stderr, "aprs_rx: bad sample rate %lu Hz\n",
                (unsigned long)rate);
        if (f != stdin)
            fclose(f);
        return 1;
    }

    while ((got = fread(buf, sizeof(buf[0]), sizeof(buf) / sizeof(buf[0]), f)) > 0)
        aprs_rx_process_s16(rx, buf, (int)got);

    aprs_rx_get_status(rx, &st);
    fprintf(stderr,
            "%llu samples, %u bits, %u frames, %u bad FCS, %u aborts, "
            "%u overflows, %u parse errors\n",
            (unsigned long long)st.samples, (unsigned)st.bits,
            (unsigned)st.frames, (unsigned)st.bad_fcs, (unsigned)st.aborts,
            (unsigned)st.overflows, (unsigned)st.parse_errors);
    if (verbose) {
        for (unsigned i = 0; i < APRS_INFO_TYPE_COUNT; i++) {
            if (st.type_count[i] != 0u)
                fprintf(stderr, "  %-6s %u\n", aprs_info_type_name((aprs_info_type_t)i),
                        (unsigned)st.type_count[i]);
        }
        fprintf(stderr, "  level %.1f dBFS, locked %u, trim %.4f\n",
                (double)st.level_dbfs, (unsigned)st.locked,
                (double)st.timing_trim);
    }

    aprs_rx_destroy(rx);
    if (f != stdin)
        fclose(f);
    return (g_packets > 0u) ? 0 : 1;
}
