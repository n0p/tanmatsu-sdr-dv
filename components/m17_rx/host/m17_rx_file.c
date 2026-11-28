/*
 * m17_rx_file.c - decode an M17 discriminator capture.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 *   m17_rx_file [-i] [-f32] capture
 *
 * The capture is the discriminator at 48 kHz: by default signed 16 bit,
 * full scale = pi radians per sample (the "fm" tap of tools/tsdr.py cap);
 * -f32 reads float radians per sample.  -i: inverted discriminator.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m17_rx.h"

static unsigned long nGood, nBad;

static void on_lsf(void *u, const m17_lsf_t *l)
{
    (void)u;
    printf("LSF%s  %s -> %s  type %04X %s data %u enc %u meta %u CAN %u", l->from_lich ? " (LICH)" : "",
           l->src, l->dst, l->type, l->stream ? "stream" : "packet", l->data_type, l->encryption,
           l->subtype, l->can);
    if (l->ecd1[0])
        printf("  ECD %s %s", l->ecd1, l->ecd2);
    if (l->gnss_valid)
        printf("  GNSS %.5f %.5f", (double)l->lat, (double)l->lon);
    printf("\n");
}

static void on_stream(void *u, const m17_stream_frame_t *f)
{
    (void)u;
    if (f->good)
        nGood++;
    else
        nBad++;
    if (getenv("V"))
        printf("  FN %5u%s LICH %d vit %u evm %.3f %s\n", f->fn, f->last ? " last" : "",
               f->lich_cnt, f->viterbi_errors, (double)f->evm, f->good ? "" : "BAD");
}

static void on_packet(void *u, const m17_packet_t *p)
{
    (void)u;
    printf("PACKET proto %02X len %u CRC %s", p->protocol, p->len, p->crc_ok ? "ok" : "BAD");
    if (p->protocol == 0x05)
        printf("  SMS \"%.*s\"", (int)(p->len > 1 ? p->len - 1 : 0), (const char *)&p->data[1]);
    printf("\n");
}

static m17_rx_t *g_rx;

static void on_eot(void *u)
{
    (void)u;
    bool c;
    const char *t = m17_rx_text(g_rx, &c);
    printf("END  frames good %lu bad %lu%s%s%s\n", nGood, nBad, t[0] ? "  text \"" : "", t,
           t[0] ? "\"" : "");
    nGood = nBad = 0;
}

int main(int argc, char **argv)
{
    int inv = 0, f32 = 0;
    const char *path = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-i"))
            inv = 1;
        else if (!strcmp(argv[i], "-f32"))
            f32 = 1;
        else
            path = argv[i];
    }
    if (!path) {
        fprintf(stderr, "usage: %s [-i] [-f32] capture\n", argv[0]);
        return 2;
    }
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        perror(path);
        return 1;
    }

    m17_rx_config_t cfg;
    m17_rx_config_default(&cfg);
    cfg.polarity = inv ? M17_POLARITY_INVERTED : M17_POLARITY_NORMAL;
    cfg.on_lsf = on_lsf;
    cfg.on_stream = on_stream;
    cfg.on_packet = on_packet;
    cfg.on_eot = on_eot;
    m17_rx_t *rx = m17_rx_create(&cfg);
    if (!rx)
        return 1;
    g_rx = rx; /* the EOT callback reads the META text from it */

    float buf[4096];
    int16_t s16[4096];
    size_t n;
    for (;;) {
        if (f32) {
            n = fread(buf, sizeof(float), 4096, fp);
        } else {
            n = fread(s16, sizeof(int16_t), 4096, fp);
            for (size_t i = 0; i < n; i++)
                buf[i] = (float)s16[i] * (3.14159265f / 32767.0f);
        }
        if (n == 0)
            break;
        m17_rx_process_f32(rx, buf, n);
    }
    fclose(fp);

    m17_rx_status_t st;
    m17_rx_get_status(rx, &st);
    printf("total: syncs %u, LSF ok %u bad %u from LICH %u, stream %u (good %u), packets %u "
           "(ok %u), EOT %u, lost %u\n",
           st.syncs, st.lsf_ok, st.lsf_bad, st.lsf_lich, st.stream, st.stream_good, st.packets,
           st.packets_ok, st.eot, st.lost);
    m17_rx_destroy(rx);
    return 0;
}
