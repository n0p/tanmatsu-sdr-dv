/*
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file p25_rx_file.c
 * @brief Decode a 48 kHz discriminator capture: a WAV (16-bit PCM mono) or a
 * raw s16le file.
 *
 *   ./build/p25_rx_file capture.wav [block]
 *
 * One line per frame, then the counters.  This is the harness of the OpenRTX
 * prototype (tests/host/p25_phy_host/main.c) on the component API: it tells a
 * receiver defect from a capture or audio-path defect.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "p25_rx.h"

static void on_frame(void *user, const p25_rx_frame_t *f)
{
    (void)user;

    printf("frame %-5s nac %03X sync %d bch %2d%s\n", p25_duid_name(f->duid),
           f->nac, f->syncErrors, f->bchErrors, f->inverted ? " inverted" : "");

    if (f->duid == P25_DUID_LDU1 || f->duid == P25_DUID_LDU2)
        printf("  voice %d/%d frames, %d bad, %d bits corrected\n",
               f->voiceCount, P25_RX_IMBE_PER_LDU, f->voiceBad, f->imbeErrors);
    if (f->lcValid)
        printf("  lc format %02X service %02X group %u source %u (rs %d)\n",
               f->lcFormat, f->lcService, f->talkgroup, (unsigned)f->source,
               f->lcRsErrors);
    if (f->hdu)
        printf("  hdu algid %02X key %04X group %u\n", f->hduAlgid, f->hduKeyid,
               f->hduGroup);
    if (f->tsbkValid)
        printf("  tsbk op %02X mfid %02X lb %d:", f->tsbkOpcode, f->tsbkMfid,
               f->tsbkLastBlock ? 1 : 0);
    if (f->tsbkValid)
    {
        for (int i = 0; i < P25_RX_TSBK_BYTES; i++)
            printf(" %02X", f->tsbk[i]);
        printf("\n");
    }
}

/** Skip a RIFF/WAVE header, if the file has one, and return the data offset. */
static long wav_data(FILE *fp, long size)
{
    unsigned char h[12];
    if (size < 12 || fread(h, 1, 12, fp) != 12)
        return 0;
    if (memcmp(h, "RIFF", 4) != 0 || memcmp(h + 8, "WAVE", 4) != 0)
        return 0;

    for (;;)
    {
        unsigned char c[8];
        if (fread(c, 1, 8, fp) != 8)
            return 0;
        unsigned long len = (unsigned long)c[4] | ((unsigned long)c[5] << 8) |
                            ((unsigned long)c[6] << 16) |
                            ((unsigned long)c[7] << 24);
        if (memcmp(c, "data", 4) == 0)
            return ftell(fp);
        if (fseek(fp, (long)len + (long)(len & 1), SEEK_CUR) != 0)
            return 0;
    }
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        fprintf(stderr, "usage: %s capture.wav|raw.s16le [block samples]\n",
                argv[0]);
        return 2;
    }

    FILE *fp = fopen(argv[1], "rb");
    if (fp == NULL)
    {
        perror(argv[1]);
        return 1;
    }
    if (fseek(fp, 0, SEEK_END) != 0)
        return 1;
    long size = ftell(fp);
    rewind(fp);

    long off = wav_data(fp, size);
    if (off > 0)
    {
        if (fseek(fp, off, SEEK_SET) != 0)
            return 1;
        size -= off;
    }
    else
    {
        rewind(fp);
    }

    size_t block = 960;
    if (argc > 2)
    {
        long b = strtol(argv[2], NULL, 0);
        if (b > 0 && b <= 48000)
            block = (size_t)b;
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

    static int16_t buf[48000];
    long left = size / 2;
    while (left > 0)
    {
        size_t want = (left > (long)block) ? block : (size_t)left;
        size_t got = fread(buf, sizeof(int16_t), want, fp);
        if (got == 0)
            break;
        p25_rx_process_s16(rx, buf, got);
        left -= (long)got;
    }
    fclose(fp);

    /* Flush the ring: the end of a file is not the end of a stream. */
    static const int16_t tail[1920];
    for (int i = 0; i < 4; i++)
        p25_rx_process_s16(rx, tail, 1920);

    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);
    printf("---\n");
    printf("samples %llu frames %u (ldu1 %u ldu2 %u hdu %u tsbk %u pdu %u tdu %u)\n",
           (unsigned long long)st.samples, st.frames, st.ldu1, st.ldu2, st.hdu,
           st.tsbk, st.pdu, st.tdu);
    printf("tsbk ok %u lc ok %u imbe %u (+%u bad, %u bits) rejects %u sync errs %u\n",
           st.tsbkValid, st.lcValid, st.imbeFrames, st.imbeBad, st.imbeBits,
           st.nidRejects, st.syncErrors);

    p25_rx_destroy(rx);
    return 0;
}
