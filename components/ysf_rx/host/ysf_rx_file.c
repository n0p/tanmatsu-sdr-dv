/*
 * ysf_rx_file.c - decode a 48 kHz discriminator recording.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Usage: ysf_rx_file <capture.wav|capture.raw> [--quiet]
 *
 * Accepts a mono/stereo 16-bit PCM WAV (the sigidwiki System Fusion capture is
 * one) or raw little-endian int16 mono at 48 kHz (the dsdcc .dis dumps).  The
 * input is scaled from int16 to the float domain the receiver expects; int16
 * full scale maps to +-pi radians, which keeps the nominal deviation of a real
 * signal (about 0.35 rad for 2.7 kHz at 48 kHz) in range.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ysf_rx.h"

#define BLOCK 4096
#define MAX_CHANNELS 2

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/* ------------------------------------------------------------------ */
/* WAV                                                               */
/* ------------------------------------------------------------------ */

struct wav_info {
    long data_offset;
    long data_size;
    int channels;
    int bits;
    long rate;
};

static int wav_parse(FILE *f, struct wav_info *w)
{
    uint8_t hdr[12];

    if (fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr))
        return -1;
    if (memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0)
        return -1;

    memset(w, 0, sizeof(*w));

    for (;;)
    {
        uint8_t ch[8];

        if (fread(ch, 1, sizeof(ch), f) != sizeof(ch))
            return -1;

        uint32_t size = rd32(ch + 4);
        long body = ftell(f);

        if (memcmp(ch, "fmt ", 4) == 0)
        {
            uint8_t fmt[40];
            uint32_t n = (size < sizeof(fmt)) ? size : (uint32_t)sizeof(fmt);

            if (fread(fmt, 1, n, f) != n)
                return -1;

            uint16_t format = rd16(fmt);

            w->channels = rd16(fmt + 2);
            w->rate = (long)rd32(fmt + 4);
            w->bits = rd16(fmt + 14);

            if (format != 1 || w->bits != 16 || w->channels < 1 ||
                w->channels > MAX_CHANNELS)
            {
                fprintf(stderr, "unsupported WAV: format %u, %d bits, %d ch\n",
                        format, w->bits, w->channels);
                return -1;
            }
        }
        else if (memcmp(ch, "data", 4) == 0)
        {
            w->data_offset = ftell(f);
            w->data_size = (long)size;
            return 0;
        }

        if (fseek(f, body + (long)size + (long)(size & 1u), SEEK_SET) != 0)
            return -1;
    }
}

/* ------------------------------------------------------------------ */
/* Callback                                                           */
/* ------------------------------------------------------------------ */

static int g_frames;
static int g_fich_ok;
static int g_fich_bad;
static int g_quiet;
static char g_last_dest[11], g_last_source[11];

static void on_frame(void *user, const ysf_frame_t *f)
{
    (void)user;

    g_frames++;

    if (f->fich.valid)
        g_fich_ok++;
    else
        g_fich_bad++;

    if (g_quiet)
        return;

    if (!f->fich.valid)
    {
        printf("#%u t=%.2fs sync=%u evm=%u%% FICH INVALID\n", f->index,
               (double)f->sample_index / 48000.0, f->sync_errors, f->evm);
        return;
    }

    printf("#%u t=%.2fs sync=%u evm=%u%% FI=%u CS=%u CM=%u BN=%u BT=%u "
           "FN=%u FT=%u Dev=%u MR=%u VoIP=%u DT=%u SQL=%u DGID=%u",
           f->index, (double)f->sample_index / 48000.0, f->sync_errors,
           f->evm, f->fich.fi, f->fich.cs, f->fich.cm, f->fich.bn, f->fich.bt,
           f->fich.fn, f->fich.ft, f->fich.narrow, f->fich.mr, f->fich.voip,
           f->fich.dt, f->fich.sql_disabled, f->fich.dgid);

    if (f->fich.dgid_valid)
        printf(" (DG-ID)");

    if (strcmp(f->call.dest, g_last_dest) != 0 ||
        strcmp(f->call.source, g_last_source) != 0)
    {
        printf(" DEST=\"%s\" SRC=\"%s\"", f->call.dest, f->call.source);
        memcpy(g_last_dest, f->call.dest, sizeof(g_last_dest));
        memcpy(g_last_source, f->call.source, sizeof(g_last_source));
    }

    if (f->voice_count > 0)
        printf(" voice=%u", f->voice_count);

    if (f->text_changed)
        printf(" TEXT");

    printf("\n");
}

/* ------------------------------------------------------------------ */

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        fprintf(stderr, "usage: %s <capture.wav|capture.raw> [--quiet]\n",
                argv[0]);
        return 2;
    }

    if ((argc > 2) && (strcmp(argv[2], "--quiet") == 0))
        g_quiet = 1;

    FILE *f = fopen(argv[1], "rb");

    if (f == NULL)
    {
        perror(argv[1]);
        return 2;
    }

    struct wav_info w;
    int is_wav = (wav_parse(f, &w) == 0);
    int channels = 1;

    if (is_wav)
    {
        if (w.rate != YSF_RX_SAMPLE_RATE)
        {
            fprintf(stderr, "%s: %ld Hz, need %d Hz\n", argv[1], w.rate,
                    YSF_RX_SAMPLE_RATE);
            return 2;
        }
        if (fseek(f, w.data_offset, SEEK_SET) != 0)
            return 2;

        channels = w.channels;
    }
    else
    {
        rewind(f);
        memset(&w, 0, sizeof(w));
    }

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    if (rx == NULL)
    {
        fprintf(stderr, "out of memory\n");
        return 2;
    }

    static int16_t pcm[BLOCK * MAX_CHANNELS];
    static float audio[BLOCK];
    int64_t total = 0;

    for (;;)
    {
        size_t n = fread(pcm, sizeof(int16_t), BLOCK * (size_t)channels, f);

        if (n == 0)
            break;

        size_t frames = n / (size_t)channels;

        for (size_t i = 0; i < frames; i++)
        {
            /* Channel 0; a stereo discriminator recording repeats it. */
            int16_t s = pcm[i * (size_t)channels];

            audio[i] = ((float)s / 32768.0f) * 3.14159265358979f;
        }

        ysf_rx_process_f32(rx, audio, frames);
        total += (int64_t)frames;
    }

    fclose(f);

    ysf_rx_status_t st;
    ysf_rx_get_status(rx, &st);

    printf("\n%lld samples (%.2f s), %d frames, %d FICH ok, %d FICH bad\n",
           (long long)total, (double)total / 48000.0, g_frames, g_fich_ok,
           g_fich_bad);
    printf("%u voice slots, %u data blocks, %u text messages, synced=%u\n",
           st.voice_slots, st.data_blocks, st.text_messages, st.synced);
    printf("library %s\n", ysf_rx_version());

    ysf_rx_destroy(rx);

    return (g_frames > 0) ? 0 : 1;
}
