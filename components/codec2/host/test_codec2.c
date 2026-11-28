/*
 * test_codec2.c - the component's Codec 2 against the upstream tree.
 *
 * SPDX-License-Identifier: LGPL-2.1-only
 *
 * Built twice by the Makefile: once from components/codec2 with the flags of
 * the ESP-IDF build (CMakeLists.txt), once from reference/codec2-dev/src as a
 * plain desktop library.  Both encode the same speech file and decode it in
 * 3200 and 1600 mode, writing the decoded audio; the Makefile then requires
 * the two outputs to be identical, and the M17 stream framing (8 bytes per
 * 20 ms in 3200, 8 bytes per 40 ms in 1600) to hold.
 *
 *   test_codec2 speech.wav out_prefix
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "codec2.h"

static int run(int mode, const char *mname, const short *pcm, long n, const char *prefix)
{
    struct CODEC2 *c = codec2_create(mode);
    if (!c) {
        printf("codec2_create(%s) failed\n", mname);
        return 1;
    }
    const int ns = codec2_samples_per_frame(c);
    const int nb = codec2_bytes_per_frame(c);
    const int want_ns = (mode == CODEC2_MODE_3200) ? 160 : 320;
    if (ns != want_ns || nb != 8) {
        printf("%s: %d samples / %d bytes per frame, want %d / 8\n", mname, ns, nb, want_ns);
        return 1;
    }

    char path[512];
    snprintf(path, sizeof(path), "%s_%s.raw", prefix, mname);
    FILE *o = fopen(path, "wb");
    if (!o)
        return 1;

    unsigned char bits[8];
    short out[320];
    long frames = 0;
    double rms = 0;
    clock_t t = 0;
    for (long i = 0; i + ns <= n; i += ns) {
        codec2_encode(c, bits, (short *)&pcm[i]);
        clock_t t0 = clock();
        codec2_decode(c, out, bits);
        t += clock() - t0;
        fwrite(out, sizeof(short), (size_t)ns, o);
        for (int k = 0; k < ns; k++)
            rms += (double)out[k] * out[k];
        frames++;
    }
    fclose(o);
    codec2_destroy(c);
    rms = frames ? __builtin_sqrt(rms / (double)(frames * ns)) : 0;
    printf("  %s: %ld frames, decoded rms %.0f, %.1f us per decoded frame on this host\n", mname,
           frames, rms, 1e6 * (double)t / CLOCKS_PER_SEC / (double)(frames ? frames : 1));
    return rms > 300 ? 0 : 1; /* speech, not silence */
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: %s speech.wav out_prefix\n", argv[0]);
        return 2;
    }
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 2;
    }
    fseek(f, 0, SEEK_END);
    long bytes = ftell(f) - 44;
    fseek(f, 44, SEEK_SET);
    short *pcm = malloc((size_t)bytes);
    long n = (long)fread(pcm, sizeof(short), (size_t)bytes / 2, f);
    fclose(f);

    int fails = run(CODEC2_MODE_3200, "3200", pcm, n, argv[2]);
    fails += run(CODEC2_MODE_1600, "1600", pcm, n, argv[2]);
    free(pcm);
    return fails;
}
