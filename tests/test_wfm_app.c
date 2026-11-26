// SPDX-License-Identifier: AGPL-3.0-only
// Host test for the WFM application glue (main/wfm_app.c).
//
// Same synthetic multiplex as the decoder tests: 1 kHz left, 2 kHz right, 19 kHz pilot,
// 38 kHz DSB-SC difference channel and a real RDS group cycle (0A with PS and AF, 2A with
// radio text, 4A with clock time).  The multiplex goes through wfm_app_process() in
// 4096-sample chunks, exactly as the receiver calls it, and the interleaved output and the
// five decoder panel lines are checked.
//
// Build (from the repository root):
//   cc -std=c11 -O2 -Wall -Wextra -Werror -Wdouble-promotion
//      -Imain -Icomponents/wfm_rds/include -Icomponents/wfm_rds/host
//      tests/test_wfm_app.c main/wfm_app.c components/wfm_rds/src/*.c
//      components/wfm_rds/host/mpx_gen.c -lm -o test_wfm_app

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mode_ext.h"
#include "mpx_gen.h"

#define MPX_RATE 288000
#define OUT_RATE 48000
#define SECONDS  4
#define CHUNK    4096  // MPX samples per wfm_app_process() call, as in radio.c

#define PI_F 3.14159265358979f

static int checks, failures;

static void check(bool ok, const char *what) {
    checks++;
    if (ok) {
        printf("  ok    %s\n", what);
    } else {
        failures++;
        printf("  FAIL  %s\n", what);
    }
}

// Amplitude of one frequency in one channel of an interleaved stereo stream (Goertzel).
static float tone_amp(const int16_t *x, int frames, int channel, float hz) {
    float w     = 2.0f * PI_F * hz / (float)OUT_RATE;
    float coeff = 2.0f * cosf(w);
    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < frames; i++) {
        float s0 = (float)x[2 * i + channel] + coeff * s1 - s2;
        s2       = s1;
        s1       = s0;
    }
    float m2 = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    if (m2 < 0.0f) m2 = 0.0f;
    return 2.0f * sqrtf(m2) / (float)frames;
}

static const rds_content_t k_content = {
    .pi      = 0x54A9,
    .pty     = 10,  // Pop Music
    .tp      = true,
    .ta      = false,
    .ps      = "TEST-FM ",
    .rt      = "Hello from Tanmatsu SDR!",
    .mjd     = 60476,  // 2024-06-15
    .hour    = 12,
    .minute  = 34,
    .off_min = 120,  // UTC+2
    .reps    = 4,
};

// Length of a panel line, which the caller has zeroed and wfm_app_panel() NUL terminates.
static size_t line_len(const char *line) {
    const char *nul = memchr(line, '\0', MODE_PANEL_LEN);
    return nul ? (size_t)(nul - line) : MODE_PANEL_LEN;
}

int main(void) {
    printf("wfm_app host test\n\n");

    check(!wfm_app_init(12345), "wfm_app_init rejects an unsupported MPX rate");
    char early[MODE_PANEL_LINES][MODE_PANEL_LEN];
    memset(early, 0, sizeof early);
    wfm_app_panel(early);
    check(strstr(early[0], "not available") != NULL, "panel reports an unavailable decoder before init");
    check(wfm_app_init(MPX_RATE), "wfm_app_init accepts 288 kHz");

    const int n = SECONDS * MPX_RATE;
    float    *mpx = malloc(sizeof(float) * (size_t)n);
    int16_t  *pcm = malloc(sizeof(int16_t) * 2u * (size_t)(n / 6 + 16));
    if (!mpx || !pcm) {
        printf("  FAIL  out of memory\n");
        free(mpx);
        free(pcm);
        return 1;
    }

    mpx_cfg_t cfg = {
        .pilot         = 0.09f,
        .rds           = 0.027f,
        .rds_on        = true,
        .rds_phase_deg = 0.0f,
        .ppm           = 0.0f,
        .l_amp         = 0.4f,
        .r_amp         = 0.4f,
        .l_hz          = 1000.0f,
        .r_hz          = 2000.0f,
    };
    mpx_gen_init(MPX_RATE);
    mpx_gen(mpx, n, &cfg, &k_content);

    // ---- streaming, chunk by chunk ------------------------------------------------------------
    printf("streaming\n");
    int frames    = 0;
    int pos       = 0;
    int overrun   = 0;
    int empty     = 0;
    while (pos < n) {
        int blk  = n - pos;
        if (blk > CHUNK) blk = CHUNK;
        int room = (blk + 5) / 6;  // exact ceiling for this block
        int got  = wfm_app_process(mpx + pos, blk, pcm + 2 * frames, room);
        if (got < 0 || got > room) overrun++;
        if (got == 0) empty++;
        frames += got;
        pos += blk;
    }
    printf("  ..    %d MPX samples -> %d stereo frames (expected %d), %d chunks\n", n, frames,
           (n + 5) / 6, (n + CHUNK - 1) / CHUNK);
    check(overrun == 0, "never writes more frames than the caller offered");
    check(empty == 0, "every chunk produces output");
    check(frames == (n + 5) / 6, "one 48 kHz frame for every six MPX samples");

    // ---- output: present, stereo, interleaved in the right order ------------------------------
    printf("interleaved output\n");
    int    skip   = OUT_RATE / 2;  // let the pilot PLL and the filters settle
    int    m      = frames - skip;
    int    maxabs = 0;
    double acc    = 0.0;
    long   count  = 0;
    for (int i = skip; i < frames; i++) {
        for (int ch = 0; ch < 2; ch++) {
            int v = pcm[2 * i + ch];
            int a = v < 0 ? -v : v;
            if (a > maxabs) maxabs = a;
            acc += (double)v * (double)v;
            count++;
        }
    }
    float rms = (float)sqrt(acc / (double)count);
    float l1  = tone_amp(pcm + 2 * skip, m, 0, 1000.0f);
    float r1  = tone_amp(pcm + 2 * skip, m, 1, 1000.0f);
    float l2  = tone_amp(pcm + 2 * skip, m, 0, 2000.0f);
    float r2  = tone_amp(pcm + 2 * skip, m, 1, 2000.0f);
    float sep_lr = 20.0f * log10f(l1 / fmaxf(r1, 1e-6f));
    float sep_rl = 20.0f * log10f(r2 / fmaxf(l2, 1e-6f));
    printf("  ..    peak %d LSB, rms %.1f LSB; L(1k) %.1f R(1k) %.2f -> %.1f dB, "
           "R(2k) %.1f L(2k) %.2f -> %.1f dB\n",
           maxabs, (double)rms, (double)l1, (double)r1, (double)sep_lr, (double)r2, (double)l2,
           (double)sep_rl);
    check(maxabs > 5000, "interleaved output is not silent");
    check(rms > 2000.0f, "both channels carry programme audio");
    check(sep_lr > 20.0f, "left holds the 1 kHz tone, right does not");
    check(sep_rl > 20.0f, "right holds the 2 kHz tone, left does not");

    // ---- decoder panel -----------------------------------------------------------------------
    printf("decoder panel\n");
    char lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    memset(lines, 0, sizeof lines);
    wfm_app_panel(lines);
    size_t longest = 0;
    for (int i = 0; i < MODE_PANEL_LINES; i++) {
        size_t len = line_len(lines[i]);
        if (len > longest) longest = len;
        printf("  ..    [%d] \"%s\"\n", i, lines[i]);
    }
    check(longest <= 95, "all five lines fit 95 characters");
    check(strstr(lines[0], "PI 54A9") != NULL, "panel line 1 carries the PI");
    check(strstr(lines[0], "PS \"TEST-FM \"") != NULL, "panel line 1 carries the PS");
    check(strstr(lines[1], "\"Hello from Tanmatsu SDR!\"") != NULL, "panel line 2 carries the RadioText");
    check(strstr(lines[2], "Pop Music") != NULL && strstr(lines[2], "PTY 10") != NULL,
          "panel line 3 carries PTY and its name");
    check(strstr(lines[2], "TP on") != NULL && strstr(lines[2], "TA off") != NULL,
          "panel line 3 carries TP and TA");
    check(strstr(lines[3], "Stereo on") != NULL, "panel line 4 reports stereo");
    check(strstr(lines[3], "pilot 0.") != NULL, "panel line 4 reports the pilot level");
    check(strstr(lines[3], "RDS sync yes") != NULL, "panel line 4 reports RDS sync");
    check(strstr(lines[3], "BLER ") != NULL, "panel line 4 reports the block error rate");
    check(strstr(lines[4], "AF (MHz)") != NULL && strstr(lines[4], "89.9") != NULL &&
              strstr(lines[4], "90.3") != NULL,
          "panel line 5 carries the alternative frequency list");

    // ---- long blocks and a tight output budget ----------------------------------------------
    printf("long blocks\n");
    int got_long = wfm_app_process(mpx, MPX_RATE, pcm, OUT_RATE);
    check(got_long == OUT_RATE, "one second of MPX fills the whole one-second output budget");
    check(wfm_app_process(mpx, CHUNK, pcm, 100) == 100, "a short budget limits the frames written");

    // ---- reset -------------------------------------------------------------------------------
    printf("reset\n");
    wfm_app_reset();
    memset(lines, 0, sizeof lines);
    wfm_app_panel(lines);
    printf("  ..    [0] \"%s\"\n", lines[0]);
    check(strstr(lines[0], "TEST-FM") == NULL, "wfm_app_reset forgets the decoded station");
    check(strstr(lines[0], "no RDS") != NULL, "panel is back to the waiting state after reset");
    int got = wfm_app_process(mpx, CHUNK, pcm, (CHUNK + 5) / 6);
    check(got > 0, "decoding still runs after a reset");

    // ---- guards ------------------------------------------------------------------------------
    printf("guards\n");
    check(wfm_app_process(NULL, CHUNK, pcm, 700) == 0, "NULL MPX is rejected");
    check(wfm_app_process(mpx, 0, pcm, 700) == 0, "zero-length MPX produces no frames");
    check(wfm_app_process(mpx, CHUNK, pcm, 0) == 0, "no output room produces no frames");

    // ---- another MPX rate: the decimation factor comes from the rate -------------------------
    printf("other MPX rates\n");
    check(wfm_app_init(384000), "wfm_app_init accepts 384 kHz");
    float *mpx2 = malloc(sizeof(float) * 384000u);
    if (mpx2) {
        mpx_gen_init(384000);
        mpx_gen(mpx2, 384000, &cfg, &k_content);
        int f2 = wfm_app_process(mpx2, 384000, pcm, OUT_RATE);
        check(f2 == OUT_RATE, "384 kHz decimates 8:1 to 48 kHz");
        free(mpx2);
    } else {
        check(false, "out of memory");
    }

    free(mpx);
    free(pcm);

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
