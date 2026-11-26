// SPDX-License-Identifier: AGPL-3.0-only
// Host tests for the WFM stereo + RDS decoder.
//
// Everything is synthetic: a multiplex built to EN 50067 / ITU-R BS.450 with two audio
// tones, a pilot, the 38 kHz difference channel and a full RDS group cycle (0A with PS
// and AF, 2A with radio text, 4A with clock time).

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mpx_gen.h"
#include "wfm_rds.h"
#include "wr_internal.h"  // wr_rds_syndrome, to cross-check the check word code

#define RATE 288000
#define OUT_RATE 48000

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

// Amplitude of one frequency component, in the units of the input, via Goertzel.
static float tone_amp(const int16_t *x, int n, float f) {
    float w     = 2.0f * PI_F * f / (float)OUT_RATE;
    float coeff = 2.0f * cosf(w);
    float s1 = 0.0f, s2 = 0.0f;
    for (int i = 0; i < n; i++) {
        float s0 = (float)x[i] + coeff * s1 - s2;
        s2       = s1;
        s1       = s0;
    }
    float m2 = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    if (m2 < 0.0f) m2 = 0.0f;
    return 2.0f * sqrtf(m2) / (float)n;
}

static int decode_all(const float *mpx, int n, int16_t *l, int16_t *r, wfm_rds_info_t *info) {
    int total = 0, pos = 0;
    while (pos < n) {
        int blk = n - pos;
        if (blk > 4096) blk = 4096;
        total += wfm_rds_process(mpx + pos, blk, l + total, r + total, 2048, info);
        pos += blk;
    }
    return total;
}

static const rds_content_t k_content = {
    .pi     = 0x54A9,
    .pty    = 10,  // Pop Music
    .tp     = true,
    .ta     = false,
    .ps     = "TEST-FM ",
    .rt     = "Hello from Tanmatsu SDR!",
    .mjd    = 60476,  // 2024-06-15
    .hour   = 12,
    .minute = 34,
    .off_min = 120,  // UTC+2
    .reps   = 4,
};

// ---- 1. check word / offset words -----------------------------------------------------------------

static void test_crc(void) {
    printf("CRC-10 and offset words\n");
    static const uint16_t data[] = {0x0000, 0x0001, 0x1234, 0x54A9, 0xFFFF};
    static const uint16_t offs[] = {0x0FC, 0x198, 0x168, 0x350, 0x1B4};
    bool all = true;
    for (unsigned i = 0; i < sizeof data / sizeof data[0]; i++) {
        for (unsigned k = 0; k < sizeof offs / sizeof offs[0]; k++) {
            uint32_t blk = ((uint32_t)data[i] << 10) |
                           (uint32_t)((mpx_rds_check(data[i]) ^ offs[k]) & 0x3FFu);
            if (wr_rds_syndrome(blk) != offs[k]) all = false;
        }
    }
    check(all, "bit-serial CRC agrees with the library syndrome for A/B/C/C'/D");

    int detected = 0, trials = 0;
    for (int b = 0; b < 26; b++) {
        uint32_t blk = ((uint32_t)0x1234 << 10) | (mpx_rds_check(0x1234) ^ 0x198u);
        blk ^= 1u << b;
        trials++;
        if (wr_rds_syndrome(blk) != 0x198) detected++;
    }
    check(detected == trials, "every single bit error changes the syndrome");
    printf("  ..    %d/%d single-bit errors detected\n", detected, trials);
}

// ---- 2. stereo separation -------------------------------------------------------------------------

static void test_stereo(void) {
    printf("stereo dematrix\n");
    const int n = 3 * RATE;
    float  *mpx = malloc(sizeof(float) * (size_t)n);
    int16_t *l  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    int16_t *r  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    if (!mpx || !l || !r) {
        check(false, "out of memory");
        free(mpx); free(l); free(r);
        return;
    }
    mpx_cfg_t cfg = {
        .pilot = 0.09f,
        .rds = 0.027f,
        .rds_on = true,
        .rds_phase_deg = 0.0f,
        .ppm = 0.0f,
        .l_amp = 0.4f,
        .r_amp = 0.4f,
        .l_hz = 1000.0f,
        .r_hz = 2000.0f,
    };
    mpx_gen_init(RATE);
    mpx_gen(mpx, n, &cfg, &k_content);

    wfm_rds_init(RATE);
    wfm_rds_set_deemphasis(false, 0.0f);
    wfm_rds_info_t info;
    int frames = decode_all(mpx, n, l, r, &info);

    int skip = OUT_RATE / 2;  // let the PLL and the filters settle
    int m    = frames - skip;
    float l1 = tone_amp(l + skip, m, 1000.0f), r1 = tone_amp(r + skip, m, 1000.0f);
    float l2 = tone_amp(l + skip, m, 2000.0f), r2 = tone_amp(r + skip, m, 2000.0f);
    float sep_lr = 20.0f * log10f(l1 / (r1 > 1e-6f ? r1 : 1e-6f));
    float sep_rl = 20.0f * log10f(r2 / (l2 > 1e-6f ? l2 : 1e-6f));
    printf("  ..    frames %d, L(1k) %.1f R(1k) %.2f -> %.1f dB, R(2k) %.1f L(2k) %.2f -> %.1f dB\n",
           frames, (double)l1, (double)r1, (double)sep_lr, (double)r2, (double)l2, (double)sep_rl);
    check(sep_lr > 30.0f, "left to right separation above 30 dB");
    check(sep_rl > 30.0f, "right to left separation above 30 dB");
    check(info.stereo, "pilot detected, stereo engaged");

    // Level: 0.4 of full scale on each channel.
    float want = 0.4f * 30000.0f;
    check(fabsf(l1 - want) < 0.1f * want, "left channel level is unity within 10 %");
    check(fabsf(r2 - want) < 0.1f * want, "right channel level is unity within 10 %");

    free(mpx); free(l); free(r);
}

// ---- 3. full RDS decode ---------------------------------------------------------------------------

static void run_rds_case(const char *name, float ppm, float phase_deg, float pilot, bool want_stereo) {
    printf("%s\n", name);
    const int n = 4 * RATE;
    float  *mpx = malloc(sizeof(float) * (size_t)n);
    int16_t *l  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    int16_t *r  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    if (!mpx || !l || !r) {
        check(false, "out of memory");
        free(mpx); free(l); free(r);
        return;
    }
    mpx_cfg_t cfg = {
        .pilot = pilot,
        .rds = 0.027f,
        .rds_on = true,
        .rds_phase_deg = phase_deg,
        .ppm = ppm,
        .l_amp = 0.4f,
        .r_amp = 0.4f,
        .l_hz = 1000.0f,
        .r_hz = 2000.0f,
    };
    mpx_gen_init(RATE);
    mpx_gen(mpx, n, &cfg, &k_content);

    wfm_rds_init(RATE);
    wfm_rds_info_t info;
    decode_all(mpx, n, l, r, &info);

    printf("  ..    pilot %.3f stereo %d sync %d blocks %u/%u bler %u%% PI %04X PS \"%s\"\n",
           (double)info.pilot, (int)info.stereo, (int)info.rds_sync, info.blocks_ok,
           info.blocks_bad, info.bler, info.pi, info.ps);
    printf("  ..    RT \"%s\"\n", info.rt);
    printf("  ..    PTY %u (%s) TP %d TA %d CT %04u-%02u-%02u %02u:%02u %+d min\n", info.pty,
           wfm_rds_pty_name(info.pty), (int)info.tp, (int)info.ta, info.ct_year, info.ct_month,
           info.ct_day, info.ct_hour, info.ct_minute, (int)info.ct_offset);

    check(info.rds_sync, "RDS block synchronisation");
    check(info.pi == 0x54A9 && info.pi_valid, "PI decoded");
    check(strcmp(info.ps, "TEST-FM ") == 0 && info.ps_valid, "PS decoded");
    check(strcmp(info.rt, "Hello from Tanmatsu SDR!") == 0 && info.rt_valid, "RadioText decoded");
    check(info.pty == 10 && strcmp(wfm_rds_pty_name(info.pty), "Pop Music") == 0, "PTY decoded");
    check(info.tp, "TP flag");
    check(!info.ta, "TA flag clear");
    check(info.ct_valid && info.ct_year == 2024 && info.ct_month == 6 && info.ct_day == 15 &&
              info.ct_hour == 12 && info.ct_minute == 34 && info.ct_offset == 120,
          "clock time decoded (2024-06-15 12:34 +02:00)");
    check(info.af_valid && info.af_count == 5 && info.af_mhz10[0] == 899 && info.af_mhz10[4] == 903,
          "alternative frequency list decoded");
    check(info.stereo == want_stereo, want_stereo ? "stereo engaged" : "stereo stays off");

    free(mpx); free(l); free(r);
}

// ---- 4. no signal, pilot only, mono ---------------------------------------------------------------

static void test_quiet(void) {
    printf("no signal\n");
    const int n = RATE / 2;
    float  *mpx = calloc((size_t)n, sizeof(float));
    int16_t *l  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    int16_t *r  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    if (!mpx || !l || !r) {
        check(false, "out of memory");
        free(mpx); free(l); free(r);
        return;
    }
    wfm_rds_init(RATE);
    wfm_rds_info_t info;
    int frames = decode_all(mpx, n, l, r, &info);
    bool silent = true;
    for (int i = 0; i < frames; i++) {
        if (l[i] != 0 || r[i] != 0) silent = false;
    }
    check(frames > 0, "produces frames from silence");
    check(silent, "output is exactly zero");
    check(!info.stereo, "no pilot, no stereo");
    check(!info.pi_valid && !info.ps_valid && !info.rds_sync, "no RDS from noise-free silence");
    free(mpx); free(l); free(r);
}

static void test_pilot_only(void) {
    printf("pilot only, mono programme\n");
    const int n = 2 * RATE;
    float  *mpx = malloc(sizeof(float) * (size_t)n);
    int16_t *l  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    int16_t *r  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    if (!mpx || !l || !r) {
        check(false, "out of memory");
        free(mpx); free(l); free(r);
        return;
    }
    // Mono: L and R carry the same 1 kHz tone, so there is no L-R energy at all.
    mpx_cfg_t cfg = {
        .pilot = 0.09f, .rds = 0.0f, .rds_on = false, .rds_phase_deg = 0.0f, .ppm = 0.0f,
        .l_amp = 0.4f, .r_amp = 0.4f, .l_hz = 1000.0f, .r_hz = 1000.0f,
    };
    mpx_gen_init(RATE);
    mpx_gen(mpx, n, &cfg, &k_content);

    wfm_rds_init(RATE);
    wfm_rds_set_deemphasis(false, 0.0f);
    wfm_rds_info_t info;
    int frames = decode_all(mpx, n, l, r, &info);
    int   skip  = OUT_RATE / 2;
    float a     = tone_amp(l + skip, frames - skip, 1000.0f);
    int   dmax  = 0;
    for (int i = skip; i < frames; i++) {
        int d = abs((int)l[i] - (int)r[i]);
        if (d > dmax) dmax = d;
    }
    // The difference channel is silent here, so whatever comes out of it is its own noise
    // floor: there must be no audio in it at all and nothing above -70 dBFS overall.
    static int16_t dif[200000];
    double         acc = 0.0;
    for (int i = skip; i < frames; i++) {
        dif[i - skip] = (int16_t)((int)l[i] - (int)r[i]);
        acc += (double)dif[i - skip] * (double)dif[i - skip];
    }
    double drms  = sqrt(acc / (double)(frames - skip));
    float  d1k   = tone_amp(dif, frames - skip, 1000.0f);
    float  d2k   = tone_amp(dif, frames - skip, 2000.0f);
    float  d19k  = tone_amp(dif, frames - skip, 19000.0f);
    printf("  ..    pilot %.3f, 1 kHz amplitude %.1f, |L-R| max %d rms %.2f LSB "
           "(1 kHz %.2f, 2 kHz %.2f, 19 kHz %.2f)\n",
           (double)info.pilot, (double)a, dmax, drms, (double)d1k, (double)d2k, (double)d19k);
    check(info.stereo, "pilot detected");
    check(drms < 4.0 && dmax <= 8, "difference channel stays quiet for a mono programme");
    check(d1k < 1.0f && d2k < 1.0f, "no programme audio leaks into the difference channel");
    check(d19k < 1.0f, "pilot cancelled out of the difference channel");
    check(fabsf(a - 0.4f * 30000.0f) < 0.1f * 0.4f * 30000.0f, "mono level preserved");
    check(!info.ps_valid, "no RDS without an RDS subcarrier");
    free(mpx); free(l); free(r);
}

static void test_mono_no_pilot(void) {
    printf("mono station, no pilot\n");
    const int n = 2 * RATE;
    float  *mpx = malloc(sizeof(float) * (size_t)n);
    int16_t *l  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    int16_t *r  = malloc(sizeof(int16_t) * (size_t)(n / 6 + 8));
    if (!mpx || !l || !r) {
        check(false, "out of memory");
        free(mpx); free(l); free(r);
        return;
    }
    mpx_cfg_t cfg = {
        .pilot = 0.0f, .rds = 0.0f, .rds_on = false, .rds_phase_deg = 0.0f, .ppm = 0.0f,
        .l_amp = 0.4f, .r_amp = 0.4f, .l_hz = 1000.0f, .r_hz = 1000.0f,
    };
    mpx_gen_init(RATE);
    mpx_gen(mpx, n, &cfg, &k_content);

    wfm_rds_init(RATE);
    wfm_rds_set_deemphasis(false, 0.0f);
    wfm_rds_info_t info;
    int frames = decode_all(mpx, n, l, r, &info);
    int skip = OUT_RATE / 2;
    float a  = tone_amp(l + skip, frames - skip, 1000.0f);
    printf("  ..    pilot %.4f, 1 kHz amplitude %.1f\n", (double)info.pilot, (double)a);
    check(!info.stereo, "no pilot, stereo stays off");
    check(fabsf(a - 0.4f * 30000.0f) < 0.1f * 0.4f * 30000.0f, "mono audio passes through");
    free(mpx); free(l); free(r);
}

int main(void) {
    printf("wfm_rds host tests\n\n");

    check(!wfm_rds_init(12345), "rejects an unsupported sample rate");
    check(wfm_rds_init(RATE), "accepts 288 kHz");

    test_crc();
    test_stereo();
    test_quiet();
    test_pilot_only();
    test_mono_no_pilot();
    run_rds_case("RDS, nominal signal", 0.0f, 0.0f, 0.09f, true);
    run_rds_case("RDS, 50 ppm sample clock error", 50.0f, 0.0f, 0.09f, true);
    run_rds_case("RDS, subcarrier in quadrature with the pilot", 0.0f, 90.0f, 0.09f, true);
    run_rds_case("RDS on a mono station (no pilot)", 0.0f, 0.0f, 0.0f, false);

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
