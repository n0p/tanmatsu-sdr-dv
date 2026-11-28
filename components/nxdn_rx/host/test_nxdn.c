/*
 * Host tests for the NXDN48 receiver.
 *
 * Three groups:
 *   1. the protocol constants, against TS 1-A (symbol map of Table 3.3-1, FSW
 *      of Table 4.4-2, scrambler of 4.6) and the FEC round trips;
 *   2. the OpenRTX air capture, compared frame by frame against a reference
 *      dump produced by the unmodified upstream code (assets/);
 *   3. synthetic frames from nxdn_gen.c: clean, noisy, shifted, inverted,
 *      chunked, plus the negative cases.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nxdn_rx.h"
#include "nxdn_gen.h"
#include "protocols/NXDN/NxdnDefs.h"
#include "protocols/NXDN/NxdnFec.h"

#ifndef NXDN_ASSETS
#define NXDN_ASSETS "assets"
#endif

#define MAX_FRAMES 64

static int g_checks;
static int g_fail;

#define CHECK(cond)                                                          \
    do {                                                                     \
        g_checks++;                                                          \
        if (!(cond)) {                                                       \
            g_fail++;                                                        \
            fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                    \
    } while (0)

#define CHECK_EQ(a, b)                                                       \
    do {                                                                     \
        g_checks++;                                                          \
        long long va_ = (long long)(a);                                      \
        long long vb_ = (long long)(b);                                      \
        if (va_ != vb_) {                                                    \
            g_fail++;                                                        \
            fprintf(stderr, "  FAIL %s:%d: %s = %lld, want %s = %lld\n",     \
                    __FILE__, __LINE__, #a, va_, #b, vb_);                   \
        }                                                                    \
    } while (0)

typedef struct {
    nxdn_frame_t f[MAX_FRAMES];
    int n;
} capture_t;

static void capture_cb(void *user, const nxdn_frame_t *f)
{
    capture_t *c = (capture_t *)user;

    if (c->n < MAX_FRAMES)
        c->f[c->n] = *f;
    c->n++;
}

static int near(float a, float b, float eps)
{
    return fabsf(a - b) <= eps;
}

/* ------------------------------------------------------------------ */
/* 1. Protocol constants                                              */
/* ------------------------------------------------------------------ */

/* TS 1-A Table 4.4-2, and the same 10 symbols read two bits each with the
 * Table 3.3-1 map (01 = +3, 00 = +1, 10 = -1, 11 = -3) give 0x0CDF59. */
static void test_fsw(void)
{
    static const int8_t want[NXDN_FSW_SYMBOLS] = {
        -3, +1, -3, +3, -3, -3, +3, +3, -1, +3,
    };
    uint32_t hex = 0;

    CHECK(memcmp(nxdnFsw, want, sizeof(want)) == 0);

    for (int i = 0; i < NXDN_FSW_SYMBOLS; i++) {
        const int s = nxdnFsw[i];
        const uint32_t dibit = (uint32_t)((s < 0 ? 2u : 0u)
                                          | ((s * s == 9) ? 1u : 0u));

        hex = (hex << 2) | dibit;
    }

    printf("  FSW header reads back as 0x%05X\n", (unsigned)hex);
    CHECK_EQ(hex, 0xCDF59);
}

/* TS 1-A 4.6: X^9 + X^4 + 1, seed 011100100, one bit per payload symbol,
 * output S0, shift towards S8, feedback S0 ^ S4.  Recomputed here from the
 * polynomial instead of trusting the table in NxdnDefs.c. */
static void test_scrambler(void)
{
    unsigned s = 0x0E4u;
    int bad = 0;

    for (int i = 0; i < 182; i++) {
        const int want = (nxdnScramble[i >> 3] >> (i & 7)) & 1;
        const int got = (int)(s & 1u);

        if (want != got)
            bad++;

        const unsigned fb = (s & 1u) ^ ((s >> 4) & 1u);

        s = (s >> 1) | (fb << 8);
    }

    CHECK_EQ(bad, 0);
}

static void test_lich(void)
{
    uint8_t dibits[NXDN_LICH_DIBITS];
    struct nxdnLich lich;

    for (unsigned control = 0; control < 128; control += 9) {
        nxdnFecLichEncode((uint8_t)control, dibits);

        memset(&lich, 0, sizeof(lich));
        CHECK(nxdnFecLich(dibits, &lich));
        CHECK_EQ(lich.raw, control & 0x7F);
        CHECK_EQ(lich.rfType, (control >> 5) & 3u);
        CHECK_EQ(lich.usc, (control >> 3) & 3u);
        CHECK_EQ(lich.steal, (control >> 1) & 3u);
        CHECK_EQ(lich.outbound, control & 1u);
        CHECK(lich.parityOk);
    }

    /* One sign bit flipped: even parity over the four MSBs must fail. */
    nxdnFecLichEncode(0x57, dibits);
    dibits[0] ^= 0x02u;
    CHECK(!nxdnFecLich(dibits, &lich));
    CHECK(!lich.parityOk);
}

static void test_fec_roundtrip(void)
{
    uint32_t seed = 0xC0FFEEu;

    /* SACCH: 26 information bits through the encoder and the Viterbi. */
    for (int round = 0; round < 20; round++) {
        uint8_t info[26];
        uint8_t bits[NXDN_SACCH_BITS];
        uint8_t out[26];

        for (int i = 0; i < 26; i++) {
            seed = seed * 1664525u + 1013904223u;
            info[i] = (uint8_t)((seed >> 20) & 1u);
        }

        nxdnFecSacchEncode(info, bits);
        memset(out, 0, sizeof(out));
        CHECK(nxdnFecSacch(bits, out));
        CHECK(memcmp(info, out, sizeof(info)) == 0);

        /* Twelve bit errors over the 60 transmitted bits: the code has to
         * report the block as damaged. */
        for (int i = 0; i < 12; i++)
            bits[(i * 5 + 1) % NXDN_SACCH_BITS] ^= 1u;
        CHECK(!nxdnFecSacch(bits, out));
    }

    /* VCH: the 72 bit AMBE+2 frame is a permutation pair. */
    for (int round = 0; round < 20; round++) {
        uint8_t in[NXDN_AMBE_BYTES];
        uint8_t dibits[NXDN_VCH_DIBITS];
        uint8_t out[NXDN_AMBE_BYTES];

        for (int i = 0; i < NXDN_AMBE_BYTES; i++) {
            seed = seed * 1664525u + 1013904223u;
            in[i] = (uint8_t)(seed >> 24);
        }

        nxdnFecVchFromAmbe(in, dibits);
        memset(out, 0, sizeof(out));
        nxdnFecVchToAmbe(dibits, out);
        CHECK(memcmp(in, out, sizeof(in)) == 0);
    }
}

/* ------------------------------------------------------------------ */
/* 2. Air capture                                                     */
/* ------------------------------------------------------------------ */

static int16_t *wav_read(const char *path, size_t *count)
{
    FILE *f = fopen(path, "rb");
    uint8_t hdr[12];
    int16_t *pcm = NULL;

    *count = 0;

    if (f == NULL)
        return NULL;

    if ((fread(hdr, 1, sizeof(hdr), f) != sizeof(hdr))
        || (memcmp(hdr, "RIFF", 4) != 0) || (memcmp(&hdr[8], "WAVE", 4) != 0)) {
        fclose(f);
        return NULL;
    }

    for (;;) {
        uint8_t chunk[8];

        if (fread(chunk, 1, sizeof(chunk), f) != sizeof(chunk))
            break;

        const uint32_t size = (uint32_t)chunk[4] | ((uint32_t)chunk[5] << 8)
                            | ((uint32_t)chunk[6] << 16)
                            | ((uint32_t)chunk[7] << 24);

        if (memcmp(chunk, "fmt ", 4) == 0) {
            uint8_t fmt[16];

            if ((size < 16u) || (fread(fmt, 1, sizeof(fmt), f) != sizeof(fmt)))
                break;

            const unsigned format = (unsigned)fmt[0] | ((unsigned)fmt[1] << 8);
            const unsigned channels = (unsigned)fmt[2] | ((unsigned)fmt[3] << 8);
            const uint32_t rate = (uint32_t)fmt[4] | ((uint32_t)fmt[5] << 8)
                                | ((uint32_t)fmt[6] << 16)
                                | ((uint32_t)fmt[7] << 24);
            const unsigned bits = (unsigned)fmt[14] | ((unsigned)fmt[15] << 8);

            if ((format != 1u) || (channels != 1u) || (rate != 48000u)
                || (bits != 16u))
                break;

            if (size > 16u)
                fseek(f, (long)(size - 16u), SEEK_CUR);
        } else if (memcmp(chunk, "data", 4) == 0) {
            const size_t samples = size / 2u;

            pcm = (int16_t *)malloc(samples * sizeof(int16_t));
            if ((pcm == NULL) || (fread(pcm, 2, samples, f) != samples)) {
                free(pcm);
                pcm = NULL;
                break;
            }

            *count = samples;
            break;
        } else {
            fseek(f, (long)(size + (size & 1u)), SEEK_CUR);
        }
    }

    fclose(f);

    return pcm;
}

/* One reference line of assets/nxdn_air_frame.ref.txt. */
typedef struct {
    long symbol;
    int sync_errors;
    float score;
    float evm;
    int inverted;
    int lich_ok;
    unsigned lich_raw;
    int rfch;
    int usc;
    int steal;
    int voice_first;
    int voice_count;
    int sacch_ok;
    int frame_count;
    char ambe[4][32];
} ref_frame_t;

static int ref_load(const char *path, ref_frame_t *out, int max)
{
    FILE *f = fopen(path, "r");
    char line[512];
    int n = 0;

    if (f == NULL)
        return -1;

    while ((n < max) && (fgets(line, sizeof(line), f) != NULL)) {
        char *tok[24];
        int nt = 0;
        char *p = strtok(line, " \t\r\n");

        while ((p != NULL) && (nt < 24)) {
            tok[nt++] = p;
            p = strtok(NULL, " \t\r\n");
        }

        if (nt < 14)
            continue;

        ref_frame_t *r = &out[n];

        memset(r, 0, sizeof(*r));
        r->symbol      = strtol(tok[0], NULL, 10);
        r->sync_errors = (int)strtol(tok[1], NULL, 10);
        r->score       = strtof(tok[2], NULL);
        r->evm         = strtof(tok[3], NULL);
        r->inverted    = (int)strtol(tok[4], NULL, 10);
        r->lich_ok     = (int)strtol(tok[5], NULL, 10);
        r->lich_raw    = (unsigned)strtoul(tok[6], NULL, 16);
        r->rfch        = (int)strtol(tok[7], NULL, 10);
        r->usc         = (int)strtol(tok[8], NULL, 10);
        r->steal       = (int)strtol(tok[9], NULL, 10);
        r->voice_first = (int)strtol(tok[10], NULL, 10);
        r->voice_count = (int)strtol(tok[11], NULL, 10);
        r->sacch_ok    = (int)strtol(tok[12], NULL, 10);
        r->frame_count = (int)strtol(tok[13], NULL, 10);

        for (int i = 0; (i < r->frame_count) && (i < 4) && ((14 + i) < nt); i++)
            snprintf(r->ambe[i], sizeof(r->ambe[i]), "%s", tok[14 + i]);

        n++;
    }

    fclose(f);

    return n;
}

static void test_air(void)
{
    char path[512];
    size_t n = 0;
    int16_t *pcm;
    capture_t *cap = (capture_t *)calloc(1, sizeof(*cap));
    nxdn_rx_config_t cfg;
    nxdn_rx_status_t st;
    nxdn_rx_t *rx;
    ref_frame_t ref[32];

    snprintf(path, sizeof(path), "%s/nxdn_air_frame.wav", NXDN_ASSETS);
    pcm = wav_read(path, &n);
    CHECK(pcm != NULL);

    if (pcm == NULL) {
        free(cap);
        return;
    }

    printf("  air capture: %zu samples (%.2f s)\n", n, (double)n / 48000.0);

    nxdn_rx_config_default(&cfg);
    cfg.on_frame = capture_cb;
    cfg.user = cap;
    rx = nxdn_rx_create(&cfg);
    CHECK(rx != NULL);

    for (size_t i = 0; i < n; i += 960) {
        const size_t k = ((n - i) > 960u) ? 960u : (n - i);

        nxdn_rx_process_s16(rx, &pcm[i], k);
    }

    nxdn_rx_get_status(rx, &st);

    CHECK_EQ(cap->n, 18);
    CHECK_EQ(st.frames, 18);
    CHECK_EQ(st.ambe_frames, 72);
    CHECK_EQ(st.voice_frames, 18);
    CHECK_EQ(st.lich_errors, 0);
    CHECK_EQ(st.sacch_ok, 18);
    CHECK(st.synced == 1);

    snprintf(path, sizeof(path), "%s/nxdn_air_frame.ref.txt", NXDN_ASSETS);

    const int nref = ref_load(path, ref, 32);

    CHECK_EQ(nref, 18);

    if (nref > 0) {
        for (int i = 0; (i < nref) && (i < cap->n); i++) {
            const nxdn_frame_t *f = &cap->f[i];
            const ref_frame_t *r = &ref[i];

            CHECK_EQ(f->symbol, r->symbol);
            CHECK_EQ(f->sync_errors, r->sync_errors);
            CHECK(near(f->score, r->score, 0.0001f));
            CHECK(near(f->evm, r->evm, 0.0001f));
            CHECK_EQ(f->inverted, r->inverted);
            CHECK_EQ(f->lich_parity_ok, r->lich_ok);
            CHECK_EQ(f->lich, r->lich_raw);
            CHECK_EQ(f->rfch, r->rfch);
            CHECK_EQ(f->usc, r->usc);
            CHECK_EQ(f->steal, r->steal);
            CHECK_EQ(f->voice_first, r->voice_first);
            CHECK_EQ(f->voice_count, r->voice_count);
            CHECK_EQ(f->sacch_ok, r->sacch_ok);
            CHECK_EQ(f->ambe_count, r->frame_count);

            for (int v = 0; (v < f->ambe_count) && (v < 4); v++) {
                char hex[32];

                snprintf(hex, sizeof(hex), "%02X%02X%02X%02X%02X%02X%02X%02X%02X",
                         f->ambe[v][0], f->ambe[v][1], f->ambe[v][2],
                         f->ambe[v][3], f->ambe[v][4], f->ambe[v][5],
                         f->ambe[v][6], f->ambe[v][7], f->ambe[v][8]);
                if (strcmp(hex, r->ambe[v]) != 0)
                    fprintf(stderr, "  frame %d vch %d: %s != %s\n", i, v, hex,
                            r->ambe[v]);
                CHECK(strcmp(hex, r->ambe[v]) == 0);
            }
        }
    }

    /* Same capture through the float path: the int16 -> float -> int16 round
     * trip of NXDN_RX_F32_SCALE must be lossless. */
    {
        float *f32 = (float *)malloc(n * sizeof(float));
        capture_t *cap2 = (capture_t *)calloc(1, sizeof(*cap2));

        CHECK((f32 != NULL) && (cap2 != NULL));

        if ((f32 != NULL) && (cap2 != NULL)) {
            for (size_t i = 0; i < n; i++)
                f32[i] = (float)pcm[i] / NXDN_RX_F32_SCALE;

            cfg.user = cap2;
            nxdn_rx_t *rx2 = nxdn_rx_create(&cfg);

            CHECK(rx2 != NULL);
            nxdn_rx_process_f32(rx2, f32, n);

            CHECK_EQ(cap2->n, 18);
            for (int i = 0; (i < cap2->n) && (i < cap->n); i++)
                CHECK(memcmp(cap2->f[i].ambe, cap->f[i].ambe,
                             sizeof(cap->f[i].ambe)) == 0);
            nxdn_rx_destroy(rx2);
        }

        free(f32);
        free(cap2);
    }

    nxdn_rx_destroy(rx);
    free(pcm);
    free(cap);
}

/* ------------------------------------------------------------------ */
/* 3. Synthetic frames                                                */
/* ------------------------------------------------------------------ */

static uint8_t prng8(uint32_t *s)
{
    *s = *s * 1664525u + 1013904223u;

    return (uint8_t)(*s >> 24);
}

static void gen_default(gen_frame_t *f, uint8_t rfch, uint8_t usc,
                        uint8_t steal, uint32_t seed)
{
    memset(f, 0, sizeof(*f));
    f->rfch = rfch;
    f->usc = usc;
    f->steal = steal;
    f->direction = 1;
    f->sr = prng8(&seed);
    for (int i = 0; i < 18; i++)
        f->l3[i] = (uint8_t)(prng8(&seed) & 1u);
    for (int v = 0; v < 4; v++)
        for (int b = 0; b < NXDN_RX_AMBE_BYTES; b++)
            f->ambe[v][b] = prng8(&seed);
    for (int i = 0; i < GEN_PAYLOAD_BYTES; i++)
        f->data[i] = prng8(&seed);
}

/*
 * The ported PHY carries the OpenRTX front end's sign convention: it locks on
 * the polarity of the air capture, which is the negation of TS 1-A Table
 * 3.3-1 (+3 = positive deviation).  So the default test waveform is negated;
 * test_polarity() exercises the other sign through the config.
 */
static void channel_default(gen_channel_t *ch)
{
    memset(ch, 0, sizeof(*ch));
    ch->outer = 2600.0f;
    ch->seed = 0x51ED270Bu;
    ch->invert = 1;
}

/** 1: frames with a bad LICH parity are dropped, as in OpMode_NXDN. */
static int g_drop_bad_lich = 1;

/** Render, feed and collect.  Leaves the status in *st when not NULL. */
static size_t synth_run_pol(const gen_frame_t *fr, size_t n,
                            const gen_channel_t *ch, size_t chunk,
                            nxdn_polarity_t pol, capture_t *cap,
                            nxdn_rx_status_t *st)
{
    const size_t cap_samples = gen_stream_samples(n);
    int16_t *pcm = (int16_t *)malloc(cap_samples * sizeof(int16_t));
    nxdn_rx_config_t cfg;
    nxdn_rx_t *rx;
    size_t got = 0;

    cap->n = 0;

    if (pcm == NULL)
        return 0;

    got = gen_stream(fr, n, ch, pcm);

    nxdn_rx_config_default(&cfg);
    cfg.on_frame = capture_cb;
    cfg.user = cap;
    cfg.polarity = pol;
    cfg.drop_bad_lich = (uint8_t)g_drop_bad_lich;
    rx = nxdn_rx_create(&cfg);

    if (rx == NULL) {
        free(pcm);
        return 0;
    }

    for (size_t i = 0; i < got; i += chunk) {
        const size_t k = ((got - i) > chunk) ? chunk : (got - i);

        nxdn_rx_process_s16(rx, &pcm[i], k);
    }

    if (st != NULL)
        nxdn_rx_get_status(rx, st);

    nxdn_rx_destroy(rx);
    free(pcm);

    return got;
}

static size_t synth_run(const gen_frame_t *fr, size_t n, const gen_channel_t *ch,
                        size_t chunk, capture_t *cap, nxdn_rx_status_t *st)
{
    return synth_run_pol(fr, n, ch, chunk, NXDN_POLARITY_AUTO, cap, st);
}

/** Same, from dibits the caller may have corrupted. */
static size_t synth_run_dibits(const uint8_t *dibits, size_t n,
                               const gen_channel_t *ch, capture_t *cap)
{
    const size_t lead = 40; /* preamble */
    const size_t n_sym = n * GEN_FRAME_SYMBOLS + lead + 48;
    const size_t n_pcm = (n_sym + 2 * GEN_SPAN) * GEN_SPS;
    int8_t *sym = (int8_t *)malloc(n_sym);
    int16_t *pcm = (int16_t *)malloc(n_pcm * sizeof(int16_t));
    nxdn_rx_config_t cfg;
    nxdn_rx_t *rx;
    size_t got;

    cap->n = 0;

    if ((sym == NULL) || (pcm == NULL)) {
        free(sym);
        free(pcm);
        return 0;
    }

    memset(sym, 0, n_sym);

    static const int8_t preamble[4] = { +3, +3, -3, -3 };

    for (size_t i = 0; i < 40; i++)
        sym[i] = preamble[i & 3u];

    for (size_t i = 0; i < n; i++)
        gen_dibits_to_symbols(&dibits[i * GEN_FRAME_DIBITS],
                              &sym[lead + i * GEN_FRAME_SYMBOLS]);

    got = gen_render(sym, n_sym, ch, pcm);

    nxdn_rx_config_default(&cfg);
    cfg.on_frame = capture_cb;
    cfg.user = cap;
    rx = nxdn_rx_create(&cfg);

    if (rx != NULL) {
        nxdn_rx_process_s16(rx, pcm, got);
        nxdn_rx_destroy(rx);
    }

    free(sym);
    free(pcm);

    return got;
}

static int bit_of(const uint8_t *bytes, int i)
{
    return (bytes[i >> 3] >> (7 - (i & 7))) & 1;
}

static const char *g_test = "";
static int g_voice_calls;

/*
 * Compare a delivered voice frame against the generator's.
 *
 * The 72 bit VCH of a voice frame carries no FEC on the air interface: the
 * AMBE+2 payload goes out as it is, so any dibit the slicer gets wrong lands
 * in the vocoder.  `max_ser` bounds how many of the 182 frame dibits may
 * differ, which measures the demodulator and nothing else.  The LICH (parity)
 * and the SACCH (K=5 rate 1/2 code plus CRC-6) are protected and must always
 * check out.
 */
static void check_voice_ser(const gen_frame_t *g, const nxdn_frame_t *f,
                            int max_ser)
{
    uint8_t tx[GEN_FRAME_DIBITS];
    int badambe = 0;
    int bad_dib = 0;
    int bad_sacch = 0;
    char badidx[160];
    size_t badlen = 0;

    /* f->dibits carries the dibits as received off the air, i.e. still
     * scrambled; compare against the generator's own air frame. */
    gen_frame_air_dibits(g, tx);
    badidx[0] = 0;

    for (int k = 0; k < GEN_FRAME_DIBITS; k++) {
        if (f->dibits[k] != tx[k]) {
            bad_dib++;
            if (badlen < sizeof(badidx) - 8) {
                int w = snprintf(&badidx[badlen], sizeof(badidx) - badlen,
                                 " %d", k);

                if (w > 0)
                    badlen += (size_t)w;
            }
        }
    }

    for (int v = 0; v < 4; v++)
        if (memcmp(f->ambe[v], g->ambe[v], NXDN_RX_AMBE_BYTES) != 0)
            badambe++;

    for (int i = 0; i < 18; i++)
        if (f->sacch_bits[i] != (g->l3[i] & 1u))
            bad_sacch++;

    if ((f->type != NXDN_FRAME_VOICE) || !f->lich_parity_ok
        || (f->voice_count != 4) || (f->ambe_count != 4) || !f->sacch_ok
        || (f->sacch_sr != g->sr) || (bad_sacch != 0) || (bad_dib > max_ser)
        || ((max_ser == 0) && (badambe != 0))) {
        fprintf(stderr, "  [voice #%d %s] sym=%lld evm=%.3f score=%.3f "
                "lichOk=%d vc=%d ac=%d sacch=%d sr=%u/%u inv=%d "
                "ser=%d/%d badambe=%d badsacch=%d\n    badidx:%s\n",
                g_voice_calls, g_test, (long long)f->symbol, (double)f->evm,
                (double)f->score, f->lich_parity_ok, f->voice_count,
                f->ambe_count, f->sacch_ok, (unsigned)f->sacch_sr,
                (unsigned)g->sr, f->inverted, bad_dib, GEN_FRAME_DIBITS,
                badambe, bad_sacch, badidx);
    }
    g_voice_calls++;

    CHECK_EQ(f->type, NXDN_FRAME_VOICE);
    CHECK_EQ(f->lich_parity_ok, 1);
    CHECK_EQ(f->rfch, g->rfch);
    CHECK_EQ(f->usc, g->usc);
    CHECK_EQ(f->steal, g->steal);
    CHECK_EQ(f->direction, g->direction);
    CHECK_EQ(f->voice_count, 4);
    CHECK_EQ(f->ambe_count, 4);
    CHECK_EQ(f->sacch_ok, 1);
    CHECK_EQ(f->sacch_sr, g->sr);
    CHECK_EQ(bad_sacch, 0);
    CHECK(bad_dib <= max_ser);

    if (max_ser == 0) {
        for (int v = 0; v < 4; v++)
            CHECK(memcmp(f->ambe[v], g->ambe[v], NXDN_RX_AMBE_BYTES) == 0);
    } else {
        /* An error in the VCH can only corrupt the AMBE frame it lands in. */
        CHECK(badambe <= bad_dib);
    }
}

/** Exact comparison, for the frames that decode without a single dibit error. */
static void check_voice(const gen_frame_t *g, const nxdn_frame_t *f)
{
    check_voice_ser(g, f, 0);
}


static void test_clean(void)
{
    g_test = "test_clean";

    gen_frame_t g;
    gen_channel_t ch;
    capture_t cap;
    nxdn_rx_status_t st;

    /* Voice, the common case. */
    gen_default(&g, 2, 2, 3, 0x1111u);
    channel_default(&ch);
    synth_run(&g, 1, &ch, 960, &cap, &st);

    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        check_voice(&g, &cap.f[0]);
        CHECK(cap.f[0].score > 0.99f);
        CHECK(cap.f[0].evm < 0.12f);
        CHECK_EQ(cap.f[0].sync_errors, 0);
        /* The PHY's own symbol table is sign-inverted with respect to
         * Table 3.3-1, so a standard-polarity signal decodes through the
         * negated hypothesis and says so. */
        CHECK_EQ(cap.f[0].inverted, 1);
    }

    CHECK_EQ(st.frames, 1);
    CHECK_EQ(st.ambe_frames, 4);
    CHECK(st.synced == 1);

    /* User data: the 348 raw bits must come back bit for bit. */
    gen_default(&g, 2, 1, 3, 0x2222u);
    synth_run(&g, 1, &ch, 960, &cap, &st);

    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        const nxdn_frame_t *f = &cap.f[0];

        CHECK_EQ(f->type, NXDN_FRAME_DATA);
        CHECK_EQ(f->lich_parity_ok, 1);
        CHECK_EQ(f->ambe_count, 0);

        /*
         * The PHY has no FEC on a UDCH block (the standard leaves that to the
         * data layer) and its matched filter runs at +-4 symbols, so on a
         * clean signal it still shows an EVM around 0.08 and the odd inner
         * symbol sitting next to the slicer boundary can flip.  Assert an
         * exact match of the LICH and SACCH dibits and at most one bit of the
         * 348 bit block.
         */
        int bad = 0;

        for (int i = 0; i < 348; i++) {
            if (bit_of(f->payload, i) != bit_of(g.data, i))
                bad++;
        }
        printf("  UDCH: %d/348 bit errors\n", bad);
        CHECK(bad <= 1);
    }

    /* Control channel. */
    gen_default(&g, 0, 0, 3, 0x3333u);
    synth_run(&g, 1, &ch, 960, &cap, &st);
    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        CHECK_EQ(cap.f[0].type, NXDN_FRAME_CONTROL);
        CHECK_EQ(cap.f[0].lich_parity_ok, 1);
    }

    /* Idle superframe. */
    gen_default(&g, 2, 3, 3, 0x4444u);
    synth_run(&g, 1, &ch, 960, &cap, &st);
    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        CHECK_EQ(cap.f[0].type, NXDN_FRAME_IDLE);
        CHECK_EQ(cap.f[0].voice_count, 0);
        CHECK_EQ(cap.f[0].ambe_count, 0);
    }
}

static void test_steal(void)
{
    g_test = "test_steal";

    gen_frame_t g;
    gen_channel_t ch;
    capture_t cap;

    channel_default(&ch);

    gen_default(&g, 2, 2, 2, 0x5555u); /* second half: VCH1/2 carry voice */
    synth_run(&g, 1, &ch, 960, &cap, NULL);
    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        CHECK_EQ(cap.f[0].type, NXDN_FRAME_VOICE_FACCH);
        CHECK_EQ(cap.f[0].voice_first, 2);
        CHECK_EQ(cap.f[0].voice_count, 2);
        CHECK_EQ(cap.f[0].ambe_count, 2);
        CHECK(memcmp(cap.f[0].ambe[0], g.ambe[2], NXDN_RX_AMBE_BYTES) == 0);
        CHECK(memcmp(cap.f[0].ambe[1], g.ambe[3], NXDN_RX_AMBE_BYTES) == 0);
    }

    gen_default(&g, 2, 2, 1, 0x6666u); /* first half */
    synth_run(&g, 1, &ch, 960, &cap, NULL);
    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        CHECK_EQ(cap.f[0].type, NXDN_FRAME_VOICE_FACCH);
        CHECK_EQ(cap.f[0].voice_first, 0);
        CHECK_EQ(cap.f[0].voice_count, 2);
        CHECK(memcmp(cap.f[0].ambe[0], g.ambe[0], NXDN_RX_AMBE_BYTES) == 0);
        CHECK(memcmp(cap.f[0].ambe[1], g.ambe[1], NXDN_RX_AMBE_BYTES) == 0);
    }

    gen_default(&g, 2, 2, 0, 0x7777u); /* both halves: no voice at all */
    synth_run(&g, 1, &ch, 960, &cap, NULL);
    CHECK_EQ(cap.n, 1);
    if (cap.n != 0) {
        CHECK_EQ(cap.f[0].type, NXDN_FRAME_VOICE_FACCH);
        CHECK_EQ(cap.f[0].voice_count, 0);
        CHECK_EQ(cap.f[0].ambe_count, 0);
    }
}

static void test_stream(void)
{
    g_test = "test_stream";

    gen_frame_t g[6];
    gen_channel_t ch;
    capture_t cap;
    nxdn_rx_status_t st;

    channel_default(&ch);

    for (int i = 0; i < 6; i++)
        gen_default(&g[i], 2, 2, 3, 0x800u + (uint32_t)i);

    synth_run(g, 6, &ch, 960, &cap, &st);

    CHECK_EQ(cap.n, 6);
    for (int i = 0; (i < cap.n) && (i < 6); i++) {
        check_voice_ser(&g[i], &cap.f[i], 4);
        CHECK_EQ(cap.f[i].symbol, cap.f[0].symbol + 192 * i);
    }

    CHECK_EQ(st.frames, 6);
    CHECK_EQ(st.ambe_frames, 24);
}

static void test_impaired(void)
{
    g_test = "test_impaired";

    gen_frame_t g[4];
    gen_channel_t ch;
    capture_t cap;
    capture_t base;

    for (int i = 0; i < 4; i++)
        gen_default(&g[i], 2, 2, 3, 0x900u + (uint32_t)i);

    channel_default(&ch);
    synth_run(g, 4, &ch, 960, &base, NULL);
    CHECK_EQ(base.n, 4);

    /* A static frequency offset: in the discriminator domain a carrier error
     * is a DC step.  200 LSB on a 2600 LSB deviation (7.7% of the outer
     * level) is tracked; from about 400 LSB on the frames still sync but the
     * slicer starts to slip, see README.md. */
    channel_default(&ch);
    ch.dc = 200.0f;
    synth_run(g, 4, &ch, 960, &cap, NULL);

    CHECK_EQ(cap.n, 4);
    for (int i = 0; (i < cap.n) && (i < 4); i++)
        check_voice_ser(&g[i], &cap.f[i], 4);

    /* Noise, DC, a fractional sample delay and 100 ppm of clock error, all
     * at once: 4 dB of SNR on a 2600 LSB deviation, where the LICH and the
     * SACCH still check out and the raw VCH picks up a few symbols. */
    channel_default(&ch);
    ch.noise = 700.0f;
    ch.dc = 200.0f;
    ch.frac = 0.37f;
    ch.ppm = 100.0f;
    synth_run(g, 4, &ch, 960, &cap, NULL);

    CHECK_EQ(cap.n, 4);
    for (int i = 0; (i < cap.n) && (i < 4); i++)
        check_voice_ser(&g[i], &cap.f[i], 16);

    /* TS 1-A polarity through NXDN_POLARITY_INVERTED: same frames. */
    channel_default(&ch);
    ch.invert = 0;
    synth_run_pol(g, 4, &ch, 960, NXDN_POLARITY_INVERTED, &cap, NULL);

    CHECK_EQ(cap.n, 4);
    for (int i = 0; (i < cap.n) && (i < 4); i++)
        check_voice_ser(&g[i], &cap.f[i], 4);

    /* A weak signal, 100 LSB of outer deviation. */
    channel_default(&ch);
    ch.outer = 100.0f;
    ch.noise = 6.0f;
    synth_run(g, 4, &ch, 960, &cap, NULL);

    CHECK_EQ(cap.n, 4);
    for (int i = 0; (i < cap.n) && (i < 4); i++)
        check_voice_ser(&g[i], &cap.f[i], 16);
}

/*
 * The ported PHY only locks on one discriminator sign; the facade hides that
 * behind nxdn_polarity_t.  Both signs must decode, and AUTO must find the
 * right one on its own.
 */
static void test_polarity(void)
{
    g_test = "test_polarity";

    gen_frame_t g[8];
    gen_channel_t ch;
    capture_t cap;
    nxdn_rx_status_t st;

    for (int i = 0; i < 8; i++)
        gen_default(&g[i], 2, 2, 3, 0x1500u + (uint32_t)i);

    /* Native polarity: locks on the first frame, nothing to learn. */
    channel_default(&ch);
    synth_run_pol(g, 8, &ch, 960, NXDN_POLARITY_AUTO, &cap, &st);
    CHECK_EQ(cap.n, 8);
    CHECK_EQ(st.lich_errors, 0);
    for (int i = 0; (i < cap.n) && (i < 8); i++)
        check_voice_ser(&g[i], &cap.f[i], 4);

    /* TS 1-A polarity: the first frames fail and are dropped, AUTO flips
     * after three and the rest decode without the caller seeing the noise. */
    channel_default(&ch);
    ch.invert = 0;
    synth_run_pol(g, 8, &ch, 960, NXDN_POLARITY_AUTO, &cap, &st);
    CHECK(st.decoded >= 8);
    CHECK(st.dropped >= 3);
    CHECK_EQ(st.lich_errors, st.dropped);
    CHECK_EQ(cap.n + st.dropped, st.decoded);
    CHECK(cap.n >= 4);
    for (int i = 0; i < cap.n; i++) {
        CHECK_EQ(cap.f[i].lich_parity_ok, 1);
        check_voice_ser(&g[8 - cap.n + i], &cap.f[i], 4);
    }

    /* Same signal, explicit INVERTED: no learning, every frame good. */
    synth_run_pol(g, 8, &ch, 960, NXDN_POLARITY_INVERTED, &cap, &st);
    CHECK_EQ(cap.n, 8);
    CHECK_EQ(st.lich_errors, 0);
    for (int i = 0; (i < cap.n) && (i < 8); i++)
        check_voice_ser(&g[i], &cap.f[i], 4);

    /* Explicit NORMAL on that signal: the PHY's LICH parity never passes, so
     * with the default filter nothing reaches the callback.  This is the
     * polarity limitation documented in README.md. */
    synth_run_pol(g, 8, &ch, 960, NXDN_POLARITY_NORMAL, &cap, &st);
    CHECK_EQ(cap.n, 0);
    CHECK(st.decoded >= 8);
    CHECK_EQ(st.frames, 0);
    CHECK_EQ(st.dropped, st.decoded);
    CHECK_EQ(st.lich_errors, st.decoded);
}

/*
 * An FM receiver with no carrier puts out noise, and the correlator finds
 * false syncs in it whose LICH parity passes about half the time.  The old
 * AUTO latched on the first such pass and stopped searching, so a TS 1-A
 * signal after a stretch of noise never decoded.  Now noise is not evidence
 * and nothing latches: by the second transmission AUTO must be on the right
 * sign.  (The first frames after the noise are lost either way while the PHY
 * re-learns its levels.)
 */
static void test_polarity_after_noise(void)
{
    g_test = "test_polarity_after_noise";

    enum { NOISE = 96000, FRAMES = 12 };
    gen_frame_t g[FRAMES];
    gen_channel_t ch;
    capture_t cap;
    nxdn_rx_config_t cfg;
    uint32_t seed = 0xC0FFEEu;

    for (int i = 0; i < FRAMES; i++)
        gen_default(&g[i], 2, 2, 3, 0x2600u + (uint32_t)i);

    channel_default(&ch);
    ch.invert = 0; /* TS 1-A: what an SDR's discriminator delivers */

    const size_t sig = gen_stream_samples(FRAMES);
    int16_t *pcm = (int16_t *)malloc((NOISE + sig) * sizeof(int16_t));
    CHECK(pcm != NULL);
    if (pcm == NULL)
        return;

    /* Carrier off: the phase step is uniform over +-pi, i.e. +-51471 LSB at
     * NXDN_RX_F32_SCALE, clipped to the int16 range. */
    for (size_t i = 0; i < NOISE; i++) {
        seed = seed * 1664525u + 1013904223u;
        pcm[i] = (int16_t)((int32_t)(seed >> 16) - 32768);
    }
    const size_t n = NOISE + gen_stream(g, FRAMES, &ch, &pcm[NOISE]);

    nxdn_rx_config_default(&cfg);
    cfg.on_frame = capture_cb;
    cfg.user = &cap;
    nxdn_rx_t *rx = nxdn_rx_create(&cfg);
    CHECK(rx != NULL);
    if (rx != NULL) {
        for (int pass = 0; pass < 2; pass++) {
            cap.n = 0;
            for (size_t i = 0; i < n; i += 960)
                nxdn_rx_process_s16(rx, &pcm[i], ((n - i) > 960) ? 960 : (n - i));
        }
        /* The PHY needs several frames to find its levels again after
         * full-scale noise; the old AUTO got 5 here, stuck on a sign it had
         * picked from the noise. */
        printf("  AUTO, second transmission: %d of %d frames\n", cap.n, FRAMES);
        CHECK(cap.n >= 8);
        for (int i = 0; (i < cap.n) && (i < MAX_FRAMES); i++)
            CHECK_EQ(cap.f[i].lich_parity_ok, 1);
        nxdn_rx_destroy(rx);
    }

    /* And with the sign set, the first transmission decodes. */
    cfg.polarity = NXDN_POLARITY_INVERTED;
    rx = nxdn_rx_create(&cfg);
    CHECK(rx != NULL);
    if (rx != NULL) {
        cap.n = 0;
        for (size_t i = 0; i < n; i += 960)
            nxdn_rx_process_s16(rx, &pcm[i], ((n - i) > 960) ? 960 : (n - i));
        printf("  TS 1-A sign set, first transmission: %d of %d frames\n", cap.n, FRAMES);
        CHECK(cap.n >= 4);
        nxdn_rx_destroy(rx);
    }

    free(pcm);
}

static int g_allocs, g_frees;
static void *count_alloc(size_t n) { g_allocs++; return malloc(n); }
static void count_free(void *p) { g_frees++; free(p); }

/* The optional allocator takes both state blocks, and gives them back. */
static void test_allocator(void)
{
    g_test = "test_allocator";
    nxdn_rx_config_t cfg;
    nxdn_rx_config_default(&cfg);
    cfg.alloc = count_alloc;
    cfg.free = count_free;
    g_allocs = g_frees = 0;
    nxdn_rx_t *rx = nxdn_rx_create(&cfg);
    CHECK(rx != NULL);
    CHECK_EQ(g_allocs, 2);
    nxdn_rx_destroy(rx);
    CHECK_EQ(g_frees, 2);
}

static void test_chunking(void)
{
    static const size_t chunk[] = { 1, 7, 480, 960, 4800 };
    gen_frame_t g[3];
    gen_channel_t ch;
    capture_t ref;
    capture_t cap;

    channel_default(&ch);
    for (int i = 0; i < 3; i++)
        gen_default(&g[i], 2, 2, 3, 0xA00u + (uint32_t)i);

    synth_run(g, 3, &ch, 960, &ref, NULL);
    CHECK_EQ(ref.n, 3);

    for (size_t c = 0; c < (sizeof(chunk) / sizeof(chunk[0])); c++) {
        synth_run(g, 3, &ch, chunk[c], &cap, NULL);

        CHECK_EQ(cap.n, ref.n);
        for (int i = 0; (i < cap.n) && (i < ref.n); i++) {
            CHECK(memcmp(cap.f[i].ambe, ref.f[i].ambe,
                         sizeof(ref.f[i].ambe)) == 0);
            CHECK_EQ(cap.f[i].symbol, ref.f[i].symbol);
        }
    }
}

static void test_negative(void)
{
    gen_frame_t g;
    gen_channel_t ch;
    capture_t cap;
    nxdn_rx_status_t st;

    /* Noise alone: nothing to sync on. */
    channel_default(&ch);
    ch.noise = 3000.0f;
    {
        static const int8_t zeros[192] = { 0 };
        size_t n_sym = 96;
        size_t n_pcm = (n_sym + 2 * GEN_SPAN) * GEN_SPS;
        int16_t *pcm = (int16_t *)malloc(n_pcm * sizeof(int16_t));
        nxdn_rx_config_t cfg;
        nxdn_rx_t *rx;

        gen_render(zeros, n_sym, &ch, pcm);
        nxdn_rx_config_default(&cfg);
        cfg.on_frame = capture_cb;
        cfg.user = &cap;
        cap.n = 0;
        rx = nxdn_rx_create(&cfg);
        nxdn_rx_process_s16(rx, pcm, n_pcm);
        nxdn_rx_get_status(rx, &st);
        nxdn_rx_destroy(rx);
        free(pcm);

        CHECK_EQ(cap.n, 0);
        CHECK_EQ(st.sync_acquired, 0);
    }

    /* DC alone. */
    {
        int16_t pcm[24000];
        nxdn_rx_config_t cfg;
        nxdn_rx_t *rx;

        for (size_t i = 0; i < 24000; i++)
            pcm[i] = 4000;
        nxdn_rx_config_default(&cfg);
        cfg.on_frame = capture_cb;
        cfg.user = &cap;
        cap.n = 0;
        rx = nxdn_rx_create(&cfg);
        nxdn_rx_process_s16(rx, pcm, 24000);
        nxdn_rx_destroy(rx);

        CHECK_EQ(cap.n, 0);
    }

    /* Sync word destroyed: the payload is perfect but there is no frame. */
    {
        uint8_t dibits[GEN_FRAME_DIBITS];

        gen_default(&g, 2, 2, 3, 0xB00Bu);
        gen_frame_dibits(&g, dibits);

        int8_t sym[GEN_FRAME_SYMBOLS];

        gen_dibits_to_symbols(dibits, sym);
        for (int i = 0; i < NXDN_FSW_SYMBOLS; i++)
            sym[i] = +3;

        size_t n_sym = GEN_FRAME_SYMBOLS + 56;
        size_t n_pcm = (n_sym + 2 * GEN_SPAN) * GEN_SPS;
        int8_t *all = (int8_t *)calloc(1, n_sym);
        int16_t *pcm = (int16_t *)malloc(n_pcm * sizeof(int16_t));
        nxdn_rx_config_t cfg;
        nxdn_rx_t *rx;

        memcpy(&all[8], sym, GEN_FRAME_SYMBOLS);
        channel_default(&ch);
        gen_render(all, n_sym, &ch, pcm);

        nxdn_rx_config_default(&cfg);
        cfg.on_frame = capture_cb;
        cfg.user = &cap;
        cap.n = 0;
        rx = nxdn_rx_create(&cfg);
        nxdn_rx_process_s16(rx, pcm, n_pcm);
        nxdn_rx_destroy(rx);
        free(all);
        free(pcm);

        CHECK_EQ(cap.n, 0);
    }

    /* Silence: nothing at all, and the receiver must not invent a frame. */
    {
        int16_t quiet[48000];

        nxdn_rx_config_t cfgv;
        nxdn_rx_t *r;

        memset(quiet, 0, sizeof(quiet));
        nxdn_rx_config_default(&cfgv);
        cfgv.on_frame = capture_cb;
        cfgv.user = &cap;
        cap.n = 0;
        r = nxdn_rx_create(&cfgv);

        CHECK(r != NULL);
        if (r != NULL) {
            nxdn_rx_status_t st;

            nxdn_rx_process_s16(r, quiet, sizeof(quiet) / sizeof(quiet[0]));
            nxdn_rx_get_status(r, &st);
            CHECK_EQ(cap.n, 0);
            CHECK_EQ(st.decoded, 0);
            nxdn_rx_destroy(r);
        }
    }

    /* Half a frame: not enough symbols for a frame, so nothing comes out. */
    {
        channel_default(&ch);
        gen_default(&g, 2, 2, 3, 0x5A5Au);
        const size_t full = gen_stream_samples(1);
        int16_t *pcm = (int16_t *)malloc(full * sizeof(int16_t));

        if (pcm != NULL) {
            nxdn_rx_config_t cfg2;
            nxdn_rx_t *r;

            gen_stream(&g, 1, &ch, pcm);
            nxdn_rx_config_default(&cfg2);
            cfg2.on_frame = capture_cb;
            cfg2.user = &cap;
            cap.n = 0;
            r = nxdn_rx_create(&cfg2);
            CHECK(r != NULL);
            if (r != NULL) {
                /* 40 preamble + 96 frame symbols is short of the 192 the
                 * correlator needs. */
                const size_t half = (40u + 96u + GEN_SPAN) * GEN_SPS;

                nxdn_rx_process_s16(r, pcm, (half < full) ? half : full);
                CHECK_EQ(cap.n, 0);
                nxdn_rx_destroy(r);
            }
            free(pcm);
        }
    }

    /* LICH parity broken: by default the frame is dropped like OpMode_NXDN
     * does, because nothing about it can be trusted. */
    {
        gen_default(&g, 2, 2, 3, 0xC0DEu);
        g.break_lich = 1;
        channel_default(&ch);
        synth_run(&g, 1, &ch, 960, &cap, &st);

        CHECK_EQ(cap.n, 0);
        CHECK_EQ(st.decoded, 1);
        CHECK_EQ(st.dropped, 1);
        CHECK_EQ(st.lich_errors, 1);
        CHECK_EQ(st.frames, 0);

        /* With the filter cleared it is reported, flagged as unusable. */
        g_drop_bad_lich = 0;
        synth_run(&g, 1, &ch, 960, &cap, &st);
        g_drop_bad_lich = 1;

        CHECK_EQ(cap.n, 1);
        if (cap.n != 0) {
            CHECK_EQ(cap.f[0].lich_parity_ok, 0);
            CHECK_EQ(cap.f[0].type, NXDN_FRAME_UNKNOWN);
            CHECK_EQ(cap.f[0].ambe_count, 0);
        }
        CHECK_EQ(st.lich_errors, 1);
        CHECK_EQ(st.dropped, 0);
        CHECK_EQ(st.frames, 1);
    }

    /* SACCH destroyed: the block must be flagged, the voice must survive. */
    {
        uint8_t dibits[GEN_FRAME_DIBITS];

        gen_default(&g, 2, 2, 3, 0xD00Du);
        gen_frame_dibits(&g, dibits);
        for (int i = 8; i < 38; i++)
            dibits[i] ^= (uint8_t)(0x01u << (i & 1));

        channel_default(&ch);
        synth_run_dibits(dibits, 1, &ch, &cap);

        CHECK_EQ(cap.n, 1);
        if (cap.n != 0) {
            CHECK_EQ(cap.f[0].lich_parity_ok, 1);
            CHECK_EQ(cap.f[0].sacch_ok, 0);
            CHECK_EQ(cap.f[0].voice_count, 4);
        }
    }

    /* VCH destroyed: the CRC of the SACCH still passes, the AMBE frame is
     * reported as it came off the air and does not match what was sent. */
    {
        uint8_t dibits[GEN_FRAME_DIBITS];

        gen_default(&g, 2, 2, 3, 0xE00Eu);
        gen_frame_dibits(&g, dibits);
        for (int i = 38; i < 74; i++)
            dibits[i] ^= 0x03u;

        channel_default(&ch);
        synth_run_dibits(dibits, 1, &ch, &cap);

        CHECK_EQ(cap.n, 1);
        if (cap.n != 0) {
            CHECK_EQ(cap.f[0].sacch_ok, 1);
            CHECK(memcmp(cap.f[0].ambe[0], g.ambe[0], NXDN_RX_AMBE_BYTES) != 0);
        }
    }
}

static void test_api(void)
{
    nxdn_rx_config_t cfg;
    capture_t cap;
    gen_frame_t g;
    gen_channel_t ch;
    size_t n_pcm;
    int16_t *pcm;

    /* NULL and empty calls. */
    nxdn_rx_config_default(NULL);
    nxdn_rx_destroy(NULL);
    nxdn_rx_get_status(NULL, NULL);
    nxdn_rx_reset(NULL);
    CHECK_EQ(nxdn_rx_process_s16(NULL, NULL, 0), 0);
    CHECK_EQ(nxdn_rx_process_f32(NULL, NULL, 0), 0);

    nxdn_rx_config_default(&cfg);
    cfg.on_frame = capture_cb;
    cfg.user = &cap;
    cap.n = 0;

    nxdn_rx_t *rx = nxdn_rx_create(&cfg);

    CHECK(rx != NULL);
    CHECK(nxdn_rx_state_size() > 8000u);

    CHECK_EQ(nxdn_rx_process_s16(rx, NULL, 10), 0);
    CHECK_EQ(nxdn_rx_process_s16(rx, NULL, 0), 0);

    {
        int16_t dummy[4] = { 0, 0, 0, 0 };

        CHECK_EQ(nxdn_rx_process_s16(rx, dummy, 0), 0);
        CHECK_EQ(nxdn_rx_process_f32(rx, NULL, 4), 0);
    }

    /* NaN and infinity must not poison the filters. */
    {
        float junk[4096];

        for (size_t i = 0; i < 4096; i++)
            junk[i] = ((i & 3u) == 0u) ? NAN
                    : ((i & 3u) == 1u) ? INFINITY
                    : ((i & 3u) == 2u) ? -INFINITY : 0.0f;

        nxdn_rx_process_f32(rx, junk, 4096);
        CHECK_EQ(cap.n, 0);
    }

    nxdn_rx_destroy(rx);

    /* No callback at all: the counters still run. */
    {
        nxdn_rx_status_t st;
        nxdn_rx_t *r = nxdn_rx_create(NULL);

        CHECK(r != NULL);
        channel_default(&ch);
        gen_default(&g, 2, 2, 3, 0xF00Fu);
        n_pcm = gen_stream_samples(1);
        pcm = (int16_t *)malloc(n_pcm * sizeof(int16_t));
        gen_stream(&g, 1, &ch, pcm);
        nxdn_rx_process_s16(r, pcm, n_pcm);
        nxdn_rx_get_status(r, &st);
        CHECK_EQ(st.frames, 1);
        CHECK_EQ(st.ambe_frames, 4);
        nxdn_rx_destroy(r);
        free(pcm);
    }

    /* reset() drops the state but keeps the callback. */
    {
        nxdn_rx_status_t st;
        nxdn_rx_t *r = nxdn_rx_create(&cfg);

        cap.n = 0;
        cfg.user = &cap;
        channel_default(&ch);
        gen_default(&g, 2, 2, 3, 0x1234u);
        n_pcm = gen_stream_samples(2);
        pcm = (int16_t *)malloc(n_pcm * sizeof(int16_t));
        gen_stream(&g, 2, &ch, pcm);

        nxdn_rx_process_s16(r, pcm, n_pcm);
        CHECK_EQ(cap.n, 2);

        nxdn_rx_reset(r);
        nxdn_rx_get_status(r, &st);
        CHECK_EQ(st.frames, 0);
        CHECK(st.synced == 0);

        cap.n = 0;
        nxdn_rx_process_s16(r, pcm, n_pcm);
        CHECK_EQ(cap.n, 2);

        nxdn_rx_destroy(r);
        free(pcm);
    }

    /* Two receivers, two signals, no shared state. */
    {
        nxdn_rx_t *a = nxdn_rx_create(&cfg);
        nxdn_rx_t *b = nxdn_rx_create(&cfg);
        capture_t ca;
        capture_t cb;
        gen_frame_t ga;
        gen_frame_t gb;
        gen_channel_t cha;
        gen_channel_t chb;
        size_t na = gen_stream_samples(1);
        size_t nb = gen_stream_samples(1);
        int16_t *pa = (int16_t *)malloc(na * sizeof(int16_t));
        int16_t *pb = (int16_t *)malloc(nb * sizeof(int16_t));

        gen_default(&ga, 2, 2, 3, 0xAAAAu);
        gen_default(&gb, 2, 2, 3, 0xBBBBu);
        channel_default(&cha);
        channel_default(&chb);
        gen_stream(&ga, 1, &cha, pa);
        gen_stream(&gb, 1, &chb, pb);

        ca.n = 0;
        cb.n = 0;
        nxdn_rx_destroy(a);
        nxdn_rx_destroy(b);
        cfg.user = &ca;
        a = nxdn_rx_create(&cfg);
        cfg.user = &cb;
        b = nxdn_rx_create(&cfg);

        for (size_t i = 0; i < na; i += 100) {
            const size_t k = ((na - i) > 100u) ? 100u : (na - i);

            nxdn_rx_process_s16(a, &pa[i], k);
        }
        for (size_t i = 0; i < nb; i += 100) {
            const size_t k = ((nb - i) > 100u) ? 100u : (nb - i);

            nxdn_rx_process_s16(b, &pb[i], k);
        }

        CHECK_EQ(ca.n, 1);
        CHECK_EQ(cb.n, 1);
        if ((ca.n == 1) && (cb.n == 1)) {
            CHECK(memcmp(ca.f[0].ambe[0], ga.ambe[0], NXDN_RX_AMBE_BYTES) == 0);
            CHECK(memcmp(cb.f[0].ambe[0], gb.ambe[0], NXDN_RX_AMBE_BYTES) == 0);
            CHECK(memcmp(ca.f[0].ambe[0], cb.f[0].ambe[0],
                         NXDN_RX_AMBE_BYTES) != 0);
        }

        nxdn_rx_destroy(a);
        nxdn_rx_destroy(b);
        free(pa);
        free(pb);
    }
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    printf("nxdn_rx host tests\n");

    printf("[constants]\n");
    test_fsw();
    test_scrambler();
    test_lich();
    test_fec_roundtrip();

    printf("[air capture]\n");
    test_air();

    printf("[synthetic]\n");
    test_clean();
    test_steal();
    test_stream();
    test_impaired();
    test_polarity();
    test_polarity_after_noise();
    test_allocator();
    test_chunking();
    test_negative();
    test_api();

    printf("\n%d checks, %d failed\n", g_checks, g_fail);

    return (g_fail == 0) ? 0 : 1;
}
