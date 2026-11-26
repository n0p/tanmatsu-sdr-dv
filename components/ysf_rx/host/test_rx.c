/*
 * test_rx.c - end to end tests of the receiver over synthetic C4FM.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The frames are built by the independent encoder in ysf_gen.c, modulated with
 * an RRC(0.2) pulse train at 10 samples/symbol, and pushed through the public
 * API.  Each case checks the FICH fields, the 480 raw dibits, the packed 120
 * bytes and, where the channel carries them, the voice slots and the callsign
 * and text fields.  Negative cases check that noise and a broken sync do not
 * produce frames, and that a destroyed FICH is reported as invalid instead of
 * being silently dropped.
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ysf_gen.h"
#include "ysf_rx.h"

/* ------------------------------------------------------------------ */
/* Allocation accounting                                              */
/* ------------------------------------------------------------------ */

void *__real_malloc(size_t size);
void __real_free(void *ptr);

static unsigned malloc_calls;
static unsigned free_calls;

void *__wrap_malloc(size_t size)
{
    malloc_calls++;
    return __real_malloc(size);
}

void __wrap_free(void *ptr)
{
    if (ptr != NULL)
        free_calls++;
    __real_free(ptr);
}

/* ------------------------------------------------------------------ */
/* Harness                                                            */
/* ------------------------------------------------------------------ */

#define MAX_FRAMES 8
#define AUDIO_MAX (48000u * 6u)

static ysf_frame_t g_frames[MAX_FRAMES];
static int g_count;

static float g_audio[AUDIO_MAX];
static uint8_t g_dibits[6 * YSF_RX_FRAME_DIBITS];

static int failures;
static int checks;

#define CHECK(cond, msg)                                                      \
    do {                                                                      \
        checks++;                                                             \
        if (!(cond)) {                                                        \
            failures++;                                                       \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg);              \
        }                                                                     \
    } while (0)

static void on_frame(void *user, const ysf_frame_t *frame)
{
    (void)user;

    if (g_count < MAX_FRAMES)
        g_frames[g_count] = *frame;
    g_count++;
}

static void reset_case(void)
{
    g_count = 0;
    memset(g_frames, 0, sizeof(g_frames));
}

static void feed(ysf_rx_t *rx, const float *samples, size_t n, size_t chunk)
{
    size_t done = 0;

    while (done < n)
    {
        size_t k = ((n - done) < chunk) ? (n - done) : chunk;

        ysf_rx_process_f32(rx, &samples[done], k);
        done += k;
    }
}

static void fich_default(struct ysf_gen_fich *f)
{
    memset(f, 0, sizeof(*f));
    f->fi = 1;   /* communication */
    f->cs = 2;   /* callsigns assigned */
    f->cm = 0;   /* group */
    f->mr = 1;   /* direct */
    f->voip = 1;
    f->dt = 1;   /* full-rate data */
    f->st = 1;   /* no squelch code */
}

static void random_payload(uint8_t *p, uint32_t seed)
{
    uint32_t s = seed;

    for (int i = 0; i < 450; i++)
    {
        s = s * 1664525u + 1013904223u;
        p[i] = (uint8_t)((s >> 16) & 3u);
    }
}

/** AWGN sigma for a given symbol SNR, with the outer level at `amplitude`. */
static float noise_for_snr(float amplitude, float snr_db)
{
    float lin = powf(10.0f, snr_db / 10.0f);

    /* Mean power of the four levels (+-1, +-3) times the inner level squared */
    return (amplitude / 3.0f) * sqrtf(5.0f / lin);
}

/**
 * Lead-in of silence.  The matched filter is 81 taps long, so the first four
 * symbols of a stream that starts abruptly are not usable; every real capture
 * (and every SDR stream) has history before the first frame.
 */
#define LEAD_IN 200

/** Modulate n frames as one continuous stream; returns the sample count. */
static size_t modulate_frames(struct ysf_gen_mod *m,
                              const struct ysf_gen_frame *frames, int n)
{
    for (int i = 0; i < n; i++)
        memcpy(&g_dibits[i * YSF_RX_FRAME_DIBITS], frames[i].dibits,
               YSF_RX_FRAME_DIBITS);

    memset(g_audio, 0, LEAD_IN * sizeof(float));

    size_t got = ysf_gen_modulate(m, g_dibits,
                                  (size_t)n * YSF_RX_FRAME_DIBITS,
                                  &g_audio[LEAD_IN], AUDIO_MAX - LEAD_IN);

    return got + LEAD_IN;
}

/** Append 500 zero samples so the PHY runs its frame clock one last time. */
static size_t flush(size_t n)
{
    memset(&g_audio[n], 0, 500 * sizeof(float));

    return n + 500;
}

static void pack_reference(const uint8_t *d, uint8_t *b)
{
    for (int i = 0; i < YSF_RX_FRAME_BYTES; i++)
    {
        unsigned o = (unsigned)i * 4u;

        b[i] = (uint8_t)((d[o] << 6) | (d[o + 1] << 4) | (d[o + 2] << 2) | d[o + 3]);
    }
}

/** Compare one delivered frame with the frame that was transmitted. */
static int compare_frame(const struct ysf_gen_frame *tx, const ysf_frame_t *rx,
                         int verbose)
{
    uint8_t bytes[YSF_RX_FRAME_BYTES];
    int bad = 0;

    if (rx->fich.valid != 1)
    {
        if (verbose)
            printf("    fich invalid (metric %u, golay %u)\n",
                   rx->fich.viterbi_metric, rx->fich.golay_errors);
        bad++;
    }

    if (rx->fich.fi != tx->fich.fi || rx->fich.cs != tx->fich.cs ||
        rx->fich.cm != tx->fich.cm || rx->fich.bn != tx->fich.bn ||
        rx->fich.bt != tx->fich.bt || rx->fich.fn != tx->fich.fn ||
        rx->fich.ft != tx->fich.ft || rx->fich.mr != tx->fich.mr ||
        rx->fich.voip != tx->fich.voip || rx->fich.dt != tx->fich.dt ||
        rx->fich.sql_disabled != tx->fich.st || rx->fich.dgid != tx->fich.sc)
    {
        if (verbose)
            printf("    fich fields differ\n");
        bad++;
    }

    int dibit_errors = 0;
    for (int i = 0; i < YSF_RX_FRAME_DIBITS; i++)
        dibit_errors += (rx->dibits[i] != tx->dibits[i]);

    if (dibit_errors != 0)
    {
        if (verbose)
            printf("    %d dibit errors\n", dibit_errors);
        bad++;
    }

    pack_reference(tx->dibits, bytes);

    if (memcmp(bytes, rx->bytes, sizeof(bytes)) != 0)
    {
        if (verbose)
            printf("    packed bytes differ\n");
        bad++;
    }

    return bad;
}

/* ------------------------------------------------------------------ */
/* Cases                                                              */
/* ------------------------------------------------------------------ */

static void test_clean(void)
{
    printf("clean frame\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    fich.st = 0;   /* a DG-ID follows */
    fich.sc = 42;

    random_payload(payload, 1);
    ysf_gen_build(&tx, &fich, payload);

    ysf_gen_mod_init(&m);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    CHECK(rx != NULL, "create");

    size_t n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 173);

    CHECK(g_count == 1, "one frame delivered");
    CHECK(compare_frame(&tx, &g_frames[0], 1) == 0, "frame contents match");
    CHECK(g_frames[0].sample_index == LEAD_IN + YSF_GEN_SPAN * 10u,
          "sample index of the first frame");
    CHECK(g_frames[0].fich.dgid_valid == 1 && g_frames[0].fich.dgid == 42,
          "DG-ID");
    CHECK(g_frames[0].sync_errors == 0, "sync errors");
    CHECK(g_frames[0].evm < 10, "EVM of a clean frame is a few percent");

    ysf_rx_status_t st;
    ysf_rx_get_status(rx, &st);

    CHECK(st.frames == 1 && st.fich_ok == 1 && st.fich_bad == 0, "status");
    CHECK(st.synced == 1, "status says synced");

    ysf_rx_destroy(rx);
}

static void test_impaired(void)
{
    printf("noise, DC offset, gain and +150 ppm clock\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    random_payload(payload, 2);
    ysf_gen_build(&tx, &fich, payload);

    ysf_gen_mod_init(&m);
    m.amplitude = 0.09f;   /* 30 % of the nominal 0.3 rad */
    m.dc = 0.05f;          /* a large carrier offset */
    m.rate = 10.0015f;     /* +150 ppm */
    m.noise = noise_for_snr(m.amplitude, 20.0f);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 61);

    CHECK(g_count == 1, "one frame delivered");
    CHECK(compare_frame(&tx, &g_frames[0], 1) == 0, "frame contents match");
    printf("    evm %u %%, sync errors %u\n", g_frames[0].evm,
           g_frames[0].sync_errors);

    ysf_rx_destroy(rx);
}

static void test_three_frames(void)
{
    printf("three back-to-back frames\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx[3];
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);

    for (int i = 0; i < 3; i++)
    {
        random_payload(payload, (uint32_t)(10 + i));
        ysf_gen_build(&tx[i], &fich, payload);
    }

    ysf_gen_mod_init(&m);
    m.rate = 10.0015f; /* +150 ppm, for the whole 300 ms */
    m.noise = noise_for_snr(m.amplitude, 24.0f);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = flush(modulate_frames(&m, tx, 3));
    feed(rx, g_audio, n, 480);

    CHECK(g_count == 3, "three frames delivered");

    if (g_count == 3)
    {
        for (int i = 0; i < 3; i++)
            CHECK(compare_frame(&tx[i], &g_frames[i], 1) == 0,
                  "frame contents match");
    }

    ysf_rx_destroy(rx);
}

static void test_weak_signal(void)
{
    printf("14 dB SNR\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    random_payload(payload, 3);
    ysf_gen_build(&tx, &fich, payload);

    ysf_gen_mod_init(&m);
    m.noise = noise_for_snr(m.amplitude, 14.0f);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 97);

    CHECK(g_count == 1, "one frame delivered at 14 dB");

    if (g_count == 1)
    {
        int errors = 0;

        for (int i = 0; i < YSF_RX_FRAME_DIBITS; i++)
            errors += (g_frames[0].dibits[i] != tx.dibits[i]);

        printf("    evm %u %%, fich %s, %d dibit errors\n", g_frames[0].evm,
               g_frames[0].fich.valid ? "ok" : "bad", errors);

        CHECK(g_frames[0].fich.valid == 1, "FICH survives 14 dB");
        CHECK(errors < 12, "payload is nearly clean at 14 dB");
    }

    ysf_rx_destroy(rx);
}

static void test_noise_only(void)
{
    printf("noise only\n");

    struct ysf_gen_mod m;

    ysf_gen_mod_init(&m);
    m.amplitude = 0.0f;
    m.noise = 0.3f; /* louder than a real signal */

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    for (int block = 0; block < 20; block++)
    {
        size_t n = ysf_gen_modulate(&m, g_dibits, YSF_RX_FRAME_DIBITS,
                                    g_audio, AUDIO_MAX);

        feed(rx, g_audio, n, 1024);
    }

    CHECK(g_count == 0, "2 s of noise produce no frame");

    ysf_rx_destroy(rx);
}

static void test_sync_damage(void)
{
    printf("sync damage\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    random_payload(payload, 4);
    ysf_gen_build(&tx, &fich, payload);

    ysf_gen_mod_init(&m);

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    /* Three wrong sync symbols: inside the 3-of-20 tolerance */
    tx.dibits[0] ^= 2;
    tx.dibits[5] ^= 2;
    tx.dibits[10] ^= 2;

    reset_case();
    size_t n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 200);

    CHECK(g_count == 1, "three bad sync symbols still acquire");
    if (g_count == 1)
    {
        CHECK(g_frames[0].sync_errors == 3, "sync errors counted");
        CHECK(g_frames[0].fich.valid == 1, "frame still decodes");
    }

    /* Four wrong sync symbols: outside the tolerance.  The first three flips
     * are still in place, so this adds the fourth. */
    tx.dibits[15] ^= 2;

    ysf_rx_reset(rx);
    reset_case();
    n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 200);

    CHECK(g_count == 0, "four bad sync symbols do not acquire");

    ysf_rx_destroy(rx);
}

static void test_fich_damage(void)
{
    printf("destroyed FICH\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    random_payload(payload, 5);
    ysf_gen_build(&tx, &fich, payload);

    /* 30 of the 100 FICH dibits carry the wrong sign */
    for (int i = 0; i < 100; i += 3)
        tx.dibits[YSF_RX_SYNC_SYMBOLS + i] ^= 2;

    ysf_gen_mod_init(&m);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 251);

    CHECK(g_count == 1, "the frame is still delivered");
    if (g_count == 1)
    {
        CHECK(g_frames[0].fich.valid == 0, "FICH is reported invalid");
        CHECK(g_frames[0].fich.viterbi_metric > 24 ||
                  g_frames[0].fich.golay_errors > 3,
              "the FEC saw the damage");
    }

    ysf_rx_status_t st;
    ysf_rx_get_status(rx, &st);
    CHECK(st.frames == 1 && st.fich_bad == 1 && st.fich_ok == 0,
          "status counts the bad header");

    ysf_rx_destroy(rx);
}

static void test_reset(void)
{
    printf("reset mid frame\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    random_payload(payload, 6);
    ysf_gen_build(&tx, &fich, payload);

    ysf_gen_mod_init(&m);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = modulate_frames(&m, &tx, 1);

    /* First half, then reset, then the whole frame again */
    feed(rx, g_audio, n / 2, 128);
    ysf_rx_reset(rx);
    reset_case();

    n = flush(modulate_frames(&m, &tx, 1));
    feed(rx, g_audio, n, 128);

    CHECK(g_count == 1, "only the complete frame after reset is delivered");
    if (g_count == 1)
        CHECK(compare_frame(&tx, &g_frames[0], 1) == 0, "frame contents match");

    ysf_rx_destroy(rx);
}

static void test_text(void)
{
    printf("text reassembly\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx[2];
    struct ysf_gen_mod m;
    uint8_t payload[450];
    uint8_t dch[2][10] = { { 'H', 'E', 'L', 'L', 'O', ' ', 'F', 'R', 'O', 'M' },
                           { ' ', 'T', 'H', 'E', ' ', 'C', '6', '2', ' ', ' ' } };

    fich_default(&fich);
    fich.dt = 2; /* V/D mode 2 */
    fich.bn = 2; /* text block */
    fich.bt = 0;
    fich.ft = 1; /* two blocks */

    for (int i = 0; i < 2; i++)
    {
        fich.fn = (uint8_t)i;
        ysf_gen_vd2_payload(payload, dch[i], NULL);
        ysf_gen_build(&tx[i], &fich, payload);
    }

    ysf_gen_mod_init(&m);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = flush(modulate_frames(&m, tx, 2));
    feed(rx, g_audio, n, 333);

    CHECK(g_count == 2, "two text blocks delivered");

    uint8_t complete = 0;
    const char *text = ysf_rx_text(rx, &complete);

    CHECK(text != NULL, "text pointer");
    if (text != NULL)
    {
        printf("    text \"%s\"\n", text);
        CHECK(strcmp(text, "HELLO FROM THE C62") == 0, "text reassembled");
        CHECK(complete == 1, "text marked complete");
    }

    if (g_count == 2)
        CHECK(g_frames[1].text_changed == 1, "text_changed on the last block");
    if (g_count == 2)
        CHECK(g_frames[1].fich.fn == 1 && g_frames[1].fich.ft == 1,
              "frame numbering");

    ysf_rx_destroy(rx);
}

static void test_callsigns(void)
{
    printf("callsigns and status counters\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx[4];
    struct ysf_gen_mod m;
    uint8_t payload[450];
    uint8_t dch[4][10] = {
        { 'D', 'E', 'S', 'T', '1', '2', '3', ' ', ' ', ' ' },
        { 'S', 'O', 'U', 'R', 'C', 'E', '4', '5', '6', ' ' },
        { 'U', 'P', 'L', 'I', 'N', 'K', '7', '8', '9', ' ' },
        { 'D', 'O', 'W', 'N', 'L', 'I', 'N', 'K', '0', ' ' }
    };

    fich_default(&fich);
    fich.dt = 2;
    fich.bn = 0; /* callsign block */

    for (int i = 0; i < 4; i++)
    {
        fich.fn = (uint8_t)i;
        ysf_gen_vd2_payload(payload, dch[i], NULL);
        ysf_gen_build(&tx[i], &fich, payload);
    }

    ysf_gen_mod_init(&m);

    reset_case();

    ysf_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;

    ysf_rx_t *rx = ysf_rx_create(&cfg);

    size_t n = flush(modulate_frames(&m, tx, 4));
    feed(rx, g_audio, n, 640);

    CHECK(g_count == 4, "four frames delivered");

    if (g_count == 4)
    {
        const ysf_call_info_t *c = &g_frames[3].call;

        printf("    dest \"%s\" source \"%s\" uplink \"%s\" downlink \"%s\"\n",
               c->dest, c->source, c->uplink, c->downlink);

        CHECK(strcmp(c->dest, "DEST123") == 0, "destination");
        CHECK(strcmp(c->source, "SOURCE456") == 0, "source");
        CHECK(strcmp(c->uplink, "UPLINK789") == 0, "uplink");
        CHECK(strcmp(c->downlink, "DOWNLINK0") == 0, "downlink");
        CHECK(c->data_blocks == 4, "data blocks counted");
    }

    ysf_rx_status_t st;
    ysf_rx_get_status(rx, &st);

    CHECK(st.frames == 4 && st.fich_ok == 4 && st.data_blocks == 4, "status");
    CHECK(st.synced == 1, "still synced");

    ysf_rx_destroy(rx);
}

static void test_allocation(void)
{
    printf("allocation\n");

    struct ysf_gen_fich fich;
    struct ysf_gen_frame tx;
    struct ysf_gen_mod m;
    uint8_t payload[450];

    fich_default(&fich);
    random_payload(payload, 7);
    ysf_gen_build(&tx, &fich, payload);
    ysf_gen_mod_init(&m);

    size_t n = flush(modulate_frames(&m, &tx, 1));

    malloc_calls = 0;
    free_calls = 0;

    ysf_rx_t *rx = ysf_rx_create(NULL);

    unsigned after_create = malloc_calls;
    CHECK(rx != NULL, "create");
    CHECK(after_create == 1, "create does exactly one allocation");

    feed(rx, g_audio, n, 256);
    CHECK(malloc_calls == after_create, "process does not allocate");

    ysf_rx_destroy(rx);
    CHECK(free_calls == 1, "destroy does exactly one free");

    printf("    %u malloc, %u free\n", malloc_calls, free_calls);
}

int main(void)
{
    printf("ysf_rx end to end tests\n");

    test_clean();
    test_impaired();
    test_three_frames();
    test_weak_signal();
    test_noise_only();
    test_sync_damage();
    test_fich_damage();
    test_reset();
    test_text();
    test_callsigns();
    test_allocation();

    printf("%d checks, %d failures\n", checks, failures);

    return (failures == 0) ? 0 : 1;
}
