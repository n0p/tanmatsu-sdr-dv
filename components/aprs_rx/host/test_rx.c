/* test_rx - end to end tests: AFSK in, callbacks out.
 *
 * Known AX.25 frames are modulated with afsk_gen, optionally with white
 * noise, a DC offset and a level ramp, then fed to the receiver in odd sized
 * chunks so the demodulator state machine is exercised across block
 * boundaries. The malloc wrappers check that aprs_rx_process_*() never
 * allocates and that a receiver costs exactly one allocation.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "afsk_gen.h"
#include "aprs_rx.h"
#include "ax25_gen.h"

/* ---- heap accounting --------------------------------------------------- */

extern void *__real_malloc(size_t size);
extern void *__real_calloc(size_t count, size_t size);
extern void *__real_realloc(void *ptr, size_t size);
extern void __real_free(void *ptr);

static unsigned long g_allocs;
static unsigned long g_frees;

void *__wrap_malloc(size_t size)
{
    g_allocs++;
    return __real_malloc(size);
}

void *__wrap_calloc(size_t count, size_t size)
{
    g_allocs++;
    return __real_calloc(count, size);
}

void *__wrap_realloc(void *ptr, size_t size)
{
    g_allocs++;
    return __real_realloc(ptr, size);
}

void __wrap_free(void *ptr)
{
    g_frees++;
    __real_free(ptr);
}

/* ---- harness ----------------------------------------------------------- */

static int g_checks;
static int g_fails;

#define CHECK(cond) \
    do { \
        g_checks++; \
        if (!(cond)) { \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fails++; \
        } \
    } while (0)

#define CHECK_STR(got, want) \
    do { \
        g_checks++; \
        if (strcmp((got), (want)) != 0) { \
            printf("FAIL %s:%d: got \"%s\" want \"%s\"\n", __FILE__, __LINE__, \
                   (got), (want)); \
            g_fails++; \
        } \
    } while (0)

#define CHECK_NEAR(got, want, eps) \
    do { \
        g_checks++; \
        double a_ = (got); \
        double b_ = (want); \
        if (fabs(a_ - b_) > (eps)) { \
            printf("FAIL %s:%d: got %.7f want %.7f\n", __FILE__, __LINE__, a_, b_); \
            g_fails++; \
        } \
    } while (0)

#define INFO(s) (s), (sizeof(s) - 1u)
#define MAX_PK 8
#define TX_CAP 400000u
#define CHUNK 257

static aprs_packet_t g_pk[MAX_PK];
static unsigned g_npk;
static int16_t g_tx[TX_CAP];
static uint8_t g_bits[40000];

static void on_packet(void *user, const aprs_packet_t *pkt)
{
    (void)user;
    if (g_npk < MAX_PK)
        g_pk[g_npk++] = *pkt;
}

static aprs_rx_t *make_rx(uint32_t flags)
{
    aprs_rx_config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.packet_cb = on_packet;
    cfg.flags = flags;
    return aprs_rx_create(&cfg);
}

/* Frames -> HDLC bits -> audio. */
static size_t build_tx(const uint8_t *const *frames, const size_t *lens, int n,
                       const afsk_gen_cfg_t *cfg)
{
    size_t pos = 0;

    for (int i = 0; i < n; i++) {
        pos = ax25_gen_bits(g_bits, sizeof(g_bits), pos, frames[i], lens[i],
                            (i == 0) ? 8 : 0, (i == n - 1) ? 4 : 1);
        if (pos == 0u)
            return 0;
    }
    return afsk_gen_modulate(g_tx, TX_CAP, g_bits, pos, cfg);
}

static void feed(aprs_rx_t *rx, size_t n)
{
    for (size_t off = 0; off < n; off += CHUNK) {
        size_t left = n - off;
        int chunk = (int)((left < CHUNK) ? left : CHUNK);

        aprs_rx_process_s16(rx, &g_tx[off], chunk);
    }
}

static void feed_f32(aprs_rx_t *rx, size_t n)
{
    static float buf[CHUNK];

    for (size_t off = 0; off < n; off += CHUNK) {
        size_t left = n - off;
        size_t m = (left < CHUNK) ? left : CHUNK;

        for (size_t i = 0; i < m; i++)
            buf[i] = (float)g_tx[off + i] * (1.0f / 32768.0f);
        aprs_rx_process_f32(rx, buf, (int)m);
    }
}

/* ---- cases ------------------------------------------------------------- */

static void case_position(void)
{
    static uint8_t frame[512];
    static const char *const digis[] = { "WIDE1-1", "WIDE2-2" };
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_status_t st;
    aprs_rx_t *rx;
    size_t n;

    printf("case: position, 19 dB level ramp, noise, DC offset\n");
    lens[0] = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", digis, 2,
                          INFO("!4026.00N/00342.00W>Test beacon"));
    CHECK(lens[0] > 18u);

    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.03;
    cfg.amp_end = 0.9;
    cfg.noise_rms = 0.004;
    cfg.dc = 0.05;

    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);

    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 1u);
    if (g_npk == 1u) {
        CHECK_STR(g_pk[0].src, "EA4ABC-9");
        CHECK_STR(g_pk[0].dst, "APRS");
        CHECK(g_pk[0].n_digis == 2u);
        CHECK_STR(g_pk[0].digi[0], "WIDE1-1");
        CHECK_STR(g_pk[0].digi[1], "WIDE2-2");
        CHECK(g_pk[0].type == APRS_INFO_POSITION);
        CHECK_NEAR(g_pk[0].pos.lat, 40.0 + 26.0 / 60.0, 1e-6);
        CHECK_NEAR(g_pk[0].pos.lon, -(3.0 + 42.0 / 60.0), 1e-6);
        CHECK_STR(g_pk[0].pos.comment, "Test beacon");
    }

    aprs_rx_get_status(rx, &st);
    CHECK(st.frames == 1u);
    CHECK(st.bad_fcs == 0u);
    CHECK(st.aborts == 0u);
    CHECK(st.overflows == 0u);
    CHECK(st.locked != 0u);
    CHECK(st.flags >= 8u);
    CHECK(st.bits > 400u);
    CHECK(st.samples == (uint64_t)n);
    CHECK(st.dcd != 0u);
    CHECK(st.level_dbfs > -60.0f && st.level_dbfs < 0.0f);
    printf("  level %.1f dBFS, trim %.4f bit/s, %u bits, %u flags\n",
           (double)st.level_dbfs, (double)st.timing_trim,
           (unsigned)st.bits, (unsigned)st.flags);

    aprs_rx_destroy(rx);
}

static void case_message(void)
{
    static uint8_t frame[512];
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_t *rx;
    size_t n;

    printf("case: message, clean signal\n");
    lens[0] = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4DEF-1", NULL, 0,
                          INFO(":EA4ABC-9 :hello world{42"));
    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.6;
    cfg.amp_end = 0.6;

    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 1u);
    if (g_npk == 1u) {
        CHECK(g_pk[0].type == APRS_INFO_MESSAGE);
        CHECK_STR(g_pk[0].msg.addressee, "EA4ABC-9");
        CHECK_STR(g_pk[0].msg.text, "hello world");
        CHECK_STR(g_pk[0].msg.msg_no, "42");
    }
    aprs_rx_destroy(rx);
}

static void case_mice(void)
{
    static uint8_t frame[512];
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_t *rx;
    size_t n;

    printf("case: Mic-E, noise\n");
    lens[0] = ax25_gen_ui(frame, sizeof(frame), "T2SP0W", "N1ZZN-9", NULL, 0,
                          INFO("`c_Vm6hk/`\"49}Jeff Mobile_%"));
    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.4;
    cfg.amp_end = 0.4;
    cfg.noise_rms = 0.01;

    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 1u);
    if (g_npk == 1u) {
        CHECK(g_pk[0].type == APRS_INFO_MIC_E);
        CHECK_STR(g_pk[0].dst, "T2SP0W");
        CHECK_NEAR(g_pk[0].pos.lat, 42.5011667, 1e-5);
        CHECK_NEAR(g_pk[0].pos.lon, -71.1263333, 1e-5);
        CHECK(g_pk[0].motion.speed_kt == 12);
        CHECK(g_pk[0].motion.course_deg == 276);
    }
    aprs_rx_destroy(rx);
}

static void case_back_to_back(void)
{
    static uint8_t frame1[512];
    static uint8_t frame2[512];
    const uint8_t *frames[2] = { frame1, frame2 };
    size_t lens[2];
    afsk_gen_cfg_t cfg;
    aprs_rx_t *rx;
    size_t n;

    printf("case: two frames back to back\n");
    lens[0] = ax25_gen_ui(frame1, sizeof(frame1), "APRS", "EA4AAA-1", NULL, 0,
                          INFO("!4026.00N/00342.00W>first"));
    lens[1] = ax25_gen_ui(frame2, sizeof(frame2), "APRS", "EA4BBB-2", NULL, 0,
                          INFO(":EA4AAA-1 :second{7"));
    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.3;
    cfg.amp_end = 0.3;
    cfg.noise_rms = 0.005;

    n = build_tx(frames, lens, 2, &cfg);
    CHECK(n > 0u);
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 2u);
    if (g_npk == 2u) {
        CHECK_STR(g_pk[0].src, "EA4AAA-1");
        CHECK(g_pk[0].type == APRS_INFO_POSITION);
        CHECK_STR(g_pk[1].src, "EA4BBB-2");
        CHECK(g_pk[1].type == APRS_INFO_MESSAGE);
        CHECK_STR(g_pk[1].msg.text, "second");
        CHECK_STR(g_pk[1].msg.msg_no, "7");
    }
    aprs_rx_destroy(rx);
}

static void case_bad_fcs(void)
{
    static uint8_t frame[512];
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_status_t st;
    aprs_rx_t *rx;
    size_t n;

    printf("case: corrupted frame is rejected\n");
    lens[0] = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4AAA-1", NULL, 0,
                          INFO("!4026.00N/00342.00W>first"));
    frame[17] ^= 0x08u; /* inside the information field, FCS now wrong */

    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.5;
    cfg.amp_end = 0.5;

    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 0u);
    aprs_rx_get_status(rx, &st);
    CHECK(st.bad_fcs == 1u);
    CHECK(st.frames == 0u);
    aprs_rx_destroy(rx);
}

static void case_noise(void)
{
    aprs_rx_status_t st;
    aprs_rx_t *rx;

    printf("case: noise only, no packets\n");
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    size_t n = afsk_gen_noise(g_tx, 96000u, 0.02, 0.2, 12345u);
    CHECK(n == 96000u);
    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 0u);
    aprs_rx_get_status(rx, &st);
    CHECK(st.frames == 0u);
    aprs_rx_destroy(rx);
}

static void case_clock_offset(void)
{
    static uint8_t frame[512];
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_status_t st;
    aprs_rx_t *rx;
    size_t n;

    printf("case: transmitter clock +0.3%%, low level\n");
    lens[0] = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4CCC-3", NULL, 0,
                          INFO(">clock offset"));
    afsk_gen_defaults(&cfg);
    cfg.baud = 1200.0 * 1.003;
    cfg.amp_start = 0.01; /* about -43 dBFS */
    cfg.amp_end = 0.01;
    cfg.noise_rms = 0.0002;

    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed(rx, n);
    CHECK(g_npk == 1u);
    if (g_npk == 1u) {
        CHECK(g_pk[0].type == APRS_INFO_STATUS);
        CHECK_STR(g_pk[0].status, "clock offset");
    }
    aprs_rx_get_status(rx, &st);
    CHECK(st.timing_trim > 0.0f);
    aprs_rx_destroy(rx);
}

static void case_float(void)
{
    static uint8_t frame[512];
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_t *rx;
    size_t n;

    printf("case: float input path\n");
    lens[0] = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4DDD-4", NULL, 0,
                          INFO("_10090556c220s004g005t077r000p000P000h50b09900"));
    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.45;
    cfg.amp_end = 0.45;
    cfg.noise_rms = 0.002;

    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);
    rx = make_rx(0);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    g_npk = 0;
    feed_f32(rx, n);
    CHECK(g_npk == 1u);
    if (g_npk == 1u) {
        CHECK(g_pk[0].type == APRS_INFO_WEATHER);
        CHECK(g_pk[0].wx.wind_dir_deg == 220);
        CHECK(g_pk[0].wx.temp_f == 77);
    }
    aprs_rx_destroy(rx);
}

static void case_api(void)
{
    static uint8_t frame[512];
    const uint8_t *frames[1] = { frame };
    size_t lens[1];
    afsk_gen_cfg_t cfg;
    aprs_rx_config_t rc;
    aprs_rx_status_t st;
    aprs_rx_t *rx;
    size_t n;
    unsigned long a0, f0;

    printf("case: allocation and API contract\n");
    memset(&rc, 0, sizeof(rc));
    rc.sample_rate_hz = 44100u; /* not a multiple of 1200 */
    CHECK(aprs_rx_create(&rc) == NULL);
    rc.sample_rate_hz = 0u;
    rc.packet_cb = on_packet;
    {
        aprs_rx_t *tmp = aprs_rx_create(&rc);
        CHECK(tmp != NULL);
        aprs_rx_destroy(tmp);
    }

    lens[0] = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4EEE-5", NULL, 0,
                          INFO("!4026.00N/00342.00W>alloc"));
    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.5;
    cfg.amp_end = 0.5;
    n = build_tx(frames, lens, 1, &cfg);
    CHECK(n > 0u);

    fflush(stdout);
    a0 = g_allocs;
    f0 = g_frees;

    rx = aprs_rx_create(&rc);
    CHECK(rx != NULL);
    CHECK(g_allocs == a0 + 1u);

    g_npk = 0;
    feed(rx, n);
    CHECK(g_allocs == a0 + 1u); /* process() must not allocate */
    CHECK(g_npk == 1u);

    aprs_rx_process_s16(rx, NULL, 16);
    aprs_rx_process_s16(rx, g_tx, 0);
    aprs_rx_process_s16(rx, g_tx, -3);
    aprs_rx_process_levels(rx, NULL, 10);
    aprs_rx_get_status(rx, NULL);
    CHECK(g_allocs == a0 + 1u);

    aprs_rx_reset(rx);
    aprs_rx_get_status(rx, &st);
    CHECK(st.samples == 0u);
    CHECK(st.frames == 0u);
    CHECK(g_allocs == a0 + 1u);

    aprs_rx_destroy(rx);
    CHECK(g_frees == f0 + 1u);

    aprs_rx_destroy(NULL);
    aprs_rx_reset(NULL);
    aprs_rx_process_s16(NULL, g_tx, 8);
}

int main(void)
{
    printf("test_rx: aprs_rx %s, %u samples per bit at 48 kHz\n",
           aprs_rx_version(), (unsigned)(48000u / APRS_RX_BAUD_HZ));

    case_position();
    case_message();
    case_mice();
    case_back_to_back();
    case_bad_fcs();
    case_noise();
    case_clock_offset();
    case_float();
    case_api();

    printf("test_rx: %d checks, %d failures\n", g_checks, g_fails);
    return (g_fails == 0) ? 0 : 1;
}
