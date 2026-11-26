/* test_aprs_app - host check of main/aprs_app.c against the real components/aprs_rx receiver.
 *
 * A synthetic Bell 202 burst is built with the generators from components/aprs_rx/host and fed
 * through aprs_app_feed() in 257 sample chunks. The stub msglog_put() records what the packet
 * callback logs, and aprs_app_panel() is checked for the receiver state, the counters and the last
 * two packets. The malloc wrappers prove that the receiver is allocated once, on the first feed,
 * and that later feeds and the panel do not allocate.
 *
 * Build and run from the repository root:
 *   cc -std=c11 -O2 -Wall -Wextra -Werror -Wdouble-promotion -Imain \
 *      -Icomponents/aprs_rx/include -Icomponents/aprs_rx/src -Icomponents/aprs_rx/host \
 *      -o /tmp/test_aprs_app tests/test_aprs_app.c main/aprs_app.c components/aprs_rx/src/[a-z]*.c \
 *      components/aprs_rx/host/afsk_gen.c components/aprs_rx/host/ax25_gen.c -lm \
 *      -Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc
 *   /tmp/test_aprs_app
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "afsk_gen.h"
#include "aprs_rx.h"
#include "ax25_gen.h"
#include "mode_ext.h"

/* ---- heap accounting --------------------------------------------------- */

extern void* __real_malloc(size_t size);
extern void* __real_calloc(size_t count, size_t size);
extern void* __real_realloc(void* ptr, size_t size);

static unsigned long g_allocs;

void* __wrap_malloc(size_t size) {
    g_allocs++;
    return __real_malloc(size);
}

void* __wrap_calloc(size_t count, size_t size) {
    g_allocs++;
    return __real_calloc(count, size);
}

void* __wrap_realloc(void* ptr, size_t size) {
    g_allocs++;
    return __real_realloc(ptr, size);
}

/* ---- msglog stub and harness ------------------------------------------- */

#define MAX_CALLS 8

typedef struct {
    char     sys[8];
    char     from[16];
    char     to[16];
    char     kind[8];
    char     text[384];
    bool     plmn;
    unsigned mcc;
    unsigned mnc;
} call_t;

static call_t g_calls[MAX_CALLS];
static int    g_ncalls;

static void copy_cut(char* dst, size_t cap, const char* src) {
    size_t n = 0;

    if (cap == 0) return;
    while (n + 1 < cap && src[n] != '\0') {
        dst[n] = src[n];
        n++;
    }
    dst[n] = '\0';
}

// Declared exactly as in main/app.h; the module under test calls this one.
void msglog_put(const char* sys, bool plmn, unsigned mcc, unsigned mnc, const char* from, const char* to,
                const char* kind, const char* text) {
    call_t* c;

    if (g_ncalls >= MAX_CALLS) return;
    c = &g_calls[g_ncalls++];
    copy_cut(c->sys, sizeof(c->sys), sys);
    copy_cut(c->from, sizeof(c->from), from);
    copy_cut(c->to, sizeof(c->to), to);
    copy_cut(c->kind, sizeof(c->kind), kind);
    copy_cut(c->text, sizeof(c->text), text);
    c->plmn = plmn;
    c->mcc  = mcc;
    c->mnc  = mnc;
}

static int g_checks;
static int g_fails;

#define CHECK(cond)                                                \
    do {                                                           \
        g_checks++;                                                \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fails++;                                             \
        }                                                          \
    } while (0)

#define CHECK_STR(got, want)                                                                   \
    do {                                                                                       \
        g_checks++;                                                                            \
        if (strcmp((got), (want)) != 0) {                                                      \
            printf("FAIL %s:%d: got \"%s\" want \"%s\"\n", __FILE__, __LINE__, (got), (want)); \
            g_fails++;                                                                         \
        }                                                                                      \
    } while (0)

/* ---- signal generator -------------------------------------------------- */

#define INFO(s) (s), (sizeof(s) - 1u)
#define TX_CAP  200000u
#define CHUNK   257

static int16_t g_tx[TX_CAP];
static uint8_t g_bits[80000];
static float   g_chunk[CHUNK];

static size_t make_audio(const uint8_t* frame, size_t flen) {
    afsk_gen_cfg_t cfg;
    size_t         bits;

    bits = ax25_gen_bits(g_bits, sizeof(g_bits), 0, frame, flen, 8, 4);
    if (bits == 0) return 0;
    afsk_gen_defaults(&cfg);
    cfg.amp_start = 0.5;
    cfg.amp_end   = 0.5;
    cfg.noise_rms = 0.002;
    return afsk_gen_modulate(g_tx, TX_CAP, g_bits, bits, &cfg);
}

static void feed(size_t n) {
    for (size_t off = 0; off < n; off += CHUNK) {
        size_t m = (n - off < CHUNK) ? n - off : CHUNK;

        for (size_t i = 0; i < m; i++) g_chunk[i] = (float)g_tx[off + i] * (1.0f / 32768.0f);
        aprs_app_feed(g_chunk, (int)m);
    }
}

/* Fills a panel from a buffer poisoned with 0x5a, so a line without a NUL is caught. */
static void get_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]) {
    memset(lines, 0x5a, sizeof(char) * MODE_PANEL_LINES * MODE_PANEL_LEN);
    aprs_app_panel(lines);
    for (int i = 0; i < MODE_PANEL_LINES; i++) {
        size_t len = 0;

        while (len < MODE_PANEL_LEN && lines[i][len] != '\0') len++;
        g_checks++;
        if (len >= MODE_PANEL_LEN) {
            printf("FAIL %s: panel line %d is not terminated\n", __FILE__, i);
            g_fails++;
        }
    }
}

/* ---- cases ------------------------------------------------------------- */

static void case_position(void) {
    static const char* const digis[] = {"WIDE1-1"};
    uint8_t                  frame[512];
    char                     lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    size_t                   flen, n;

    printf("case: position packet, callback and panel\n");
    flen = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", digis, 1, INFO("!4026.00N/00342.00W>Test beacon"));
    CHECK(flen > 18u);
    n = make_audio(frame, flen);
    CHECK(n > 0u);

    g_ncalls = 0;
    feed(n);

    CHECK(g_ncalls == 1);
    if (g_ncalls == 1) {
        CHECK_STR(g_calls[0].sys, "APRS");
        CHECK(!g_calls[0].plmn);
        CHECK(g_calls[0].mcc == 0u);
        CHECK(g_calls[0].mnc == 0u);
        CHECK_STR(g_calls[0].from, "EA4ABC-9");
        CHECK_STR(g_calls[0].to, "APRS");
        CHECK_STR(g_calls[0].kind, "POS");
        CHECK_STR(g_calls[0].text, "POS 40.43333N 3.70000W /> \"Test beacon\"");
    }

    get_panel(lines);
    CHECK(strstr(lines[0], "APRS 1200 Bd") != NULL);
    CHECK(strstr(lines[0], "DCD on") != NULL);
    CHECK(strstr(lines[0], "clock locked") != NULL);
    CHECK(strstr(lines[0], "level") != NULL && strstr(lines[0], "dBFS") != NULL);
    CHECK(strstr(lines[1], "frames 1") != NULL);
    CHECK(strstr(lines[1], "bad FCS 0") != NULL);
    CHECK_STR(lines[2], "1 EA4ABC-9>APRS,WIDE1-1 [POS]");
    CHECK_STR(lines[3], "   POS 40.43333N 3.70000W /> \"Test beacon\"");
    CHECK_STR(lines[4], "2  -");
}

static void case_second_packet(void) {
    uint8_t frame[512];
    char    lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    size_t  flen, n;

    printf("case: message packet, the panel keeps the last two\n");
    flen = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4DEF-1", NULL, 0, INFO(":EA4BBB-2 :hello world{42"));
    CHECK(flen > 18u);
    n = make_audio(frame, flen);
    CHECK(n > 0u);

    g_ncalls = 0;
    feed(n);

    CHECK(g_ncalls == 1);
    if (g_ncalls == 1) {
        CHECK_STR(g_calls[0].from, "EA4DEF-1");
        CHECK_STR(g_calls[0].to, "APRS");
        CHECK_STR(g_calls[0].kind, "MSG");
        CHECK_STR(g_calls[0].text, "MSG EA4BBB-2 \"hello world\" {42");
    }

    get_panel(lines);
    CHECK(strstr(lines[1], "frames 2") != NULL);
    CHECK_STR(lines[2], "1 EA4DEF-1>APRS [MSG]");
    CHECK_STR(lines[3], "   MSG EA4BBB-2 \"hello world\" {42");
    CHECK(strstr(lines[4], "2 EA4ABC-9>APRS,WIDE1-1 [POS]") != NULL);
    CHECK(strstr(lines[4], "POS 40.43333N") != NULL);
}

static void case_reset(void) {
    char lines[MODE_PANEL_LINES][MODE_PANEL_LEN];

    printf("case: reset clears the counters and the panel history\n");
    aprs_app_reset();
    get_panel(lines);
    CHECK(strstr(lines[0], "DCD off") != NULL);
    CHECK(strstr(lines[1], "frames 0") != NULL);
    CHECK(strstr(lines[1], "bad FCS 0") != NULL);
    CHECK_STR(lines[2], "1  -  no packets yet");
    CHECK_STR(lines[3], "");
    CHECK_STR(lines[4], "2  -");
}

static void case_redecode(void) {
    uint8_t frame[512];
    char    lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    size_t  flen, n;

    printf("case: the receiver decodes again after a reset\n");
    flen = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4CCC-3", NULL, 0, INFO(">after reset"));
    CHECK(flen > 18u);
    n = make_audio(frame, flen);
    CHECK(n > 0u);

    g_ncalls = 0;
    feed(n);
    CHECK(g_ncalls == 1);
    if (g_ncalls == 1) {
        CHECK_STR(g_calls[0].kind, "STATUS");
        CHECK_STR(g_calls[0].text, "STATUS \"after reset\"");
    }
    get_panel(lines);
    CHECK(strstr(lines[1], "frames 1") != NULL);
    CHECK_STR(lines[2], "1 EA4CCC-3>APRS [STATUS]");
    CHECK_STR(lines[3], "   STATUS \"after reset\"");
}

static void case_strict_pid(void) {
    uint8_t  frame[512];
    char     lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    uint16_t fcs;
    size_t   flen, n;

    printf("case: a UI frame with another PID is dropped\n");
    aprs_app_reset();
    flen = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4XXX-1", NULL, 0, INFO("!4026.00N/00342.00W>pid"));
    CHECK(flen > 18u);
    frame[15]       = 0x01;  // 14 address bytes, control, then the PID: not 0xF0, so not APRS
    fcs             = aprs_fcs16(frame, flen - 2u);
    frame[flen - 2] = (uint8_t)(fcs & 0xffu);
    frame[flen - 1] = (uint8_t)(fcs >> 8);
    CHECK(aprs_fcs_ok(frame, flen));

    n = make_audio(frame, flen);
    CHECK(n > 0u);
    g_ncalls = 0;
    feed(n);

    CHECK(g_ncalls == 0);
    get_panel(lines);
    CHECK(strstr(lines[1], "frames 0") != NULL);
    CHECK(strstr(lines[1], "drop 1") != NULL);
    CHECK_STR(lines[2], "1  -  no packets yet");
}

static void case_guards(void) {
    printf("case: empty, NULL and negative blocks are ignored\n");
    g_ncalls = 0;
    aprs_app_feed(NULL, 16);
    aprs_app_feed(g_chunk, 0);
    aprs_app_feed(g_chunk, -3);
    CHECK(g_ncalls == 0);
}

static void case_no_alloc(void) {
    uint8_t       frame[512];
    char          lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    unsigned long before;
    size_t        flen, n;

    printf("case: feed and panel do not allocate\n");
    aprs_app_reset();
    flen = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4EEE-5", NULL, 0, INFO("!4026.00N/00342.00W>alloc"));
    CHECK(flen > 18u);
    n = make_audio(frame, flen);
    CHECK(n > 0u);

    g_ncalls = 0;
    before   = g_allocs;
    feed(n);
    get_panel(lines);

    CHECK(g_allocs == before);
    CHECK(g_ncalls == 1);
    CHECK(strstr(lines[1], "frames 1") != NULL);
}

int main(void) {
    unsigned long base;

    printf("test_aprs_app: aprs_rx %s\n", aprs_rx_version());
    fflush(stdout);

    base = g_allocs;
    aprs_app_init();
    CHECK(g_allocs == base);  // the receiver is allocated lazily, on the first feed

    case_position();
    case_second_packet();
    case_reset();
    case_redecode();
    case_strict_pid();
    case_guards();
    case_no_alloc();

    printf("test_aprs_app: %d checks, %d failures\n", g_checks, g_fails);
    return (g_fails == 0) ? 0 : 1;
}
