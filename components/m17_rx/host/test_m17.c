/*
 * test_m17.c - host tests for components/m17_rx.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 * 1. The vendored libm17 against the specification's own vectors (CRC table,
 *    callsign example, dibit mapping example, sync bursts, randomizer).
 * 2. End to end: libm17-encoded transmissions, modulated from the spec by
 *    host/m17_tx.c, through an FM channel, into the receiver: stream with
 *    LSF, META text over the LICH, late entry, packets (SMS), carrier and
 *    clock offsets, noise, inverted discriminator, transmissions back to
 *    back, lost carrier.
 * 3. Noise only: nothing may come out.
 * 4. API: allocations, NULL safety, throughput.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "m17.h"
#include "m17_rx.h"
#include "m17_tx.h"

static int checks, failures;
#define CHECK(c, ...)                                                          \
    do {                                                                       \
        checks++;                                                              \
        if (!(c)) {                                                            \
            failures++;                                                        \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                      \
            printf(__VA_ARGS__);                                               \
            printf("\n");                                                      \
        }                                                                      \
    } while (0)

/* ------------------------------------------------------------------------ */
/* 1. specification vectors                                                 */
/* ------------------------------------------------------------------------ */

static void test_spec_vectors(void)
{
    printf("[spec vectors]\n");

    /* CRC table */
    CHECK(CRC_M17((const uint8_t *)"", 0) == 0xFFFF, "crc empty");
    CHECK(CRC_M17((const uint8_t *)"A", 1) == 0x206E, "crc A");
    CHECK(CRC_M17((const uint8_t *)"123456789", 9) == 0x772B, "crc 123456789");
    uint8_t all[256];
    for (int i = 0; i < 256; i++)
        all[i] = (uint8_t)i;
    CHECK(CRC_M17(all, 256) == 0x1C31, "crc 00..FF = %04X", CRC_M17(all, 256));

    /* callsign example: AB1CD = 0x9FDD51 */
    uint64_t v = 0;
    encode_callsign_value(&v, "AB1CD");
    CHECK(v == 0x9FDD51u, "AB1CD encodes to %llx", (unsigned long long)v);
    char cs[16];
    decode_callsign_value(cs, 0x9FDD51u);
    CHECK(strcmp(cs, "AB1CD") == 0, "0x9FDD51 decodes to '%s'", cs);
    decode_callsign_value(cs, 0xFFFFFFFFFFFFull);
    CHECK(strcmp(cs, "@ALL") == 0, "broadcast decodes to '%s'", cs);

    /* dibit mapping example: byte 0xB4 -> -1, -3, +3, +1 */
    int8_t s[8];
    uint32_t c = 0;
    gen_syncword_i8(s, &c, 0xB4B4);
    CHECK(s[0] == -1 && s[1] == -3 && s[2] == 3 && s[3] == 1, "0xB4 -> %d %d %d %d",
          s[0], s[1], s[2], s[3]);

    /* sync bursts table */
    static const struct { uint16_t w; int8_t s[8]; } sb[] = {
        { 0x55F7, { 3, 3, 3, 3, -3, -3, 3, -3 } },
        { 0xDF55, { -3, 3, -3, -3, 3, 3, 3, 3 } },
        { 0xFF5D, { -3, -3, -3, -3, 3, 3, -3, 3 } },
        { 0x75FF, { 3, -3, 3, 3, -3, -3, -3, -3 } },
        { 0x555D, { 3, 3, 3, 3, 3, 3, -3, 3 } },
    };
    for (size_t i = 0; i < sizeof(sb) / sizeof(sb[0]); i++) {
        c = 0;
        gen_syncword_i8(s, &c, sb[i].w);
        CHECK(memcmp(s, sb[i].s, 8) == 0, "sync %04X symbols", sb[i].w);
    }

    /* randomizer: first byte 0xD6, second 0xB5, last 0xC3 */
    CHECK(rand_seq[0] == 0xD6 && rand_seq[1] == 0xB5 && rand_seq[45] == 0xC3,
          "randomizer sequence ends");

    /* preamble before an LSF: +3, -3, ..., last symbol opposite the sync's first */
    int8_t pre[192];
    c = 0;
    gen_preamble_i8(pre, &c, PREAM_LSF);
    CHECK(pre[0] == 3 && pre[1] == -3 && pre[191] == -3, "LSF preamble");
}

/* ------------------------------------------------------------------------ */
/* Receiver harness                                                         */
/* ------------------------------------------------------------------------ */

#define MAX_FRAMES 400

static struct {
    int lsf, lsfLich, eot, packets, stream, good;
    m17_lsf_t lastLsf;
    m17_packet_t lastPkt;
    uint16_t fn[MAX_FRAMES];
    bool frameGood[MAX_FRAMES];
    bool payloadOk[MAX_FRAMES];
    bool last[MAX_FRAMES];
    int32_t type[MAX_FRAMES];
} R;

static void expected_payload(uint16_t fn, uint8_t p[16])
{
    for (int i = 0; i < 16; i++)
        p[i] = (uint8_t)(fn * 7 + i * 13 + 1);
}

static void on_lsf(void *u, const m17_lsf_t *l)
{
    (void)u;
    R.lsf++;
    if (l->from_lich)
        R.lsfLich++;
    R.lastLsf = *l;
}
static void on_stream(void *u, const m17_stream_frame_t *f)
{
    (void)u;
    if (R.stream < MAX_FRAMES) {
        uint8_t p[16];
        expected_payload(f->fn, p);
        R.fn[R.stream] = f->fn;
        R.frameGood[R.stream] = f->good;
        R.payloadOk[R.stream] = memcmp(p, f->payload, 16) == 0;
        R.last[R.stream] = f->last;
        R.type[R.stream] = f->type;
    }
    R.stream++;
    if (f->good)
        R.good++;
}
static void on_packet(void *u, const m17_packet_t *p)
{
    (void)u;
    R.packets++;
    R.lastPkt = *p;
}
static void on_eot(void *u)
{
    (void)u;
    R.eot++;
}

static m17_rx_t *make_rx(m17_polarity_t pol)
{
    m17_rx_config_t cfg;
    m17_rx_config_default(&cfg);
    cfg.polarity = pol;
    cfg.on_lsf = on_lsf;
    cfg.on_stream = on_stream;
    cfg.on_packet = on_packet;
    cfg.on_eot = on_eot;
    return m17_rx_create(&cfg);
}

/* feed in odd block sizes, as the application does */
static void feed(m17_rx_t *rx, const float *x, size_t n)
{
    static const size_t blk[] = { 336, 17, 512, 1, 1000, 255 };
    size_t i = 0, b = 0;
    while (i < n) {
        size_t k = blk[b++ % 6];
        if (k > n - i)
            k = n - i;
        m17_rx_process_f32(rx, x + i, k);
        i += k;
    }
}

static const char TEXT1[14] = "Tanmatsu SDR ";
static const char TEXT2[14] = "M17 test text";

static void make_lsf(lsf_t *l, int superframe)
{
    uint8_t meta[14];
    memset(meta, 0, sizeof(meta));
    meta[0] = (superframe & 1) ? 0x32 : 0x31; /* two blocks, this one */
    memcpy(&meta[1], (superframe & 1) ? TEXT2 : TEXT1, 13);
    set_LSF(l, "N0P", "@ALL",
            M17_TYPE_STREAM | M17_TYPE_VOICE | M17_TYPE_ENCR_NONE | M17_TYPE_META_TEXT
                | M17_TYPE_CAN(5),
            meta);
}

/** A stream transmission of `frames` frames; `skip` frames left out at the
 *  start (late entry: no preamble or LSF either when skip > 0). */
static size_t build_stream(int8_t *sym, int frames, int skip, bool eot)
{
    size_t n = 0;
    lsf_t l;
    make_lsf(&l, 0);
    if (skip == 0) {
        m17_tx_preamble(sym, &n);
        m17_tx_lsf(sym, &n, &l);
    }
    for (int f = skip; f < frames; f++) {
        lsf_t ls;
        make_lsf(&ls, f / 6);
        uint8_t p[16];
        expected_payload((uint16_t)f, p);
        uint16_t fn = (uint16_t)f | ((f == frames - 1) ? 0x8000u : 0u);
        m17_tx_stream(sym, &n, &ls, (uint8_t)(f % 6), fn, p);
    }
    if (eot)
        m17_tx_eot(sym, &n);
    return n;
}

static float *sig;
static int8_t *syms;
#define SIG_MAX (48000 * 200)

typedef struct {
    const char *name;
    double ppm, foff, cnr, dev;
    double lead_s;
    int invert;
    int minGood; /* of 50 */
} cond_t;

static void test_stream(void)
{
    printf("[stream, 50 frames, LSF + META text]\n");
    static const cond_t cond[] = {
        { "clean", 0, 0, 100, 1.0, 0.2, 0, 50 },
        { "1 s of noise first", 0, 0, 100, 1.0, 1.0, 0, 50 },
        { "+2 kHz offset", 0, 2000, 100, 1.0, 0.5, 0, 50 },
        { "-2 kHz offset", 0, -2000, 100, 1.0, 0.5, 0, 50 },
        { "+150 ppm clock", 150, 0, 100, 1.0, 0.5, 0, 50 },
        { "-150 ppm clock", -150, 0, 100, 1.0, 0.5, 0, 50 },
        { "deviation 70 %", 0, 0, 100, 0.7, 0.5, 0, 50 },
        { "deviation 130 %", 0, 0, 100, 1.3, 0.5, 0, 50 },
        { "CNR 20 dB", 0, 0, 20, 1.0, 0.5, 0, 50 },
        { "CNR 15 dB", 0, 0, 15, 1.0, 0.5, 0, 48 },
        { "CNR 12 dB, 1 kHz, 50 ppm", 50, 1000, 12, 1.0, 0.5, 0, 40 },
        { "inverted discriminator", 0, 500, 30, 1.0, 0.5, 1, 50 },
    };

    for (size_t c = 0; c < sizeof(cond) / sizeof(cond[0]); c++) {
        const cond_t *k = &cond[c];
        size_t ns = build_stream(syms, 50, 0, true);
        m17_chan_t ch;
        m17_chan_default(&ch);
        ch.clock_ppm = k->ppm;
        ch.foff_hz = k->foff;
        ch.cnr_db = k->cnr;
        ch.dev_scale = k->dev;
        ch.chan_half_hz = 6250;
        ch.invert = k->invert;
        ch.seed = (uint32_t)(c * 7919 + 3);
        size_t n = m17_tx_render(syms, ns, &ch, (size_t)(k->lead_s * 48000), 9600, sig, SIG_MAX);

        memset(&R, 0, sizeof(R));
        m17_rx_t *rx = make_rx(k->invert ? M17_POLARITY_INVERTED : M17_POLARITY_NORMAL);
        feed(rx, sig, n);
        m17_rx_status_t st;
        m17_rx_get_status(rx, &st);
        bool complete = false;
        const char *txt = m17_rx_text(rx, &complete);

        int okPay = 0, seq = 1;
        for (int i = 0; i < R.stream && i < MAX_FRAMES; i++) {
            if (R.frameGood[i] && R.payloadOk[i])
                okPay++;
            if (i > 0 && R.fn[i] != R.fn[i - 1] + 1)
                seq = 0;
        }
        printf("  %-28s frames %2d good %2d payload ok %2d  LSF %d (LICH %d)  EOT %d  "
               "evm %.3f  offset %+5.0f Hz  vit %u  text '%s'%s\n",
               k->name, R.stream, R.good, okPay, R.lsf, R.lsfLich, R.eot, (double)st.evm,
               (double)st.offset_hz, st.last_viterbi, txt, complete ? " (complete)" : "");

        CHECK(okPay >= k->minGood, "%s: %d good frames, want %d", k->name, okPay, k->minGood);
        CHECK(R.stream <= 50, "%s: %d frames delivered for 50 sent", k->name, R.stream);
        CHECK(seq, "%s: frame numbers not consecutive", k->name);
        CHECK(R.lsf >= 1, "%s: no LSF", k->name);
        CHECK(strcmp(R.lastLsf.src, "N0P") == 0 && strcmp(R.lastLsf.dst, "@ALL") == 0,
              "%s: callsigns '%s' -> '%s'", k->name, R.lastLsf.src, R.lastLsf.dst);
        CHECK(R.lastLsf.stream && R.lastLsf.data_type == M17_DATA_VOICE
                  && R.lastLsf.encryption == 0 && R.lastLsf.can == 5,
              "%s: LSF type %04X", k->name, R.lastLsf.type);
        CHECK(R.eot == 1, "%s: %d end of transmission callbacks", k->name, R.eot);
        if (k->cnr >= 15) {
            CHECK(complete && strcmp(txt, "Tanmatsu SDR M17 test text") == 0,
                  "%s: META text '%s'", k->name, txt);
            CHECK(R.stream > 0 && R.last[R.stream - 1] && R.fn[R.stream - 1] == 49,
                  "%s: last frame flag", k->name);
        }
        if (k->foff != 0 && k->cnr >= 20)
            CHECK(fabsf(st.offset_hz - (float)k->foff) < 150.0f, "%s: offset %.0f Hz",
                  k->name, (double)st.offset_hz);
        m17_rx_destroy(rx);
    }
}

static void test_late_entry(void)
{
    printf("[late entry at every LICH position; META text changes every superframe]\n");
    /* The META (text block) alternates between superframes, so a LICH set
     * gathered across a superframe boundary fails its CRC: the LSF can only
     * be rebuilt from the six chunks of one superframe. */
    for (int skip = 6; skip <= 11; skip++) {
        const int frames = 48;
        size_t ns = build_stream(syms, frames, skip, true);
        m17_chan_t ch;
        m17_chan_default(&ch);
        ch.chan_half_hz = 6250;
        ch.cnr_db = 25;
        ch.seed = (uint32_t)skip;
        size_t n = m17_tx_render(syms, ns, &ch, 24000, 9600, sig, SIG_MAX);
        memset(&R, 0, sizeof(R));
        m17_rx_t *rx = make_rx(M17_POLARITY_NORMAL);
        feed(rx, sig, n);
        bool complete = false;
        const char *txt = m17_rx_text(rx, &complete);
        int untyped = 0;
        for (int i = 0; i < R.stream && i < MAX_FRAMES; i++)
            if (R.type[i] < 0)
                untyped++;
        printf("  entering at LICH %d: frames %d good %d, LSF from LICH %d, TYPE unknown for %d "
               "frames, text '%s'\n",
               skip % 6, R.stream, R.good, R.lsfLich, untyped, txt);
        CHECK(R.good >= frames - skip - 1, "entry at %d: %d good frames", skip % 6, R.good);
        CHECK(R.lsfLich >= 1 && strcmp(R.lastLsf.src, "N0P") == 0,
              "entry at LICH %d: LSF rebuilt from LICH", skip % 6);
        CHECK(untyped <= 6, "entry at LICH %d: TYPE unknown for %d frames", skip % 6, untyped);
        CHECK(R.stream > 0 && R.type[R.stream - 1] == (int32_t)R.lastLsf.type, "TYPE matches");
        CHECK(complete && strcmp(txt, "Tanmatsu SDR M17 test text") == 0, "text after late entry");
        CHECK(R.eot == 1, "EOT");
        m17_rx_destroy(rx);
    }
}

static void test_lsf_only_and_lost_first_frame(void)
{
    printf("[LSF then EOT; LSF then a lost first frame]\n");
    /* preamble, LSF, EOT: a valid, empty transmission */
    size_t ns = 0;
    lsf_t l;
    make_lsf(&l, 0);
    m17_tx_preamble(syms, &ns);
    m17_tx_lsf(syms, &ns, &l);
    m17_tx_eot(syms, &ns);
    m17_chan_t ch;
    m17_chan_default(&ch);
    ch.chan_half_hz = 6250;
    size_t n = m17_tx_render(syms, ns, &ch, 9600, 9600, sig, SIG_MAX);
    memset(&R, 0, sizeof(R));
    m17_rx_t *rx = make_rx(M17_POLARITY_NORMAL);
    feed(rx, sig, n);
    m17_rx_status_t st;
    m17_rx_get_status(rx, &st);
    CHECK(R.lsf == 1 && st.eot == 1 && st.lost == 0, "LSF + EOT: lsf %d eot %u lost %u", R.lsf,
          st.eot, st.lost);
    m17_rx_destroy(rx);

    /* LSF, then the first stream frame wiped out (its sync too) */
    ns = build_stream(syms, 20, 0, true);
    memset(&syms[384], 0, 192); /* frame 0: no deviation at all */
    n = m17_tx_render(syms, ns, &ch, 9600, 9600, sig, SIG_MAX);
    memset(&R, 0, sizeof(R));
    rx = make_rx(M17_POLARITY_NORMAL);
    feed(rx, sig, n);
    m17_rx_get_status(rx, &st);
    printf("  lost first frame: frames %d good %d, LSF heard %d, lost %u\n", R.stream, R.good,
           R.lsf - R.lsfLich, st.lost);
    CHECK(R.good == 19 && st.lost == 0 && st.eot == 1, "transmission kept after a lost first frame");
    CHECK(R.stream > 0 && R.type[0] == (int32_t)R.lastLsf.type, "TYPE known from the heard LSF");
    m17_rx_destroy(rx);
}

static size_t build_packet(int8_t *sym, const char *text)
{
    size_t n = 0;
    lsf_t l;
    uint8_t meta[14] = { 0 };
    set_LSF(&l, "EA5ABC", "N0P", M17_TYPE_PACKET | M17_TYPE_META_TEXT, meta);
    m17_tx_preamble(sym, &n);
    m17_tx_lsf(sym, &n, &l);

    uint8_t pkt[M17_RX_PACKET_MAX];
    size_t len = 0;
    pkt[len++] = 0x05; /* SMS */
    size_t tl = strlen(text) + 1;
    memcpy(&pkt[len], text, tl);
    len += tl;
    uint16_t crc = CRC_M17(pkt, (uint16_t)len);
    pkt[len++] = (uint8_t)(crc >> 8);
    pkt[len++] = (uint8_t)crc;

    size_t off = 0;
    uint8_t fn = 0;
    while (off < len) {
        uint8_t chunk[25] = { 0 };
        size_t k = len - off > 25 ? 25 : len - off;
        memcpy(chunk, &pkt[off], k);
        off += k;
        bool eof = off >= len;
        m17_tx_packet(sym, &n, chunk, eof, eof ? (uint8_t)k : fn);
        fn++;
    }
    m17_tx_eot(sym, &n);
    return n;
}

static void test_packet(void)
{
    printf("[packet mode, SMS]\n");
    static const char *msgs[] = {
        "Hola!",
        "Mensaje SMS de M17 recibido en un Tanmatsu con un RTL-SDR, de varias tramas de paquete.",
    };
    for (int i = 0; i < 2; i++) {
        size_t ns = build_packet(syms, msgs[i]);
        m17_chan_t ch;
        m17_chan_default(&ch);
        ch.chan_half_hz = 6250;
        ch.cnr_db = 20;
        ch.foff_hz = -700;
        ch.seed = 99 + (uint32_t)i;
        size_t n = m17_tx_render(syms, ns, &ch, 30000, 9600, sig, SIG_MAX);
        memset(&R, 0, sizeof(R));
        m17_rx_t *rx = make_rx(M17_POLARITY_NORMAL);
        feed(rx, sig, n);
        printf("  packets %d crc %d proto %02X len %u text '%s' LSF %s->%s EOT %d\n", R.packets,
               R.lastPkt.crc_ok, R.lastPkt.protocol, R.lastPkt.len,
               R.packets ? (const char *)&R.lastPkt.data[1] : "", R.lastLsf.src, R.lastLsf.dst,
               R.eot);
        CHECK(R.packets == 1 && R.lastPkt.crc_ok, "packet %d received", i);
        CHECK(R.lastPkt.protocol == 0x05, "protocol SMS");
        CHECK(R.packets && strcmp((const char *)&R.lastPkt.data[1], msgs[i]) == 0,
              "SMS text matches");
        CHECK(R.lsf == 1 && !R.lastLsf.stream && strcmp(R.lastLsf.src, "EA5ABC") == 0,
              "packet LSF");
        CHECK(R.eot == 1, "EOT after a packet");
        m17_rx_destroy(rx);
    }
}

static void test_back_to_back_and_lost(void)
{
    printf("[two transmissions, the first without EOT]\n");
    /* first: 20 frames, carrier simply stops (no EOT, no end flag) */
    size_t n1 = build_stream(syms, 21, 0, false);
    n1 -= 192; /* drop the last frame, which carries the end flag */
    m17_chan_t ch;
    m17_chan_default(&ch);
    ch.chan_half_hz = 6250;
    ch.cnr_db = 25;
    size_t n = m17_tx_render(syms, n1, &ch, 12000, 24000, sig, SIG_MAX);
    size_t ns2 = build_stream(syms, 30, 0, true);
    ch.seed = 5;
    ch.foff_hz = 800;
    n += m17_tx_render(syms, ns2, &ch, 0, 9600, sig + n, SIG_MAX - n);

    memset(&R, 0, sizeof(R));
    m17_rx_t *rx = make_rx(M17_POLARITY_NORMAL);
    feed(rx, sig, n);
    m17_rx_status_t st;
    m17_rx_get_status(rx, &st);
    printf("  frames %d good %d LSF %d EOT callbacks %d (eot %u lost %u)\n", R.stream, R.good,
           R.lsf, R.eot, st.eot, st.lost);
    CHECK(R.good >= 50, "%d good frames of 50", R.good);
    CHECK(R.eot == 2 && st.lost == 1 && st.eot == 1, "one lost, one clean end");
    /* on_lsf also fires when the META changes (each superframe here), so
     * count the LSFs heard as such */
    CHECK(R.lsf - R.lsfLich == 2, "two LSFs heard (%d)", R.lsf - R.lsfLich);
    m17_rx_destroy(rx);
}

static void test_noise(void)
{
    printf("[noise only]\n");
    /* discriminator of pure channel noise: uniform phase steps, filtered */
    m17_chan_t ch;
    m17_chan_default(&ch);
    ch.chan_half_hz = 6250;
    ch.cnr_db = -10; /* carrier absent anyway */
    const size_t secs = 120;
    size_t n = m17_tx_render(syms, 0, &ch, 48000 * secs, 0, sig, SIG_MAX);
    memset(&R, 0, sizeof(R));
    m17_rx_t *rx = make_rx(M17_POLARITY_NORMAL);
    feed(rx, sig, n);
    m17_rx_status_t st;
    m17_rx_get_status(rx, &st);
    printf("  %zu s: syncs accepted %u, LSF bad %u, frames %d, LSF %d, packets %d\n", secs,
           st.syncs, st.lsf_bad, R.stream, R.lsf, R.packets);
    CHECK(R.lsf == 0 && R.packets == 0, "nothing decoded from noise");
    CHECK(R.stream == 0, "%d stream frames from noise", R.stream);
    m17_rx_destroy(rx);

    /* weak carrier with random FM (unmodulated carrier wobble) */
    int8_t zero[4800];
    memset(zero, 0, sizeof(zero));
    ch.cnr_db = 3;
    n = m17_tx_render(zero, 4800, &ch, 0, 0, sig, SIG_MAX);
    memset(&R, 0, sizeof(R));
    rx = make_rx(M17_POLARITY_NORMAL);
    feed(rx, sig, n);
    CHECK(R.stream == 0 && R.lsf == 0, "nothing from a noisy bare carrier");
    m17_rx_destroy(rx);
}

/* ------------------------------------------------------------------------ */
/* BERT                                                                     */
/* ------------------------------------------------------------------------ */

/* The spec's PRBS9 generator (appendix "PRBS Generation"), state 1 at start. */
static uint16_t prbs_state;
static unsigned prbs_gen(void)
{
    unsigned r = ((prbs_state >> 8) ^ (prbs_state >> 4)) & 1u;
    prbs_state = (uint16_t)(((prbs_state << 1) | r) & 0x1FFu);
    return r;
}

/** Preamble (BERT form), `frames` BERT frames, EOT. `flip`: bits of the PRBS
 *  to invert before encoding (errors the FEC cannot see as channel errors). */
static size_t build_bert(int8_t *sym, int frames, int wipe)
{
    size_t n = 0;
    uint32_t c = 0;
    prbs_state = 1;
    gen_preamble_i8(sym, &c, PREAM_BERT);
    n = c;
    for (int f = 0; f < frames; f++) {
        uint8_t d[25] = { 0 };
        for (int i = 0; i < 197; i++)
            d[i / 8] |= (uint8_t)(prbs_gen() << (7 - (i % 8)));
        gen_frame_i8(&sym[n], d, FRAME_BERT, NULL, 0, 0);
        if (f == wipe)
            memset(&sym[n], 0, 192); /* this frame lost on the air */
        n += 192;
    }
    c = 0;
    gen_eot_i8(&sym[n], &c);
    return n + c;
}

static int bertFrames, bertUnsynced;
static void on_bert(void *u, const m17_bert_frame_t *b)
{
    (void)u;
    bertFrames++;
    if (!b->synced)
        bertUnsynced++;
}

static m17_bert_totals_t run_bert(int frames, int wipe, double cnr, double foff, uint32_t seed,
                                  int *eot)
{
    size_t ns = build_bert(syms, frames, wipe);
    m17_chan_t ch;
    m17_chan_default(&ch);
    ch.chan_half_hz = 5500;
    ch.cnr_db = cnr;
    ch.foff_hz = foff;
    ch.seed = seed;
    size_t n = m17_tx_render(syms, ns, &ch, 9600, 9600, sig, SIG_MAX);
    m17_rx_config_t cfg;
    m17_rx_config_default(&cfg);
    cfg.on_bert = on_bert;
    cfg.on_eot = on_eot;
    memset(&R, 0, sizeof(R));
    bertFrames = bertUnsynced = 0;
    m17_rx_t *rx = m17_rx_create(&cfg);
    feed(rx, sig, n);
    m17_rx_status_t st;
    m17_rx_get_status(rx, &st);
    m17_rx_destroy(rx);
    *eot = R.eot;
    return st.bert;
}

static void test_bert(void)
{
    printf("[BERT]\n");
    int eot;
    m17_bert_totals_t t = run_bert(100, -1, 100, 0, 1, &eot);
    printf("  clean, 100 frames: frames %u, bits %u, errors %u, channel %u/%u, locks %u, EOT %d\n",
           t.frames, t.bits, t.errors, t.channel_errors, t.channel_bits, t.locks, eot);
    CHECK(t.frames == 100 && t.errors == 0 && t.channel_errors == 0, "clean BERT");
    CHECK(t.bits == 100 * 197 - 18 && t.locks == 1 && t.synced, "locked after 18 bits");
    CHECK(eot == 1, "EOT");
    CHECK(bertUnsynced == 0, "locked from the first frame");

    t = run_bert(100, 50, 100, 1500, 2, &eot);
    printf("  frame 50 lost: frames %u, bits %u, errors %u, locks %u\n", t.frames, t.bits, t.errors,
           t.locks);
    CHECK(t.frames == 100 && t.locks == 2, "relocked after a lost frame (locks %u)", t.locks);
    CHECK(t.errors > 0 && t.errors < 197, "the lost frame counts as errors until the unlock");

    /* a dropout in the middle: 25 frames without carrier, the counters go on */
    {
        size_t ns = build_bert(syms, 60, -1);
        memset(&syms[192 + 30 * 192], 0, 192 * 25);
        m17_chan_t ch;
        m17_chan_default(&ch);
        ch.chan_half_hz = 5500;
        ch.cnr_db = 25;
        size_t n = m17_tx_render(syms, ns, &ch, 9600, 9600, sig, SIG_MAX);
        /* the zeroed symbols are a bare carrier: cut it out, as a real dropout */
        m17_rx_config_t cfg;
        m17_rx_config_default(&cfg);
        m17_rx_t *rx = m17_rx_create(&cfg);
        feed(rx, sig, n);
        m17_rx_status_t st;
        m17_rx_get_status(rx, &st);
        printf("  25-frame dropout: frames %u, bits %u, errors %u, locks %u, lost %u\n",
               st.bert.frames, st.bert.bits, st.bert.errors, st.bert.locks, st.lost);
        CHECK(st.bert.frames >= 60 - 25 && st.bert.locks >= 2,
              "counters kept across a dropout (frames %u, locks %u)", st.bert.frames, st.bert.locks);
        m17_rx_destroy(rx);
    }

    double prev = -1;
    unsigned acq4 = 0;
    for (double cnr = 8; cnr >= 3; cnr -= 1) {
        double be = 0, ce = 0;
        unsigned bits = 0, cbits = 0;
        for (uint32_t sd = 1; sd <= 3; sd++) {
            t = run_bert(80, -1, cnr, 300, sd * 17 + (uint32_t)cnr, &eot);
            if (cnr == 4)
                acq4 += t.frames;
            be += t.errors;
            bits += t.bits;
            ce += t.channel_errors;
            cbits += t.channel_bits;
        }
        const double cber = ce / (cbits ? cbits : 1);
        printf("  CNR %.0f dB: channel BER %.2e, BER after FEC %.2e (%u bits)\n", cnr, cber,
               be / (bits ? bits : 1), bits);
        CHECK(cber >= prev, "channel BER grows as the CNR falls");
        prev = cber;
    }
    CHECK(prev > 1e-2, "channel errors are seen at 3 dB (%.2e)", prev);
    CHECK(acq4 >= 200, "BERT followed at 4 dB: %u frames of 240", acq4);
}

/* ------------------------------------------------------------------------ */
/* API                                                                      */
/* ------------------------------------------------------------------------ */

static int nAlloc, nFree;
static void *my_alloc(size_t n)
{
    nAlloc++;
    return malloc(n);
}
static void my_free(void *p)
{
    nFree++;
    free(p);
}

static void test_api(void)
{
    printf("[API]\n");
    printf("  instance size %zu bytes\n", m17_rx_instance_size());
    CHECK(m17_rx_instance_size() < 24000, "instance size");
    m17_rx_config_t cfg;
    m17_rx_config_default(&cfg);
    cfg.alloc = my_alloc;
    cfg.free = my_free;
    m17_rx_t *rx = m17_rx_create(&cfg);
    CHECK(rx != NULL && nAlloc == 1, "one allocation");
    size_t ns = build_stream(syms, 10, 0, true);
    m17_chan_t ch;
    m17_chan_default(&ch);
    size_t n = m17_tx_render(syms, ns, &ch, 4800, 4800, sig, SIG_MAX);
    m17_rx_process_f32(rx, sig, n);
    CHECK(nAlloc == 1, "no allocation while processing");
    m17_rx_status_t st;
    m17_rx_get_status(rx, &st);
    CHECK(st.stream_good == 10 && st.lsf_ok == 1, "decodes without callbacks");
    m17_rx_reset(rx);
    m17_rx_get_status(rx, &st);
    CHECK(st.stream == 0 && st.state == M17_STATE_HUNT, "reset");
    m17_rx_process_f32(rx, sig, n);
    m17_rx_get_status(rx, &st);
    CHECK(st.stream_good == 10, "works after reset");
    m17_rx_destroy(rx);
    CHECK(nFree == 1, "one free");

    m17_rx_process_f32(NULL, sig, 10);
    m17_rx_get_status(NULL, &st);
    m17_rx_destroy(NULL);
    CHECK(m17_rx_create(NULL) == NULL, "NULL config");
    bool c;
    CHECK(strcmp(m17_rx_text(NULL, &c), "") == 0 && !c, "NULL text");

    /* NaN and inf in the input */
    float bad[1000];
    for (int i = 0; i < 1000; i++)
        bad[i] = (i & 1) ? NAN : INFINITY;
    rx = make_rx(M17_POLARITY_NORMAL);
    m17_rx_process_f32(rx, bad, 1000);
    memset(&R, 0, sizeof(R));
    m17_rx_process_f32(rx, sig, n);
    CHECK(R.good == 10, "decodes after NaN input (%d)", R.good);
    m17_rx_destroy(rx);

    /* throughput */
    m17_chan_default(&ch);
    ch.cnr_db = 0;
    n = m17_tx_render(syms, 0, &ch, 48000 * 30, 0, sig, SIG_MAX);
    rx = make_rx(M17_POLARITY_NORMAL);
    clock_t t0 = clock();
    m17_rx_process_f32(rx, sig, n);
    double dt = (double)(clock() - t0) / CLOCKS_PER_SEC;
    printf("  throughput on noise: %.0fx real time on this host\n", 30.0 / dt);
    m17_rx_destroy(rx);
}

int main(void)
{
    sig = malloc(sizeof(float) * SIG_MAX);
    syms = malloc(192 * 400);
    if (!sig || !syms)
        return 2;

    test_spec_vectors();
    test_stream();
    test_late_entry();
    test_lsf_only_and_lost_first_frame();
    test_packet();
    test_back_to_back_and_lost();
    test_bert();
    test_noise();
    test_api();

    printf("\n%d checks, %d failures\n", checks, failures);
    free(sig);
    free(syms);
    return failures ? 1 : 0;
}
