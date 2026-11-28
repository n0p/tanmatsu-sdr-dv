/*
 * Host tests for the D-STAR DV receiver: FEC, slow data, a GMSK transmitter ->
 * receiver loopback, negative cases, inverted discriminator and allocation
 * accounting.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The transmitter is the OpenRTX DStarTx port in host/dstar_tx.c: it produces
 * the exact JARL STD-7 chain (bit sync, frame sync, coded header, 96-bit
 * frames, resync words, end pattern) as a 48 kHz GMSK waveform, so the test
 * exercises the same samples a discriminator would deliver.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "dstar_rx.h"
#include "dstar_fec.h"
#include "dstar_phy.h"
#include "dstar_slowdata.h"
#include "dstar_tx.h"

static int gFails;

static void check(int cond, const char *what)
{
    if (cond) {
        printf("  ok   %s\n", what);
    } else {
        printf("  FAIL %s\n", what);
        gFails++;
    }
}

/* --------------------------------------------------------------- capture --- */

#define MAX_FRAMES 160

struct capture {
    int headers;
    dstar_rx_header_t header;

    int frames;
    dstar_rx_frame_t frame[MAX_FRAMES];

    int resyncs;
    int eot;
    int slowBlocks;
    int texts;
    char text[64];
    int sentences;
    char sentence[160];
    int headerCopies;
    bool copyCrc;
    dstar_rx_header_t copy;
};

static void onHeader(void *user, const dstar_rx_header_t *hdr)
{
    struct capture *c = (struct capture *)user;
    c->header = *hdr;
    c->headers++;
}

static void onFrame(void *user, const dstar_rx_frame_t *f)
{
    struct capture *c = (struct capture *)user;
    if (c->frames < MAX_FRAMES)
        c->frame[c->frames] = *f;
    c->frames++;
    if (f->sync)
        c->resyncs++;
}

static void onSlow(void *user, const dstar_rx_slow_t *s)
{
    struct capture *c = (struct capture *)user;
    c->slowBlocks++;
    if (s->text != NULL) {
        snprintf(c->text, sizeof(c->text), "%s", s->text);
        c->texts++;
    }
    if (s->sentence != NULL) {
        snprintf(c->sentence, sizeof(c->sentence), "%s", s->sentence);
        c->sentences++;
    }
    if (s->header_copy_crc_ok) {
        c->copy = s->header;
        c->copyCrc = true;
        c->headerCopies++;
    }
}

static void onEot(void *user)
{
    struct capture *c = (struct capture *)user;
    c->eot++;
}

/* ------------------------------------------------------------ tx fixture --- */

static void defaultHeader(struct dstar_header *h)
{
    memset(h, 0, sizeof(*h));
    h->flags[0] = 0x40; /* voice, via repeater, normal */
    strcpy(h->rpt2, "ED1ZAR G");
    strcpy(h->rpt1, "ED1ZAR B");
    strcpy(h->ur, "CQCQCQ");
    strcpy(h->my, "EA5TEST");
    strcpy(h->sfx, "C62");
}

static int16_t *makeTx(const struct dstar_header *h, const char *text,
                       bool repeatHeader, int voiceFrames, int *outLen)
{
    struct dstarTxConfig cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.hdr = *h;
    cfg.text = text;
    cfg.repeatHeader = repeatHeader;
    cfg.useNullVoice = true;

    dstarTx_begin(&cfg);

    int frameSamples =
        (int)(((int64_t)(64 + 15 + 660 + voiceFrames * 96) * 48000) / 4800) + 64;
    int endSamples = (48 * 48000) / 4800 + 4800;
    int total = frameSamples + endSamples;

    int16_t *buf = (int16_t *)calloc((size_t)total, sizeof(int16_t));
    if (buf == NULL) {
        printf("  FAIL calloc(%d)\n", total);
        gFails++;
        *outLen = 0;
        return NULL;
    }

    dstarTx_samples(buf, frameSamples, 24000);
    dstarTx_end();
    dstarTx_samples(buf + frameSamples, endSamples, 24000);
    *outLen = total;
    return buf;
}

static void runF32(dstar_rx_t *rx, const int16_t *sig, size_t len, float gain)
{
    float buf[160];

    for (size_t off = 0; off < len; off += 160) {
        size_t n = (len - off < 160) ? len - off : 160;
        for (size_t i = 0; i < n; i++)
            buf[i] = (float)sig[off + i] * (1.0f / 32768.0f) * gain;
        dstar_rx_process_f32(rx, buf, n);
    }
}

/* ------------------------------------------------------------------ CRC --- */

static uint16_t crcX25(const char *s, int len)
{
    uint16_t crc = 0xFFFF;

    for (int i = 0; i < len; i++) {
        crc ^= (uint8_t)s[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408)
                            : (uint16_t)(crc >> 1);
    }
    return (uint16_t)(crc ^ 0xFFFF);
}

/* ------------------------------------------------------------ unit tests --- */

static void testPn(void)
{
    uint8_t pn[24];
    uint8_t packed[3] = {0, 0, 0};

    printf("PN scrambler\n");
    dstar_pn_bits(pn, 24);
    for (int i = 0; i < 24; i++)
        packed[i >> 3] = (uint8_t)(packed[i >> 3] | (uint8_t)(pn[i] << (i & 7)));
    check(memcmp(packed, dstarSlowScrambler, 3) == 0,
          "PN[0..23] packs to 70 4F 93");
}

static void testFec(void)
{
    struct dstar_header h, back;
    uint8_t raw[DSTAR_HEADER_BYTES];
    uint8_t bits[DSTAR_CODED_BITS];
    int8_t soft[DSTAR_CODED_BITS];
    struct dstar_fec fec;

    printf("header FEC\n");
    defaultHeader(&h);
    dstar_header_pack(&h, raw);
    check(dstar_header_check(raw), "packed header passes P_FCS");

    dstar_header_encode(raw, bits);
    dstar_fec_init(&fec);

    /* The on-air bit order is pinned by testAirHeader(), a header sent by a
     * real MMDVM hotspot.  (This test used to pin a hash of the OpenRTX
     * encoder's output, whose interleaver ran backwards.) */

    for (int trial = 0; trial < 3; trial++) {
        int errs = (trial == 0) ? 0 : (trial == 1 ? 6 : 20);
        for (int i = 0; i < DSTAR_CODED_BITS; i++)
            soft[i] = (int8_t)(bits[i] ? 96 : -96);
        for (int i = 0; i < errs; i++)
            soft[(i * 37) % DSTAR_CODED_BITS] =
                (int8_t)(-soft[(i * 37) % DSTAR_CODED_BITS]);

        bool ok = dstar_header_decode(&fec, soft, &back);
        char what[64];
        snprintf(what, sizeof(what), "%d channel bit errors: CRC %s", errs,
                 ok ? "ok" : "bad");
        check(ok && strcmp(back.my, "EA5TEST") == 0 &&
                  strcmp(back.rpt1, "ED1ZAR B") == 0 &&
                  strcmp(back.ur, "CQCQCQ") == 0 &&
                  strcmp(back.sfx, "C62") == 0,
              what);
    }

    /* A random 660-bit word must not pass the CRC. */
    uint32_t seed = 0x12345678u;
    for (int i = 0; i < DSTAR_CODED_BITS; i++) {
        seed = seed * 1664525u + 1013904223u;
        soft[i] = (int8_t)(seed >> 24);
    }
    check(!dstar_header_decode(&fec, soft, &back),
          "random 660 soft bits fail the CRC");
}

static void pushBlock(struct dstar_slow *sd, const uint8_t block[6])
{
    dstar_slow_push(sd, block);
    dstar_slow_push(sd, block + 3);
}

static void testSlowData(void)
{
    struct dstar_slow sd;
    const char *msg = "HOLA DESDE EL C62   ";
    uint8_t blocks[4][DSTAR_SLOW_BLOCK];

    printf("slow data\n");
    dstar_slow_reset(&sd);
    for (int f = 0; f < 4; f++) {
        memset(blocks[f], DSTAR_SLOW_FILL, DSTAR_SLOW_BLOCK);
        blocks[f][0] = (uint8_t)(DSTAR_SLOW_TEXT | f);
        memcpy(blocks[f] + 1, msg + f * 5, 5);
    }
    for (int f = 0; f < 4; f++)
        pushBlock(&sd, blocks[f]);
    const char *t = dstar_slow_text(&sd);
    check(t != NULL && strcmp(t, msg) == 0, "20-character text reassembly");

    /* NMEA GGA in five-character fragments. */
    dstar_slow_reset(&sd);
    char gga[96];
    snprintf(gga, sizeof(gga),
             "$GPGGA,120000,5437.232,N,02516.782,E,1,08,1.0,112.0,M,,M,,");
    uint8_t ck = 0;
    for (int i = 1; gga[i] != '\0'; i++)
        ck ^= (uint8_t)gga[i];
    int n = (int)strlen(gga);
    snprintf(gga + n, sizeof(gga) - (size_t)n, "*%02X", ck);

    int glen = (int)strlen(gga);
    for (int off = 0; off < glen; off += 5) {
        uint8_t b[DSTAR_SLOW_BLOCK];
        memset(b, DSTAR_SLOW_FILL, sizeof(b));
        int k = (glen - off < 5) ? glen - off : 5;
        b[0] = (uint8_t)(DSTAR_SLOW_GPS | k);
        memcpy(b + 1, gga + off, (size_t)k);
        pushBlock(&sd, b);
    }
    {
        uint8_t b[DSTAR_SLOW_BLOCK] = {DSTAR_SLOW_GPS | 5, '\r', '\n',
                                       DSTAR_SLOW_FILL, DSTAR_SLOW_FILL,
                                       DSTAR_SLOW_FILL};
        pushBlock(&sd, b);
    }
    const char *s = dstar_slow_sentence(&sd);
    check(s != NULL && strcmp(s, gga) == 0, "NMEA GGA sentence reassembly");

    struct dstar_fix fix;
    bool fixOk = (s != NULL) && dstar_fix_parse(s, &fix);
    check(fixOk && fix.valid && fix.lat > 54000000 && fix.lat < 55000000 &&
              fix.lon > 25000000 && fix.lon < 26000000,
          "NMEA GGA position parsed");

    /* D-PRS: CRC-16/X.25 over the payload after the comma. */
    char body[128];
    snprintf(body, sizeof(body),
             "EA5TEST>API51,DSTAR*:!5437.23N/00251.68E>test");
    uint16_t crc = crcX25(body, (int)strlen(body));
    char dprs[160];
    snprintf(dprs, sizeof(dprs), "$$CRC%04X,%s", crc, body);
    struct dstar_fix dfix;
    bool dprsOk = dstar_fix_parse(dprs, &dfix);
    check(dprsOk && dfix.valid && dfix.fromAprs && dfix.lat > 54000000 &&
              dfix.lat < 55000000 && dfix.lon > 2000000 && dfix.lon < 3000000,
          "D-PRS position parsed with its CRC");
}

/* ---------------------------------------------------------- end to end --- */

static void testClean(void)
{
    struct dstar_header h;
    struct capture cap;
    dstar_rx_config_t cfg;
    dstar_rx_status_t st;

    printf("clean loopback (60 frames)\n");
    defaultHeader(&h);
    int len = 0;
    int16_t *sig = makeTx(&h, "PRUEBA D-STAR C62", true, 60, &len);
    if (sig == NULL)
        return;

    memset(&cap, 0, sizeof(cap));
    memset(&cfg, 0, sizeof(cfg));
    cfg.on_header = onHeader;
    cfg.on_frame = onFrame;
    cfg.on_slow = onSlow;
    cfg.on_eot = onEot;
    cfg.user = &cap;

    dstar_rx_t *rx = dstar_rx_create(&cfg);
    check(rx != NULL, "dstar_rx_create");
    if (rx == NULL) {
        free(sig);
        return;
    }

    runF32(rx, sig, (size_t)len, 1.0f);
    dstar_rx_get_status(rx, &st);

    printf("  status: headers=%u frames=%u resync=%u eot=%u slow=%u text=%u "
           "copies=%u crc_fail=%u bits=%u level=%d\n",
           (unsigned)st.headers, (unsigned)st.frames, (unsigned)st.resyncs,
           (unsigned)st.eot, (unsigned)st.slow_blocks, (unsigned)st.texts,
           (unsigned)st.header_copies, (unsigned)st.header_crc_fail,
           (unsigned)st.bits, (int)st.last_level);

    check(st.headers == 1, "one header delivered");
    check(st.frames >= 60, "at least 60 DV frames delivered");
    check(st.resyncs >= 3, "resync words at frames 0, 21 and 42");
    check(st.texts >= 1, "slow-data text delivered");
    check(st.header_copies >= 1, "slow-data header copy delivered");
    check(st.header_crc_fail == 0, "no header CRC failures");
    check(st.last_level > 0, "frame level is positive");
    check(st.eot == 1 && cap.eot == 1, "end pattern ends the transmission");

    check(cap.headers == 1 && cap.header.crc_ok, "header CRC ok");
    check(cap.header.flags[0] == 0x40, "flags[0] = 0x40");
    check(strcmp(cap.header.rpt2, "ED1ZAR G") == 0, "RPT2 callsign");
    check(strcmp(cap.header.rpt1, "ED1ZAR B") == 0, "RPT1 callsign");
    check(strcmp(cap.header.ur, "CQCQCQ") == 0, "UR callsign");
    check(strcmp(cap.header.my, "EA5TEST") == 0, "MY callsign");
    check(strcmp(cap.header.sfx, "C62") == 0, "suffix");
    check(cap.header.sync_errors <= 2, "frame sync errors <= 2");
    check(cap.header.viterbi_errors <= 2, "Viterbi changed <= 2 bits");

    check(cap.texts >= 1 && strcmp(cap.text, "PRUEBA D-STAR C62   ") == 0,
          "20-character TX message matches");
    check(cap.copyCrc && strcmp(cap.copy.my, "EA5TEST") == 0 &&
              strcmp(cap.copy.rpt1, "ED1ZAR B") == 0,
          "repeated header copy fields match");

    check(cap.frames >= 60 && cap.frame[0].index == 0 && cap.frame[0].sync,
          "frame 0 carries the resync word");
    int badVoice = 0;
    int badSync = 0;
    for (int i = 0; i < cap.frames && i < MAX_FRAMES; i++) {
        if (cap.frame[i].index < 60 &&
            memcmp(cap.frame[i].voice, dstarNullVoice,
                   DSTAR_RX_VOICE_BYTES) != 0)
            badVoice++;
        if ((cap.frame[i].index == 21 || cap.frame[i].index == 42) &&
            !cap.frame[i].sync)
            badSync++;
    }
    check(badVoice == 0, "every voice frame matches the null AMBE frame");
    check(badSync == 0, "frames 21 and 42 are resync frames");

    dstar_rx_destroy(rx);
    free(sig);
}

static void testInverted(void)
{
    struct dstar_header h;
    struct capture cap;
    dstar_rx_config_t cfg;
    dstar_rx_status_t st;

    printf("inverted discriminator\n");
    defaultHeader(&h);
    int len = 0;
    int16_t *sig = makeTx(&h, "INVERTIDO", false, 40, &len);
    if (sig == NULL)
        return;

    memset(&cap, 0, sizeof(cap));
    memset(&cfg, 0, sizeof(cfg));
    cfg.on_header = onHeader;
    cfg.on_frame = onFrame;
    cfg.on_slow = onSlow;
    cfg.user = &cap;

    dstar_rx_t *rx = dstar_rx_create(&cfg);
    if (rx == NULL) {
        check(0, "dstar_rx_create");
        free(sig);
        return;
    }

    runF32(rx, sig, (size_t)len, -1.0f);
    dstar_rx_get_status(rx, &st);

    printf("  status: headers=%u frames=%u polarity=%u\n", (unsigned)st.headers,
           (unsigned)st.frames, (unsigned)st.polarity);
    check(st.headers == 1, "header decoded with inverted audio");
    check(st.polarity == 1, "polarity latched to inverted");
    check(st.frames >= 40, "at least 40 frames with inverted audio");
    check(cap.headers == 1 && strcmp(cap.header.my, "EA5TEST") == 0,
          "inverted header fields match");

    dstar_rx_destroy(rx);
    free(sig);
}

static void testNoise(void)
{
    dstar_rx_config_t cfg;
    dstar_rx_status_t st;
    uint32_t seed = 0xC0FFEE01u;

    printf("negative: noise only\n");
    memset(&cfg, 0, sizeof(cfg));
    dstar_rx_t *rx = dstar_rx_create(&cfg);
    if (rx == NULL) {
        check(0, "dstar_rx_create");
        return;
    }

    for (int off = 0; off < 48000; off += 160) {
        float buf[160];
        for (int i = 0; i < 160; i++) {
            seed = seed * 1664525u + 1013904223u;
            buf[i] = ((float)(seed >> 8) * (1.0f / 8388608.0f)) - 1.0f;
        }
        dstar_rx_process_f32(rx, buf, 160);
    }

    dstar_rx_get_status(rx, &st);
    printf("  status: state=%d headers=%u frames=%u bits=%u crc_fail=%u\n",
           (int)st.state, (unsigned)st.headers, (unsigned)st.frames,
           (unsigned)st.bits, (unsigned)st.header_crc_fail);
    check(st.headers == 0, "no header in noise");
    check(st.frames == 0, "no DV frames in noise");
    check(st.state == DSTAR_RX_STATE_SEARCH, "PHY stays in SEARCH");
    check(st.bits > 0, "demodulator produced bits");

    dstar_rx_destroy(rx);
}

/*
 * What an SDR hands over: discriminator noise until the carrier comes up, and
 * a carrier that is a few hundred Hz off, i.e. a DC term on the signal.  The
 * PHY used to slice at zero (500 Hz off was enough to lose everything), keep
 * the symbol clock it had wandered to on the noise, and spend most of the
 * noise in false header hunts; each of these alone lost the header.
 */
static void testNoiseThenOffset(void)
{
    struct dstar_header h;
    dstar_rx_config_t cfg;
    dstar_rx_status_t st;
    struct capture cap;

    printf("noise before the carrier, 40 %% DC offset\n");
    defaultHeader(&h);
    int len = 0;
    int16_t *tx = makeTx(&h, "OFFSET AND NOISE    ", false, 60, &len);
    if (tx == NULL)
        return;

    const int noise = 48000;
    int16_t *sig = (int16_t *)malloc((size_t)(noise + len) * sizeof(int16_t));
    if (sig == NULL) {
        free(tx);
        return;
    }
    uint32_t seed = 0x5EEDu;
    for (int i = 0; i < noise; i++) {
        seed = seed * 1664525u + 1013904223u;
        sig[i] = (int16_t)((int32_t)(seed >> 16) - 32768);
    }
    /* makeTx swings +-24000; 9600 is the DC of a carrier 480 Hz off. */
    for (int i = 0; i < len; i++) {
        int32_t v = (int32_t)tx[i] + 9600;
        sig[noise + i] = (int16_t)((v > 32767) ? 32767 : v);
    }

    for (int sign = 0; sign < 2; sign++) {
        memset(&cap, 0, sizeof(cap));
        memset(&cfg, 0, sizeof(cfg));
        cfg.on_header = onHeader;
        cfg.on_frame = onFrame;
        cfg.user = &cap;
        dstar_rx_t *rx = dstar_rx_create(&cfg);
        if (rx == NULL) {
            check(0, "dstar_rx_create");
            break;
        }
        runF32(rx, sig, (size_t)(noise + len), sign ? -1.0f : 1.0f);
        dstar_rx_get_status(rx, &st);
        printf("  %s: headers=%u frames=%u crc_fail=%u\n",
               sign ? "inverted" : "normal", (unsigned)st.headers,
               (unsigned)st.frames, (unsigned)st.header_crc_fail);
        check(st.headers == 1, "header found after noise and with an offset");
        check(st.frames >= 59, "frames after noise and with an offset");
        dstar_rx_destroy(rx);
    }

    free(sig);
    free(tx);
}

/*
 * A header as an MMDVM hotspot sent it (network to RF), demodulated from the
 * Tanmatsu's discriminator with a plain slicer: the 660 bits after the frame
 * sync, two of them wrong.  The port's interleaver ran backwards, which its
 * own round trip could not see; this vector can.
 */
static const char airHeaderHex[] =
    "20dbe7f0c5bc5824450e042f5e4aa542c0a44d6d82601b64594bccc4d8dbdcee7c"
    "417e17dc2578d34370fa45c2a37e1dc369e6ee305531f63175394d9b940e4d7654"
    "23e0cdc433a009d62517daeefa68d27170";

static void testAirHeader(void)
{
    printf("header from the air (MMDVM hotspot)\n");
    int8_t soft[DSTAR_CODED_BITS];
    for (int i = 0; i < DSTAR_CODED_BITS; i++) {
        char c = airHeaderHex[i / 4];
        int v = (c <= '9') ? c - '0' : c - 'a' + 10;
        soft[i] = ((v >> (3 - (i % 4))) & 1) ? 96 : -96;
    }
    static struct dstar_fec fec;
    struct dstar_header h;
    dstar_fec_init(&fec);
    bool ok = dstar_header_decode(&fec, soft, &h);
    printf("  MY %s/%s UR %s RPT1 %s RPT2 %s, Viterbi %d\n", h.my, h.sfx, h.ur, h.rpt1,
           h.rpt2, h.viterbi);
    check(ok, "real header passes the CRC");
    check(strcmp(h.my, "EA5IDN") == 0 && strcmp(h.sfx, "INFO") == 0, "MY / suffix");
    check(strcmp(h.ur, "CQCQCQ") == 0, "UR");
    check(strcmp(h.rpt1, "EA5IDN G") == 0 && strcmp(h.rpt2, "EA5IDN B") == 0, "RPT1 / RPT2");

    /* And the encoder must produce what the hotspot sent, bar the two errors. */
    uint8_t packed[DSTAR_HEADER_BYTES];
    uint8_t bits[DSTAR_CODED_BITS];
    dstar_header_pack(&h, packed);
    dstar_header_encode(packed, bits);
    int diff = 0;
    for (int i = 0; i < DSTAR_CODED_BITS; i++)
        diff += (bits[i] != (soft[i] > 0));
    printf("  re-encoded: %d of 660 bits differ\n", diff);
    check(diff <= 4, "encoder matches the air");
}

static void testCorruptHeader(void)
{
    struct dstar_header h;
    dstar_rx_config_t cfg;
    dstar_rx_status_t st;

    printf("negative: destroyed header\n");
    defaultHeader(&h);
    int len = 0;
    int16_t *sig = makeTx(&h, "NO HEADER", false, 20, &len);
    if (sig == NULL)
        return;

    /* The header starts at bit 79 (sample 790 at 10 samples/bit).  Leave the
     * frame sync intact and fill the coded header with noise. */
    uint32_t seed = 0xDEADBEEFu;
    for (int i = 900; i < 7500 && i < len; i++) {
        seed = seed * 1664525u + 1013904223u;
        sig[i] = (int16_t)(((float)(seed >> 8) * (1.0f / 8388608.0f) - 1.0f) *
                           30000.0f);
    }

    memset(&cfg, 0, sizeof(cfg));
    dstar_rx_t *rx = dstar_rx_create(&cfg);
    if (rx == NULL) {
        check(0, "dstar_rx_create");
        free(sig);
        return;
    }
    runF32(rx, sig, (size_t)len, 1.0f);
    dstar_rx_get_status(rx, &st);
    printf("  status: headers=%u frames=%u state=%d crc_fail=%u\n",
           (unsigned)st.headers, (unsigned)st.frames, (int)st.state,
           (unsigned)st.header_crc_fail);
    check(st.headers == 0, "destroyed header is not delivered");
    /* Late entry: the data sync word that closes frame 0 lets the frames
     * after it through, header or not (frames 1..19 of the 20 sent). */
    check(st.frames == 19, "late entry on the resync word: frames 1..19");
    dstar_rx_destroy(rx);
    free(sig);

    /* The same with the header repeated in the slow data: after the late
     * entry the copy is the only header there is. */
    sig = makeTx(&h, NULL, true, 60, &len);
    if (sig == NULL)
        return;
    seed = 0xDEADBEEFu;
    for (int i = 900; i < 7500 && i < len; i++) {
        seed = seed * 1664525u + 1013904223u;
        sig[i] = (int16_t)(((float)(seed >> 8) * (1.0f / 8388608.0f) - 1.0f) *
                           30000.0f);
    }
    rx = dstar_rx_create(&cfg);
    if (rx == NULL) {
        check(0, "dstar_rx_create");
        free(sig);
        return;
    }
    runF32(rx, sig, (size_t)len, 1.0f);
    dstar_rx_get_status(rx, &st);
    printf("  repeated header: headers=%u frames=%u header_copies=%u\n",
           (unsigned)st.headers, (unsigned)st.frames,
           (unsigned)st.header_copies);
    check(st.headers == 0, "destroyed header is not delivered");
    check(st.frames == 59, "late entry: frames 1..59");
    check(st.header_copies >= 1, "header copy from the slow data after a late entry");
    check(st.header_crc_fail >= 1, "at least one header CRC failure counted");

    dstar_rx_destroy(rx);
    free(sig);
}

static void testResetAndS16(void)
{
    struct dstar_header h;
    struct capture cap;
    dstar_rx_config_t cfg;
    dstar_rx_status_t st;

    printf("reset and int16 input\n");
    defaultHeader(&h);
    int len = 0;
    int16_t *sig = makeTx(&h, "RESET", false, 25, &len);
    if (sig == NULL)
        return;

    memset(&cap, 0, sizeof(cap));
    memset(&cfg, 0, sizeof(cfg));
    cfg.on_header = onHeader;
    cfg.on_frame = onFrame;
    cfg.user = &cap;

    dstar_rx_t *rx = dstar_rx_create(&cfg);
    if (rx == NULL) {
        check(0, "dstar_rx_create");
        free(sig);
        return;
    }

    dstar_rx_process_s16(rx, sig, (size_t)len);
    dstar_rx_get_status(rx, &st);
    check(st.headers == 1 && st.frames >= 25, "int16 path decodes");

    dstar_rx_reset(rx);
    dstar_rx_get_status(rx, &st);
    check(st.headers == 0 && st.frames == 0 && st.samples == 0 &&
              st.state == DSTAR_RX_STATE_SEARCH,
          "reset clears counters and state");

    dstar_rx_process_s16(rx, sig, (size_t)len);
    dstar_rx_get_status(rx, &st);
    check(st.headers == 1 && st.frames >= 25, "receiver works after reset");

    dstar_rx_destroy(rx);
    free(sig);
}

/* --------------------------------------------------------- allocation --- */

void *__real_malloc(size_t size);
void *__real_calloc(size_t count, size_t size);
void *__real_realloc(void *ptr, size_t size);
void __real_free(void *ptr);

static int gMallocCalls;
static int gCallocCalls;
static int gReallocCalls;
static int gFreeCalls;

void *__wrap_malloc(size_t size)
{
    gMallocCalls++;
    return __real_malloc(size);
}

void *__wrap_calloc(size_t count, size_t size)
{
    gCallocCalls++;
    return __real_calloc(count, size);
}

void *__wrap_realloc(void *ptr, size_t size)
{
    gReallocCalls++;
    return __real_realloc(ptr, size);
}

void __wrap_free(void *ptr)
{
    gFreeCalls++;
    __real_free(ptr);
}

static int gCustomAllocs;
static int gCustomFrees;

static void *customAlloc(size_t size, void *user)
{
    (void)user;
    gCustomAllocs++;
    return malloc(size);
}

static void customFree(void *ptr, void *user)
{
    (void)user;
    gCustomFrees++;
    free(ptr);
}

static void testAllocation(void)
{
    struct dstar_header h;
    int len = 0;
    int16_t *sig;
    dstar_rx_status_t st;

    printf("allocation accounting\n");
    defaultHeader(&h);
    sig = makeTx(&h, "ALLOC", false, 10, &len);
    if (sig == NULL)
        return;

    /* Warm stdio before counting. */
    printf("  (warming stdio)\n");

    gMallocCalls = 0;
    gCallocCalls = 0;
    gReallocCalls = 0;
    gFreeCalls = 0;

    dstar_rx_t *rx = dstar_rx_create(NULL);
    check(rx != NULL, "create without callbacks");
    check(gMallocCalls == 1, "create makes exactly one malloc");
    check(gCallocCalls == 0 && gReallocCalls == 0, "create uses no calloc/realloc");

    int before = gMallocCalls + gCallocCalls + gReallocCalls;
    runF32(rx, sig, (size_t)len, 1.0f);
    dstar_rx_get_status(rx, &st);
    check(gMallocCalls + gCallocCalls + gReallocCalls == before,
          "processing makes no allocation");
    check(st.headers == 1, "receiver with no callbacks still decodes");

    dstar_rx_destroy(rx);
    check(gFreeCalls == 1, "destroy makes exactly one free");

    memset(&h, 0, sizeof(h));
    dstar_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.alloc = customAlloc;
    cfg.free = customFree;
    gCustomAllocs = 0;
    gCustomFrees = 0;
    dstar_rx_t *rx2 = dstar_rx_create(&cfg);
    check(rx2 != NULL && gCustomAllocs == 1, "custom allocator used once");
    dstar_rx_destroy(rx2);
    check(gCustomFrees == 1, "custom free called once");

    free(sig);
}

static void testApiSafety(void)
{
    dstar_rx_status_t st;
    float one = 0.0f;

    printf("API safety\n");
    check(dstar_rx_instance_size() > 1024 && dstar_rx_instance_size() < 16384,
          "instance size is in the expected range");
    printf("  instance size: %u bytes\n", (unsigned)dstar_rx_instance_size());

    dstar_rx_process_f32(NULL, &one, 1);
    dstar_rx_process_s16(NULL, NULL, 0);
    dstar_rx_reset(NULL);
    dstar_rx_destroy(NULL);
    dstar_rx_get_status(NULL, &st);
    check(1, "NULL receiver calls are no-ops");

    dstar_rx_t *rx = dstar_rx_create(NULL);
    check(rx != NULL, "create with NULL config");
    if (rx != NULL) {
        dstar_rx_process_f32(rx, NULL, 10);
        dstar_rx_get_status(rx, NULL);
        check(1, "NULL sample/status pointers are no-ops");
        dstar_rx_destroy(rx);
    }
}

/* The PHY keeps absolute Q8 timing positions in int32.  Drive a PHY object to
 * the rebase threshold and check that the internal rebase keeps both counters
 * bounded; this is the long-run path that a short synthetic transmission does
 * not reach. */
static void testTimingRebase(void)
{
    printf("timing rebase\n");

    struct dstar_phy phy;
    dstar_phy_init(&phy);
    phy.symPosQ8 = 0x40000000;
    phy.yTotal = (uint32_t)(phy.symPosQ8 >> 8) + 400u;
    phy.inCount = 64;
    phy.decPhase = 1;

    int16_t zeros[2] = {0, 0};
    dstar_phy_push(&phy, zeros, 2, NULL);

    check(phy.symPosQ8 > 0 && phy.symPosQ8 < 0x20000000,
          "timing rebase keeps the Q8 position bounded");
    check(phy.yTotal < 0x20000000,
          "timing rebase keeps the sample count bounded");
}

int main(void)
{
    printf("D-STAR DV receiver host tests\n");

    testPn();
    testFec();
    testSlowData();
    testClean();
    testInverted();
    testNoise();
    testAirHeader();
    testNoiseThenOffset();
    testCorruptHeader();
    testResetAndS16();
    testTimingRebase();
    testAllocation();
    testApiSafety();

    printf("\n%s: %d failure(s)\n", (gFails == 0) ? "PASS" : "FAIL", gFails);
    return (gFails == 0) ? 0 : 1;
}
