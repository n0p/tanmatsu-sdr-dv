/*
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file test_rx.c
 * @brief End-to-end tests of the P25 Phase 1 receiver: C4FM in, frames out.
 *
 * The signal is synthesized at 48 kHz exactly as a discriminator would present
 * it (p25_gen.c), fed in 20 ms blocks the way the radio hands audio over, and
 * the frames the callback reports are compared against what was transmitted.
 *
 * Two frame sources:
 *   - one real LDU1 captured off the air (p25_gen_real_ldu1): independent of
 *     every encoder in this tree, so it pins the bit tables and the FEC to the
 *     actual air interface;
 *   - frames built here from the component's encoders, which is what lets the
 *     tests sweep NAC, DUID, link control, IMBE payload and TSBK contents.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "P25Defs.h"
#include "P25Fec.h"
#include "p25_gen.h"
#include "p25_rx.h"

static int failures;
static int checks;

#define CHECK(cond)                                                          \
    do {                                                                     \
        checks++;                                                            \
        if (!(cond)) {                                                       \
            failures++;                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
        }                                                                    \
    } while (0)

#define CHECK_EQ(a, b)                                                       \
    do {                                                                     \
        long long _a = (long long)(a), _b = (long long)(b);                  \
        checks++;                                                            \
        if (_a != _b) {                                                      \
            failures++;                                                      \
            printf("FAIL %s:%d: %s == %s (%lld != %lld)\n", __FILE__,        \
                   __LINE__, #a, #b, _a, _b);                                \
        }                                                                    \
    } while (0)

/* ---- capture ----------------------------------------------------------- */

typedef struct
{
    int frames;
    p25_rx_frame_t last;
    int nacForeign;         /* frames whose NAC is not the expected one */
    int expectedNac;
} capture_t;

static void on_frame(void *user, const p25_rx_frame_t *f)
{
    capture_t *c = (capture_t *)user;

    if (f->nac != (uint16_t)c->expectedNac)
        c->nacForeign++;
    c->frames++;
    c->last = *f;
}

/* ---- harness ----------------------------------------------------------- */

typedef struct
{
    int16_t pcm[P25_GEN_MAX_SAMPLES];
    size_t n;
} signal_t;

/** Modulate one frame, then feed it in 20 ms blocks plus a tail of silence. */
static void demod(p25_rx_t *rx, const signal_t *s, capture_t *c)
{
    const size_t block = 960;

    for (size_t off = 0; off < s->n; off += block)
    {
        size_t n = s->n - off;
        if (n > block)
            n = block;
        p25_rx_process_s16(rx, &s->pcm[off], n);
    }

    /* The end of a buffer is not the end of a stream: let the last symbols
     * arrive, like the radio always does. */
    static const int16_t tail[2 * 960];
    for (int i = 0; i < 4; i++)
        p25_rx_process_s16(rx, tail, sizeof(tail) / sizeof(tail[0]));

    (void)c;
}

static void setup(p25_rx_t **rx, capture_t *c, uint16_t nac)
{
    p25_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;
    cfg.user = c;
    memset(c, 0, sizeof(*c));
    c->expectedNac = nac;
    *rx = p25_rx_create(&cfg);
}

/* ---- the real capture -------------------------------------------------- */

static void real_frame(uint8_t bits[P25_FRAME_BITS])
{
    p25_gen_unpack(p25_gen_real_ldu1, bits);
}

static void check_real(const capture_t *c, bool inverted)
{
    CHECK_EQ(c->frames, 1);
    CHECK_EQ(c->nacForeign, 0);
    CHECK_EQ(c->last.nac, 0x293);
    CHECK_EQ(c->last.duid, P25_DUID_LDU1);
    CHECK_EQ(c->last.bchErrors, 0);
    CHECK_EQ(c->last.syncErrors, 0);
    CHECK_EQ(c->last.lcValid, true);
    CHECK_EQ(c->last.lcRsErrors, 0);
    CHECK_EQ(c->last.talkgroup, 1);
    CHECK_EQ(c->last.source, 1);
    CHECK_EQ(c->last.voiceCount, P25_IMBE_PER_LDU);
    CHECK_EQ(c->last.voiceBad, 0);
    CHECK_EQ(c->last.imbeErrors, 0);
    CHECK_EQ(c->last.inverted, inverted);
}

/**
 * One symbol period of sub-sample phase, in 1/40 symbol steps.  The five
 * sampling instants of the 24 kHz ring are all covered, and the offsets in
 * between are the ones a demodulator that only slices the ring samples loses.
 */
static void test_real_frame_phases(void)
{
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    real_frame(bits);

    for (int i = 0; i < 40; i++)
    {
        double phase = (double)i * P25_GEN_SPS / 40.0;

        signal_t s;
        s.n = p25_gen_c4fm(bits, phase, false, &o, s.pcm, sizeof(s.pcm) / 2);
        CHECK(s.n > 0);

        p25_rx_t *rx;
        capture_t c;
        setup(&rx, &c, 0x293);
        CHECK(rx != NULL);
        if (rx == NULL)
            return;

        demod(rx, &s, &c);
        p25_rx_status_t st;
        p25_rx_get_status(rx, &st);

        if (c.frames != 1 || c.last.duid != P25_DUID_LDU1)
            printf("  phase %.3f: %d frames\n", phase, c.frames);
        check_real(&c, false);
        CHECK_EQ(st.frames, 1);
        CHECK_EQ(st.nidRejects, 0);
        CHECK_EQ(st.ldu1, 1);
        CHECK_EQ(st.imbeFrames, P25_IMBE_PER_LDU);
        CHECK_EQ(st.imbeBad, 0);
        CHECK_EQ(st.imbeBits, 0);
        CHECK_EQ(st.synced, true);
        CHECK(st.samples > 0);
        p25_rx_destroy(rx);
    }
}

static void test_real_frame_inverted(void)
{
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    real_frame(bits);

    signal_t s;
    s.n = p25_gen_c4fm(bits, 3.25, true, &o, s.pcm, sizeof(s.pcm) / 2);

    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x293);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);
    check_real(&c, true);
    p25_rx_destroy(rx);
}

/** Two frames back to back: the grid prediction must find the second one. */
static void test_two_frames(void)
{
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    real_frame(bits);

    const size_t frame_len = (size_t)P25_FRAME_SYMBOLS * P25_GEN_SPS;
    static int16_t one[P25_GEN_MAX_SAMPLES];
    static int16_t two[2 * P25_FRAME_SYMBOLS * P25_GEN_SPS];
    size_t n = p25_gen_c4fm(bits, 1.0, false, &o, one, sizeof(one) / 2);
    CHECK(n >= (size_t)o.lead + frame_len);
    if (n < (size_t)o.lead + frame_len)
        return;

    /* Frames are contiguous on the air: drop the silence the modulator puts
     * before the frame and butt the two together. */
    memcpy(two, &one[o.lead], frame_len * sizeof(int16_t));
    memcpy(two + frame_len, &one[o.lead], frame_len * sizeof(int16_t));

    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x293);
    if (rx == NULL)
        return;

    for (size_t off = 0; off < 2 * frame_len; off += 960)
        p25_rx_process_s16(rx, &two[off], 960);
    static const int16_t tail[1920];
    for (int i = 0; i < 4; i++)
        p25_rx_process_s16(rx, tail, 1920);

    CHECK_EQ(c.frames, 2);
    CHECK_EQ(c.nacForeign, 0);
    p25_rx_destroy(rx);
}

/* ---- synthesized frames ------------------------------------------------ */

static void fill_voice(uint8_t voice[P25_IMBE_PER_LDU][P25_IMBE_BYTES])
{
    for (int n = 0; n < P25_IMBE_PER_LDU; n++)
        for (int k = 0; k < P25_IMBE_BYTES; k++)
            voice[n][k] = (uint8_t)(0x11 * n + 7 * k + 3);
}

static void test_synth_ldu1(void)
{
    /* The link control of the real capture: group voice, talkgroup 1,
     * source 1.  Twelve symbols of RS(24,12), no encryption. */
    static const uint8_t lc[P25_RX_LC_BYTES] = {0x00, 0x00, 0x40,
                                             0x00, 0x00, 0x01,
                                             0x00, 0x00, 0x01};
    uint8_t voice[P25_IMBE_PER_LDU][P25_IMBE_BYTES];
    uint8_t lc2[P25_RX_LC_BYTES];
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    fill_voice(voice);
    memcpy(lc2, lc, sizeof(lc2));

    /* NAC 0x2A7, talkgroup 0xBEEF and source 0x010203: an LDU1 of our own, so
     * the test cannot pass by accident on the capture it already knows. */
    lc2[4] = 0xBE;
    lc2[5] = 0xEF;
    lc2[6] = 0x01;
    lc2[7] = 0x02;
    lc2[8] = 0x03;

    CHECK(p25_gen_ldu(bits, 0x2A7, P25_DUID_LDU1, lc2, voice));

    signal_t s;
    s.n = p25_gen_c4fm(bits, 0.4, false, &o, s.pcm, sizeof(s.pcm) / 2);

    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x2A7);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);

    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.nac, 0x2A7);
    CHECK_EQ(c.last.duid, P25_DUID_LDU1);
    CHECK_EQ(c.last.lcValid, true);
    CHECK_EQ(c.last.lcRsErrors, 0);
    CHECK_EQ(c.last.lcFormat, 0x00);
    CHECK_EQ(c.last.lcService, 0x40);
    CHECK_EQ(c.last.talkgroup, 0xBEEF);
    CHECK_EQ(c.last.source, 0x010203);
    CHECK_EQ(memcmp(c.last.lc, lc2, sizeof(lc2)), 0);
    CHECK_EQ(c.last.voiceCount, P25_IMBE_PER_LDU);
    CHECK_EQ(c.last.voiceBad, 0);
    CHECK_EQ(c.last.imbeErrors, 0);
    for (int n = 0; n < P25_IMBE_PER_LDU; n++)
    {
        CHECK_EQ(c.last.voiceValid[n], true);
        CHECK_EQ(memcmp(c.last.voice[n], voice[n], P25_IMBE_BYTES), 0);
    }
    p25_rx_destroy(rx);
}

/**
 * The NID is a BCH(63,16) code: the receiver corrects and reports up to four
 * bits, and refuses a frame that needs more (five is a different frame with a
 * plausible NAC, so it is dropped rather than mis-reported).
 */
static void test_nid_bch(void)
{
    static const int flips[] = {1, 2, 3, 4};
    p25_gen_opts_t o;
    p25_gen_defaults(&o);

    for (size_t t = 0; t < sizeof(flips) / sizeof(flips[0]); t++)
    {
        uint8_t bits[P25_FRAME_BITS];
        uint16_t pos[8];
        int k = flips[t];

        p25_gen_filler(bits, 0x77u);
        p25_gen_sync(bits);
        p25_gen_status(bits, 0x99u);
        CHECK(p25_gen_nid(bits, 0x155, P25_DUID_TDU));

        /* Codeword bits 0, 5, 10, 20 (the last NID bit is the DUID parity,
         * which is not protected by the BCH code). */
        static const int idx[8] = {0, 5, 10, 20, 30, 40, 50, 60};
        for (int i = 0; i < k; i++)
            pos[i] = p25_imbe_nid_bits[idx[i]];
        p25_gen_flip(bits, pos, k);

        signal_t s;
        s.n = p25_gen_c4fm(bits, 2.5, false, &o, s.pcm, sizeof(s.pcm) / 2);

        p25_rx_t *rx;
        capture_t c;
        setup(&rx, &c, 0x155);
        if (rx == NULL)
            return;
        demod(rx, &s, &c);

        CHECK_EQ(c.frames, 1);
        CHECK_EQ(c.last.nac, 0x155);
        CHECK_EQ(c.last.duid, P25_DUID_TDU);
        CHECK_EQ(c.last.bchErrors, k);

        p25_rx_status_t st;
        p25_rx_get_status(rx, &st);
        CHECK_EQ(st.tdu, 1);
        p25_rx_destroy(rx);
    }

    /* Five corrections: valid BCH, but past the policy -> no frame. */
    uint8_t bits[P25_FRAME_BITS];
    uint16_t pos[5] = {0, 5, 10, 20, 30};
    p25_gen_filler(bits, 0x78u);
    p25_gen_sync(bits);
    CHECK(p25_gen_nid(bits, 0x155, P25_DUID_TDU));
    for (int i = 0; i < 5; i++)
        pos[i] = p25_imbe_nid_bits[pos[i]];
    /* the in-place mapping above reused pos as indices; redo it cleanly */
    static const int idx5[5] = {0, 5, 10, 20, 30};
    for (int i = 0; i < 5; i++)
        pos[i] = p25_imbe_nid_bits[idx5[i]];
    p25_gen_flip(bits, pos, 5);

    signal_t s;
    s.n = p25_gen_c4fm(bits, 2.5, false, &o, s.pcm, sizeof(s.pcm) / 2);
    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x155);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);
    CHECK_EQ(c.frames, 0);
    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);
    CHECK(st.nidRejects >= 1);
    p25_rx_destroy(rx);
}

/** The last NID bit is the per-DUID parity: wrong for the DUID, no frame. */
static void test_duid_parity(void)
{
    p25_gen_opts_t o;
    p25_gen_defaults(&o);

    struct
    {
        enum p25Duid duid;
        int bit;
    } cases[] = {
        {P25_DUID_LDU1, 1},   /* LDU1 expects 1, flip it to 0 */
        {P25_DUID_TDU, 0},    /* TDU expects 0, flip it to 1  */
    };

    for (size_t t = 0; t < sizeof(cases) / sizeof(cases[0]); t++)
    {
        uint8_t bits[P25_FRAME_BITS];
        uint16_t pos = p25_imbe_nid_bits[P25_NID_BITS - 1];

        p25_gen_filler(bits, 0x11u);
        p25_gen_sync(bits);
        CHECK(p25_gen_nid(bits, 0x0C3, cases[t].duid));
        CHECK_EQ(bits[pos], cases[t].bit);
        p25_gen_flip(bits, &pos, 1);

        signal_t s;
        s.n = p25_gen_c4fm(bits, 1.7, false, &o, s.pcm, sizeof(s.pcm) / 2);
        p25_rx_t *rx;
        capture_t c;
        setup(&rx, &c, 0x0C3);
        if (rx == NULL)
            return;
        demod(rx, &s, &c);
        CHECK_EQ(c.frames, 0);
        p25_rx_status_t st;
        p25_rx_get_status(rx, &st);
        CHECK(st.nidRejects >= 1);
        p25_rx_destroy(rx);
    }
}

/** One bit of one low-speed-data word: the Hamming(10,6) code corrects it. */
static void test_lsd_correction(void)
{
    uint8_t bits[P25_FRAME_BITS];
    uint8_t voice[P25_IMBE_PER_LDU][P25_IMBE_BYTES];
    static const uint8_t lc[P25_RX_LC_BYTES] = {0x00, 0x00, 0x40, 0x00,
                                             0x00, 0x22, 0x00, 0x00, 0x33};
    uint16_t pos;
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    fill_voice(voice);

    CHECK(p25_gen_ldu(bits, 0x0F0, P25_DUID_LDU1, lc, voice));
    pos = p25_ldu_ls_bits[3];   /* first word of the link control */
    p25_gen_flip(bits, &pos, 1);

    signal_t s;
    s.n = p25_gen_c4fm(bits, 3.9, false, &o, s.pcm, sizeof(s.pcm) / 2);
    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x0F0);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);
    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.lcValid, true);
    CHECK_EQ(c.last.lcRsErrors, 0);   /* the Hamming code absorbed it */
    CHECK_EQ(memcmp(c.last.lc, lc, sizeof(lc)), 0);
    p25_rx_destroy(rx);
}

/* ---- TSBK -------------------------------------------------------------- */

static void fill_tsbk(uint8_t blk[3][P25_TSBK_BYTES], uint8_t opcode,
                      uint8_t mfid, bool last, uint32_t seed)
{
    uint32_t s = seed;
    for (int b = 0; b < 3; b++)
    {
        for (int i = 0; i < 10; i++)
        {
            s = s * 1664525u + 1013904223u;
            blk[b][i] = (uint8_t)(s >> 24);
        }
        blk[b][0] = (uint8_t)((last ? 0x80u : 0x00u) | (opcode & 0x3Fu));
        blk[b][1] = mfid;
        /* the CRC is appended by p25_gen_tsbk() */
    }
}

static void test_tsbk(void)
{
    uint8_t bits[P25_FRAME_BITS];
    uint8_t blk[3][P25_TSBK_BYTES];
    uint8_t expect[P25_TSBK_BYTES];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);

    /* Group voice channel grant in the first block of the frame, standard
     * MFID.  The receiver reports the first block whose CRC checks out, so the
     * three blocks carry different opcodes to show which one came back. */
    fill_tsbk(blk, 0x00, 0x00, false, 0xC0FFEEu);
    blk[0][0] = (uint8_t)(0x80u | 0x00u);   /* last block, group voice grant */
    blk[1][0] = 0x11;
    blk[2][0] = 0x12;

    CHECK(p25_gen_tsbk(bits, 0x3C1, blk, true));
    memcpy(expect, blk[0], sizeof(expect));

    signal_t s;
    s.n = p25_gen_c4fm(bits, 0.9, false, &o, s.pcm, sizeof(s.pcm) / 2);
    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x3C1);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);

    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.duid, P25_DUID_TSBK);
    CHECK_EQ(c.last.nac, 0x3C1);
    CHECK_EQ(c.last.tsbkValid, true);
    CHECK_EQ(c.last.tsbkOpcode, 0x00);
    CHECK_EQ(c.last.tsbkMfid, 0x00);
    CHECK_EQ(c.last.tsbkLastBlock, true);
    if (memcmp(c.last.tsbk, expect, sizeof(expect)) != 0)
    {
        printf("  got   ");
        for (int i = 0; i < P25_RX_TSBK_BYTES; i++)
            printf(" %02X", c.last.tsbk[i]);
        printf("\n  want  ");
        for (int i = 0; i < P25_RX_TSBK_BYTES; i++)
            printf(" %02X", expect[i]);
        printf("\n");
    }
    CHECK_EQ(memcmp(c.last.tsbk, expect, sizeof(expect)), 0);

    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);
    CHECK_EQ(st.tsbk, 1);
    p25_rx_destroy(rx);
}

/** First block with a stale CRC: the receiver falls through to the second. */
static void test_tsbk_block_skip(void)
{
    uint8_t bits[P25_FRAME_BITS];
    uint8_t blk[3][P25_TSBK_BYTES];
    uint8_t expect[P25_TSBK_BYTES];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);

    fill_tsbk(blk, 0x00, 0x00, false, 0x5EEDu);
    blk[0][0] = 0x00;
    blk[1][0] = 0x80u | 0x03u;      /* unit-to-unit answer request */
    blk[2][0] = 0x04;
    CHECK(p25_gen_tsbk(bits, 0x111, blk, true));

    /* break the first block's CRC (it covered the byte before the flip) and
     * send the frame as it is */
    blk[0][6] ^= 0x20u;
    CHECK(p25_gen_tsbk(bits, 0x111, blk, false));
    memcpy(expect, blk[1], sizeof(expect));

    signal_t s;
    s.n = p25_gen_c4fm(bits, 3.3, false, &o, s.pcm, sizeof(s.pcm) / 2);
    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x111);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);
    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.tsbkValid, true);
    CHECK_EQ(c.last.tsbkOpcode, 0x03);
    CHECK_EQ(c.last.tsbkLastBlock, true);
    CHECK_EQ(memcmp(c.last.tsbk, expect, sizeof(expect)), 0);
    p25_rx_destroy(rx);
}

/** A block whose CRC does not cover it: the trellis decodes, the CRC refuses. */
static void test_tsbk_bad_crc(void)
{
    uint8_t bits[P25_FRAME_BITS];
    uint8_t blk[3][P25_TSBK_BYTES];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);

    fill_tsbk(blk, 0x02, 0x00, false, 0x1234u);
    for (int b = 0; b < 3; b++)
    {
        p25_gen_crc(blk[b]);
        /* change a payload bit without recomputing the CRC: the trellis is a
         * valid codeword, the block does not check out */
        blk[b][5] ^= 0x10u;
    }
    CHECK(p25_gen_tsbk(bits, 0x3C2, blk, false));

    signal_t s;
    s.n = p25_gen_c4fm(bits, 2.0, false, &o, s.pcm, sizeof(s.pcm) / 2);
    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x3C2);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);
    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.duid, P25_DUID_TSBK);
    CHECK_EQ(c.last.tsbkValid, false);
    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);
    CHECK_EQ(st.tsbkValid, 0);
    p25_rx_destroy(rx);
}

/* ---- negatives --------------------------------------------------------- */

static void test_noise(void)
{
    static int16_t pcm[48000];
    uint32_t state = 0x12345678u;
    for (size_t i = 0; i < 48000; i++)
    {
        state = state * 1664525u + 1013904223u;
        pcm[i] = (int16_t)(((state >> 16) & 0x7FFFu) - 0x4000);
    }

    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0);
    if (rx == NULL)
        return;

    for (size_t off = 0; off < 48000; off += 960)
        p25_rx_process_s16(rx, &pcm[off], 960);

    CHECK_EQ(c.frames, 0);
    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);
    CHECK_EQ(st.frames, 0);
    CHECK_EQ(st.synced, false);
    CHECK_EQ(st.samples, 48000);
    p25_rx_destroy(rx);
}

/** An inverted discriminator with noise and half amplitude still decodes. */
static void test_impaired(void)
{
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    o.outer = 3000.0f;
    o.dc = -0.1f;
    o.noise = 200;
    real_frame(bits);

    signal_t s;
    s.n = p25_gen_c4fm(bits, 0.75, true, &o, s.pcm, sizeof(s.pcm) / 2);

    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x293);
    if (rx == NULL)
        return;
    demod(rx, &s, &c);
    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.nac, 0x293);
    CHECK_EQ(c.last.voiceCount, P25_IMBE_PER_LDU);
    p25_rx_destroy(rx);
}

/* ---- allocator wrappers ------------------------------------------------ */

/*
 * The build links with -Wl,--wrap=malloc,--wrap=free,--wrap=calloc,--wrap=realloc
 * so a receiver can be shown to cost exactly one allocation and to make none
 * while it runs.  That is the whole point of the component: the audio task must
 * not enter the heap.
 */
static long alloc_calls;
static long free_calls;

void *__wrap_malloc(size_t n);
void *__wrap_calloc(size_t n, size_t sz);
void *__wrap_realloc(void *p, size_t n);
void __wrap_free(void *p);
void *__real_malloc(size_t n);
void *__real_calloc(size_t n, size_t sz);
void *__real_realloc(void *p, size_t n);
void __real_free(void *p);

void *__wrap_malloc(size_t n)
{
    alloc_calls++;
    return __real_malloc(n);
}

void *__wrap_calloc(size_t n, size_t sz)
{
    alloc_calls++;
    return __real_calloc(n, sz);
}

void *__wrap_realloc(void *p, size_t n)
{
    alloc_calls++;
    return __real_realloc(p, n);
}

void __wrap_free(void *p)
{
    free_calls++;
    __real_free(p);
}

static void test_no_allocation(void)
{
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    real_frame(bits);

    static signal_t s;
    s.n = p25_gen_c4fm(bits, 1.9, false, &o, s.pcm, sizeof(s.pcm) / 2);
    CHECK(s.n > 0);

    long a = alloc_calls;
    long f = free_calls;

    p25_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.frame_cb = on_frame;
    capture_t c;
    memset(&c, 0, sizeof(c));
    cfg.user = &c;

    p25_rx_t *rx = p25_rx_create(&cfg);
    CHECK(rx != NULL);
    if (rx == NULL)
        return;
    CHECK_EQ(alloc_calls - a, 1);

    a = alloc_calls;
    f = free_calls;
    for (size_t off = 0; off < s.n; off += 960)
    {
        size_t n = s.n - off;
        if (n > 960)
            n = 960;
        p25_rx_process_s16(rx, &s.pcm[off], n);
    }
    p25_rx_reset(rx);
    CHECK_EQ(alloc_calls - a, 0);
    CHECK_EQ(free_calls - f, 0);
    CHECK_EQ(c.frames, 1);

    f = free_calls;
    p25_rx_destroy(rx);
    CHECK_EQ(free_calls - f, 1);
}

/* ---- API --------------------------------------------------------------- */

static void test_api(void)
{
    /* create with no config at all */
    p25_rx_t *rx = p25_rx_create(NULL);
    CHECK(rx != NULL);
    p25_rx_status_t st;
    p25_rx_get_status(rx, &st);
    CHECK_EQ(st.frames, 0);
    CHECK_EQ(st.synced, false);
    CHECK_EQ(st.duid, 0xFF);
    p25_rx_process_f32(rx, NULL, 10);
    p25_rx_process_s16(rx, NULL, 10);
    p25_rx_reset(rx);
    p25_rx_destroy(rx);
    p25_rx_destroy(NULL);

    /* a mixed allocator pair is refused */
    p25_rx_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.alloc = malloc;
    CHECK(p25_rx_create(&cfg) == NULL);

    CHECK(p25_rx_instance_size() > 0);
    CHECK(strcmp(p25_duid_name(P25_DUID_LDU1), "LDU1") == 0);
    CHECK(p25_duid_is_voice(P25_DUID_LDU2));
    CHECK(!p25_duid_is_voice(P25_DUID_TSBK));
    CHECK(p25_rx_version() != NULL);
}

/** Float and int16 inputs are the same signal: both decode the capture. */
static void test_float_path(void)
{
    uint8_t bits[P25_FRAME_BITS];
    p25_gen_opts_t o;
    p25_gen_defaults(&o);
    real_frame(bits);

    signal_t s;
    s.n = p25_gen_c4fm(bits, 1.25, false, &o, s.pcm, sizeof(s.pcm) / 2);

    static float f[P25_GEN_MAX_SAMPLES];
    for (size_t i = 0; i < s.n; i++)
        f[i] = (float)s.pcm[i] / 32768.0f;

    p25_rx_t *rx;
    capture_t c;
    setup(&rx, &c, 0x293);
    if (rx == NULL)
        return;

    for (size_t off = 0; off < s.n; off += 960)
    {
        size_t n = s.n - off;
        if (n > 960)
            n = 960;
        p25_rx_process_f32(rx, &f[off], n);
    }
    static const int16_t tail[1920];
    for (int i = 0; i < 4; i++)
        p25_rx_process_s16(rx, tail, 1920);

    CHECK_EQ(c.frames, 1);
    CHECK_EQ(c.last.nac, 0x293);
    CHECK_EQ(c.last.voiceCount, P25_IMBE_PER_LDU);
    p25_rx_destroy(rx);
}

int main(void)
{
    printf("%s", "");   /* let stdio take its buffer before counting */
    test_api();
    test_no_allocation();
    test_real_frame_phases();
    test_real_frame_inverted();
    test_two_frames();
    test_synth_ldu1();
    test_nid_bch();
    test_duid_parity();
    test_lsd_correction();
    test_tsbk();
    test_tsbk_block_skip();
    test_tsbk_bad_crc();
    test_noise();
    test_impaired();
    test_float_path();

    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
