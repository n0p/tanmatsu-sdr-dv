/*
 * m17_rx.c - M17 receiver: physical layer and data link layer.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 * Physical layer (written for this receiver from the M17 specification,
 * chapter "Physical Layer"):
 *
 *   discriminator (rad/sample, 48 kHz)
 *     -> scale to symbol units (1 unit = 800 Hz, spec table 2.2)
 *     -> root raised cosine matched filter, alpha 0.5, 81 taps (libm17's
 *        rrc_taps_10, rescaled to unity DC gain)
 *     -> ring of filtered samples, 10 per symbol
 *
 *   Sync search.  The sync burst is 8 outer symbols (+-3).  At every sample
 *   the 8 values one symbol apart that end there are fitted, by least squares,
 *   to each sync pattern (LSF, stream, packet, BERT) as  y = a * b + d  (b = +-1, a = outer level,
 *   d = carrier offset).  The fit residual, in symbol units, is the match
 *   quality; a must also be positive (polarity is fixed: the stream sync is
 *   the LSF sync negated, and the BERT sync the packet sync negated, so a
 *   free sign would confuse them).  The best sample within half a symbol is
 *   the symbol centre.  A sync found in the hunt is only a candidate: the
 *   frame behind it has to decode (LSF CRC, or LICH / Viterbi metric of a
 *   stream or packet frame) before the receiver follows it; if it does not,
 *   the hunt resumes right after the candidate, from samples kept in the ring.
 *
 *   Following a transmission, each next sync is looked for 1920 samples
 *   (one frame) after the last one, +-3 samples, which tracks the sample
 *   clock error of the dongle and the transmitter.  The levels a and d of
 *   each sync (averaged with the previous frame's) normalise the payload to
 *   the nominal {-3,-1,+1,+3} that libm17's soft slicer expects.  Two missed
 *   syncs in a row end the transmission.
 *
 * Data link layer: libm17 (vendored in libm17/) decodes the payloads; this
 * file assembles the LSF from the LICH, the META text and the packets.
 */

#include "m17_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "m17.h"

/* ------------------------------------------------------------------------ */
/* Constants                                                                */
/* ------------------------------------------------------------------------ */

#define SPS 10                       /* samples per symbol at 48 kHz        */
#define SYNC_SYMS 8
#define PLD_SYMS 184
#define FRAME_SAMPLES (192 * SPS)    /* 1920: one 40 ms frame               */
#define RRC_TAPS 81
#define RING_LEN 4096u               /* > two frames; power of two          */
#define RING_MASK (RING_LEN - 1u)
#define CHUNK 256                    /* samples pushed before the machine runs */

/* 1 symbol unit = 800 Hz of deviation = 2*pi*800/48000 rad/sample. */
#define RAD_PER_UNIT (2.0f * 3.14159265f * 800.0f / (float)M17_RX_SAMPLE_RATE)

/* Sync fit thresholds: RMS residual in symbol units (levels are 2 apart).
 * The hunt threshold sets how weak a signal can be acquired: 0.55 lost
 * every BERT transmission at CNR 3.5 dB, 0.80 acquires down to about 3 dB;
 * the frame check behind it keeps noise out (600 s of noise: 2 false
 * acquisitions at 0.70 and at 0.80, 8 at 0.95, none of them delivering an
 * LSF, a packet or a BERT frame). */
#define HUNT_MAX_ERR 0.80f
#define TRACK_MAX_ERR 0.95f

/* Outer level accepted in the hunt, symbol units (nominal about 3). */
#define LEVEL_MIN 0.9f
#define LEVEL_MAX 9.0f

/* Peak picking: a candidate is final this many samples after it was best. */
#define PEAK_HOLD (SPS / 2)

/* Search span around the predicted sync when following a transmission. */
#define TRACK_SPAN 3

/* Missed syncs before a transmission is given up. */
#define MAX_MISSES 2

/* Viterbi metric (libm17's soft path cost / 0xFFFF, "bit errors") under which
 * a frame is trusted.  Measured with host/test_m17-style channels: random
 * symbols never go below 40 (stream; mean 47), 53 (packet; mean 61) or 45
 * (LSF); correct stream frames near the FM threshold (CNR 3-8 dB in 12.5 kHz)
 * spread from 8 to 40, and the wrong ones that come under 28 are nearly
 * right (a few bits off).  No frame with a wrong payload came out under 18. */
#define STR_GOOD_ERRORS 28
#define STR_LICH_ERRORS 32 /* with a good LICH, for a stream frame found by the hunt; 36
                              let 2 false acquisitions a 10 minutes of noise through */
#define BER_VERIFY_ERRORS 36 /* BERT frame found by the hunt (no LSF, no LICH) */

/* A BERT run that comes back within this many samples after a lost sync
 * keeps its counters: a bit error meter adds up across dropouts. */
#define BERT_CONTINUE_SAMPLES (48000u)
#define PKT_GOOD_ERRORS 32
#define VIT_UNIT 0xFFFFu

enum sync_type { ST_NONE = -1, ST_LSF = 0, ST_STR, ST_PKT, ST_BER, ST_EOT, ST_COUNT };

/* Sync patterns as +-1, first symbol on air first (spec table "Frame
 * Specific Sync Bursts" and the EoT marker 0x555D). */
static const int8_t SYNC_PAT[ST_COUNT][SYNC_SYMS] = {
    { +1, +1, +1, +1, -1, -1, +1, -1 }, /* LSF    0x55F7 */
    { -1, -1, -1, -1, +1, +1, -1, +1 }, /* stream 0xFF5D */
    { +1, -1, +1, +1, -1, -1, -1, -1 }, /* packet 0x75FF */
    { -1, +1, -1, -1, +1, +1, +1, +1 }, /* BERT   0xDF55 */
    { +1, +1, +1, +1, +1, +1, -1, +1 }, /* EoT    0x555D */
};

/* ------------------------------------------------------------------------ */
/* State                                                                    */
/* ------------------------------------------------------------------------ */

struct fit {
    float err;  /* RMS residual, symbol units                             */
    float a;    /* outer level (a +3 symbol), filter output units          */
    float d;    /* offset                                                   */
};

struct m17_rx {
    m17_rx_config_t cfg;
    float sign;                   /* +1, or -1 for an inverted discriminator */

    /* matched filter */
    float taps[RRC_TAPS];
    float hist[2 * RRC_TAPS];     /* doubled delay line, no wrap in the MAC */
    unsigned hpos;

    /* filtered samples */
    float ring[RING_LEN];
    uint32_t n;                   /* samples written; index of the next one */

    /* hunt */
    uint32_t scan;                /* next sample the hunt looks at           */
    bool cand;
    uint32_t candAt;
    int candType;
    struct fit candFit;

    /* frame tracking */
    m17_state_t state;
    bool verify;                  /* frame found by the hunt, not decoded yet */
    uint32_t syncAt;              /* sample of the last sync symbol's centre */
    int frameType;                /* SYNC_* of the current frame            */
    bool payloadDone;
    float a, d;                   /* levels used for the current payload    */
    int misses;
    bool lastSeen;                /* stream FN with the end bit, or packet EOF */

    viterbi_ctx_t vit;
    float sym[PLD_SYMS];

    /* LSF of the current transmission and its LICH reconstruction */
    m17_lsf_t lsf;
    bool lsfKnown;
    uint8_t lich[30];
    uint8_t lichMask;
    int32_t lichType;             /* TYPE from LICH chunk 2, -1 if not yet  */

    /* META text */
    char text[M17_RX_TEXT_MAX + 1];
    uint8_t textHave, textNeed;

    /* BERT: PRBS9 receiver (spec appendix "PRBS Receiver") */
    uint16_t prbs;                /* LFSR state, 9 bits                     */
    uint8_t prbsGood;             /* consecutive good bits while locking    */
    bool prbsSynced;
    uint32_t prbsHist[4];         /* error flags of the last 128 bits       */
    uint8_t prbsHistPos;
    uint8_t prbsHistCount;
    bool bertActive;              /* a BERT run whose counters are kept      */
    uint32_t bertLastAt;          /* sample of its last frame               */

    /* packet assembly */
    m17_packet_t pkt;
    uint16_t pktLen;              /* bytes collected, CRC included          */
    uint8_t pktNext;              /* next packet frame number               */
    bool pktBroken;

    m17_rx_status_t st;
};

/* ------------------------------------------------------------------------ */
/* Helpers                                                                  */
/* ------------------------------------------------------------------------ */

static inline float ring_at(const struct m17_rx *rx, uint32_t i)
{
    return rx->ring[i & RING_MASK];
}

/** Samples in the ring up to and including index i (i < n). */
static inline bool have(const struct m17_rx *rx, uint32_t i)
{
    return (int32_t)(rx->n - 1u - i) >= 0;
}

/**
 * Least-squares fit of the 8 sync symbols ending at sample `at` to pattern p:
 * y_k = a * b_k + d.  Returns the residual in symbol units (outer level = 3).
 */
static void sync_fit(const struct m17_rx *rx, uint32_t at, int p, struct fit *f)
{
    float sy = 0.0f, syy = 0.0f, sby = 0.0f;
    int sb = 0;

    for (int k = 0; k < SYNC_SYMS; k++) {
        const float y = ring_at(rx, at - (uint32_t)(SPS * (SYNC_SYMS - 1 - k)));
        const int b = SYNC_PAT[p][k];
        sy += y;
        syy += y * y;
        sby += (float)b * y;
        sb += b;
    }

    const float n = (float)SYNC_SYMS;
    const float fsb = (float)sb;
    const float den = n - fsb * fsb / n;
    const float a = (sby - fsb * sy / n) / den;
    const float d = (sy - a * fsb) / n;
    float rss = syy - a * sby - d * sy;
    if (rss < 0.0f)
        rss = 0.0f;

    f->a = a;
    f->d = d;
    f->err = (a > 1e-6f) ? 3.0f * sqrtf(rss / n) / a : 1e9f;
}

static uint16_t vit_errors(uint32_t metric)
{
    uint32_t e = (metric + VIT_UNIT / 2u) / VIT_UNIT;
    return (uint16_t)((e > 0xFFFFu) ? 0xFFFFu : e);
}

/* ------------------------------------------------------------------------ */
/* LSF, META text, LICH                                                     */
/* ------------------------------------------------------------------------ */

static void text_reset(struct m17_rx *rx)
{
    memset(rx->text, 0, sizeof(rx->text));
    rx->textHave = 0;
    rx->textNeed = 0;
}

static void text_block(struct m17_rx *rx, const uint8_t meta[14])
{
    const uint8_t ctl = meta[0];
    const uint8_t blk = ctl & 0x0Fu;

    if (ctl == 0 || blk == 0 || (blk & (blk - 1u)) != 0)
        return; /* no text, or not exactly one block bit */

    int idx = 0;
    while (((blk >> idx) & 1u) == 0)
        idx++;

    for (int i = 0; i < 13; i++) {
        uint8_t c = meta[1 + i];
        rx->text[idx * 13 + i] = (char)((c == 0) ? ' ' : c);
    }
    rx->textHave |= blk;
    rx->textNeed |= (uint8_t)(ctl >> 4);

    /* NUL after the last block received so far, trailing spaces trimmed. */
    int end = 0;
    for (int b = 0; b < 4; b++)
        if (rx->textHave & (1u << b))
            end = (b + 1) * 13;
    rx->text[end] = 0;
    while (end > 0 && rx->text[end - 1] == ' ')
        rx->text[--end] = 0;
    /* A gap left by a missing block reads as spaces; keep them. */
    for (int i = 0; i < end; i++)
        if (rx->text[i] == 0)
            rx->text[i] = ' ';
}

static void parse_lsf(m17_lsf_t *out, const uint8_t raw[30], bool fromLich)
{
    memset(out, 0, sizeof(*out));
    memcpy(out->raw, raw, 30);
    decode_callsign_bytes(out->dst, &raw[0]);
    decode_callsign_bytes(out->src, &raw[6]);
    out->type = (uint16_t)((raw[12] << 8) | raw[13]);
    out->stream = (out->type & 1u) != 0;
    out->data_type = (uint8_t)((out->type >> 1) & 3u);
    out->encryption = (uint8_t)((out->type >> 3) & 3u);
    out->subtype = (uint8_t)((out->type >> 5) & 3u);
    out->can = (uint8_t)((out->type >> 7) & 0xFu);
    out->is_signed = ((out->type >> 11) & 1u) != 0;
    out->from_lich = fromLich;

    if (out->encryption == 0 && out->subtype == 2) {
        decode_callsign_bytes(out->ecd1, &raw[14]);
        decode_callsign_bytes(out->ecd2, &raw[20]);
    } else if (out->encryption == 0 && out->subtype == 1) {
        lsf_t l;
        uint8_t src, stype, valid;
        uint16_t bearing;
        float alt, speed, radius;
        memcpy(&l, raw, sizeof(l));
        if (get_LSF_meta_position(&src, &stype, &out->lat, &out->lon, &valid, &alt,
                                  &bearing, &speed, &radius, &l) == 0)
            out->gnss_valid = (valid & M17_GNSS_LAT_LON_VALID) != 0;
    }
}

/** A good LSF (heard, or rebuilt from the LICH). */
static void lsf_found(struct m17_rx *rx, const uint8_t raw[30], bool fromLich)
{
    if (rx->lsfKnown && memcmp(rx->lsf.raw, raw, 30) == 0)
        return; /* the same as before: nothing new */

    parse_lsf(&rx->lsf, raw, fromLich);
    rx->lsfKnown = true;
    if (fromLich)
        rx->st.lsf_lich++;
    if (rx->lsf.encryption == 0 && rx->lsf.subtype == 0)
        text_block(rx, &raw[14]);
    if (rx->cfg.on_lsf)
        rx->cfg.on_lsf(rx->cfg.user, &rx->lsf);
}

static void lich_chunk(struct m17_rx *rx, int cnt, const uint8_t chunk[5])
{
    /* LSF bytes 10..14: the TYPE field is bytes 12 and 13 */
    if (cnt == 2)
        rx->lichType = (int32_t)((chunk[2] << 8) | chunk[3]);

    /* The six chunks have to come from one superframe: META, and with it
     * chunks 2..5, may change at every superframe boundary (spec, "Stream
     * Contents"), so a set gathered across a boundary fails its CRC, and
     * would fail it forever if it always straddled the same boundary.
     * Collection starts at LICH_CNT 0; a superframe with a lost frame is
     * simply skipped. */
    if (cnt == 0)
        rx->lichMask = 0;
    memcpy(&rx->lich[cnt * 5], chunk, 5);
    rx->lichMask |= (uint8_t)(1u << cnt);
    if (rx->lichMask != 0x3Fu)
        return;
    rx->lichMask = 0;
    if (CRC_M17(rx->lich, 30) == 0)
        lsf_found(rx, rx->lich, true);
}

/* ------------------------------------------------------------------------ */
/* Transmission boundaries                                                  */
/* ------------------------------------------------------------------------ */

static void tx_begin(struct m17_rx *rx)
{
    rx->lsfKnown = false;
    rx->lichMask = 0;
    rx->lichType = -1;
    rx->lastSeen = false;
    rx->pktLen = 0;
    rx->pktNext = 0;
    rx->pktBroken = false;
    text_reset(rx);
}

static void bert_begin(struct m17_rx *rx)
{
    rx->prbs = 1;
    rx->prbsGood = 0;
    rx->prbsSynced = false;
    memset(rx->prbsHist, 0, sizeof(rx->prbsHist));
    rx->prbsHistPos = 0;
    rx->prbsHistCount = 0;
    memset(&rx->st.bert, 0, sizeof(rx->st.bert));
}

static void go_hunt(struct m17_rx *rx, uint32_t from)
{
    rx->state = M17_STATE_HUNT;
    rx->verify = false;
    rx->cand = false;
    rx->scan = from;
    /* never further back than the ring holds a full sync window */
    const uint32_t oldest = rx->n - (RING_LEN - (uint32_t)(SPS * SYNC_SYMS) - 8u);
    if ((int32_t)(rx->scan - oldest) < 0 && rx->n > RING_LEN)
        rx->scan = oldest;
}

static void tx_end(struct m17_rx *rx, bool clean)
{
    if (clean)
        rx->bertActive = false; /* EOT: the next BERT run starts afresh */
    if (clean)
        rx->st.eot++;
    else
        rx->st.lost++;
    if (rx->cfg.on_eot)
        rx->cfg.on_eot(rx->cfg.user);
}

/* ------------------------------------------------------------------------ */
/* Payload decoding                                                         */
/* ------------------------------------------------------------------------ */

/** Normalised payload of the current frame into rx->sym; returns its EVM. */
static float load_payload(struct m17_rx *rx)
{
    const float g = 3.0f / rx->a;
    float evm = 0.0f;

    for (int k = 0; k < PLD_SYMS; k++) {
        const float y = ring_at(rx, rx->syncAt + (uint32_t)(SPS * (k + 1)));
        const float s = (y - rx->d) * g;
        rx->sym[k] = s;
        /* distance to the nearest of -3,-1,+1,+3 */
        float q = (s >= 2.0f) ? 3.0f : (s >= 0.0f) ? 1.0f : (s >= -2.0f) ? -1.0f : -3.0f;
        evm += fabsf(s - q);
    }
    evm /= (float)PLD_SYMS * 2.0f; /* fraction of the level spacing */
    return evm;
}

/** Status fields of a frame the receiver follows. */
static void note_frame(struct m17_rx *rx, float evm)
{
    rx->st.evm = evm;
    rx->st.level = rx->a;
    /* d is in symbol units after the polarity correction: on-air offset */
    rx->st.offset_hz = rx->d * 800.0f;
}

/**
 * Would the frame in rx->sym, found by the hunt, decode?  No side effects:
 * a false sync in the noise after a transmission must not touch the LSF,
 * the text or the counters of the one that just ended.
 */
static bool frame_plausible(struct m17_rx *rx, int type)
{
    switch (type) {
    case ST_LSF: {
        lsf_t l;
        decode_LSF_ctx(&rx->vit, &l, rx->sym);
        return CRC_M17((const uint8_t *)&l, 30) == 0;
    }
    case ST_STR: {
        uint8_t pl[16], lich[5], cnt = 0xFF;
        uint16_t fn;
        uint32_t m = decode_str_frame_ctx(&rx->vit, pl, lich, &fn, &cnt, rx->sym);
        /* A LICH that decodes is not enough on its own: the four Golay words
         * of a random frame all land within 3 bits of a codeword about one
         * time in ten.  With it, the payload must still be clearly better
         * than random symbols (never under 40). */
        const uint16_t e = vit_errors(m);
        return e <= STR_GOOD_ERRORS || (cnt <= 5 && e <= STR_LICH_ERRORS);
    }
    case ST_BER: {
        uint16_t soft[2 * PLD_SYMS];
        uint8_t out[27];
        slice_derandomize_deinterleave(soft, rx->sym);
        uint32_t m = viterbi_decode_punctured_ctx(&rx->vit, out, soft, puncture_pattern_2,
                                                  2 * PLD_SYMS, sizeof(puncture_pattern_2));
        return vit_errors(m) <= BER_VERIFY_ERRORS;
    }
    case ST_PKT: {
        uint8_t d[25], eof, fn;
        uint32_t m = decode_pkt_frame_ctx(&rx->vit, d, &eof, &fn, rx->sym);
        return vit_errors(m) <= PKT_GOOD_ERRORS;
    }
    default:
        return false;
    }
}

/** Decode the LSF of the current frame; returns true if its CRC is good. */
static bool do_lsf(struct m17_rx *rx)
{
    lsf_t l;
    uint32_t m = decode_LSF_ctx(&rx->vit, &l, rx->sym);
    rx->st.last_viterbi = vit_errors(m);
    if (CRC_M17((const uint8_t *)&l, 30) != 0) {
        rx->st.lsf_bad++;
        return false;
    }
    rx->st.lsf_ok++;
    lsf_found(rx, (const uint8_t *)&l, false);
    return true;
}

/** Decode a stream frame; returns true if it is trustworthy. */
static bool do_stream(struct m17_rx *rx, float evm, bool deliverAlways)
{
    m17_stream_frame_t f;
    uint8_t lich[5], cnt = 0xFF;
    uint16_t fn = 0;

    memset(&f, 0, sizeof(f));
    uint32_t m = decode_str_frame_ctx(&rx->vit, f.payload, lich, &fn, &cnt, rx->sym);
    f.viterbi_errors = vit_errors(m);
    f.fn = fn & 0x7FFFu;
    f.last = (fn & 0x8000u) != 0;
    f.lich_cnt = (cnt <= 5) ? (int8_t)cnt : -1;
    f.good = f.viterbi_errors <= STR_GOOD_ERRORS;
    f.evm = evm;
    rx->st.last_viterbi = f.viterbi_errors;

    const bool ok = f.good || f.lich_cnt >= 0;
    if (!ok && !deliverAlways)
        return false;

    if (f.lich_cnt >= 0) {
        rx->st.lich_ok++;
        lich_chunk(rx, f.lich_cnt, lich);
    }
    f.type = rx->lsfKnown ? (int32_t)rx->lsf.type : rx->lichType;
    rx->st.stream++;
    if (f.good) {
        rx->st.stream_good++;
        if (f.last)
            rx->lastSeen = true;
    }
    if (rx->cfg.on_stream)
        rx->cfg.on_stream(rx->cfg.user, &f);
    return ok;
}

/**
 * One bit through the PRBS9 receiver of the spec ("PRBS Receiver"): while
 * locking, the received bit is checked against the LFSR taps and shifted in,
 * and 18 good bits in a row lock it; locked, it is compared with the free
 * running generator, and more than 18 errors within the last 128 bits start
 * the locking anew.  Returns 1 if the bit was counted, and sets *err.
 */
static int prbs_bit(struct m17_rx *rx, unsigned bit, unsigned *err)
{
    const unsigned fb = ((rx->prbs >> 8) ^ (rx->prbs >> 4)) & 1u;
    *err = 0;
    if (!rx->prbsSynced) {
        const unsigned e = (bit ^ fb) & 1u;
        rx->prbs = (uint16_t)(((rx->prbs << 1) | (bit & 1u)) & 0x1FFu);
        if (e) {
            rx->prbsGood = 0;
        } else if (++rx->prbsGood == 18) {
            rx->prbsSynced = true;
            rx->prbsGood = 0;
            memset(rx->prbsHist, 0, sizeof(rx->prbsHist));
            rx->prbsHistCount = 0;
            rx->prbsHistPos = 0;
            rx->st.bert.locks++;
        }
        return 0;
    }
    /* free running generator: the spec's generate() */
    rx->prbs = (uint16_t)(((rx->prbs << 1) | fb) & 0x1FFu);
    const unsigned e = (bit ^ fb) & 1u;
    *err = e;
    const unsigned w = rx->prbsHistPos >> 5, b = rx->prbsHistPos & 31u;
    if (rx->prbsHist[w] & (1u << b))
        rx->prbsHistCount--;
    if (e) {
        rx->prbsHist[w] |= 1u << b;
        rx->prbsHistCount++;
    } else {
        rx->prbsHist[w] &= ~(1u << b);
    }
    rx->prbsHistPos = (uint8_t)((rx->prbsHistPos + 1u) & 127u);
    if (rx->prbsHistCount > 18) {
        rx->prbsSynced = false; /* lost: lock again */
        rx->prbsGood = 0;
    }
    return 1;
}

/** Decode a BERT frame and run its 197 bits through the PRBS receiver. */
static bool do_bert(struct m17_rx *rx, float evm)
{
    uint16_t soft[2 * PLD_SYMS];
    uint8_t out[27], enc[2 * PLD_SYMS];
    m17_bert_frame_t b;

    memset(&b, 0, sizeof(b));
    slice_derandomize_deinterleave(soft, rx->sym);
    uint32_t m = viterbi_decode_punctured_ctx(&rx->vit, out, soft, puncture_pattern_2,
                                              2 * PLD_SYMS, sizeof(puncture_pattern_2));
    b.viterbi_errors = vit_errors(m);
    rx->st.last_viterbi = b.viterbi_errors;

    /* channel errors: the decoded bits encoded again, against the hard
     * decisions on the coded bits (0xFFFF is a 1) */
    conv_encode_bert_frame(enc, &out[1]);
    for (int i = 0; i < 2 * PLD_SYMS; i++)
        if ((soft[i] > 0x7FFFu) != (enc[i] != 0))
            b.channel_errors++;

    /* the 197 PRBS bits: out[1..25], MSB first, the last byte's top 5 */
    for (int i = 0; i < 197; i++) {
        unsigned e;
        const unsigned bit = (out[1 + i / 8] >> (7 - (i % 8))) & 1u;
        if (prbs_bit(rx, bit, &e)) {
            b.bits++;
            b.errors = (uint8_t)(b.errors + e);
        }
    }
    b.synced = rx->prbsSynced;
    b.evm = evm;

    rx->bertLastAt = rx->syncAt;
    m17_bert_totals_t *t = &rx->st.bert;
    t->frames++;
    t->bits += b.bits;
    t->errors += b.errors;
    t->channel_bits += 2 * PLD_SYMS;
    t->channel_errors += b.channel_errors;
    t->synced = rx->prbsSynced;
    if (rx->cfg.on_bert)
        rx->cfg.on_bert(rx->cfg.user, &b);
    return true;
}

/** Decode a packet frame; returns true if it is trustworthy. */
static bool do_packet(struct m17_rx *rx)
{
    uint8_t data[25], eof = 0, fn = 0;
    uint32_t m = decode_pkt_frame_ctx(&rx->vit, data, &eof, &fn, rx->sym);
    rx->st.last_viterbi = vit_errors(m);
    if (rx->st.last_viterbi > PKT_GOOD_ERRORS)
        return false;

    if (!eof) {
        if (fn != rx->pktNext || rx->pktLen + 25u > M17_RX_PACKET_MAX) {
            rx->pktBroken = true;
        } else {
            memcpy(&rx->pkt.data[rx->pktLen], data, 25);
            rx->pktLen = (uint16_t)(rx->pktLen + 25u);
            rx->pktNext++;
        }
        return true;
    }

    /* last frame: fn is the number of valid bytes, 1..25 */
    rx->lastSeen = true;
    if (fn < 1 || fn > 25 || rx->pktBroken || rx->pktLen + fn > M17_RX_PACKET_MAX) {
        rx->pktBroken = true;
        return true;
    }
    memcpy(&rx->pkt.data[rx->pktLen], data, fn);
    rx->pktLen = (uint16_t)(rx->pktLen + fn);

    if (rx->pktLen >= 3) {
        rx->pkt.crc_ok = CRC_M17(rx->pkt.data, rx->pktLen) == 0;
        rx->pkt.len = (uint16_t)(rx->pktLen - 2u);
        rx->pkt.protocol = rx->pkt.data[0];
        rx->st.packets++;
        if (rx->pkt.crc_ok)
            rx->st.packets_ok++;
        if (rx->cfg.on_packet)
            rx->cfg.on_packet(rx->cfg.user, &rx->pkt);
    }
    rx->pktLen = 0;
    rx->pktNext = 0;
    return true;
}

/** The payload of the current frame is in the ring: decode it. */
static void payload_ready(struct m17_rx *rx)
{
    const float evm = load_payload(rx);
    rx->payloadDone = true;

    if (rx->verify) {
        /* A hunt candidate: keep it only if its frame decodes. */
        if (!frame_plausible(rx, rx->frameType)) {
            if (rx->frameType == ST_LSF)
                rx->st.lsf_bad++;
            go_hunt(rx, rx->candAt + (uint32_t)PEAK_HOLD + 1u);
            return;
        }
        rx->verify = false;
        rx->misses = 0;
        rx->st.syncs++;
        tx_begin(rx);
        note_frame(rx, evm);
        if (rx->frameType != ST_BER)
            rx->bertActive = false; /* another kind of transmission ends a BERT run */
        switch (rx->frameType) {
        case ST_LSF:
            rx->state = M17_STATE_LSF;
            do_lsf(rx);
            break;
        case ST_STR:
            rx->state = M17_STATE_STREAM;
            do_stream(rx, evm, true);
            break;
        case ST_BER:
            rx->state = M17_STATE_BERT;
            if (!rx->bertActive || rx->syncAt - rx->bertLastAt > BERT_CONTINUE_SAMPLES)
                bert_begin(rx);
            else {
                /* back after a dropout: the counters go on, the PRBS locks again */
                rx->prbsSynced = false;
                rx->prbsGood = 0;
            }
            rx->bertActive = true;
            do_bert(rx, evm);
            break;
        default:
            /* a packet without its LSF: its first frames are lost, but the
             * transmission is real; follow it to its end */
            rx->state = M17_STATE_PACKET;
            rx->pktBroken = true;
            do_packet(rx);
            break;
        }
        return;
    }

    note_frame(rx, evm);
    switch (rx->frameType) {
    case ST_STR:
        rx->state = M17_STATE_STREAM;
        do_stream(rx, evm, true);
        break;
    case ST_PKT:
        rx->state = M17_STATE_PACKET;
        do_packet(rx);
        break;
    case ST_BER:
        rx->state = M17_STATE_BERT;
        do_bert(rx, evm);
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------------ */
/* Sync handling                                                            */
/* ------------------------------------------------------------------------ */

static void accept_sync(struct m17_rx *rx, uint32_t at, int type, const struct fit *f, bool avg)
{
    rx->syncAt = at;
    rx->frameType = type;
    rx->payloadDone = false;
    if (avg) {
        rx->a = 0.5f * (rx->a + f->a);
        rx->d = 0.5f * (rx->d + f->d);
    } else {
        rx->a = f->a;
        rx->d = f->d;
    }
}

/** The window for the next sync is in the ring: find it, or count a miss. */
static void next_sync(struct m17_rx *rx)
{
    const uint32_t pred = rx->syncAt + FRAME_SAMPLES;
    bool allowed[ST_COUNT] = { false, false, false, false };

    switch (rx->state) {
    case M17_STATE_LSF:
        /* an LSF and nothing else is a valid, if empty, transmission */
        allowed[ST_STR] = allowed[ST_PKT] = allowed[ST_EOT] = true;
        break;
    case M17_STATE_STREAM:
        allowed[ST_STR] = allowed[ST_EOT] = true;
        break;
    case M17_STATE_PACKET:
        allowed[ST_PKT] = allowed[ST_EOT] = true;
        break;
    case M17_STATE_BERT:
        allowed[ST_BER] = allowed[ST_EOT] = true;
        break;
    default:
        return;
    }

    struct fit best = { 1e9f, 0.0f, 0.0f }, f;
    int bestType = ST_NONE;
    uint32_t bestAt = pred;
    for (int dlt = -TRACK_SPAN; dlt <= TRACK_SPAN; dlt++) {
        const uint32_t at = pred + (uint32_t)dlt;
        for (int p = 0; p < ST_COUNT; p++) {
            if (!allowed[p])
                continue;
            sync_fit(rx, at, p, &f);
            if (f.a > 0.0f && f.err < best.err) {
                best = f;
                bestType = p;
                bestAt = at;
            }
        }
    }

    if (bestType != ST_NONE && best.err <= TRACK_MAX_ERR) {
        if (bestType == ST_EOT) {
            tx_end(rx, true);
            go_hunt(rx, bestAt + 1u);
            return;
        }
        rx->misses = 0;
        accept_sync(rx, bestAt, bestType, &best, true);
        return;
    }

    /* No sync where one should be. */
    if (rx->lastSeen || ++rx->misses > MAX_MISSES) {
        tx_end(rx, rx->lastSeen);
        go_hunt(rx, pred - (uint32_t)TRACK_SPAN);
        return;
    }
    if (rx->state == M17_STATE_LSF) {
        /* the first frame after the LSF was missed: the LSF says which kind
         * follows; without this one lost sync would also lose the LSF */
        rx->state = rx->lsf.stream ? M17_STATE_STREAM : M17_STATE_PACKET;
        rx->frameType = rx->lsf.stream ? ST_STR : ST_PKT;
        if (!rx->lsf.stream)
            rx->pktBroken = true; /* its first frame is gone */
    }
    /* Coast: the payload is decoded at the predicted position with the
     * levels of the last frame. */
    rx->syncAt = pred;
    rx->payloadDone = false;
}

/** One hunt step: is there a sync ending at sample `at`? */
static void hunt_at(struct m17_rx *rx, uint32_t at)
{
    if (rx->cand && (int32_t)(at - rx->candAt) > PEAK_HOLD) {
        /* the candidate stayed the best for half a symbol: take it */
        rx->cand = false;
        rx->verify = true;
        rx->state = M17_STATE_HUNT;
        accept_sync(rx, rx->candAt, rx->candType, &rx->candFit, false);
        return;
    }

    struct fit f;
    for (int p = ST_LSF; p <= ST_BER; p++) {
        sync_fit(rx, at, p, &f);
        if (f.err > HUNT_MAX_ERR || f.a < LEVEL_MIN || f.a > LEVEL_MAX)
            continue;
        if (!rx->cand || f.err < rx->candFit.err) {
            rx->cand = true;
            rx->candAt = at;
            rx->candType = p;
            rx->candFit = f;
        }
    }
}

/** Run the state machine over everything the ring holds. */
static void run(struct m17_rx *rx)
{
    for (;;) {
        if (rx->state == M17_STATE_HUNT && !rx->verify) {
            /* need the whole window: 70 samples back from `scan` */
            if (!have(rx, rx->scan))
                return;
            hunt_at(rx, rx->scan);
            rx->scan++;
            continue;
        }
        if (!rx->payloadDone) {
            if (!have(rx, rx->syncAt + (uint32_t)(SPS * PLD_SYMS)))
                return;
            payload_ready(rx);
            continue;
        }
        if (!have(rx, rx->syncAt + FRAME_SAMPLES + TRACK_SPAN))
            return;
        next_sync(rx);
    }
}

/* ------------------------------------------------------------------------ */
/* Public API                                                               */
/* ------------------------------------------------------------------------ */

void m17_rx_config_default(m17_rx_config_t *cfg)
{
    if (cfg == NULL)
        return;
    memset(cfg, 0, sizeof(*cfg));
    cfg->polarity = M17_POLARITY_NORMAL;
}

size_t m17_rx_instance_size(void)
{
    return sizeof(struct m17_rx);
}

void m17_rx_reset(m17_rx_t *rx)
{
    if (rx == NULL)
        return;
    memset(rx->hist, 0, sizeof(rx->hist));
    memset(rx->ring, 0, sizeof(rx->ring));
    rx->hpos = 0;
    rx->n = 0;
    rx->a = 3.0f;
    rx->d = 0.0f;
    rx->misses = 0;
    memset(&rx->st, 0, sizeof(rx->st));
    rx->bertActive = false;
    tx_begin(rx);
    go_hunt(rx, (uint32_t)(SPS * SYNC_SYMS));
    rx->state = M17_STATE_HUNT;
}

m17_rx_t *m17_rx_create(const m17_rx_config_t *cfg)
{
    if (cfg == NULL)
        return NULL;
    void *(*al)(size_t) = (cfg->alloc != NULL) ? cfg->alloc : malloc;
    struct m17_rx *rx = al(sizeof(*rx));
    if (rx == NULL)
        return NULL;
    memset(rx, 0, sizeof(*rx));
    rx->cfg = *cfg;
    if (rx->cfg.free == NULL)
        rx->cfg.free = (cfg->alloc != NULL) ? NULL : free;
    rx->sign = (cfg->polarity == M17_POLARITY_INVERTED) ? -1.0f : 1.0f;

    /* Matched filter: libm17's taps (alpha 0.5, span 8, sps 10), unity DC
     * gain, and the input scale folded in: out = symbol units. */
    float sum = 0.0f;
    for (int i = 0; i < RRC_TAPS; i++)
        sum += rrc_taps_10[i];
    for (int i = 0; i < RRC_TAPS; i++)
        rx->taps[i] = rrc_taps_10[i] / sum / RAD_PER_UNIT;

    m17_rx_reset(rx);
    return rx;
}

void m17_rx_destroy(m17_rx_t *rx)
{
    if (rx == NULL)
        return;
    void (*fr)(void *) = rx->cfg.free;
    if (fr != NULL)
        fr(rx);
}

void m17_rx_process_f32(m17_rx_t *rx, const float *samples, size_t count)
{
    if (rx == NULL || samples == NULL)
        return;

    while (count > 0) {
        size_t k = (count > CHUNK) ? CHUNK : count;
        for (size_t i = 0; i < k; i++) {
            float x = samples[i] * rx->sign;
            if (!(x > -10.0f && x < 10.0f)) /* NaN, inf, nonsense */
                x = 0.0f;
            rx->hist[rx->hpos] = x;
            rx->hist[rx->hpos + RRC_TAPS] = x;
            if (++rx->hpos == RRC_TAPS)
                rx->hpos = 0;
            /* hist[hpos .. hpos+80] is oldest .. newest; taps are symmetric */
            const float *h = &rx->hist[rx->hpos];
            float acc = 0.0f;
            for (int t = 0; t < RRC_TAPS; t++)
                acc += h[t] * rx->taps[t];
            rx->ring[rx->n & RING_MASK] = acc;
            rx->n++;
        }
        samples += k;
        count -= k;
        run(rx);
    }
}

void m17_rx_get_status(const m17_rx_t *rx, m17_rx_status_t *st)
{
    if (rx == NULL || st == NULL)
        return;
    *st = rx->st;
    st->state = rx->verify ? M17_STATE_HUNT : rx->state;
}

const char *m17_rx_text(const m17_rx_t *rx, bool *complete)
{
    if (rx == NULL) {
        if (complete)
            *complete = false;
        return "";
    }
    if (complete)
        *complete = rx->textNeed != 0 && (rx->textHave & rx->textNeed) == rx->textNeed;
    return rx->text;
}
