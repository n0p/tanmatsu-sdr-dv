/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file P25Phy.c
 * @brief P25 Phase 1 receive PHY, see P25Phy.h.
 *
 * The matched filter runs at the 48 kHz of the discriminator stream and its
 * output is decimated to 24 kHz (five samples per symbol) into a ring that holds
 * a little more than one frame.  Once the ring holds a whole frame beyond the
 * last one decoded, the sync is searched for and the frame is sliced out of the
 * ring: the sync fixes the symbol phase of that frame and the four-level eye is
 * measured on that frame.  This is the algorithm the host prototype in
 * work/p25-rx validates against dsd-neo and op25 on real captures, with the
 * samples arriving in blocks instead of sitting in a vector.
 *
 * The frame decode (NID, link control, TSBK) is the same code, ported from the
 * prototype; that is why the bit-position tables and the Golay/Hamming/RS
 * decoders live in this directory instead of being rewritten here.
 */

#include "p25_internal.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "P25Fec.h"


/** Sync gate: the 24 symbol field is all outer levels. */
#define P25_APERTURE_GATE 0.75f
#define P25_SYNC_MIN_SCORE 0.55f
#define P25_SYNC_MAX_ERRORS 3

/** Grid search around the predicted frame start, in samples. */
#define P25_GRID_SAMPLES 8

/**
 * Sub-phases tried per candidate start.
 *
 * The ring is written at 24 kHz and the symbol clock is 5 samples per symbol,
 * so a start taken from the ring grid leaves the sampling instant anywhere
 * inside a symbol.  Only the sample instants that happen to fall on the eye
 * pass the aperture gate, which is one in five: the other four are evaluated
 * here at the interpolated phases between them.  This is the same fractional
 * search the host prototype does over the whole capture, and skipping it is
 * what kept the firmware from decoding a frame its own slicer could slice
 * perfectly (see docs/RX_P25.md).
 */
#define P25_SYNC_PHASES 5

/**
 * Fine timing: +-0.5 symbol around the best sub-phase, 0.05 symbol steps.
 *
 * The span has to cover the coarse grid, one sample or 0.2 symbol at 24 kHz:
 * the score is flat to within its own rounding over that distance, so which
 * sub-phase wins the coarse pass is arbitrary among the good ones, and a narrow
 * refinement would clamp against its own edge instead of finding the eye.
 */
#define P25_FINE_SPAN 1.0f
#define P25_FINE_STEPS 21


/** The RRC impulse response, unit energy, 81 taps at 10 samples/symbol. */
static const float p25_rrc[P25_MF_TAPS] =
{
    0.008657f, 0.006031f, 0.002235f, -0.002385f, -0.007331f,
    -0.012003f, -0.015765f, -0.018017f, -0.018281f, -0.016268f,
    -0.011939f, -0.005537f, 0.002410f, 0.011121f, 0.019626f,
    0.026858f, 0.031772f, 0.033464f, 0.031296f, 0.024997f,
    0.014741f, 0.001179f, -0.014572f, -0.030993f, -0.046272f,
    -0.058453f, -0.065608f, -0.066028f, -0.058402f, -0.041967f,
    -0.016626f, 0.016994f, 0.057548f, 0.103040f, 0.150952f,
    0.198427f, 0.242489f, 0.280273f, 0.309261f, 0.327489f,
    0.333708f, 0.327489f, 0.309261f, 0.280273f, 0.242489f,
    0.198427f, 0.150952f, 0.103040f, 0.057548f, 0.016994f,
    -0.016626f, -0.041967f, -0.058402f, -0.066028f, -0.065608f,
    -0.058453f, -0.046272f, -0.030993f, -0.014572f, 0.001179f,
    0.014741f, 0.024997f, 0.031296f, 0.033464f, 0.031772f,
    0.026858f, 0.019626f, 0.011121f, 0.002410f, -0.005537f,
    -0.011939f, -0.016268f, -0.018281f, -0.018017f, -0.015765f,
    -0.012003f, -0.007331f, -0.002385f, 0.002235f, 0.006031f,
    0.008657f,
};


/* The rx->ring, the sliced bits and the symbol buffer are members of struct
 * p25_rx (p25_internal.h): OpenRTX keeps them in a file-static PSRAM
 * section, here they belong to the instance. */

/** Matched-filter sample at an absolute ring index. */
static float ringAt(struct p25_rx *rx, long index)
{
    if (index < 0)
        index = 0;
    /* Scale up with a multiply: dividing by 0.5 costs an FP division per tap */
    return (float)rx->ring[(unsigned)index & P25_RING_MASK] * (1.0f / P25_RING_SCALE);
}

/**
 * Four-point Lagrange interpolation of the ring at a fractional index.
 *
 * Single precision throughout: the M33 has no double-precision FPU, so a
 * double here becomes libgcc calls on the per-symbol path, and the coefficients
 * do not need more than a float to the 1e-7 the eye cares about.
 */
static float ringInterp(struct p25_rx *rx, long base, float rel)
{
    /* The position is base + rel: base is an absolute sample count, which a
     * float stops resolving after 2^23 samples (six minutes at 24 kHz); rel
     * stays within a frame.  With absolute float positions the receiver lost
     * half its frames after a quarter of an hour in P25 mode and all of them
     * after half an hour. */
    long ri = (long)rel;
    if ((float)ri > rel)
        ri--;
    float t = rel - (float)ri;
    long i = base + ri;
    if (i < 0)
    {
        i = 0;
        t = 0.0f;
    }
    float y0 = ringAt(rx, i - 1), y1 = ringAt(rx, i), y2 = ringAt(rx, i + 1),
          y3 = ringAt(rx, i + 2);
    float c0 = -t * (t - 1.0f) * (t - 2.0f) * (1.0f / 6.0f);
    float c1 = (t + 1.0f) * (t - 1.0f) * (t - 2.0f) * 0.5f;
    float c2 = -(t + 1.0f) * t * (t - 2.0f) * 0.5f;
    float c3 = (t + 1.0f) * t * (t - 1.0f) * (1.0f / 6.0f);
    return c0 * y0 + c1 * y1 + c2 * y2 + c3 * y3;
}

/**
 * Correlation of a 24-symbol window with the sync pattern, plus the aperture.
 *
 * The sync field is all outer levels, so the normalised correlation is close to
 * 1 for a real sync and to 0 for payload, and the aperture (fraction of the
 * window at the outer level) rejects a lone noise spike.
 *
 * The polarity is returned instead of assumed: a discriminator with the
 * opposite slope flips every level, and the prototype decodes those captures
 * too, so the sign of the correlation is the polarity of the frame.
 */
static float syncScore(const struct p25_rx *rx, const float *w, float *aperture, int *errors, int *pol)
{
    float sum = 0.0f;
    for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
        sum += w[i];
    float c = sum / P25_SYNC_SYMBOLS;

    float num = 0.0f, den = 0.0f, dev = 0.0f;
    for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
    {
        float y = w[i] - c;
        num += y * (float)rx->syncPat[i];
        den += fabsf(y);
        dev += fabsf(y);
    }
    dev /= P25_SYNC_SYMBOLS;

    int outerCount = 0;
    for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
        if (fabsf(w[i] - c) > 0.55f * dev)
            outerCount++;
    *aperture = (dev > 1e-9f) ? (float)outerCount / P25_SYNC_SYMBOLS : 0.0f;

    int p = (num >= 0.0f) ? 1 : -1;
    int errs = 0;
    for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
        if (((w[i] - c) > 0.0f) != (rx->syncPat[i] * p > 0))
            errs++;
    *errors = errs;
    *pol = p;

    if (den < 1e-9f)
        return -1.0f;
    return fabsf(num) / den;
}

/* ------------------------------------------------------------ frame decode */

static void decodeLdu(const uint8_t *bits, struct p25Frame *f);
static void decodeTsbk(const uint8_t *bits, struct p25Frame *f);

/**
 * IMBE header decode: four Golay(23,12) words and three Hamming(15,11) words
 * descrambled by the PN sequence the first word seeds, then the seven raw
 * bits (TIA-102.BABA-A, as in op25's imbe_header_decode).
 */
static bool decodeImbe(const uint8_t *cw, uint8_t out[P25_IMBE_BYTES],
                       int *errors)
{
    uint32_t u[8];
    uint32_t v = 0;
    for (int i = 0; i < 23; i++)
        v = (v << 1) | (cw[i] & 1);

    int ec = p25Fec_golayDecode(&v);
    if (ec < 0)
        return false;
    u[0] = v >> 11;
    *errors = ec;

    uint32_t pn = u[0] << 4;    /* 16-bit LFSR, advanced per word */
    for (int i = 1; i <= 3; i++)
    {
        uint32_t m = 0;
        for (int b = 22; b >= 0; b--)
        {
            pn = (173u * pn + 13849u) & 0xFFFFu;
            if (pn & 0x8000u)
                m |= 1u << b;
        }
        uint32_t w = 0;
        for (int b = 0; b < 23; b++)
            w = (w << 1) | (cw[23 * i + b] & 1);
        w ^= m;
        int e2 = p25Fec_golayDecode(&w);
        if (e2 < 0)
            return false;
        u[i] = w >> 11;
        *errors += e2;
    }

    for (int i = 4; i <= 6; i++)
    {
        uint32_t m = 0;
        for (int b = 14; b >= 0; b--)
        {
            pn = (173u * pn + 13849u) & 0xFFFFu;
            if (pn & 0x8000u)
                m |= 1u << b;
        }
        uint16_t w = 0;
        for (int b = 0; b < 15; b++)
            w = (uint16_t)((w << 1) | (cw[92 + 15 * (i - 4) + b] & 1));
        w ^= (uint16_t)m;
        int e2 = p25Fec_hamDecode(&w);
        if (e2 < 0)
            return false;
        u[i] = w >> 4;
        *errors += e2;
    }

    uint32_t u7 = 0;
    for (int b = 0; b < 7; b++)
        u7 = (u7 << 1) | (cw[137 + b] & 1);

    /* Pack the 88 parameter bits, MSB first: 4 x 12, 3 x 11, 7. */
    memset(out, 0, P25_IMBE_BYTES);
    int p = 0;
    for (int i = 0; i < 4; i++)
        for (int b = 11; b >= 0; b--)
        {
            if ((u[i] >> b) & 1)
                out[p >> 3] |= (uint8_t)(0x80 >> (p & 7));
            p++;
        }
    for (int i = 4; i <= 6; i++)
        for (int b = 10; b >= 0; b--)
        {
            if ((u[i] >> b) & 1)
                out[p >> 3] |= (uint8_t)(0x80 >> (p & 7));
            p++;
        }
    for (int b = 6; b >= 0; b--)
    {
        if ((u7 >> b) & 1)
            out[p >> 3] |= (uint8_t)(0x80 >> (p & 7));
        p++;
    }
    return true;
}

static void decodeLdu(const uint8_t *bits, struct p25Frame *f)
{
    f->voiceCount = 0;
    f->voiceBad = 0;
    f->imbeErrors = 0;

    for (int n = 0; n < P25_IMBE_PER_LDU; n++)
    {
        uint8_t cw[P25_IMBE_BITS];
        for (int i = 0; i < P25_IMBE_BITS; i++)
            cw[i] = bits[p25_voice_bits[n][i]] & 1;

        int errs = 0;
        if (decodeImbe(cw, f->voice[n], &errs))
        {
            f->voiceValid[n] = true;
            f->voiceCount++;
            f->imbeErrors += errs;
        }
        else
        {
            f->voiceValid[n] = false;
            f->voiceBad++;
        }
    }

    /* Low-speed data: 24 Hamming(10,6) words; in LDU1 they carry the LCW. */
    uint8_t hb[P25_LC_HEXBITS];
    for (int i = 0; i < P25_LC_HEXBITS; i++)
    {
        uint32_t w = p25_gather(bits, &p25_ldu_ls_bits[10 * i], 10);
        int v = p25Fec_ham10Decode(w >> 4, w & 0xF);
        hb[i] = (uint8_t)((v < 0) ? (int)(w >> 4) : v);
    }

    if (f->duid != P25_DUID_LDU1)
        return;

    int rs = p25Fec_rsDecode(hb, 24, 12);
    f->lcRsErrors = rs;
    if (rs < 0)
        return;

    /* Twelve six-bit symbols -> nine bytes: LCF, MFID, service options,
     * reserved, group (16), source (24).  TIA-102.AABF-D 7.3.1. */
    for (int k = 0; k < 3; k++)
    {
        const uint8_t *h = &hb[4 * k];
        uint8_t *b = &f->lc[3 * k];
        b[0] = (uint8_t)((h[0] << 2) | (h[1] >> 4));
        b[1] = (uint8_t)(((h[1] & 0xF) << 4) | (h[2] >> 2));
        b[2] = (uint8_t)(((h[2] & 0x3) << 6) | h[3]);
    }
    f->lcValid = true;
    f->lcFormat = (uint8_t)(f->lc[0] & 0x3F);
    f->lcService = f->lc[2];
    f->talkgroup = (uint16_t)((f->lc[4] << 8) | f->lc[5]);
    f->source = ((uint32_t)f->lc[6] << 16) | ((uint32_t)f->lc[7] << 8) |
                f->lc[8];
}

static void decodeTsbk(const uint8_t *bits, struct p25Frame *f)
{
    /* Three 196-bit blocks: 98 dibits plus three status symbols each. */
    for (int b = 0; b < 3; b++)
    {
        uint8_t blk[P25_TSBK_BITS];
        int n = 0;
        int start = 57 + 101 * b;
        for (int s = 0; s < 101 && n < P25_TSBK_BITS; s++)
        {
            int sym = start + s;
            if (sym >= P25_FRAME_SYMBOLS)
                break;
            if ((sym % 36) == 35)
                continue;   /* status symbol, not payload */
            blk[n++] = bits[2 * sym];
            if (n < P25_TSBK_BITS)
                blk[n++] = bits[2 * sym + 1];
        }
        if (n < P25_TSBK_BITS)
            continue;

        uint8_t bytes[P25_TSBK_BYTES];
        if (p25Fec_trellisDecode(blk, bytes) < 0)
            continue;
        if (p25Fec_crc16(bytes, P25_TSBK_BYTES) != 0)
            continue;
        /* Header of the block (TIA-102.AABF): byte 0 bit 7 is the last block
         * flag, byte 0 bits 5..0 the opcode, byte 1 the manufacturer id. */
        f->tsbkOpcode = (uint8_t)(bytes[0] & 0x3Fu);
        f->tsbkMfid = bytes[1];
        f->tsbkLastBlock = (bytes[0] & 0x80u) != 0;

        memcpy(f->tsbk, bytes, P25_TSBK_BYTES);
        f->tsbkValid = true;
        break;   /* the mode shows one block per frame */
    }
}

/**
 * Decode a complete frame body: NID first (it carries the NAC and the DUID),
 * then whatever that DUID announces.
 */
static bool decodeFrame(struct p25_rx *rx, struct p25Frame *f)
{
    uint32_t w = p25_gather(rx->bits, p25_imbe_nid_bits, 32);
    uint32_t w2 = p25_gather(rx->bits, &p25_imbe_nid_bits[32], 32);
    uint64_t nid = ((uint64_t)w << 32) | w2;

    int parity = (int)(nid & 1);
    uint64_t cw = nid >> 1;         /* 63 BCH rx->bits, bit i = x^i */
    int ec = p25Fec_bchDecode(&cw);
#ifdef P25_PHY_TRACE
    fprintf(stderr, "[nid] %016llx ec=%d\n", (unsigned long long)nid, ec);
#endif
    if (ec < 0 || ec > 4)
        return false;

    uint64_t fixed = (cw << 1) | (uint64_t)parity;
    uint16_t nac = (uint16_t)((fixed >> 52) & 0xFFF);
    uint8_t duid = (uint8_t)((fixed >> 48) & 0xF);

    /* The last bit of the NID is the parity of the DUID (TIA-102.BAAC). */
    bool parityOk;
    switch (duid)
    {
        case P25_DUID_HDU:
        case P25_DUID_TDU:
        case P25_DUID_TSBK:
        case P25_DUID_PDU:
        case P25_DUID_TDU15:
            parityOk = (parity == 0);
            break;
        case P25_DUID_LDU1:
        case P25_DUID_LDU2:
            parityOk = (parity == 1);
            break;
        default:
            parityOk = false;
            break;
    }
    if (!parityOk)
        return false;

    f->duid = (enum p25Duid)duid;
    f->nac = nac;
    f->bchErrors = ec;

    switch (f->duid)
    {
        case P25_DUID_LDU1:
        case P25_DUID_LDU2:
            decodeLdu(rx->bits, f);
            break;

        case P25_DUID_TSBK:
            decodeTsbk(rx->bits, f);
            break;

        case P25_DUID_HDU:
        {
            /* 36 words of the (18,6) Golay code carry the RS(36,20) symbols
             * of the header: MI, algorithm, key and talkgroup. */
            uint8_t hb[36];
            int bad = 0;
            for (int i = 0; i < 36; i++)
            {
                uint8_t air[18];
                uint32_t hex = 0;

                for (int b = 0; b < 18; b++)
                    air[b] = rx->bits[p25_hdu_bits[18 * i + b]] & 1u;

                if (p25Fec_golay18Decode(air, &hex) < 0)
                    bad++;
                hb[i] = (uint8_t)(hex & 0x3Fu);
            }
            f->hdu = true;
#ifdef P25_PHY_TRACE
            fprintf(stderr, "[hdu] words");
            for (int i = 0; i < 36; i++)
                fprintf(stderr, " %02X", hb[i]);
            fprintf(stderr, "\n");
#endif
            if (bad == 0 && p25Fec_rsDecode(hb, 36, 20) >= 0)
            {
                int j = 0;
                for (int i = 0; i < 9;)
                {
                    i += 3;
                    j += 4;
                }
                f->hduAlgid = (uint8_t)((hb[j + 1] & 0xF) << 4 |
                                        (hb[j + 2] >> 2));
                f->hduKeyid = (uint16_t)(((hb[j + 2] & 0x3) << 14) |
                                         (hb[j + 3] << 8) | (hb[j + 4] << 2) |
                                         (hb[j + 5] >> 4));
                f->hduGroup = (uint16_t)(((hb[j + 5] & 0xF) << 12) |
                                         (hb[j + 6] << 6) | hb[j + 7]);
            }
            break;
        }

        default:
            break;
    }

    rx->st.frames++;
    rx->st.nac = f->nac;
    rx->st.duid = (uint8_t)f->duid;
    rx->st.lastBchErrors = f->bchErrors;
    rx->st.inverted = f->inverted;
    switch (f->duid)
    {
        case P25_DUID_LDU1:  rx->st.ldu1++;  break;
        case P25_DUID_LDU2:  rx->st.ldu2++;  break;
        case P25_DUID_HDU:   rx->st.hdu++;   break;
        case P25_DUID_TSBK:  rx->st.tsbk++;  break;
        case P25_DUID_PDU:   rx->st.pdu++;   break;
        case P25_DUID_TDU:
        case P25_DUID_TDU15: rx->st.tdu++;   break;
        default: break;
    }
    if (f->lcValid)
        rx->st.lcValid++;
    if (f->tsbkValid)
        rx->st.tsbkValid++;
    rx->st.imbeFrames += f->voiceCount;
    rx->st.imbeBad += f->voiceBad;
    rx->st.imbeBits += (uint32_t)f->imbeErrors;
    rx->st.syncErrors += (uint32_t)f->syncErrors;

    if (rx->handler)
        rx->handler(rx->user, f);
    return true;
}

/* ------------------------------------------------------------ frame slice */

/** DC and outer level of one frame. */
struct p25Levels
{
    float dc;
    float outer;
};

/**
 * Four-level model of one frame.  The sync field is all outer levels and sign
 * balanced, so it gives the DC and the outer level directly; the refinement
 * passes re-fit the outer level from the symbols the slicer puts at the outer
 * level, which keeps a compressed eye from pushing inner symbols across the
 * threshold.
 */
static struct p25Levels frameLevels(const float *sym, int n)
{
    struct p25Levels L;
    float sum = 0.0f, acc = 0.0f;

    for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
        sum += sym[i];
    L.dc = sum / P25_SYNC_SYMBOLS;
    for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
        acc += fabsf(sym[i] - L.dc);
    L.outer = acc / P25_SYNC_SYMBOLS;
    if (!(L.outer > 1e-6f))
        L.outer = 1.0f;

    for (int it = 0; it < 3; it++)
    {
        float so = 0.0f;
        int no = 0;
        const float mid = 0.666f * L.outer;   /* two of three units */
        for (int i = 0; i < n; i++)
        {
            float v = fabsf(sym[i] - L.dc);
            if (v > mid)
            {
                so += v;
                no++;
            }
        }
        if (no >= 16)
            L.outer = so / (float)no;
    }
    if (L.outer < 1e-6f)
        L.outer = 1.0f;
    return L;
}

/** Slice one symbol against the frame levels; returns the C4FM dibit. */
static int sliceSymbol(float y, struct p25Levels L, int pol)
{
    float v = 3.0f * (float)pol * (y - L.dc) / L.outer;
    if (v > 2.0f)
        return 1;   /* +1800 Hz, dibit 01 */
    if (v > 0.0f)
        return 0;   /* +600 Hz, dibit 00 */
    if (v > -2.0f)
        return 2;   /* -600 Hz, dibit 10 */
    return 3;       /* -1800 Hz, dibit 11 */
}

/**
 * Try to decode the frame whose sync starts at ring sample @p start.
 *
 * The frame start comes from the ring grid, which steps in whole symbols, so
 * the sampling instant is anywhere inside one symbol period.  The sync is
 * therefore evaluated at the five interpolated sub-phases that cover that
 * period, then refined over +-0.25 symbol by maximising the DC-free
 * correlation with the pattern, exactly like the prototype's acquire() and
 * decodeFrame().
 *
 * Evaluating only the sample instants (the previous version) lost four frames
 * in five: at a sampling instant 0.4-0.45 symbol off the eye, the matched
 * filter attenuates the outer levels enough for only 16 of the 24 sync symbols
 * to clear the aperture threshold, so the true sync was thrown away by the
 * gate before the refinement could run.
 */
static bool tryFrame(struct p25_rx *rx, long start, struct p25Frame *f)
{
    float bestScore = -2.0f, bestAp = 0.0f;
    int bestErrs = P25_SYNC_MAX_ERRORS + 1, bestPol = 1;
    float bestPh = 0.0f;   /* relative to start, see ringInterp() */
    bool found = false;

    /* Coarse: every sub-phase in one symbol period.  With five samples a
     * symbol and five phases every position is a whole sample, where the
     * Lagrange interpolator returns the sample itself: read it directly.  This
     * runs once per symbol on every symbol of noise, and the interpolation was
     * most of the receiver's time on the ESP32-P4. */
    _Static_assert(P25_SPS == 5.0f && P25_SYNC_PHASES == 5,
                   "coarse search positions must be whole samples");
    for (int p = 0; p < P25_SYNC_PHASES; p++)
    {
        float ph = (float)p * (P25_SPS / P25_SYNC_PHASES);
        float w[P25_SYNC_SYMBOLS];
        for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
            w[i] = ringAt(rx, start + p + i * 5);

        float ap;
        int er, pol;
        float sc = syncScore(rx, w, &ap, &er, &pol);
        if (sc < P25_SYNC_MIN_SCORE || ap < P25_APERTURE_GATE ||
            er > P25_SYNC_MAX_ERRORS)
            continue;

        if (!found || er < bestErrs || (er == bestErrs && sc > bestScore))
        {
            found = true;
            bestScore = sc;
            bestAp = ap;
            bestErrs = er;
            bestPol = pol;
            bestPh = ph;
        }
    }
    if (!found)
        return false;

    /* Fine: the correlation does not distinguish +-0.1 symbol, where the eye
     * is attenuated but every sign is still right. */
    float fine = bestPh;
    float bestCorr = -1.0f;
    for (int s = 0; s < P25_FINE_STEPS; s++)
    {
        float ph = bestPh + (((float)s / (P25_FINE_STEPS - 1)) - 0.5f) *
                            P25_FINE_SPAN * P25_SPS;
        float w[P25_SYNC_SYMBOLS];
        float sum = 0.0f;
        for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
        {
            w[i] = ringInterp(rx, start, ph + i * P25_SPS);
            sum += w[i];
        }
        float c = sum / P25_SYNC_SYMBOLS;
        float corr = 0.0f;
        for (int i = 0; i < P25_SYNC_SYMBOLS; i++)
            corr += (w[i] - c) * (float)(rx->syncPat[i] * bestPol);
        if (corr > bestCorr)
        {
            bestCorr = corr;
            fine = ph;
        }
    }

    for (int k = 0; k < P25_FRAME_SYMBOLS; k++)
        rx->symBuf[k] = ringInterp(rx, start, fine + k * P25_SPS);

    struct p25Levels L = frameLevels(rx->symBuf, P25_FRAME_SYMBOLS);
#ifdef P25_PHY_TRACE
    fprintf(stderr, "[sy] start %ld ph %.2f sc %.2f ap %.2f e %d pol %d\n",
            start, (double)fine, bestScore, bestAp, bestErrs,
            bestPol);
#else
    (void)bestAp;
#endif
    for (int k = 0; k < P25_FRAME_SYMBOLS; k++)
    {
        int d = sliceSymbol(rx->symBuf[k], L, bestPol);
        rx->bits[2 * k] = (uint8_t)((d >> 1) & 1);
        rx->bits[2 * k + 1] = (uint8_t)(d & 1);
    }

    {
        long fi = (long)fine;
        if ((float)fi > fine)
            fi--;
        rx->lastFineAt = start + fi;
    }
    f->symbol = start / 5;
    f->syncErrors = bestErrs;
    f->inverted = (bestPol < 0);
    f->bchErrors = -1;
    f->lcRsErrors = -1;
    if (decodeFrame(rx, f))
        return true;
    rx->st.nidRejects++;
    return false;
}

/* ------------------------------------------------------------------- API */

void p25_phy_init(struct p25_rx *rx)
{
    p25_phy_reset(rx);
}

void p25_phy_reset(struct p25_rx *rx)
{
    p25_rx_frame_cb handler = rx->handler;
    void *user = rx->user;
    void (*free_fn)(void *) = rx->free_fn;
    int16_t *ring = rx->ring;
    void (*ring_free)(void *) = rx->ring_free;

    memset(rx, 0, sizeof(*rx));
    rx->handler = handler;
    rx->user = user;
    rx->free_fn = free_fn;
    rx->ring = ring;
    rx->ring_free = ring_free;
    memset(ring, 0, P25_RING_LEN * sizeof(int16_t));

    p25_sync_symbols(rx->syncPat);
    rx->search = -(long)P25_RING_LEN;
    rx->st.duid = (uint8_t)P25_DUID_UNKNOWN;
}

/**
 * A frame decoded at @p start: resume the search after it.
 *
 * The grid prediction is one frame later than the integer position the frame
 * was found at.  The rescan position comes from the interpolated phase of the
 * sync, one sample past it: any start up to a symbol period before that phase
 * would find this same frame again, and a demodulator that decodes the same
 * frame twice shows two calls for one transmission.
 */
static void frameDecoded(struct p25_rx *rx, long start, bool grid)
{
    rx->search = start + (long)P25_FRAME_SYMBOLS * 5;
    rx->rescan = rx->lastFineAt + 4;
    rx->haveGrid = grid;
    rx->lastFrameAt = rx->ringCount;
}

/**
 * Push one matched-filter output sample: into the ring, and decode the frame
 * that it completes when there is one.
 *
 * One position is tried per decimated sample, moving in whole symbols, so the
 * search costs one correlation per symbol and not one per sample.  After a
 * frame the next one is looked for on the grid it established (frames are
 * contiguous); when that fails, the search restarts from the oldest sample the
 * ring still holds, which is how a frame that starts somewhere else - after a
 * header, after a lost frame, on a late entry - is still found instead of
 * being skipped for ever.
 */
static void push_decimated(struct p25_rx *rx, float mf)
{
    float scaled = mf * P25_RING_SCALE;
    if (scaled > 32767.0f)
        scaled = 32767.0f;
    if (scaled < -32768.0f)
        scaled = -32768.0f;

    rx->ring[(unsigned)rx->ringCount & P25_RING_MASK] = (int16_t)lroundf(scaled);
    rx->ringCount++;

    const long frameSamples = (long)P25_FRAME_SYMBOLS * 5;
    const long oldest = rx->ringCount - P25_RING_LEN + 8;
    const long newest = rx->ringCount - frameSamples - 8;

    if (rx->search < oldest)
        rx->search = oldest;
    if (rx->search > newest)
        return;                 /* the frame at that position is not in yet */

    struct p25Frame f;
    memset(&f, 0, sizeof(f));

    /* On the grid the last frame established: a few samples either side. */
    if (rx->haveGrid)
    {
        long from = rx->search - P25_GRID_SAMPLES;
        long to = rx->search + P25_GRID_SAMPLES;
        if (from < oldest)
            from = oldest;
        if (to > newest)
            to = newest;
        for (long pos = from; pos <= to; pos++)
        {
            memset(&f, 0, sizeof(f));
            if (tryFrame(rx, pos, &f))
            {
                frameDecoded(rx, pos, true);
                return;
            }
        }
        /* Frame missing or somewhere else: scan again from just after the frame
         * that was decoded, never from before it (that would decode the same
         * frame for ever), but not from the grid either (a truncated header
         * before a call starts the next frame early). */
        rx->haveGrid = false;
        rx->search = rx->rescan;
        if (rx->search < oldest)
            rx->search = oldest;
        return;
    }

    if (tryFrame(rx, rx->search, &f))
    {
        frameDecoded(rx, rx->search, true);
        return;
    }

    /* Not here: move on by one symbol and wait for the samples to catch up. */
    rx->search += 5;
}

/**
 * One input sample through the matched filter at 48 kHz, over the history ring.
 *
 * The history is written twice (Tk95 style): inHist[pos] and inHist[pos + TAPS]
 * get the same sample, so the taps are read forward from pos with no wrap-around
 * test in the loop.  With the wrap tests the kernel cost 20 instructions per tap
 * pair and 33 M instructions per second of audio in QEMU, a third of the
 * demodulator.
 */
static void matched_filter(struct p25_rx *rx, float x)
{
    rx->inHist[rx->inPos] = x;
    rx->inHist[rx->inPos + P25_MF_TAPS] = x;
    /* Only every P25_DECIM-th output is used: skip the others. */
    if (rx->decim + 1 < P25_DECIM)
    {
        rx->decim++;
        rx->inPos = (rx->inPos + 1) % P25_MF_TAPS;
        return;
    }
    const float *h = &rx->inHist[rx->inPos];
    float acc0 = 0.0f, acc1 = 0.0f;
    for (int t = 0; t < P25_MF_TAPS - 1; t += 2)
    {
        acc0 += p25_rrc[t] * h[t];
        acc1 += p25_rrc[t + 1] * h[t + 1];
    }
    acc0 += p25_rrc[P25_MF_TAPS - 1] * h[P25_MF_TAPS - 1];
    rx->inPos = (rx->inPos + 1) % P25_MF_TAPS;

    if (++rx->decim < P25_DECIM)
        return;
    rx->decim = 0;
    push_decimated(rx, acc0 + acc1);
}

void p25_phy_push_s16(struct p25_rx *rx, const int16_t *samples, size_t count)
{
    for (size_t i = 0; i < count; i++)
        matched_filter(rx, (float)samples[i]);
}

void p25_phy_push_f32(struct p25_rx *rx, const float *samples, size_t count)
{
    for (size_t i = 0; i < count; i++)
        matched_filter(rx, samples[i] * 32768.0f);
}
