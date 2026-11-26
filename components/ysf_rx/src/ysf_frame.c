/*
 * ysf_frame.c - System Fusion frame layer: FICH, data channel, voice slots.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Port of openrtx/src/protocols/YSF/YsfFrame.c (branch c62/mega).  The logic,
 * the constants and the comments are OpenRTX's.  The differences are the ones
 * the component needs to be self-contained:
 *
 *   - the decoded snapshots, the call/text state and the Viterbi survivor
 *     history are members of struct ysf_frame_layer instead of file statics in
 *     a separately mapped PSRAM section (ysf_mem.h);
 *   - the Golay(24,12) decoder is local instead of the one in lib/dmr_vocoder.
 *     Same code, same generator (0xC75), same return value: the number of
 *     corrected bits, or -1 when the word is outside the three-bit radius.
 *     It computes the syndrome of each single-bit pattern instead of carrying
 *     the 4 KiB syndrome table; 23 entries are built per call and only when a
 *     word is actually in error;
 *   - each decode also reports how many data blocks and text messages the
 *     frame produced, so the public status can count them without watching
 *     the 16-bit UI counters wrap.
 *
 * Verified against the sigidwiki System Fusion recording (callsigns and text
 * fields decode) and against synthetic frames in host/test_rx.c.
 */

#include "ysf_frame.h"

#include <string.h>

#include "ysf_golay.h"
#include "ysf_mem.h"

/** Bits of the FICH, as transmitted. */
#define FICH_BITS 200
/** Bits of the FICH after the convolutional decoder. */
#define FICH_INFO_BITS 48

#define PN95_SEED 0x1C9

#define FICH_MAX_METRIC 24

/* ------------------------------------------------------------------ */
/* Helpers                                                            */
/* ------------------------------------------------------------------ */

/** Expand dibits to bits, MSB first, the order they go on the air in. */
static void dibits_to_bits(const uint8_t *dibits, int count, uint8_t *bits)
{
    for (int i = 0; i < count; i++)
    {
        bits[2 * i] = (uint8_t)((dibits[i] >> 1) & 1);
        bits[2 * i + 1] = (uint8_t)(dibits[i] & 1);
    }
}

/**
 * Undo the block interleaver: it was written row by row into a
 * rows x cols matrix and read column by column.
 */
static void deinterleave(const uint8_t *in, int rows, int cols, uint8_t *outb)
{
    for (int i = 0; i < rows; i++)
        for (int j = 0; j < cols; j++)
            outb[j + i * cols] = in[i + j * rows];
}

/**
 * CRC-16 as System Fusion defines it: polynomial 0x1021, registers start at
 * zero, the result is inverted.  Checking a message that carries its own CRC
 * therefore gives zero.
 */
static uint16_t crc16(const uint8_t *bits, int len)
{
    uint32_t crc = 0;

    for (int i = 0; i < len; i++)
    {
        crc = ((crc << 1) | (bits[i] & 1u)) & 0x1FFFFu;
        if (crc & 0x10000u)
            crc = (crc & 0xFFFFu) ^ 0x1021u;
    }

    return (uint16_t)((crc ^ 0xFFFFu) & 0xFFFFu);
}

/** PN(9,5) whitening: 9-bit LFSR, S0 ^ S4 feedback, output S0. */
static uint8_t pn95_bit(uint16_t *reg)
{
    uint8_t bit = (uint8_t)(*reg & 1u);
    uint8_t feedback = (uint8_t)(((*reg >> 4) ^ *reg) & 1u);

    *reg = (uint16_t)((*reg >> 1) | ((uint16_t)feedback << 8));

    return bit;
}

/** De-whiten n bits in place (the sequence is its own inverse). */
static void dewhiten(uint8_t *bits, int n)
{
    uint16_t reg = PN95_SEED;

    for (int i = 0; i < n; i++)
        bits[i] ^= pn95_bit(&reg);
}

/* ------------------------------------------------------------------ */
/* Convolutional code: rate 1/2, K = 5, generators 0o31 / 0o27         */
/* ------------------------------------------------------------------ */

/*
 * The register is shifted as reg = (reg << 1) | bit and the two output bits
 * are the parities of reg & 0x19 and reg & 0x17, which is the form every
 * working System Fusion implementation uses (op25, MMDVM, dsd-fme).  Encoding
 * is terminated with four zero bits, so the trellis starts and ends at state
 * zero.
 */

/** Parity of a 5-bit window, as a 32-entry table. */
static const uint8_t parity32[32] = { 0, 1, 1, 0, 1, 0, 0, 1, 1, 0, 0,
                                      1, 0, 1, 1, 0, 1, 0, 0, 1, 0, 1,
                                      1, 0, 0, 1, 1, 0, 1, 0, 0, 1 };

#define TRELLIS_STATES 16

/**
 * Hard-decision Viterbi.  Returns the number of differing bits along the
 * winning path (0 on a clean frame) and writes `steps` information bits.
 */
static int viterbi(struct ysf_frame_layer *fl, const uint8_t *bits, int steps,
                   uint8_t *decoded)
{
    uint16_t metric[TRELLIS_STATES];
    uint16_t next[TRELLIS_STATES];
    const uint16_t inf = 0x3FFF;

    for (int s = 0; s < TRELLIS_STATES; s++)
        metric[s] = inf;
    metric[0] = 0;

    for (int t = 0; t < steps; t++)
    {
        uint8_t r0 = bits[2 * t];
        uint8_t r1 = bits[2 * t + 1];

        for (int s = 0; s < TRELLIS_STATES; s++)
            next[s] = inf;

        for (int s = 0; s < TRELLIS_STATES; s++)
        {
            if (metric[s] >= inf)
                continue;

            for (int b = 0; b < 2; b++)
            {
                uint8_t reg = (uint8_t)(((s << 1) | b) & 0x1F);
                uint8_t o0 = parity32[reg & 0x19];
                uint8_t o1 = parity32[reg & 0x17];
                uint8_t ns = (uint8_t)(reg & 0x0F);
                uint16_t m = (uint16_t)(metric[s] + (o0 != r0) + (o1 != r1));

                if (m < next[ns])
                {
                    next[ns] = m;
                    fl->trellisHist[t][ns] = (uint8_t)((s << 1) | b);
                }
            }
        }

        memcpy(metric, next, sizeof(metric));
    }

    int best = 0;
    for (int s = 1; s < TRELLIS_STATES; s++)
        if (metric[s] < metric[best])
            best = s;

    int state = best;
    for (int t = steps - 1; t >= 0; t--)
    {
        uint8_t v = fl->trellisHist[t][state];
        decoded[t] = (uint8_t)(v & 1u);
        state = v >> 1;
    }

    return metric[best];
}

/* ------------------------------------------------------------------ */
/* FICH                                                               */
/* ------------------------------------------------------------------ */

/** Bit field of the FICH information, most significant first. */
struct ysfFich {
    uint8_t fi, cs, cm, bn, bt, fn, ft, rsv, dev, mr, vp, dt, st, sc;
    uint8_t golayErrors;
    uint8_t metric;
};

static uint32_t field(const uint8_t *bits, int offset, int length)
{
    uint32_t v = 0;

    for (int i = 0; i < length; i++)
        v = (v << 1) | (bits[offset + i] & 1u);

    return v;
}

static bool fich_decode(struct ysf_frame_layer *fl, const uint8_t *dibits,
                        struct ysfFich *fich)
{
    uint8_t inter[100];
    uint8_t bits[FICH_BITS];
    uint8_t decoded[100];
    uint8_t info[FICH_INFO_BITS];
    int errors = 0;

    /* 100 dibits, interleaved as 20 rows of 5 */
    deinterleave(dibits, 20, 5, inter);
    dibits_to_bits(inter, 100, bits);

    int metric = viterbi(fl, bits, 100, decoded);

    fich->metric = (uint8_t)metric;

    if (metric > FICH_MAX_METRIC)
        return false;

    for (int g = 0; g < 4; g++)
    {
        uint32_t w = 0;
        uint16_t data = 0;

        for (int i = 0; i < 24; i++)
            w = (w << 1) | (decoded[g * 24 + i] & 1u);

        int n = ysf_golay24_correct(w, &data);
        if (n < 0)
            return false;

        errors += n;
        fich->golayErrors = (uint8_t)errors;
        for (int i = 0; i < 12; i++)
            info[g * 12 + i] = (uint8_t)((data >> (11 - i)) & 1u);
    }

    if (crc16(info, FICH_INFO_BITS) != 0)
        return false;

    fich->fi = (uint8_t)field(info, 0, 2);
    fich->cs = (uint8_t)field(info, 2, 2);
    fich->cm = (uint8_t)field(info, 4, 2);
    fich->bn = (uint8_t)field(info, 6, 2);
    fich->bt = (uint8_t)field(info, 8, 2);
    fich->fn = (uint8_t)field(info, 10, 3);
    fich->ft = (uint8_t)field(info, 13, 3);
    fich->rsv = (uint8_t)field(info, 16, 1);
    fich->dev = (uint8_t)field(info, 17, 1);
    fich->mr = (uint8_t)field(info, 18, 3);
    fich->vp = (uint8_t)field(info, 21, 1);
    fich->dt = (uint8_t)field(info, 22, 2);
    /* The squelch flag is inverted: clear means "a DG-ID follows" */
    fich->st = (uint8_t)field(info, 24, 1);
    fich->sc = (uint8_t)field(info, 25, 7);
    fich->golayErrors = (uint8_t)errors;

    return true;
}

/* ------------------------------------------------------------------ */
/* Data channel                                                       */
/* ------------------------------------------------------------------ */

/**
 * Copy a callsign field out of the decoded bytes, dropping what is not
 * printable and the trailing padding.
 */
static void copy_field(char *dst, const uint8_t *src, int len)
{
    int n = (len > YSF_CALLSIGN_LEN) ? YSF_CALLSIGN_LEN : len;

    for (int i = 0; i < n; i++)
    {
        uint8_t c = src[i];

        dst[i] = ((c >= 0x20) && (c < 0x7F)) ? (char)c : ' ';
    }

    /* Trim the right, System Fusion pads with spaces */
    int last = n - 1;
    while ((last >= 0) && (dst[last] == ' '))
        last--;
    dst[last + 1] = '\0';
}

/**
 * Pack information bits into bytes.  The data channel carries characters, and
 * the Viterbi output is one bit per byte.
 */
static void bits_to_bytes(const uint8_t *bits, int nbits, uint8_t *out)
{
    memset(out, 0, (size_t)((nbits + 7) / 8));

    for (int i = 0; i < nbits; i++)
        out[i >> 3] = (uint8_t)((out[i >> 3] << 1) | (bits[i] & 1u));
}

/**
 * Decode one data channel block: de-whiten, de-interleave, Viterbi, CRC.  The
 * whitening covers the information bits before the CRC, so the CRC settles it
 * and only then are the bits de-whitened for their content.
 *
 * @param dibits: 100 dibits (200-bit block) or 180 dibits (360-bit block)
 * @return the number of information bits, or 0 if the block is bad
 */
static int dch_decode(struct ysf_frame_layer *fl, const uint8_t *dibits,
                      int blockSteps, int rows, int cols, uint8_t *info)
{
    uint8_t inter[400];
    uint8_t bits[400];
    uint8_t decoded[YSF_TRELLIS_MAX_STEPS];
    int nbits = blockSteps * 2;

    if ((nbits > (int)sizeof(inter)) || (rows * cols != nbits / 2))
        return 0;

    deinterleave(dibits, rows, cols, inter);
    dibits_to_bits(inter, blockSteps, bits);

    viterbi(fl, bits, blockSteps, decoded);

    int dataBits = blockSteps - 4 - 16; /* tail, then CRC */

    if (dataBits <= 0)
        return 0;
    if (crc16(decoded, (int)(blockSteps - 4)) != 0)
        return 0;

    memcpy(info, decoded, (size_t)dataBits);
    dewhiten(info, dataBits);

    return dataBits;
}

/* ------------------------------------------------------------------ */
/* Text messages                                                      */
/* ------------------------------------------------------------------ */

static void text_reset(struct ysf_frame_layer *fl)
{
    memset(&fl->text, 0, sizeof(fl->text));
    fl->text.expected = 0xFF;
}

/**
 * Add one block of message text.  A message is carried in the data channel
 * with bn = 2, one field per frame: fn is its index, ft the index of the last
 * one.  Fields are 20 characters wide in V/D mode 1 and 10 in V/D mode 2.
 */
static void text_block(struct ysf_frame_layer *fl, const uint8_t *info,
                       int length)
{
    struct ysfText *text = &fl->text;

    /* A new message starts whenever the sequence restarts or the last one
     * was already delivered */
    if ((fl->call.fn == 0) || text->complete)
    {
        memset(text->text, 0, sizeof(text->text));
        text->length = 0;
        text->received = 0;
        text->complete = false;
        text->expected = fl->call.ft;
    }

    for (int i = 0; i < length; i++)
    {
        uint8_t c = info[i];

        if (text->length >= YSF_RX_TEXT_MAX)
            break;
        text->text[text->length++] = ((c >= 0x20) && (c < 0x7F)) ? (char)c : ' ';
    }

    text->received++;

    if (fl->call.fn == fl->call.ft)
    {
        while ((text->length > 0) && (text->text[text->length - 1] == ' '))
            text->length--;
        text->text[text->length] = '\0';

        if (text->length > 0)
        {
            text->complete = true;
            text->messages++;
            fl->out.textChanged = true;
            fl->out.textMessages++;
        }
    }
}

/* ------------------------------------------------------------------ */
/* Voice                                                              */
/* ------------------------------------------------------------------ */

/** 72-bit AMBE+2 channel frame: the bits go to the vocoder as they are. */
static void voice72(const uint8_t *dibits, struct ysfVoiceSlot *slot)
{
    uint8_t bits[YSF_RX_VOICE_MAX_BITS];

    dibits_to_bits(dibits, YSF_RX_VOICE_MAX_BITS / 2, bits);
    slot->nbits = YSF_RX_VOICE_MAX_BITS;
    memcpy(slot->bits, bits, YSF_RX_VOICE_MAX_BITS);
}

/**
 * V/D mode 2 voice: 52 dibits, interleaved 26 x 4, whitened, then 27 bits sent
 * three times each and 22 bits sent once, plus one fixed bit that is checked.
 *
 * @return false if the fixed bit is set, which means the slot is corrupt
 */
static bool voice49(const uint8_t *dibits, struct ysfVoiceSlot *slot)
{
    uint8_t bits[104];
    uint8_t ordered[104];

    dibits_to_bits(dibits, 52, bits);

    /* air index t holds data index (t / 4) + (t % 4) * 26 */
    for (int t = 0; t < 104; t++)
        ordered[(t / 4) + (t % 4) * 26] = bits[t];

    dewhiten(ordered, 104);

    if (ordered[103] != 0)
        return false;

    slot->nbits = 49;

    for (int j = 0; j < 27; j++)
    {
        uint8_t votes = (uint8_t)((ordered[3 * j] << 2)
                                  | (ordered[3 * j + 1] << 1)
                                  | ordered[3 * j + 2]);
        /* majority of three: 000->0, 001->0, 010->0, 011->1,
         * 100->0, 101->1, 110->1, 111->1 */
        static const uint8_t majority[8] = { 0, 0, 0, 1, 0, 1, 1, 1 };

        slot->bits[j] = majority[votes & 7];
    }

    for (int j = 0; j < 22; j++)
        slot->bits[27 + j] = ordered[81 + j];

    return true;
}

/* ------------------------------------------------------------------ */
/* Frame                                                              */
/* ------------------------------------------------------------------ */

void ysf_frame_reset(struct ysf_frame_layer *fl)
{
    memset(&fl->out, 0, sizeof(fl->out));
    memset(&fl->call, 0, sizeof(fl->call));
    memset(fl->trellisHist, 0, sizeof(fl->trellisHist));
    text_reset(fl);
}

const struct ysfCallInfo *ysf_frame_call(const struct ysf_frame_layer *fl)
{
    return &fl->call;
}

const struct ysfText *ysf_frame_text(const struct ysf_frame_layer *fl)
{
    return &fl->text;
}

/**
 * Hand the snapshot out with the call information in it.
 *
 * The frame's own fields live in `call` (which the UI reads between frames);
 * the structure a decode returns carries a copy.
 */
static const struct ysfDecoded *snapshot(struct ysf_frame_layer *fl)
{
    fl->out.call = fl->call;

    return &fl->out;
}

/** Translate the internal header to the public one. */
static void fich_export(const struct ysfFich *src, ysf_fich_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    dst->valid = 1;
    dst->fi = src->fi;
    dst->cs = src->cs;
    dst->cm = src->cm;
    dst->bn = src->bn;
    dst->bt = src->bt;
    dst->fn = src->fn;
    dst->ft = src->ft;
    dst->reserved = src->rsv;
    dst->narrow = src->dev;
    dst->mr = src->mr;
    dst->voip = src->vp;
    dst->dt = src->dt;
    dst->sql_disabled = src->st;
    dst->dgid = src->sc;
    dst->dgid_valid = (uint8_t)((src->st == 0) && (src->sc <= 99));
    dst->golay_errors = src->golayErrors;
    dst->viterbi_metric = src->metric;
}

const struct ysfDecoded *ysf_frame_decode(struct ysf_frame_layer *fl,
                                          const struct ysf_phy_frame *frame,
                                          ysf_fich_t *fich)
{
    struct ysfFich f;

    fl->out.voiceCount = 0;
    fl->out.textChanged = false;
    fl->out.fichOk = false;
    fl->out.dataBlocks = 0;
    fl->out.textMessages = 0;
    fl->out.unsupported = 0;

    if (fich != NULL)
        memset(fich, 0, sizeof(*fich));
    if (frame == NULL)
        return NULL;

    memset(&f, 0, sizeof(f));

    if (!fich_decode(fl, &frame->dibits[YSF_RX_SYNC_SYMBOLS], &f))
    {
        /* Keep the diagnostics: a caller can tell a Golay failure from a
         * Viterbi metric over the gate. */
        if (fich != NULL)
        {
            fich->viterbi_metric = f.metric;
            fich->golay_errors = f.golayErrors;
        }

        fl->call.badFich++;
        /*
         * A frame whose FICH did not verify still carries voice, and the
         * previous frame's layout is the best guess for it, but the frame
         * does not update what the transmission says.
         */
        return snapshot(fl);
    }

    if (fich != NULL)
        fich_export(&f, fich);

    fl->out.fichOk = true;
    fl->call.frames++;
    fl->call.fi = f.fi;
    fl->call.cm = f.cm;
    fl->call.bn = f.bn;
    fl->call.bt = f.bt;
    fl->call.fn = f.fn;
    fl->call.ft = f.ft;
    fl->call.dt = f.dt;
    fl->call.dgidValid = (uint8_t)((f.st == 0) && (f.sc <= 99));
    fl->call.dgid = f.sc;

    /* A header opens the transmission: start from a clean state */
    if (f.fi == 0)
    {
        memset(fl->call.dest, 0, sizeof(fl->call.dest));
        memset(fl->call.source, 0, sizeof(fl->call.source));
        memset(fl->call.uplink, 0, sizeof(fl->call.uplink));
        memset(fl->call.downlink, 0, sizeof(fl->call.downlink));
        text_reset(fl);
    }

    const uint8_t *payload = &frame->dibits[YSF_RX_SYNC_SYMBOLS + 100];

    if ((f.fi == 0) || (f.fi == 2) || (f.dt == 1))
    {
        /*
         * Header, terminator and full-rate data: ten 36-dibit blocks, which
         * are two 180-dibit data channel blocks taken alternately.
         */
        uint8_t block[180];
        uint8_t info[192];

        for (int b = 0; b < 2; b++)
        {
            for (int i = 0; i < 5; i++)
                memcpy(&block[i * 36], &payload[(i * 2 + b) * 36], 36);

            int n = dch_decode(fl, block, 180, 20, 9, info);
            if (n == 160)
            {
                uint8_t bytes[20];

                fl->call.dataBlocks++;
                fl->out.dataBlocks++;
                bits_to_bytes(info, 160, bytes);

                if (b == 0)
                {
                    copy_field(fl->call.dest, bytes, 10);
                    copy_field(fl->call.source, &bytes[10], 10);
                }
                else
                {
                    copy_field(fl->call.downlink, bytes, 10);
                    copy_field(fl->call.uplink, &bytes[10], 10);
                }
            }
        }

        return snapshot(fl);
    }

    if (f.dt == 3)
    {
        /* Voice FR: full-rate voice, 144 bits per slot, not AMBE+2 2450 */
        fl->call.unsupported += YSF_RX_VOICE_SLOTS;
        fl->out.unsupported = YSF_RX_VOICE_SLOTS;
        return snapshot(fl);
    }

    if (f.dt == 0)
    {
        /* V/D mode 1: five pairs of 36-dibit CSD and voice */
        uint8_t csd[180];
        uint8_t info[192];

        for (int i = 0; i < YSF_RX_VOICE_SLOTS; i++)
        {
            memcpy(&csd[i * 36], &payload[i * 72], 36);
            voice72(&payload[i * 72 + 36], &fl->out.voice[i]);
        }

        fl->out.voiceCount = YSF_RX_VOICE_SLOTS;
        fl->call.voices += YSF_RX_VOICE_SLOTS;

        int n = dch_decode(fl, csd, 180, 20, 9, info);
        if (n == 160)
        {
            uint8_t bytes[20];

            fl->call.dataBlocks++;
            fl->out.dataBlocks++;
            bits_to_bytes(info, 160, bytes);

            if (f.bn == 2)
            {
                text_block(fl, bytes, 20);
            }
            else if (f.bn == 0)
            {
                copy_field(fl->call.dest, bytes, 10);
                copy_field(fl->call.source, &bytes[10], 10);
            }
            else if (f.bn == 1)
            {
                copy_field(fl->call.uplink, bytes, 10);
                copy_field(fl->call.downlink, &bytes[10], 10);
            }
        }

        return snapshot(fl);
    }

    if (f.dt == 2)
    {
        /* V/D mode 2: five pairs of 20-dibit DCH and 52-dibit voice */
        uint8_t dch[100];
        uint8_t info[96];

        for (int i = 0; i < YSF_RX_VOICE_SLOTS; i++)
        {
            memcpy(&dch[i * 20], &payload[i * 72], 20);

            if (voice49(&payload[i * 72 + 20], &fl->out.voice[fl->out.voiceCount]))
            {
                fl->out.voiceCount++;
                fl->call.voices++;
            }
        }

        int n = dch_decode(fl, dch, 100, 20, 5, info);
        if (n == 80)
        {
            uint8_t bytes[10];

            fl->call.dataBlocks++;
            fl->out.dataBlocks++;
            bits_to_bytes(info, 80, bytes);

            if (f.bn == 2)
            {
                text_block(fl, bytes, 10);
            }
            else
            {
                /* The data channel cycles its fields with the frame number */
                switch (f.fn)
                {
                    case 0:
                        copy_field(fl->call.dest, bytes, 10);
                        break;
                    case 1:
                        copy_field(fl->call.source, bytes, 10);
                        break;
                    case 2:
                        copy_field(fl->call.uplink, bytes, 10);
                        break;
                    case 3:
                        copy_field(fl->call.downlink, bytes, 10);
                        break;
                    default:
                        break;
                }
            }
        }

        return snapshot(fl);
    }

    return snapshot(fl);
}
