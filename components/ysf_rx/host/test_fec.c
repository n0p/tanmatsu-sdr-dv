/*
 * test_fec.c - unit tests for the frame layer and its FEC, without a modem.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The Golay decoder is exercised exhaustively (every codeword, every single
 * bit, all four-bit patterns of one word); the CRC against a textbook
 * bit-by-bit reference; the FICH, the data channel and the voice slots
 * through ysf_frame_decode() with frames built by the independent encoder in
 * ysf_gen.c.
 */

#include <stdio.h>
#include <string.h>

#include "ysf_frame.h"
#include "ysf_gen.h"
#include "ysf_golay.h"
#include "ysf_rx.h"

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

/* ------------------------------------------------------------------ */

static void test_golay(void)
{
    unsigned errors = 0;
    uint16_t data = 0;

    for (uint32_t m = 0; m < 4096; m++)
    {
        uint32_t w = ysf_gen_golay24(m);
        int n = ysf_golay24_correct(w, &data);

        if ((n != 0) || (data != m))
            errors++;

        /* Every single-bit error in every codeword */
        for (int b = 0; b < 24; b++)
        {
            n = ysf_golay24_correct(w ^ (1u << b), &data);

            if ((n != 1) || (data != m))
                errors++;
        }
    }

    CHECK(errors == 0, "Golay: all 4096 codewords and 24 single-bit errors");
    printf("  golay: 4096 codewords, %u single-bit errors, %u mismatches\n",
           4096u * 24u, errors);

    /* Weight 2 and 3 patterns on a sample of messages */
    errors = 0;
    for (uint32_t m = 0; m < 4096; m += 137)
    {
        uint32_t w = ysf_gen_golay24(m);

        for (int a = 0; a < 24; a++)
        {
            for (int b = a + 1; b < 24; b++)
            {
                if (ysf_golay24_correct(w ^ (1u << a) ^ (1u << b), &data) != 2 ||
                    data != m)
                    errors++;

                int c = (b + 1) % 24;

                if (c == a || c == b)
                    continue;

                if (ysf_golay24_correct(w ^ (1u << a) ^ (1u << b) ^ (1u << c),
                                        &data) != 3 ||
                    data != m)
                    errors++;
            }
        }
    }

    CHECK(errors == 0, "Golay: weight-2/3 patterns on a message sample");
    printf("  golay: weight-2/3 sample done, %u mismatches\n", errors);

    /* Four-bit errors are outside the correction radius of the extended code:
     * d = 8, so no other codeword is within three bits. */
    errors = 0;
    for (int a = 0; a < 24; a++)
        for (int b = a + 1; b < 24; b++)
            for (int c = b + 1; c < 24; c++)
                for (int d = c + 1; d < 24; d++)
                {
                    uint32_t w = ysf_gen_golay24(0x5A5u) ^ (1u << a) ^
                                 (1u << b) ^ (1u << c) ^ (1u << d);

                    if (ysf_golay24_correct(w, &data) != -1)
                        errors++;
                }

    CHECK(errors == 0, "Golay: every four-bit error of one word is rejected");
    printf("  golay: 10626 four-bit patterns, %u wrongly accepted\n", errors);
}

/** Textbook CRC-16, bit by bit, to cross-check the table-free SD version. */
static uint16_t crc_reference(const uint8_t *bits, int len)
{
    uint16_t crc = 0;

    for (int i = 0; i < len; i++)
    {
        uint16_t top = (uint16_t)(crc & 0x8000u);

        crc = (uint16_t)(crc << 1);

        if (bits[i] != 0)
            crc |= 1u;
        if (top != 0)
            crc ^= 0x1021u;
    }

    return (uint16_t)(crc ^ 0xFFFFu);
}

static void test_crc(void)
{
    uint8_t bits[64];
    uint32_t s = 0x12345678u;
    int mismatch = 0;
    int nonzero = 0;

    for (int round = 0; round < 200; round++)
    {
        for (int i = 0; i < 48; i++)
        {
            s = s * 1664525u + 1013904223u;
            bits[i] = (uint8_t)((s >> 17) & 1u);
        }
        for (int i = 48; i < 64; i++)
            bits[i] = 0;

        uint16_t a = ysf_gen_crc16(bits, 64);
        uint16_t b = crc_reference(bits, 64);

        if (a != b)
            mismatch++;

        for (int i = 0; i < 16; i++)
            bits[48 + i] = (uint8_t)((a >> (15 - i)) & 1u);

        if (ysf_gen_crc16(bits, 64) != 0)
            nonzero++;
    }

    CHECK(mismatch == 0, "CRC: matches the textbook reference");
    CHECK(nonzero == 0, "CRC: message plus its CRC checks to zero");
    printf("  crc: 200 messages, %d mismatches, %d non-zero checks\n",
           mismatch, nonzero);
}

static void test_conv_and_interleave(void)
{
    uint8_t bits[16];
    uint8_t dibits[16];
    static const uint8_t impulse[6] = { 3, 1, 1, 2, 3, 0 };

    memset(bits, 0, sizeof(bits));
    bits[0] = 1;
    ysf_gen_conv(bits, 6, dibits);

    CHECK(memcmp(dibits, impulse, sizeof(impulse)) == 0,
          "conv: impulse response is the K=5 0o31/0o27 pair");

    for (int rows = 20; rows <= 20; rows += 9)
    {
        (void)rows;
    }

    /* Both block shapes: 20x5 (FICH, V/D 2 DCH) and 20x9 (V/D 1, full rate) */
    for (int pass = 0; pass < 2; pass++)
    {
        int rows = 20;
        int cols = (pass == 0) ? 5 : 9;
        int n = rows * cols;
        uint8_t in[200];
        uint8_t tx[200];
        uint8_t rx[200];

        for (int i = 0; i < n; i++)
            in[i] = (uint8_t)(i & 1);

        ysf_gen_interleave(in, rows, cols, tx);

        for (int i = 0; i < rows; i++)
            for (int j = 0; j < cols; j++)
                rx[j + i * cols] = tx[i + j * rows];

        CHECK(memcmp(in, rx, (size_t)n) == 0, "interleave: round trip");
    }

    printf("  conv: impulse ok; interleave: 20x5 and 20x9 round trip\n");
}

/** Decode one generated frame without a modem. */
static const struct ysfDecoded *decode_frame(struct ysf_frame_layer *fl,
                                             const struct ysf_gen_frame *f,
                                             ysf_fich_t *fich)
{
    struct ysf_phy_frame phy;

    memset(&phy, 0, sizeof(phy));
    memcpy(phy.dibits, f->dibits, sizeof(phy.dibits));

    return ysf_frame_decode(fl, &phy, fich);
}

static void test_fich(void)
{
    struct ysf_frame_layer fl;
    struct ysf_gen_frame f;
    struct ysf_gen_fich fich;
    uint8_t payload[450];
    ysf_fich_t got;

    memset(payload, 0, sizeof(payload));
    memset(&fich, 0, sizeof(fich));
    fich.fi = 1;
    fich.cs = 2;
    fich.cm = 3;
    fich.bn = 2;
    fich.bt = 1;
    fich.fn = 5;
    fich.ft = 6;
    fich.reserved = 0;
    fich.narrow = 1;
    fich.mr = 5;
    fich.voip = 1;
    fich.dt = 2;
    fich.st = 0;
    fich.sc = 42;

    ysf_gen_build(&f, &fich, payload);
    ysf_frame_reset(&fl);

    const struct ysfDecoded *d = decode_frame(&fl, &f, &got);

    CHECK(got.valid == 1, "FICH: clean frame is valid");
    CHECK(got.fi == 1 && got.cs == 2 && got.cm == 3, "FICH: fi/cs/cm");
    CHECK(got.bn == 2 && got.bt == 1 && got.fn == 5 && got.ft == 6,
          "FICH: bn/bt/fn/ft");
    CHECK(got.reserved == 0 && got.narrow == 1, "FICH: reserved and Dev bit");
    CHECK(got.mr == 5 && got.voip == 1 && got.dt == 2, "FICH: mr/voip/dt");
    CHECK(got.sql_disabled == 0 && got.dgid == 42 && got.dgid_valid == 1,
          "FICH: squelch code");
    CHECK(got.golay_errors == 0 && got.viterbi_metric == 0,
          "FICH: clean frame needs no corrections");
    CHECK(d->fichOk, "FICH: layer reports the header");

    /* One corrupted dibit must be corrected by the convolutional code */
    f.dibits[YSF_RX_SYNC_SYMBOLS] ^= 1;
    d = decode_frame(&fl, &f, &got);
    CHECK(got.valid == 1, "FICH: one bad dibit still decodes");
    CHECK(got.bn == 2 && got.dgid == 42, "FICH: fields survive one bad dibit");
    CHECK(got.viterbi_metric > 0, "FICH: the metric sees the bad dibit");
    f.dibits[YSF_RX_SYNC_SYMBOLS] ^= 1;

    /* Heavy damage: every other dibit of the header is destroyed */
    for (int i = 0; i < 100; i += 2)
        f.dibits[YSF_RX_SYNC_SYMBOLS + i] ^= 2;

    d = decode_frame(&fl, &f, &got);
    CHECK(got.valid == 0, "FICH: heavy damage is rejected");
    CHECK(!d->fichOk, "FICH: layer says the header is bad");
    CHECK(fl.call.badFich == 1, "FICH: bad header counted");

    printf("  fich: clean, one-dibit and heavy-damage cases\n");
}

static void test_dch_and_voice(void)
{
    struct ysf_frame_layer fl;
    struct ysf_gen_frame f;
    struct ysf_gen_fich fich;
    uint8_t payload[450];
    uint8_t blocks[2][20];
    uint8_t voice[5][49];
    ysf_fich_t got;

    memset(&fich, 0, sizeof(fich));
    fich.fi = 1;
    fich.cs = 2;
    fich.mr = 1;
    fich.voip = 1;
    fich.dt = 1;
    fich.st = 1;

    memset(blocks, ' ', sizeof(blocks));
    memcpy(blocks[0], "DEST123   ", 10);
    memcpy(blocks[0] + 10, "SOURCE456 ", 10);
    memcpy(blocks[1], "DOWNLINK0 ", 10);
    memcpy(blocks[1] + 10, "UPLINK789 ", 10);

    ysf_gen_dt1_payload(payload, blocks);
    ysf_gen_build(&f, &fich, payload);
    ysf_frame_reset(&fl);

    const struct ysfDecoded *d = decode_frame(&fl, &f, &got);

    CHECK(d->fichOk && d->dataBlocks == 2, "DCH: two full-rate blocks decode");
    CHECK(strcmp(fl.call.dest, "DEST123") == 0, "DCH: destination callsign");
    CHECK(strcmp(fl.call.source, "SOURCE456") == 0, "DCH: source callsign");
    CHECK(strcmp(fl.call.uplink, "UPLINK789") == 0, "DCH: uplink callsign");
    CHECK(strcmp(fl.call.downlink, "DOWNLINK0") == 0, "DCH: downlink callsign");

    /* V/D mode 2: one DCH block plus five voice slots */
    fich.dt = 2;
    fich.bn = 0;
    fich.fn = 0;

    for (int s = 0; s < 5; s++)
        for (int b = 0; b < 49; b++)
            voice[s][b] = (uint8_t)((s + b) & 1);

    uint8_t dch[10] = { 'T', 'E', 'X', 'T', '0', '1', '2', '3', '4', '5' };

    ysf_gen_vd2_payload(payload, dch, (const uint8_t (*)[49])voice);
    ysf_gen_build(&f, &fich, payload);
    ysf_frame_reset(&fl);

    d = decode_frame(&fl, &f, &got);

    CHECK(d->voiceCount == 5, "V/D 2: five voice slots survive the 3x vote");
    CHECK(d->voice[0].nbits == 49, "V/D 2: slot length is 49 bits");
    for (int b = 0; b < 49; b++)
        CHECK(d->voice[0].bits[b] == voice[0][b], "V/D 2: voice bits");

    /* V/D mode 1: five CSD/voice pairs, 72-bit voice */
    fich.dt = 0;
    fich.bn = 0;
    fich.fn = 0;

    uint8_t csd[20];
    uint8_t voice72[5][72];

    memset(csd, ' ', sizeof(csd));
    memcpy(csd, "CSD-DEST  ", 10);
    memcpy(csd + 10, "CSD-SRC   ", 10);

    for (int s = 0; s < 5; s++)
        for (int b = 0; b < 72; b++)
            voice72[s][b] = (uint8_t)(((s * 7 + b) >> 1) & 1);

    ysf_gen_vd1_payload(payload, csd, (const uint8_t (*)[72])voice72);
    ysf_gen_build(&f, &fich, payload);
    ysf_frame_reset(&fl);

    d = decode_frame(&fl, &f, &got);

    CHECK(d->voiceCount == 5, "V/D 1: five voice slots");
    CHECK(d->voice[2].nbits == 72, "V/D 1: slot length is 72 bits");
    for (int b = 0; b < 72; b++)
        CHECK(d->voice[2].bits[b] == voice72[2][b], "V/D 1: voice bits");
    CHECK(strcmp(fl.call.dest, "CSD-DEST") == 0, "V/D 1: CSD destination");
    CHECK(strcmp(fl.call.source, "CSD-SRC") == 0, "V/D 1: CSD source");

    printf("  dch: callsigns, V/D 1 and V/D 2 voice slots\n");
}

int main(void)
{
    printf("ysf_rx frame layer tests\n");

    test_golay();
    test_crc();
    test_conv_and_interleave();
    test_fich();
    test_dch_and_voice();

    printf("%d checks, %d failures\n", checks, failures);

    return (failures == 0) ? 0 : 1;
}
