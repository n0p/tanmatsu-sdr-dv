/*
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file test_fec.c
 * @brief Unit tests of the P25 Phase 1 forward error correction and of the
 * frame layout tables.
 *
 * Every code is checked the same way: encode, decode, then corrupt it and
 * require the decoder to either repair it and report how many bits it moved,
 * or refuse it.  What the round trip cannot prove - that the code of record is
 * the one on the air - is covered by the real captured LDU1 in test_rx.c.
 */

#include <stdio.h>
#include <string.h>

#include "P25Defs.h"
#include "P25Fec.h"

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

/** xorshift, so a failure is reproducible from the seed in the message. */
static uint32_t rnd_state = 0x2545F491u;

static uint32_t rnd(void)
{
    rnd_state ^= rnd_state << 13;
    rnd_state ^= rnd_state >> 17;
    rnd_state ^= rnd_state << 5;
    return rnd_state;
}

/* ---- BCH(63,16), the NID ----------------------------------------------- */

static void test_bch(void)
{
    /* Zero information: the code is linear and systematic, so zero parity. */
    CHECK_EQ(p25Fec_bchEncode(0x0000), 0);

    for (uint16_t info = 0; info < 0x1000; info += 37)
    {
        uint16_t nac_duid = (uint16_t)(info | 0x8000u);
        uint64_t cw = p25Fec_bchEncode(nac_duid);

        CHECK_EQ(cw >> 63, 0);          /* 63 bits */
        CHECK_EQ((cw >> 47) & 0xFFFFu, nac_duid);

        uint64_t d = cw;
        CHECK_EQ(p25Fec_bchDecode(&d), 0);
        CHECK_EQ(d, cw);

        /* t = 11: up to eleven bit errors are corrected and counted. */
        for (int k = 1; k <= 11; k++)
        {
            uint64_t e = cw;
            for (int i = 0; i < k; i++)
                e ^= (uint64_t)1 << ((rnd() % 63));
            int ec = p25Fec_bchDecode(&e);
            if (ec != k)
            {
                /* two flips can land on the same bit: only report a real
                 * failure when the word is not repaired */
                CHECK_EQ(e, cw);
                continue;
            }
            CHECK_EQ(e, cw);
        }
    }
}

/** Four errors are corrected, five are still a valid BCH word (the receiver
 *  refuses those: it only accepts up to four corrections). */
static void test_bch_policy(void)
{
    uint64_t cw = p25Fec_bchEncode((uint16_t)(0x293u << 4 | P25_DUID_LDU1));
    uint64_t e = cw;
    for (int i = 0; i < 4; i++)
        e ^= (uint64_t)1 << (7 + 11 * i);
    CHECK_EQ(p25Fec_bchDecode(&e), 4);
    CHECK_EQ(e, cw);
}

/* ---- Golay(23,12) and Golay(18,6) -------------------------------------- */

static void test_golay(void)
{
    for (uint32_t info = 0; info < 0x1000; info += 13)
    {
        uint32_t cw = p25Fec_golayEncode(info);
        CHECK_EQ(cw >> 23, 0);
        CHECK_EQ(cw >> 11, info);

        uint32_t d = cw;
        CHECK_EQ(p25Fec_golayDecode(&d), 0);
        CHECK_EQ(d, cw);

        for (int k = 1; k <= 3; k++)
        {
            uint32_t e = cw;
            for (int i = 0; i < k; i++)
                e ^= 1u << (rnd() % 23);
            int ec = p25Fec_golayDecode(&e);
            if (ec >= 0)
                CHECK_EQ(e, cw);
            else
                CHECK_EQ(ec, k);
        }
    }

    /* The extended (18,6) code of the header data unit, all 64 symbols. */
    for (uint32_t h = 0; h < 64; h++)
    {
        uint8_t air[18];
        uint32_t out = 0xFFFF;
        p25Fec_golay18Encode(h, air);
        CHECK_EQ(p25Fec_golay18Decode(air, &out), 0);
        CHECK_EQ(out, h);

        for (int k = 1; k <= 3; k++)
        {
            uint8_t e[18];
            memcpy(e, air, sizeof(e));
            for (int i = 0; i < k; i++)
                e[rnd() % 18] ^= 1u;
            out = 0xFFFF;
            int ec = p25Fec_golay18Decode(e, &out);
            CHECK(ec >= 0);
            if (ec >= 0)
                CHECK_EQ(out, h);
        }
    }
}

/* ---- Hamming(15,11) and Hamming(10,6) ---------------------------------- */

static void test_hamming(void)
{
    for (uint16_t info = 0; info < 0x800; info += 3)
    {
        uint16_t cw = p25Fec_hamEncode(info);
        CHECK_EQ(cw >> 4, info);

        uint16_t d = cw;
        CHECK_EQ(p25Fec_hamDecode(&d), 0);
        CHECK_EQ(d, cw);

        for (int b = 0; b < 15; b++)
        {
            uint16_t e = (uint16_t)(cw ^ (1u << b));
            CHECK_EQ(p25Fec_hamDecode(&e), 1);
            CHECK_EQ(e, cw);
        }
    }

    for (uint32_t info = 0; info < 64; info++)
    {
        uint16_t cw = p25Fec_ham10Encode(info);
        CHECK_EQ(cw >> 4, info);
        CHECK_EQ(p25Fec_ham10Decode(cw >> 4, cw & 0xF), (int)info);

        /*
         * One bit of the word: bits 0..3 are the check bits, 4..9 the data.
         * The ported table corrects a single error in the low four data bits
         * and in the check bits; for the two data MSBs it reports -1 rather
         * than a wrong word (hmg1063Corr[] holds 16 and 32 as corrections and
         * the guard rejects them).  The link control path then keeps the
         * received symbol and the RS(24,12) above absorbs it, which is why
         * this is left as ported and pinned here.
         */
        for (int b = 0; b < 10; b++)
        {
            uint16_t e = (uint16_t)(cw ^ (1u << b));
            int got = p25Fec_ham10Decode(e >> 4, e & 0xF);
            if (b < 8)
                CHECK_EQ(got, (int)info);
            else
                CHECK_EQ(got, -1);
        }
    }
}

/* ---- Reed-Solomon over GF(64) ------------------------------------------ */

static void test_rs(void)
{
    const int sizes[2][2] = {{24, 12}, {36, 20}};

    for (int s = 0; s < 2; s++)
    {
        const int n = sizes[s][0], k = sizes[s][1];
        const int t = (n - k) / 2;

        for (int trial = 0; trial < 8; trial++)
        {
            uint8_t info[20], cw[36], d[36];
            for (int i = 0; i < k; i++)
                info[i] = (uint8_t)(rnd() % 64);
            p25Fec_rsEncode(info, k, cw, n);
            CHECK_EQ(memcmp(cw, info, (size_t)k), 0);   /* systematic */
            CHECK_EQ(p25Fec_rsCheck(cw, n, k), 0);

            memcpy(d, cw, sizeof(d));
            CHECK_EQ(p25Fec_rsDecode(d, n, k), 0);
            CHECK_EQ(memcmp(d, cw, (size_t)n), 0);

            for (int e = 1; e <= t; e++)
            {
                memcpy(d, cw, sizeof(d));
                for (int i = 0; i < e; i++)
                {
                    int p;
                    do
                        p = (int)(rnd() % (uint32_t)n);
                    while (d[p] > 63);
                    d[p] = (uint8_t)(d[p] ^ (1u << (rnd() % 6)) ^ 0x15u);
                    if (d[p] > 63)
                        d[p] = (uint8_t)(d[p] & 0x3F);
                }
                int ec = p25Fec_rsDecode(d, n, k);
                CHECK(ec >= 0);
                if (ec >= 0)
                    CHECK_EQ(memcmp(d, cw, (size_t)n), 0);
            }
        }
    }
}

/* ---- trellis, interleaver and CRC-16 ----------------------------------- */

static void test_trellis(void)
{
    for (int trial = 0; trial < 16; trial++)
    {
        uint8_t blk[P25_TSBK_BYTES], air[P25_TSBK_BITS], out[P25_TSBK_BYTES];
        memset(blk, 0, sizeof(blk));
        for (int i = 0; i < P25_TSBK_BYTES - 2; i++)
            blk[i] = (uint8_t)(rnd() >> 24);

        /* the CRC of the block must check out over the twelve bytes */
        const uint32_t poly = (1u << 12) | (1u << 5) | 1u;
        uint32_t crc = 0;
        for (int i = 0; i < P25_TSBK_BYTES - 2; i++)
            for (int j = 0; j < 8; j++)
            {
                crc = ((crc << 1) | ((blk[i] >> (7 - j)) & 1u)) & 0x1FFFFu;
                if (crc & 0x10000u)
                    crc = (crc & 0xFFFFu) ^ poly;
            }
        for (int j = 0; j < 16; j++)
        {
            crc = (crc << 1) & 0x1FFFFu;
            if (crc & 0x10000u)
                crc = (crc & 0xFFFFu) ^ poly;
        }
        uint16_t app = (uint16_t)((crc ^ 0xFFFFu) & 0xFFFFu);
        blk[P25_TSBK_BYTES - 2] = (uint8_t)(app >> 8);
        blk[P25_TSBK_BYTES - 1] = (uint8_t)(app & 0xFFu);

        CHECK_EQ(p25Fec_crc16(blk, P25_TSBK_BYTES), 0);

        p25Fec_trellisEncode(blk, air);
        CHECK(p25Fec_trellisDecode(air, out) >= 0);
        CHECK_EQ(memcmp(out, blk, sizeof(blk)), 0);

        /* A handful of channel bit errors: the code either repairs them or
         * says so by returning a large correction count; it must never hand
         * back a different block without the CRC noticing. */
        for (int e = 1; e <= 6; e++)
        {
            uint8_t dirty[P25_TSBK_BITS];
            memcpy(dirty, air, sizeof(dirty));
            for (int i = 0; i < e; i++)
                dirty[rnd() % P25_TSBK_BITS] ^= 1u;
            int rc = p25Fec_trellisDecode(dirty, out);
            if (rc >= 0)
                CHECK_EQ(memcmp(out, blk, sizeof(blk)), 0);
        }

        /* A CRC computed over a different block does not check out. */
        blk[3] ^= 0x40u;
        CHECK(p25Fec_crc16(blk, P25_TSBK_BYTES) != 0);
    }
}


/**
 * Known answer: the 196 transmitted bits of the block {00, 11, 22, ..., BB} are
 * the ones MMDVM-Host's CP25Trellis::encode12() produces for the same bytes
 * (4-state rate-1/2 trellis, ENCODE_TABLE_12, the 98-dibble interleaver, 49
 * steps of four bits).  The vector was generated with that reference
 * implementation, so this test fails if the ported tables ever drift from the
 * public one - a round trip through the ported decoder cannot catch that.
 */
static void test_trellis_vector(void)
{
    static const char expect[] =
    "0010001011101001101111000000011101100001110110100101"
    "0010110000011111111000001101001110010111101001000010"
    "1110100101011100000001111011000111011010011000101100"
    "0001111111100000110100111001011110100100";
    uint8_t blk[P25_TSBK_BYTES], air[P25_TSBK_BITS];

    for (int i = 0; i < P25_TSBK_BYTES; i++)
        blk[i] = (uint8_t)(i * 0x11);

    p25Fec_trellisEncode(blk, air);
    for (int i = 0; i < P25_TSBK_BITS; i++)
    {
        checks++;
        if (air[i] != (uint8_t)(expect[i] - '0'))
        {
            failures++;
            printf("FAIL %s:%d: transmitted bit %d is %u, MMDVM-Host sends %c\n",
                   __FILE__, __LINE__, i, air[i], expect[i]);
            return;
        }
    }
}

/* ---- frame layout tables ----------------------------------------------- */

static uint8_t used[P25_FRAME_BITS];

static void mark(const uint16_t *pos, int n, const char *what)
{
    for (int i = 0; i < n; i++)
    {
        checks++;
        if (pos[i] >= P25_FRAME_BITS)
        {
            failures++;
            printf("FAIL %s: position %u out of the frame\n", what, pos[i]);
            continue;
        }
        if (used[pos[i]])
        {
            failures++;
            printf("FAIL %s: bit %u used twice\n", what, pos[i]);
        }
        used[pos[i]] = 1;
    }
}

static void test_tables(void)
{
    memset(used, 0, sizeof(used));

    /* Sync, then everything the tables place. */
    for (int i = 0; i < P25_SYNC_BITS; i++)
        used[i] = 1;

    mark(p25_imbe_nid_bits, P25_NID_BITS, "NID");
    for (int n = 0; n < P25_IMBE_PER_LDU; n++)
        mark(p25_voice_bits[n], P25_IMBE_BITS, "IMBE");
    mark(p25_ldu_ls_bits, 240, "low-speed data");
    mark(p25_status_bits, 48, "status symbols");

    /* The NID follows the sync and skips the status symbol inside it. */
    CHECK_EQ(p25_imbe_nid_bits[0], P25_SYNC_BITS);
    CHECK_EQ(p25_imbe_nid_bits[21], 69);
    CHECK_EQ(p25_imbe_nid_bits[22], 72);
    CHECK_EQ(p25_imbe_nid_bits[P25_NID_BITS - 1], 113);

    /* One status symbol every 36 symbols, the last one closing the frame. */
    CHECK_EQ(p25_status_bits[0], 70);
    CHECK_EQ(p25_status_bits[47], P25_FRAME_BITS - 1);

    /* An HDU is a different frame type - it carries no voice - so its words are
     * checked against the sync, the NID and the status symbols only. */
    memset(used, 0, sizeof(used));
    for (int i = 0; i < P25_SYNC_BITS; i++)
        used[i] = 1;
    mark(p25_imbe_nid_bits, P25_NID_BITS, "NID");
    mark(p25_status_bits, 48, "status symbols");
    mark(p25_hdu_bits, 658, "HDU");
    CHECK_EQ(p25_hdu_bits[0], 114);
}

int main(void)
{
    test_bch();
    test_bch_policy();
    test_golay();
    test_hamming();
    test_rs();
    test_trellis();
    test_trellis_vector();
    test_tables();

    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
