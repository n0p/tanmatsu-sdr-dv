/*
 * xcheck_m17tools.cpp - libm17's encoder against an independent decoder.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 * The receiver decodes with libm17, and the tests transmit with libm17, so
 * a mistake shared by libm17's encoder and decoder would go unnoticed (this
 * is what happened with D-STAR: the port's transmitter and receiver agreed
 * with each other and with no radio).  Here frames built by libm17 are fed to
 * Mobilinkd's M17FrameDecoder (m17-tools, an implementation written
 * separately, used by the M17 command line tools and gateways), which does
 * its own derandomizing, deinterleaving, depuncturing, Viterbi, Golay and CRC.
 * Only the decoder of m17-tools is used: its modulator follows an older
 * revision of the specification (CRC in stream frames, source before
 * destination in the LSF).
 *
 * Host only; built by `make test` when reference/m17-tools is checked out.
 */
#include <cstdio>
#include <cstring>
#include <random>

#include "M17FrameDecoder.h"

extern "C" {
#include "m17.h"
}

using mobilinkd::M17FrameDecoder;

static int checks, failures;
#define CHECK(c, ...)                                                          \
    do {                                                                       \
        checks++;                                                              \
        if (!(c)) {                                                            \
            failures++;                                                        \
            printf("  FAIL line %d: ", __LINE__);                              \
            printf(__VA_ARGS__);                                               \
            printf("\n");                                                      \
        }                                                                      \
    } while (0)

/* Captured by the decoder callback. */
static M17FrameDecoder::output_buffer_t got;
static int gotCount;
static int gotCost;

static bool cb(const M17FrameDecoder::output_buffer_t &o, int cost)
{
    got = o;
    gotCost = cost;
    gotCount++;
    return true;
}

/* Hard symbols of one frame (192, sync first) -> 368 LLRs of the payload,
 * using the specification's dibit table: +3 = 01, +1 = 00, -1 = 10, -3 = 11.
 * m17-tools reads a positive LLR as a 1. */
static void to_llr(const int8_t sym[192], M17FrameDecoder::input_buffer_t &buf)
{
    for (int k = 0; k < 184; k++) {
        int s = sym[8 + k];
        int b1 = (s < 0) ? 1 : 0;
        int b0 = (s == 3 || s == -3) ? 1 : 0;
        buf[2 * k] = b1 ? 7 : -7;
        buf[2 * k + 1] = b0 ? 7 : -7;
    }
}

int main()
{
    std::mt19937 rng(17);
    printf("[libm17 encoder vs m17-tools decoder]\n");

    int lsfOk = 0, strOk = 0, lichOk = 0, pktOk = 0;
    const int N = 200;

    for (int t = 0; t < N; t++) {
        /* random LSF: callsigns, stream voice, random META */
        lsf_t l;
        uint8_t meta[14];
        for (auto &m : meta)
            m = (uint8_t)rng();
        char src[10], dst[10];
        snprintf(src, sizeof(src), "EA%u%c%c", (unsigned)(rng() % 10), 'A' + (char)(rng() % 26),
                 'A' + (char)(rng() % 26));
        snprintf(dst, sizeof(dst), "M17-%03u", (unsigned)(rng() % 1000));
        set_LSF(&l, src, dst, M17_TYPE_STREAM | M17_TYPE_VOICE | M17_TYPE_CAN(t % 16), meta);

        int8_t sym[192];
        M17FrameDecoder dec(cb);
        M17FrameDecoder::input_buffer_t buf;
        size_t cost;

        /* LSF */
        gen_frame_i8(sym, nullptr, FRAME_LSF, &l, 0, 0);
        to_llr(sym, buf);
        gotCount = 0;
        auto r = dec(M17FrameDecoder::SyncWordType::LSF, buf, cost);
        if (r == M17FrameDecoder::DecodeResult::OK && gotCount == 1
            && memcmp(got.lsf.data(), &l, 30) == 0)
            lsfOk++;

        /* stream frames after it */
        for (int f = 0; f < 6; f++) {
            uint8_t pl[16];
            for (auto &p : pl)
                p = (uint8_t)rng();
            uint16_t fn = (uint16_t)(rng() & 0x7FFF);
            gen_frame_i8(sym, pl, FRAME_STR, &l, (uint8_t)f, fn);
            to_llr(sym, buf);
            gotCount = 0;
            dec(M17FrameDecoder::SyncWordType::STREAM, buf, cost);
            if (gotCount == 1 && got.type == M17FrameDecoder::FrameType::STREAM
                && got.stream[0] == (fn >> 8) && got.stream[1] == (fn & 0xFF)
                && memcmp(&got.stream[2], pl, 16) == 0)
                strOk++;
        }

        /* late entry: a fresh decoder rebuilds the LSF from six LICH chunks */
        M17FrameDecoder dec2(cb);
        bool lichAll = true;
        for (int f = 0; f < 6; f++) {
            uint8_t pl[16] = { 0 };
            gen_frame_i8(sym, pl, FRAME_STR, &l, (uint8_t)f, (uint16_t)f);
            to_llr(sym, buf);
            gotCount = 0;
            r = dec2(M17FrameDecoder::SyncWordType::STREAM, buf, cost);
            /* every chunk is reported as LICH; the sixth completes the LSF */
            if (f < 5 && r != M17FrameDecoder::DecodeResult::INCOMPLETE)
                lichAll = false;
            if (f == 5 && !(r == M17FrameDecoder::DecodeResult::OK
                            && memcmp(got.lsf.data(), &l, 30) == 0))
                lichAll = false;
        }
        if (lichAll)
            lichOk++;

        /* packet: LSF in packet mode, then one frame with 25 random bytes */
        lsf_t lp;
        uint8_t m0[14] = { 0 };
        set_LSF(&lp, src, dst, M17_TYPE_PACKET, m0);
        M17FrameDecoder dec3(cb);
        gen_frame_i8(sym, nullptr, FRAME_LSF, &lp, 0, 0);
        to_llr(sym, buf);
        dec3(M17FrameDecoder::SyncWordType::LSF, buf, cost);
        uint8_t pk[26];
        for (int i = 0; i < 25; i++)
            pk[i] = (uint8_t)rng();
        pk[25] = (uint8_t)((1u << 7) | ((uint8_t)(1 + rng() % 25) << 2));
        gen_frame_i8(sym, pk, FRAME_PKT, nullptr, 0, 0);
        to_llr(sym, buf);
        gotCount = 0;
        dec3(M17FrameDecoder::SyncWordType::PACKET, buf, cost);
        if (gotCount == 1 && memcmp(got.packet.data(), pk, 26) == 0)
            pktOk++;
    }

    /* BERT: the spec's PRBS9 (as test_m17.c generates it) in libm17 BERT
     * frames, through m17-tools' BERT decoder and its own PRBS9 receiver */
    {
        uint16_t ps = 1;
        mobilinkd::PRBS9 rxprbs;
        M17FrameDecoder dec4(cb);
        int bertOk = 0;
        for (int f = 0; f < 50; f++) {
            uint8_t d[25] = { 0 };
            for (int i = 0; i < 197; i++) {
                unsigned r = ((ps >> 8) ^ (ps >> 4)) & 1u;
                ps = (uint16_t)(((ps << 1) | r) & 0x1FF);
                d[i / 8] |= (uint8_t)(r << (7 - (i % 8)));
            }
            int8_t sym[192];
            gen_frame_i8(sym, d, FRAME_BERT, nullptr, 0, 0);
            M17FrameDecoder::input_buffer_t buf;
            to_llr(sym, buf);
            size_t cost;
            gotCount = 0;
            dec4(M17FrameDecoder::SyncWordType::BERT, buf, cost);
            if (gotCount == 1 && memcmp(got.bert.data(), d, 25) == 0)
                bertOk++;
            for (int i = 0; i < 197; i++)
                rxprbs.validate((got.bert[i / 8] >> (7 - (i % 8))) & 1);
        }
        printf("  BERT frames %d/50; m17-tools PRBS9: %s, %u bits, %u errors\n", bertOk,
               rxprbs.sync() ? "locked" : "NOT locked", rxprbs.sync() ? rxprbs.bits() : 0,
               rxprbs.sync() ? rxprbs.errors() : 0);
        CHECK(bertOk == 50, "BERT frames");
        CHECK(rxprbs.sync() && rxprbs.errors() == 0, "our PRBS9 is m17-tools' PRBS9");
    }

    printf("  LSF %d/%d, stream frames %d/%d, LSF from LICH %d/%d, packet frames %d/%d\n",
           lsfOk, N, strOk, 6 * N, lichOk, N, pktOk, N);
    CHECK(lsfOk == N, "LSF");
    CHECK(strOk == 6 * N, "stream");
    CHECK(lichOk == N, "LICH");
    CHECK(pktOk == N, "packet");

    printf("\n%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
