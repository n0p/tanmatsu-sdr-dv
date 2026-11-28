/*
 * xcheck_demod.cpp - the test modulator against an independent demodulator.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 * host/m17_tx.c is written from the specification and the receiver is tested
 * with it, so a convention both got wrong (the sign of the deviation, the
 * scale, the pulse) would pass every test and fail on the air.  Here the same
 * transmissions go into Mobilinkd's M17Demodulator (m17-tools, the
 * demodulator of m17-demod, which takes the output of rtl_fm: positive
 * frequency = positive sample) with its polarity at the default, not
 * inverted.  It must decode them; and must not decode the inverted signal.
 */
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "M17Demodulator.h"

extern "C" {
#include "m17.h"
#include "m17_tx.h"
}

using mobilinkd::M17FrameDecoder;

static int nLsf, nStream, nStreamOk;
static uint16_t lastFn;

static bool cb(const M17FrameDecoder::output_buffer_t &o, int cost)
{
    using FT = M17FrameDecoder::FrameType;
    if (o.type == FT::LSF)
        nLsf++;
    if (o.type == FT::STREAM) {
        nStream++;
        uint16_t fn = (uint16_t)((o.stream[0] << 8) | o.stream[1]) & 0x7FFF;
        bool ok = true;
        for (int i = 0; i < 16; i++)
            ok = ok && o.stream[2 + i] == (uint8_t)(fn * 7 + i * 13 + 1);
        if (ok && cost < 60)
            nStreamOk++;
        lastFn = fn;
    }
    return true;
}

static void diag(bool, float, float, float, bool, float, int, int, int, int) {}

int main()
{
    /* 60 frames of stream with an LSF, the payload pattern of test_m17.c */
    std::vector<int8_t> sym(192 * 70);
    size_t n = 0;
    lsf_t l;
    uint8_t meta[14] = { 0 };
    set_LSF(&l, "N0P", "@ALL", M17_TYPE_STREAM | M17_TYPE_VOICE, meta);
    m17_tx_preamble(sym.data(), &n);
    m17_tx_lsf(sym.data(), &n, &l);
    for (int f = 0; f < 60; f++) {
        uint8_t p[16];
        for (int i = 0; i < 16; i++)
            p[i] = (uint8_t)(f * 7 + i * 13 + 1);
        m17_tx_stream(sym.data(), &n, &l, (uint8_t)(f % 6), (uint16_t)f | (f == 59 ? 0x8000 : 0), p);
    }
    m17_tx_eot(sym.data(), &n);

    int fails = 0;
    for (int inv = 0; inv < 2; inv++) {
        m17_chan_t ch;
        m17_chan_default(&ch);
        ch.chan_half_hz = 6250;
        ch.cnr_db = 30;
        ch.invert = inv;
        std::vector<float> x(48000 * 5);
        size_t ns = m17_tx_render(sym.data(), n, &ch, 9600, 9600, x.data(), x.size());

        nLsf = nStream = nStreamOk = 0;
        mobilinkd::M17Demodulator<float> demod(cb);
        demod.diagnostics(diag);
        /* as m17-demod reads rtl_fm: int16 = rad * 2^14 / pi, then / 44000 */
        for (size_t i = 0; i < ns; i++) {
            float s16 = x[i] * 16384.0f / 3.14159265f;
            demod(s16 / 44000.0f);
        }
        printf("  m17-tools demodulator, %s signal: LSF %d, stream frames %d (payload ok %d) of 60\n",
               inv ? "inverted" : "normal  ", nLsf, nStream, nStreamOk);
        if (!inv && !(nLsf >= 1 && nStreamOk >= 58)) {
            printf("  FAIL: the independent demodulator does not decode the test signal\n");
            fails++;
        }
        if (inv && nStreamOk > 0) {
            printf("  FAIL: the independent demodulator decodes the inverted signal\n");
            fails++;
        }
    }
    printf("\n%d failures\n", fails);
    return fails ? 1 : 0;
}
