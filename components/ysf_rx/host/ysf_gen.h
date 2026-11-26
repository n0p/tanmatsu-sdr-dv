/*
 * ysf_gen.h - transmitter-side reference for the host tests.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Nothing here is used by the receiver.  It is the inverse of the receive
 * chain, written from the published System Fusion description (and checked
 * against the openrtx tests/host/ysf_host/txmodel.c reference encoder), so a
 * test failure means the receiver or this model is wrong, never that both
 * share a bug in the code under test.
 *
 * Frame geometry: 20 sync symbols (0xD471C9634D), 100 FICH dibits (32
 * information bits, CRC-16, four Golay(24,12) words, four zero tail bits,
 * rate-1/2 K=5 convolutional code, 20x5 interleave), 450 payload dibits.
 */
#ifndef YSF_GEN_H
#define YSF_GEN_H

#include <stddef.h>
#include <stdint.h>

#include "ysf_rx.h"

/** FICH fields, in the order the Yaesu table lists them. */
struct ysf_gen_fich {
    uint8_t fi, cs, cm, bn, bt, fn, ft;
    uint8_t reserved, narrow;
    uint8_t mr, voip, dt, st, sc;
};

/** One frame ready to modulate. */
struct ysf_gen_frame {
    struct ysf_gen_fich fich;
    uint8_t dibits[YSF_RX_FRAME_DIBITS];
};

/** Reference encoders (also used by test_fec.c). */
uint32_t ysf_gen_golay24(uint32_t info12);
uint16_t ysf_gen_crc16(const uint8_t *bits, int len);
void ysf_gen_conv(const uint8_t *bits, int steps, uint8_t *dibits);
void ysf_gen_interleave(const uint8_t *in, int rows, int cols, uint8_t *out);

/** Build sync + FICH + payload (payload450 is 450 dibits). */
void ysf_gen_build(struct ysf_gen_frame *f, const struct ysf_gen_fich *fich,
                   const uint8_t *payload450);

/** V/D mode 2 payload: one 10-byte DCH block plus five 49-bit voice slots. */
void ysf_gen_vd2_payload(uint8_t payload450[450], const uint8_t dch[10],
                         const uint8_t voice49[5][49]);

/** V/D mode 1 payload: one 20-byte CSD block plus five 72-bit voice slots. */
void ysf_gen_vd1_payload(uint8_t payload450[450], const uint8_t csd[20],
                         const uint8_t voice72[5][72]);

/** Full-rate data payload: two 20-byte blocks (180 dibits each). */
void ysf_gen_dt1_payload(uint8_t payload450[450], const uint8_t blocks[2][20]);

/* ------------------------------------------------------------------ */
/* C4FM modulator                                                     */
/* ------------------------------------------------------------------ */

struct ysf_gen_mod {
    float amplitude; /**< outer deviation, e.g. 0.3 rad                       */
    float dc;        /**< carrier offset added to every sample               */
    float rate;      /**< samples per symbol, 10.0 nominal (clock error here) */
    float noise;     /**< AWGN sigma, same units as amplitude                */
    uint32_t seed;   /**< LCG state, advanced by the noise generator         */
    float alpha;     /**< RRC roll-off, 0.2 on the air                       */
};

/** Symbols of pulse tail generated on each side of the dibit sequence. */
#define YSF_GEN_SPAN 8

/** Nominal modulator: amplitude 0.3, no DC, 10 samples/symbol, no noise. */
void ysf_gen_mod_init(struct ysf_gen_mod *m);

/**
 * Modulate `count` dibits with an RRC(alpha) pulse train.  The output starts
 * YSF_GEN_SPAN symbols before the first dibit and ends YSF_GEN_SPAN symbols
 * after the last one, so the first symbol is not a step: its frame begins at
 * sample YSF_GEN_SPAN * rate.
 *
 * @return the number of samples written (0 if `max` is too small)
 */
size_t ysf_gen_modulate(struct ysf_gen_mod *m, const uint8_t *dibits,
                        size_t count, float *out, size_t max);

#endif /* YSF_GEN_H */
