/*
 * m17_tx.h - test transmitter and FM channel for the M17 receiver tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 * Frame contents come from libm17's encoder (gen_frame and friends), which is
 * the M17 Project's reference and is checked against the specification's test
 * vectors and against an independent decoder (m17-tools) in the tests.  The
 * modulator here is written from the specification alone: symbol -> deviation
 * (+3 = +2.4 kHz), root raised cosine pulse (alpha 0.5) evaluated in
 * continuous time, so it shares no filter code with the receiver, then an FM
 * channel with noise, a carrier offset, a sample clock error, the channel
 * filter of the application and a phase discriminator.
 */
#ifndef M17_TX_H
#define M17_TX_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    double clock_ppm;   /* receiver sample clock error                       */
    double foff_hz;     /* carrier offset                                    */
    double cnr_db;      /* carrier to noise in 12.5 kHz; >= 99: no noise     */
    double dev_scale;   /* deviation relative to nominal (1.0)               */
    double chan_half_hz;/* channel filter half width; 0: none                */
    int invert;         /* negate the discriminator output                   */
    uint32_t seed;
    float *iq;          /* non-NULL: write the complex baseband here instead
                           (I,Q interleaved, max pairs; no filter, no
                           discriminator) and return the pairs written     */
} m17_chan_t;

void m17_chan_default(m17_chan_t *c);

/**
 * Render symbols (one per entry, -3..+3) to discriminator samples at 48 kHz,
 * radians per sample, preceded by `lead` and followed by `tail` samples of
 * channel without a carrier (noise only).  Returns the samples written, at
 * most `max`.
 */
size_t m17_tx_render(const int8_t *sym, size_t nsym, const m17_chan_t *ch,
                     size_t lead, size_t tail, float *out, size_t max);

#include "m17.h"

/* Symbol builders on top of libm17; each appends to `sym` at *n. */
void m17_tx_preamble(int8_t *sym, size_t *n);
void m17_tx_eot(int8_t *sym, size_t *n);
void m17_tx_lsf(int8_t *sym, size_t *n, const lsf_t *lsf);
void m17_tx_stream(int8_t *sym, size_t *n, const lsf_t *lsf, uint8_t lich_cnt,
                   uint16_t fn, const uint8_t payload[16]);
void m17_tx_packet(int8_t *sym, size_t *n, const uint8_t chunk[25], int eof,
                   uint8_t cnt);

#endif
