/*
 * SPDX-FileCopyrightText: 2026 OpenRTX Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * AMBE 3600x2400 decoder for the D-STAR DV mode, decode only. The core is a
 * C port of mbelib-neo v2.6.2's D-STAR path; the 72-bit air frame mapping and
 * Golay/PN front end are the ones of OpenRTX's DStarVocoder.c.
 */
#ifndef DSTAR_VOCODER_H
#define DSTAR_VOCODER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 72 voice bits of a DV frame, air order (bit 0 of byte 0 is the first bit). */
#define DSTAR_VOCODER_FRAME_BYTES 9
/** PCM samples per frame (20 ms at 8 kHz). */
#define DSTAR_VOCODER_PCM_SAMPLES 160
/** Output sample rate. */
#define DSTAR_VOCODER_SAMPLE_RATE 8000

/** Forget the previous talker: pitch, phases, noise and error history. */
void dstar_vocoder_reset(void);

/** Decode one 72-bit D-STAR voice frame. Returns 0, or -1 on bad arguments. */
int dstar_vocoder_decode(const uint8_t air[DSTAR_VOCODER_FRAME_BYTES],
                         int16_t       pcm[DSTAR_VOCODER_PCM_SAMPLES]);

/** True: the decoder is linked in. */
bool dstar_vocoder_available(void);

/** Static RAM used by the decoder state, in bytes. */
size_t dstar_vocoder_state_bytes(void);

#ifdef __cplusplus
}
#endif

#endif /* DSTAR_VOCODER_H */
