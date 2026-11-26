/*
 * Synthetic NXDN48 transmitter for the host tests.
 *
 * Builds a 48 kHz discriminator waveform out of the same channel coding the
 * receiver expects (LICH, SACCH, VCH, scrambler) and shapes it with the
 * root-raised-cosine of TS 1-A 3.4 (alpha = 0.2).  Polarity follows the
 * standard: symbol +3 is a positive deviation.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef NXDN_GEN_H
#define NXDN_GEN_H

#include <stddef.h>
#include <stdint.h>

#define GEN_SPS 20              /* 48 kHz / 2400 symbol/s */
#define GEN_SPAN 8              /* RRC support, symbols each side */
#define GEN_FRAME_SYMBOLS 192
#define GEN_FRAME_DIBITS 182
#define GEN_PAYLOAD_BYTES 44

typedef struct {
    uint8_t rfch;               /* 0 RCCH, 1 RTCH, 2 RDCH, 3 RTCH-C */
    uint8_t usc;                /* 0 SACCH_NS, 1 UDCH, 2 SACCH_SF, 3 IDLE */
    uint8_t steal;              /* 0 both, 1 first, 2 second, 3 none */
    uint8_t direction;
    uint8_t sr;                 /* SACCH SR octet */
    uint8_t l3[18];             /* SACCH layer 3 bits, one per byte */
    uint8_t ambe[4][9];         /* VCH payload when usc is voice */
    uint8_t data[GEN_PAYLOAD_BYTES]; /* 348 raw bits when usc == UDCH */
    uint8_t break_lich;         /* 1: flip the sign of the first LICH symbol */
} gen_frame_t;

typedef struct {
    float outer;                /* outer deviation, int16 LSB (+-1050 Hz) */
    float noise;                /* uniform noise RMS, int16 LSB */
    float dc;                   /* DC offset, int16 LSB */
    float ppm;                  /* sample clock error, 100 = 100 ppm fast */
    float frac;                 /* fractional sample delay, 0..1 */
    int invert;                 /* negate the whole waveform */
    uint32_t seed;              /* noise seed */
} gen_channel_t;

/** Channel coding of one frame: 182 scrambled payload dibits. */
void gen_frame_dibits(const gen_frame_t *f, uint8_t dibits[GEN_FRAME_DIBITS]);

/** Sync word plus payload: 192 symbols, +-1 and +-3. */
void gen_dibits_to_symbols(const uint8_t dibits[GEN_FRAME_DIBITS],
                           int8_t sym[GEN_FRAME_SYMBOLS]);

/** Both of the above. */
void gen_frame_symbols(const gen_frame_t *f, int8_t sym[GEN_FRAME_SYMBOLS]);
/* Same as gen_frame_dibits() but with the TS 1-A scrambler applied, i.e.
 * the dibits actually sent over the air. */
void gen_frame_air_dibits(const gen_frame_t *f,
                          uint8_t dibits[GEN_FRAME_DIBITS]);

/**
 * Render symbols at 48 kHz with the RRC pulse of the standard.
 *
 * `out` receives (n_sym + 2 * GEN_SPAN) * GEN_SPS samples: GEN_SPAN symbols
 * of lead-in silence so the receiver's matched filter has history, the
 * symbols, and GEN_SPAN symbols of tail.  Callers that want more tail append
 * zeros themselves.  Returns the number of samples written.
 */
size_t gen_render(const int8_t *sym, size_t n_sym, const gen_channel_t *ch,
                  int16_t *out);

/** Render `n` frames back to back.  Returns the sample count. */
size_t gen_stream(const gen_frame_t *frames, size_t n, const gen_channel_t *ch,
                  int16_t *out);

/** Samples gen_stream() writes for n frames. */
size_t gen_stream_samples(size_t n);

#endif /* NXDN_GEN_H */
