/*
 * nxdn_rx - NXDN48 (Icom IDAS / Kenwood NEXEDGE) receiver.
 *
 * Input : 48 kHz real FM-discriminator samples (int16 natively, float through
 *         nxdn_rx_process_f32(); arbitrary gain, DC offset and polarity).
 * Output: one synchronous callback per 384-bit frame (80 ms) with the LICH,
 *         the SACCH block and its CRC-6, the raw descrambled payload and the
 *         AMBE+2 voice frames of the frame.
 *
 * The demodulator and the channel coding are a port of OpenRTX's NXDN
 * receive PHY (openrtx/src/protocols/NXDN/Nxdn{Defs,Fec,Phy}.c, branch
 * c62/mega, GPL-3.0-or-later).  See README.md for what was changed and for
 * what is still missing (nothing of the vocoder, no transmit side).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef NXDN_RX_H
#define NXDN_RX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** The only supported input sample rate. */
#define NXDN_RX_SAMPLE_RATE 48000

/** NXDN48: 4800 bit/s, 2400 symbol/s, 4-level FSK, 2 bits per symbol. */
#define NXDN_RX_SYMBOL_RATE 2400

/** One frame: 192 symbols / 384 bits / 80 ms. */
#define NXDN_RX_FRAME_SYMBOLS 192
#define NXDN_RX_FRAME_BITS    384

/** Descrambled payload of a frame: LICH 8 + SACCH 30 + 4 x VCH 36 dibits. */
#define NXDN_RX_PAYLOAD_DIBITS 182

/** Raw bits after the LICH: SACCH 60 + 4 x 72 bit VCH = 348 bits. */
#define NXDN_RX_PAYLOAD_BITS  348
#define NXDN_RX_PAYLOAD_BYTES 44

/** AMBE+2 3600x2450 frames per voice frame and their size. */
#define NXDN_RX_VCH_PER_FRAME 4
#define NXDN_RX_AMBE_BYTES    9

/** float input scaling: x = 1.0 maps to 16384 LSB, i.e. the float is taken
 *  as a phase difference in radians.  For reference, the +-1050 Hz outer
 *  deviation of NXDN48 is 0.137 rad at 48 kHz, about 2245 LSB. */
#define NXDN_RX_F32_SCALE 16384.0f

typedef struct nxdn_rx nxdn_rx_t;

/**
 * Discriminator polarity.
 *
 * The ported PHY carries the sign convention of the OpenRTX front end: it
 * locks on the polarity of host/assets/nxdn_air_frame.wav, which is the
 * negation of TS 1-A Table 3.3-1 (where symbol +3 is a positive deviation).
 * Fed the other sign, every frame fails the LICH parity and comes back with
 * lich_parity_ok = 0.
 *
 * AUTO starts on the PHY's native polarity and, after three consecutive
 * frames whose LICH parity fails, negates the input and keeps going; the
 * first frame that passes then locks the choice.  NORMAL and INVERTED skip
 * the search.  See the polarity note in README.md.
 */
typedef enum {
    NXDN_POLARITY_AUTO = 0,
    NXDN_POLARITY_NORMAL,
    NXDN_POLARITY_INVERTED
} nxdn_polarity_t;

/** What a frame carries, from its LICH. */
typedef enum {
    NXDN_FRAME_UNKNOWN = 0, /* LICH parity failed: nothing usable in it    */
    NXDN_FRAME_VOICE,       /* 2 or 4 VCH of AMBE+2                        */
    NXDN_FRAME_VOICE_FACCH, /* FACCH1 steals at least one VCH half         */
    NXDN_FRAME_IDLE,        /* SACCH superframe with an idle FACCH1        */
    NXDN_FRAME_DATA,        /* UDCH / FACCH2: one 348 bit data block       */
    NXDN_FRAME_CONTROL      /* RCCH: CAC block                             */
} nxdn_frame_type_t;

/** RF channel type, LICH bits 6..5. */
typedef enum {
    NXDN_RX_RF_RCCH   = 0,
    NXDN_RX_RF_RTCH   = 1,
    NXDN_RX_RF_RDCH   = 2,
    NXDN_RX_RF_RTCH_C = 3
} nxdn_rfch_t;

/** Functional channel / usage sub-channel, LICH bits 4..3. */
typedef enum {
    NXDN_RX_USC_SACCH_NS      = 0, /* SACCH, non superframe (first/last frame) */
    NXDN_RX_USC_UDCH          = 1, /* user data channel                        */
    NXDN_RX_USC_SACCH_SF      = 2, /* SACCH, superframe                        */
    NXDN_RX_USC_SACCH_IDLE = 3  /* SACCH superframe, idle                   */
} nxdn_usc_t;

/** Steal flag, LICH bits 2..1 (meaning depends on the USC). */
typedef enum {
    NXDN_RX_STEAL_BOTH = 0, /* both VCH halves stolen: FACCH1 / FACCH2 */
    NXDN_RX_STEAL_FIRST = 1, /* first two VCH stolen: FACCH1 part 1     */
    NXDN_RX_STEAL_SECOND = 2, /* last two VCH stolen: FACCH1 part 2      */
    NXDN_RX_STEAL_NONE = 3  /* no steal                                */
} nxdn_steal_t;

/**
 * One received frame.  Bits are MSB first; a dibit is the sign bit followed
 * by the magnitude bit, i.e. +3 -> 3, +1 -> 2, -1 -> 0, -3 -> 1, which is the
 * numbering the scrambler and the AMBE+2 schedule use.
 */
typedef struct {
    nxdn_frame_type_t type;
    uint8_t rfch;           /* nxdn_rfch_t, LICH bits 6..5                  */
    uint8_t usc;            /* nxdn_usc_t,  LICH bits 4..3                  */
    uint8_t steal;          /* nxdn_steal_t, LICH bits 2..1                 */
    uint8_t direction;      /* LICH bit 0: 1 = outbound                     */
    uint8_t lich;           /* the 7 control bits, bit 6 first              */
    uint8_t lich_parity_ok; /* even parity over the 4 most significant bits */
    uint8_t sacch_ok;       /* CRC-6 of the SACCH block matched             */
    uint8_t sacch_sr;       /* the 8 SR bits of that block                  */
    uint8_t sacch_bits[18]; /* its 18 layer 3 bits                          */

    uint8_t voice_first;    /* first VCH that carries voice (0 or 2)        */
    uint8_t voice_count;    /* VCHs that carry voice: 0, 2 or 4             */
    uint8_t ambe_count;     /* AMBE+2 frames decoded, 0..4                  */
    uint8_t ambe[NXDN_RX_VCH_PER_FRAME][NXDN_RX_AMBE_BYTES]; /* A|B|C      */

    uint8_t dibits[NXDN_RX_PAYLOAD_DIBITS];  /* descrambled, LICH first    */
    uint8_t payload[NXDN_RX_PAYLOAD_BYTES];  /* 348 bits after the LICH    */

    uint8_t inverted;       /* polarity hypothesis the PHY decoded with:
                             * diagnostic only, 1 for every frame this port
                             * decodes (see nxdn_polarity_t)               */
    int16_t sync_errors;    /* sign errors in the 10 sync symbols (0..10)   */
    float score;            /* normalised sync correlation, 0..1            */
    float evm;              /* RMS error to the symbol levels, 0..1         */
    int64_t symbol;         /* 24 kHz symbol index of the frame sync word   */
} nxdn_frame_t;

/** Frame callback, called from nxdn_rx_process_*(). */
typedef void (*nxdn_rx_cb_t)(void *user, const nxdn_frame_t *frame);

/** Pollable snapshot.  The counters are 32 bit and wrap. */
typedef struct {
    uint32_t frames;        /* frames handed to the callback                */
    uint32_t decoded;       /* frames the correlator produced, dropped ones
                             * included                                     */
    uint32_t dropped;       /* of those, dropped for a bad LICH parity      */
    uint32_t lich_errors;   /* of the decoded ones, LICH parity failures    */
    uint32_t voice_frames;  /* frames with at least one AMBE+2 frame        */
    uint32_t ambe_frames;   /* AMBE+2 frames delivered in total             */
    uint32_t sacch_ok;      /* SACCH blocks whose CRC-6 matched             */
    uint32_t sync_acquired; /* 0 -> 1 transitions of `synced`               */
    uint32_t sync_lost;     /* 1 -> 0 transitions of `synced`               */
    uint8_t synced;         /* a frame was decoded in the last 300 ms       */
    int16_t last_sync_errors;
    float last_score;
    float last_evm;
    int64_t last_symbol;
} nxdn_rx_status_t;

typedef struct {
    nxdn_rx_cb_t on_frame; /* may be NULL: the status counters still run    */
    void *user;
    nxdn_polarity_t polarity;
    /**
     * Drop frames whose LICH parity does not check out, the way
     * OpMode_NXDN does before handing a frame to the vocoder.  A bad LICH
     * means the frame type, the voice position and the SACCH are unknown, and
     * a false sync on noise almost always lands there.  Default 1; clear it to
     * see every frame the correlator emits.
     */
    uint8_t drop_bad_lich;
    /**
     * Optional allocator for the receiver and its PHY state (two blocks,
     * about 1.6 kB and 12.4 kB, both touched on every sample).  NULL selects
     * malloc/free.  On the ESP32-P4 a plain malloc of this size can land in
     * the uncached LP SRAM when the main internal RAM is fragmented, and the
     * matched filter then runs about 30 times slower than real time allows.
     */
    void *(*alloc)(size_t size);
    void (*free)(void *ptr);
} nxdn_rx_config_t;

/* ------------------------------------------------------------------------ */

/** Fill `cfg` with the defaults: no callback, AUTO polarity. */
void nxdn_rx_config_default(nxdn_rx_config_t *cfg);

/** Allocate a receiver.  `cfg` may be NULL for the defaults.  This is the
 *  only allocation; returns NULL when out of memory. */
nxdn_rx_t *nxdn_rx_create(const nxdn_rx_config_t *cfg);

void nxdn_rx_destroy(nxdn_rx_t *rx);

/** Drop all state (after a retune, or to force re-acquisition).  Keeps the
 *  configuration and the callback. */
void nxdn_rx_reset(nxdn_rx_t *rx);

/** Feed `count` samples of 48 kHz discriminator output in the -1..+1 range
 *  (see NXDN_RX_F32_SCALE).  Returns the number of frames delivered. */
size_t nxdn_rx_process_f32(nxdn_rx_t *rx, const float *samples, size_t count);

/** Same, with the PHY's native signed 16 bit samples: no conversion at all. */
size_t nxdn_rx_process_s16(nxdn_rx_t *rx, const int16_t *samples, size_t count);

/** Copy a status snapshot. */
void nxdn_rx_get_status(const nxdn_rx_t *rx, nxdn_rx_status_t *out);

/** Bytes of the single allocation, for budgeting. */
size_t nxdn_rx_state_size(void);

#ifdef __cplusplus
}
#endif

#endif /* NXDN_RX_H */
