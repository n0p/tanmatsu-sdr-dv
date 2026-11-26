/*
 * ysf_rx - Yaesu System Fusion (C4FM) receive-only decoder, phase 1.
 *
 * Input : 48 kHz real FM-discriminator audio (float), the same stream dmr_rx
 *         takes.  Nominal float scale is radians of phase deviation, i.e. the
 *         output of fmdisc_run() in main/dsp.h (+-pi full scale); any other
 *         consistent scale works because every level is estimated from the
 *         signal itself.  Values beyond +-4 radians are clipped.
 *         The stream goes through an RRC(0.2) matched filter (81 taps at ten
 *         samples per symbol, 40 samples of group delay) before the slicer,
 *         because the air signal is RRC shaped and an SDR has no IF filter
 *         after the channeliser to do it.  The first four symbols after
 *         create() or reset() fall inside the filter warm-up and are not
 *         usable; a continuous stream never notices.
 * Output: one callback per 100 ms frame, with the raw 120-byte frame, the
 *         parsed FICH and -- when the data/voice channel decodes -- the five
 *         voice slots as bits (49 for V/D mode 2, 72 for V/D mode 1) and the
 *         callsign / text fields of the data channel.
 *
 * This component is a port of OpenRTX's System Fusion receive chain
 * (openrtx/src/protocols/YSF/YsfPhy.c and YsfFrame.c, GPL-3.0-or-later,
 * Copyright 2026 OpenRTX Contributors).  The PHY, the sync search, the frame
 * clock and the frame layer are theirs; the C API, the float input path, the
 * single-allocation instance and the host tests are new here.  See README.md
 * for exactly what is verified and what is not.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef YSF_RX_H
#define YSF_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- air interface ----------------------------------------------------- */

/** The only supported input sample rate. */
#define YSF_RX_SAMPLE_RATE 48000

/** Symbol rate: 4800 symbols/s, two bits per symbol, 9600 bit/s. */
#define YSF_RX_SYMBOL_RATE 4800

/** Symbols (and dibits) in one frame: 100 ms. */
#define YSF_RX_FRAME_SYMBOLS 480
#define YSF_RX_FRAME_DIBITS  480

/** Bytes in one frame: 5 sync + 25 FICH + 5 x 18 payload. */
#define YSF_RX_FRAME_BYTES 120

/** Frame sync: 40 bits / 20 symbols, 0xD471C9634D. */
#define YSF_RX_SYNC_BYTES 5
#define YSF_RX_SYNC_SYMBOLS 20

/** FICH: 200 transmitted bits, 25 bytes. */
#define YSF_RX_FICH_BYTES 25

/** Payload: five 20 ms slots of 18 bytes each. */
#define YSF_RX_VOICE_SLOTS 5

/** Longest voice slot: the 72-bit AMBE+2 channel frame of V/D mode 1. */
#define YSF_RX_VOICE_MAX_BITS 72

/** Longest text message kept, in characters. */
#define YSF_RX_TEXT_MAX 80

/**
 * Nominal float-to-internal scale, in counts per radian of discriminator
 * deviation.  Only the ratio between signal and levels matters; this value
 * keeps a +-pi radian input inside int16 without clipping.
 */
#define YSF_RX_INPUT_SCALE 8192.0f

/* ---- FICH -------------------------------------------------------------- */

/** Frame information (FI), FICH bits 0-1. */
typedef enum {
    YSF_FI_HEADER        = 0,
    YSF_FI_COMMUNICATION = 1,
    YSF_FI_TERMINATOR    = 2,
    YSF_FI_TEST          = 3
} ysf_fi_t;

/** Call mode (CM), FICH bits 4-5. */
typedef enum {
    YSF_CM_GROUP      = 0,
    YSF_CM_RADIO_ID   = 1,
    YSF_CM_RESERVED   = 2,
    YSF_CM_INDIVIDUAL = 3
} ysf_cm_t;

/** Data type (DT), FICH bits 22-23. */
typedef enum {
    YSF_DT_VD_MODE1  = 0, /**< voice + data, 36 + 36 dibits per slot */
    YSF_DT_DATA_FR   = 1, /**< full-rate data                            */
    YSF_DT_VD_MODE2  = 2, /**< "DN": 20 data + 52 voice dibits per slot  */
    YSF_DT_VOICE_FR  = 3  /**< full-rate voice (IMBE 7200, not decoded)  */
} ysf_dt_t;

/**
 * The 32 information bits of the FICH, after the FEC chain, plus the result of
 * that chain.  The field names and bit positions are the ones of the Yaesu
 * "Amateur Radio Digital Standards" revision 1.02, figure 4-9 / table 4-1.
 *
 * The phase-1 brief mentions "DTX" and "HN" fields; the published FICH has no
 * such fields.  Its 32 bits are exactly FI, CS, CM, BN, BT, FN, FT, rsv, Dev,
 * MR, VoIP, DT, SQL, SC -- all of them are exposed here, including `reserved`
 * (bit 16, always zero) and `narrow` (the Dev bit).
 */
typedef struct {
    uint8_t valid;        /**< FICH decoded and its CRC-16 checked           */
    uint8_t fi;           /**< frame information, ysf_fi_t                    */
    uint8_t cs;           /**< callsign information (2 bits)                  */
    uint8_t cm;           /**< call mode, ysf_cm_t                            */
    uint8_t bn;           /**< data-channel block number (2 bits)             */
    uint8_t bt;           /**< data-channel block total (2 bits)              */
    uint8_t fn;           /**< frame number in the superframe (3 bits)        */
    uint8_t ft;           /**< last frame number of the superframe (3 bits)   */
    uint8_t reserved;     /**< bit 16, transmitted as zero                    */
    uint8_t narrow;       /**< Dev: 1 = narrow deviation (0.45/1.35 kHz)      */
    uint8_t mr;           /**< message routing (3 bits)                       */
    uint8_t voip;         /**< 0 local/simplex, 1 internet/repeater           */
    uint8_t dt;           /**< data type, ysf_dt_t                            */
    uint8_t sql_disabled; /**< SQL type: 1 = squelch code not used            */
    uint8_t dgid;         /**< squelch code / DG-ID, 7 bits (0..99 valid)     */
    uint8_t dgid_valid;   /**< SQL type says a DG-ID is present and it is 0..99 */
    uint8_t golay_errors; /**< bits corrected by the four Golay codewords, 0..12 */
    uint8_t viterbi_metric; /**< differing bits along the winning Viterbi path, 0..200 */
} ysf_fich_t;

/* ---- frame ------------------------------------------------------------- */

/** One 20 ms voice slot, as bits (one per byte) so both modes fit. */
typedef struct {
    uint8_t nbits;                    /**< 49 (V/D 2) or 72 (V/D 1), 0 if none */
    uint8_t bits[YSF_RX_VOICE_MAX_BITS];
} ysf_voice_slot_t;

/** Per-transmission state, as the frame layer tracks it. */
typedef struct {
    uint8_t fi, cm, bn, bt, fn, ft, dt;
    uint8_t dgid_valid, dgid;
    char dest[11];     /**< destination callsign or DG-ID text, trimmed       */
    char source[11];   /**< sending station                                   */
    char uplink[11];   /**< Wires-X uplink node                               */
    char downlink[11]; /**< Wires-X downlink node                             */
    uint16_t frames;      /**< frames with a good FICH (wraps)               */
    uint16_t bad_fich;    /**< frames whose FICH failed Golay or CRC         */
    uint16_t voices;      /**< voice slots handed on (wraps)                 */
    uint16_t unsupported; /**< slots of a mode this build cannot decode      */
    uint16_t data_blocks; /**< data-channel blocks with a good CRC           */
} ysf_call_info_t;

/** One received frame, handed to the callback. */
typedef struct {
    uint32_t index;        /**< 1-based counter of frames delivered          */
    uint64_t sample_index; /**< input sample of the frame's first sync symbol */
    uint8_t sync_errors;   /**< 0..20 sync symbols that did not match         */
    uint8_t evm;           /**< payload error, percent of the level (0..100)  */
    uint8_t dibits[YSF_RX_FRAME_DIBITS]; /**< 480 raw dibits, sync first     */
    uint8_t bytes[YSF_RX_FRAME_BYTES];   /**< the same, packed MSB first      */
    ysf_fich_t fich;
    uint8_t voice_count;   /**< 0..5 slots in `voice`                        */
    ysf_voice_slot_t voice[YSF_RX_VOICE_SLOTS];
    uint8_t text_changed;  /**< a complete text message just finished        */
    ysf_call_info_t call;  /**< snapshot of the per-transmission state       */
} ysf_frame_t;

/** Frame callback.  Runs in the caller's thread, inside process_f32(). */
typedef void (*ysf_frame_cb_t)(void *user, const ysf_frame_t *frame);

/* ---- configuration and status ----------------------------------------- */

typedef struct {
    ysf_frame_cb_t frame_cb; /**< called once per decoded frame, may be NULL */
    void *user;
    /** Optional allocator, used once in create and once in destroy. */
    void *(*alloc)(size_t size);
    void (*free)(void *ptr);
} ysf_rx_config_t;

typedef struct {
    uint8_t synced;       /**< a System Fusion carrier is being tracked     */
    uint8_t sync_errors;  /**< sync errors of the last frame                */
    uint8_t evm;          /**< EVM of the last frame, percent               */
    uint32_t frames;      /**< frames delivered to the callback             */
    uint32_t fich_ok;     /**< frames with a valid FICH                     */
    uint32_t fich_bad;    /**< frames whose FICH failed                     */
    uint32_t voice_slots; /**< voice slots handed on                        */
    uint32_t unsupported; /**< slots of a mode this build cannot decode     */
    uint32_t data_blocks; /**< data-channel blocks with a good CRC          */
    uint32_t text_messages; /**< complete text messages                    */
} ysf_rx_status_t;

typedef struct ysf_rx ysf_rx_t;

/* ---- receiver ---------------------------------------------------------- */

/**
 * Create a receiver.  The whole state, including the 14.7 kB sample ring, is
 * one allocation; there is no allocation after this call.  cfg may be NULL.
 * Returns NULL on allocation failure.
 */
ysf_rx_t *ysf_rx_create(const ysf_rx_config_t *cfg);

/** Free a receiver.  NULL is accepted. */
void ysf_rx_destroy(ysf_rx_t *rx);

/** Drop sync, clear the frame layer and start hunting again. */
void ysf_rx_reset(ysf_rx_t *rx);

/**
 * Push 48 kHz discriminator samples.  Frames are delivered synchronously from
 * inside this call, at 100 ms boundaries.  The library does no locking: one
 * receiver belongs to one task at a time.
 */
void ysf_rx_process_f32(ysf_rx_t *rx, const float *samples, size_t count);

/** Copy the current counters and the sync/EVM state. */
void ysf_rx_get_status(const ysf_rx_t *rx, ysf_rx_status_t *status);

/**
 * The text message being assembled, or the last one completed (V/D modes,
 * FICH block BN = 2).  NULL if rx is NULL.  `complete` may be NULL.
 */
const char *ysf_rx_text(const ysf_rx_t *rx, uint8_t *complete);

/** Library version, "major.minor.patch". */
const char *ysf_rx_version(void);

#ifdef __cplusplus
}
#endif

#endif /* YSF_RX_H */
