/*
 * dstar_rx - D-STAR DV receiver (phase 1) for 48 kHz discriminator audio.
 *
 * Ported from OpenRTX branch c62/mega:
 *   openrtx/include/protocols/DSTAR/DStarDefs.h
 *   openrtx/include/protocols/DSTAR/DStarFec.h
 *   openrtx/include/protocols/DSTAR/DStarPhy.h
 *   openrtx/include/protocols/DSTAR/DStarSlowData.h
 *   openrtx/src/protocols/DSTAR/DStarFec.c
 *   openrtx/src/protocols/DSTAR/DStarPhy.c
 *   openrtx/src/protocols/DSTAR/DStarSlowData.c
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Input is the receiver's discriminator audio at 48 kHz (real GMSK baseband,
 * positive deviation = 1 by default).  The chain is:
 *
 *   Gaussian matched filter (BT 0.5) + 2:1 decimation to 24 kHz
 *     -> block symbol timing (5 samples/symbol, 64-symbol blocks)
 *     -> 15-bit frame sync hunt (Hamming distance <= 2)
 *     -> 660 soft bits -> Viterbi / de-interleave / de-scramble -> 41-byte
 *        header with CRC-16/X.25
 *     -> 96-bit DV frames: 72 voice bits (AMBE 3600x2400 channel frame) and
 *        24 slow-data bits, with the resync word on every 21st frame
 *
 * There is no vocoder here: the frame callback delivers the 72 raw AMBE bits.
 * No heap allocation happens after dstar_rx_create(); process calls are
 * allocation-free and take no locks, so one receiver belongs to one task.
 */
#ifndef DSTAR_RX_H
#define DSTAR_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- fixed format ------------------------------------------------------ */

/** Discriminator sample rate, Hz.  The PHY is fixed at this rate. */
#define DSTAR_RX_SAMPLE_RATE_HZ 48000

/** Voice bits per DV frame: one AMBE 3600x2400 channel frame. */
#define DSTAR_RX_VOICE_BITS 72
/** Voice bytes per DV frame (72 bits, air order, LSB first). */
#define DSTAR_RX_VOICE_BYTES 9
/** Slow-data bits per DV frame. */
#define DSTAR_RX_SLOW_BITS 24
/** Slow-data bytes per DV frame (air order, de-scrambled). */
#define DSTAR_RX_SLOW_BYTES 3
/** Frames between two resynchronisation words. */
#define DSTAR_RX_SUPERFRAME 21

/** Callsign / repeater field width on air. */
#define DSTAR_RX_CALL_LEN 8
/** Own-callsign suffix width on air. */
#define DSTAR_RX_SUFFIX_LEN 4
/** Slow-data free-text length. */
#define DSTAR_RX_TEXT_LEN 20
/** Room for one reassembled NMEA / D-PRS sentence. */
#define DSTAR_RX_GPS_LEN 90
/** Slow-data block width: two consecutive frames. */
#define DSTAR_RX_SLOW_BLOCK 6

/* Header flag 1 bits (JARL STD-7 4.1.1 c). */
#define DSTAR_RX_FLAG_DATA 0x80u      /**< 1: data packet, 0: voice */
#define DSTAR_RX_FLAG_REPEATER 0x40u  /**< 1: via a repeater, 0: direct */
#define DSTAR_RX_FLAG_INTERRUPT 0x20u /**< break-in */
#define DSTAR_RX_FLAG_CONTROL 0x10u   /**< control signal */
#define DSTAR_RX_FLAG_EMERGENCY 0x08u /**< emergency */

/* Slow-data block types (G4KLX, "The Format of D-STAR Slow Data"). */
#define DSTAR_RX_SLOW_GPS 0x30u      /**< NMEA / D-PRS fragments */
#define DSTAR_RX_SLOW_TEXT 0x40u     /**< 20-character TX message */
#define DSTAR_RX_SLOW_HEADER 0x50u   /**< copy of the radio header */
#define DSTAR_RX_SLOW_FILLER 0x60u   /**< filler */
#define DSTAR_RX_SLOW_FAST 0x80u     /**< fast data (not interpreted) */
#define DSTAR_RX_SLOW_SQUELCH 0xC0u  /**< code squelch (not interpreted) */

/* ---- receiver state ---------------------------------------------------- */

/** PHY state, for diagnostics. */
typedef enum {
    DSTAR_RX_STATE_SEARCH = 0, /**< hunting the 15-bit frame sync */
    DSTAR_RX_STATE_HEADER = 1, /**< collecting the 660 coded header bits */
    DSTAR_RX_STATE_DATA = 2    /**< receiving 96-bit DV frames */
} dstar_rx_state_t;

/** One decoded radio header (callsigns trimmed and NUL terminated). */
typedef struct {
    uint8_t flags[3];  /**< flag 1, 2, 3; see DSTAR_RX_FLAG_* */
    char rpt2[DSTAR_RX_CALL_LEN + 1];   /**< destination repeater */
    char rpt1[DSTAR_RX_CALL_LEN + 1];   /**< source repeater */
    char ur[DSTAR_RX_CALL_LEN + 1];     /**< other station ("CQCQCQ" = general) */
    char my[DSTAR_RX_CALL_LEN + 1];     /**< own callsign */
    char sfx[DSTAR_RX_SUFFIX_LEN + 1];  /**< own-callsign suffix */
    bool crc_ok;                       /**< P_FCS checked out (always true on delivery) */
    int viterbi_errors;                /**< channel bits the Viterbi flipped, 0..660 */
    int sync_errors;                   /**< bit errors in the 15-bit frame sync, 0..2 */
} dstar_rx_header_t;

/** One decoded 96-bit DV frame. */
typedef struct {
    uint32_t index;                /**< frame number since the header, 0 based */
    bool sync;                     /**< carried the resync word instead of slow data */
    uint8_t voice[DSTAR_RX_VOICE_BYTES]; /**< 72 AMBE bits, air order (LSB first) */
    uint8_t slow[DSTAR_RX_SLOW_BYTES];   /**< 24 slow bits, de-scrambled; zero on sync */
    int8_t level;                  /**< mean |soft| of the frame, 0..127 (SNR proxy) */
} dstar_rx_frame_t;

/** One complete slow-data block and anything it completed. */
typedef struct {
    uint8_t block[DSTAR_RX_SLOW_BLOCK]; /**< the six bytes as received */
    uint8_t type;                       /**< block[0] & 0xF0; see DSTAR_RX_SLOW_* */
    uint8_t len;                        /**< block[0] & 0x0F */
    const char *text;      /**< 20-char message if just completed, else NULL */
    const char *sentence;  /**< NMEA / D-PRS sentence if just completed, else NULL */
    bool header_copy_ready;    /**< a 41-byte header copy was assembled */
    bool header_copy_crc_ok;   /**< that copy passed its P_FCS */
    dstar_rx_header_t header;  /**< parsed copy; valid when header_copy_crc_ok */
    uint32_t block_count;      /**< complete blocks since the last header */
} dstar_rx_slow_t;

/** Counters and current state; a snapshot, safe only on the receiver's task. */
typedef struct {
    dstar_rx_state_t state;
    bool synced;              /**< true while the PHY is in DATA state */
    uint8_t polarity;         /**< 0: positive deviation is 1; 1: inverted */
    uint32_t samples;         /**< input samples pushed (wraps at 2^32) */
    uint32_t bits;            /**< demodulated bits (wraps at 2^32) */
    uint32_t frames;          /**< DV frames delivered, sync frames included */
    uint32_t frames_this_tx;  /**< frames since the last decoded header */
    uint32_t headers;         /**< headers delivered with a good P_FCS */
    uint32_t header_crc_fail; /**< headers that failed both polarity attempts */
    uint32_t resyncs;         /**< resync words found */
    uint32_t eot;             /**< end-of-transmission events */
    uint32_t slow_blocks;     /**< complete slow-data blocks */
    uint32_t texts;           /**< 20-character messages completed */
    uint32_t sentences;       /**< NMEA / D-PRS sentences completed */
    uint32_t header_copies;   /**< slow-data header copies with a good CRC */
    int last_sync_errors;     /**< frame-sync errors of the last header */
    int8_t last_level;        /**< level of the last frame */
} dstar_rx_status_t;

/* ---- callbacks --------------------------------------------------------- */

/** Header decoded with a good P_FCS.  Runs in the pushing task. */
typedef void (*dstar_rx_header_cb_t)(void *user, const dstar_rx_header_t *hdr);
/** One DV frame; voice is always present, slow is zero on resync frames. */
typedef void (*dstar_rx_frame_cb_t)(void *user, const dstar_rx_frame_t *frame);
/** One complete slow-data block.  text/sentence point into the receiver. */
typedef void (*dstar_rx_slow_cb_t)(void *user, const dstar_rx_slow_t *slow);
/** End pattern found or the carrier went away. */
typedef void (*dstar_rx_eot_cb_t)(void *user);

/** Allocator used by dstar_rx_create(); both hooks must be supplied together. */
typedef void *(*dstar_rx_alloc_t)(size_t size, void *user);
typedef void (*dstar_rx_free_t)(void *ptr, void *user);

typedef struct {
    dstar_rx_header_cb_t on_header; /**< may be NULL */
    dstar_rx_frame_cb_t on_frame;   /**< may be NULL */
    dstar_rx_slow_cb_t on_slow;     /**< may be NULL */
    dstar_rx_eot_cb_t on_eot;       /**< may be NULL */
    dstar_rx_alloc_t alloc;         /**< NULL: malloc() */
    dstar_rx_free_t free;           /**< NULL: free() */
    void *user;                     /**< passed to every callback and allocator */
} dstar_rx_config_t;

/* ---- API --------------------------------------------------------------- */

/** Opaque receiver instance. */
typedef struct dstar_rx dstar_rx_t;

/**
 * @brief Create a receiver.
 *
 * Makes exactly one allocation (dstar_rx_instance_size() bytes).  A NULL
 * config is valid and creates a receiver with no callbacks.
 *
 * @return the receiver, or NULL when the allocation failed.
 */
dstar_rx_t *dstar_rx_create(const dstar_rx_config_t *cfg);

/** Destroy a receiver created by dstar_rx_create().  NULL is ignored. */
void dstar_rx_destroy(dstar_rx_t *rx);

/** Drop all state (sync, timing, counters, slow-data accumulators). */
void dstar_rx_reset(dstar_rx_t *rx);

/**
 * @brief Push discriminator audio as float.
 *
 * @param samples: real samples at 48 kHz.  Full scale is +-1.0; values outside
 *                 that range are clipped.  The sign convention is positive
 *                 deviation = 1, but an inverted discriminator is detected and
 *                 corrected on the first header.
 * @param count: number of samples.
 */
void dstar_rx_process_f32(dstar_rx_t *rx, const float *samples, size_t count);

/** Same as dstar_rx_process_f32() for signed 16-bit samples. */
void dstar_rx_process_s16(dstar_rx_t *rx, const int16_t *samples, size_t count);

/** Copy the current counters.  NULL arguments are ignored. */
void dstar_rx_get_status(const dstar_rx_t *rx, dstar_rx_status_t *status);

/** Bytes dstar_rx_create() allocates (for a static pool or accounting). */
size_t dstar_rx_instance_size(void);

#ifdef __cplusplus
}
#endif

#endif /* DSTAR_RX_H */
