/*
 * SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 * SPDX-FileCopyrightText: 2026 the tanmatsu-sdr contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/**
 * @file p25_rx.h
 * @brief P25 Phase 1 receiver: C4FM demodulator, frame sync, NID, LDU1/LDU2,
 * link control, TSBK and 88-bit IMBE voice frames.
 *
 * Input is the radio's flat discriminator audio at 48 kHz (the same stream the
 * DMR and TETRA modes take): a C4FM baseband whose carrier offset appears as
 * DC.  The chain is
 *
 *   RRC alpha 0.2 matched filter, decimated to 24 kHz (5 samples/symbol)
 *     -> symbol clock at 4800 symbol/s, interpolated (4-point Lagrange)
 *     -> 24-symbol frame sync correlation (both polarities, aperture gated)
 *     -> per-frame levels from the sync field, then slicing to dibits
 *     -> NID: BCH(63,16) + DUID parity -> NAC and DUID
 *     -> LDU1/LDU2: 9 IMBE codewords (Golay/Hamming), LCW (Hamming + RS)
 *        TSBK: trellis blocks, CRC-16, opcode and fields
 *
 * This is a port of the P25 receive PHY of OpenRTX (branch c62/mega,
 * openrtx/src/protocols/P25), GPL-3.0-or-later; see README.md for the exact
 * files, the changes and what is not implemented.  The vocoder is not here:
 * the receiver stops at the 88 IMBE parameter bits.
 *
 * The receiver keeps all state in one allocation made by p25_rx_create();
 * p25_rx_process_*() never allocates and does not call into the heap.
 */

#ifndef P25_RX_H
#define P25_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "P25Defs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- limits and defaults ----------------------------------------------- */

/** Nominal discriminator rate the demodulator expects. */
#define P25_RX_SAMPLE_RATE_HZ 48000
/** Channel symbol rate (9600 bit/s, two bits per symbol). */
#define P25_RX_SYMBOL_RATE_HZ 4800
/** IMBE parameter bits of one 20 ms voice frame. */
#define P25_RX_IMBE_BITS  88
/** Same, packed into bytes. */
#define P25_RX_IMBE_BYTES 11
/** Voice frames in one LDU (180 ms). */
#define P25_RX_IMBE_PER_LDU 9
/** A decoded TSBK, CRC included. */
#define P25_RX_TSBK_BYTES 12
/** The 72-bit link control of an LDU1. */
#define P25_RX_LC_BYTES 9

/* ---- frame model ------------------------------------------------------- */

/**
 * One decoded frame.  Everything in it is only valid during the callback:
 * copy what you keep.
 *
 * The field names are the ones of the OpenRTX struct p25Frame this component
 * ports, so the two can be compared line by line.
 */
typedef struct p25Frame
{
    long symbol;              /**< Symbol index of the sync, for traces     */
    enum p25Duid duid;        /**< Data unit ID of the frame                */
    uint16_t nac;             /**< Network access code, 0x000 to 0xFFF      */
    int syncErrors;           /**< Sign errors in the 24 sync symbols       */
    int bchErrors;            /**< Bits corrected in the NID, -1 if bad     */
    bool inverted;            /**< Received with an inverted discriminator  */

    bool lcValid;             /**< Link control of an LDU1 decoded          */
    int lcRsErrors;           /**< Symbols corrected by RS(24,12), -1 if bad*/
    uint8_t lc[P25_RX_LC_BYTES]; /**< The 72-bit link control, nine bytes   */
    uint8_t lcFormat;         /**< Link control format (0x00 = group voice) */
    uint8_t lcService;        /**< Service options (0x40 = encrypted)       */
    uint16_t talkgroup;       /**< Group address of the call                */
    uint32_t source;          /**< Source subscriber unit                   */

    bool hdu;                 /**< Header data unit seen                    */
    uint8_t hduAlgid;         /**< Encryption algorithm, 0x80 = clear       */
    uint16_t hduKeyid;        /**< Encryption key id                        */
    uint16_t hduGroup;        /**< Talkgroup announced by the header        */

    uint8_t voiceCount;       /**< IMBE frames decoded (0..9)               */
    uint8_t voiceBad;         /**< Frames with an uncorrectable word        */
    int imbeErrors;           /**< Bits corrected over the nine frames      */
    uint8_t voice[P25_RX_IMBE_PER_LDU][P25_RX_IMBE_BYTES];
    bool voiceValid[P25_RX_IMBE_PER_LDU];

    bool tsbkValid;           /**< A TSBK block decoded with a good CRC     */
    uint8_t tsbk[P25_RX_TSBK_BYTES]; /**< The block as decoded              */
    /* TSBK header, decoded from the first two bytes of that block.  Only
     * meaningful when tsbkValid.  TIA-102.AABF: byte 0 bit 7 is the last
     * block flag, byte 0 bits 5..0 the opcode, byte 1 the manufacturer id. */
    uint8_t tsbkOpcode;       /**< tsbk[0] & 0x3F                           */
    uint8_t tsbkMfid;         /**< tsbk[1]                                  */
    bool tsbkLastBlock;       /**< tsbk[0] & 0x80                           */
} p25_rx_frame_t;

/**
 * Frame callback: called synchronously from p25_rx_process_*().  Keep it
 * short; it runs on the audio task.
 */
typedef void (*p25_rx_frame_cb)(void *user, const p25_rx_frame_t *frame);

/* ---- status ------------------------------------------------------------ */

typedef struct
{
    uint64_t samples;      /**< Audio samples fed since the reset           */
    uint32_t frames;       /**< Frames decoded (NID and DUID parity good)   */
    uint32_t ldu1;         /**< Voice frames with link control              */
    uint32_t ldu2;         /**< Voice frames with encryption sync           */
    uint32_t hdu;          /**< Header data units                           */
    uint32_t tsbk;         /**< TSBK frames (control channel)               */
    uint32_t pdu;          /**< Packet data units                           */
    uint32_t tdu;          /**< Terminators (DUID 3 and 15)                 */
    uint32_t tsbkValid;    /**< TSBK blocks with a good CRC                 */
    uint32_t lcValid;      /**< LDU1 frames whose link control decoded      */
    uint32_t imbeFrames;   /**< 88-bit voice frames delivered               */
    uint32_t imbeBad;      /**< Voice frames with an uncorrectable word     */
    uint32_t imbeBits;     /**< Bits corrected over those voice frames      */
    uint32_t nidRejects;   /**< Frames refused: BCH bad or DUID parity bad  */
    uint32_t syncErrors;   /**< Sign errors over every sync field accepted  */
    int32_t lastBchErrors; /**< BCH corrections of the last frame, -1 none  */
    uint16_t nac;          /**< NAC of the last frame                        */
    uint8_t duid;          /**< DUID of the last frame, 0xFF none           */
    bool synced;           /**< A frame decoded in the last 300 ms          */
    bool inverted;         /**< The last frame had an inverted polarity     */
} p25_rx_status_t;

/* ---- configuration ----------------------------------------------------- */

typedef struct
{
    /** Called once per decoded frame; may be NULL. */
    p25_rx_frame_cb frame_cb;
    /** Opaque pointer passed to frame_cb. */
    void *user;
    /**
     * Optional allocator, used once in p25_rx_create() and once in
     * p25_rx_destroy(); NULL selects malloc/free.  The receiver is about 38 kB
     * (the matched-filter ring is most of it), so an application that keeps
     * its audio state in PSRAM can hand in a PSRAM allocator here.
     */
    void *(*alloc)(size_t size);
    void (*free)(void *ptr);
    /**
     * Optional second allocator for the 32 kB sample ring alone.  NULL keeps
     * the ring in the one allocation above.  Given, the instance proper (about
     * 6 kB, its matched-filter history read on every sample) comes from alloc
     * and the ring from here, so an application can keep the small hot part
     * in internal RAM and only the ring in PSRAM.
     */
    void *(*ring_alloc)(size_t size);
    void (*ring_free)(void *ptr);
} p25_rx_config_t;

typedef struct p25_rx p25_rx_t;

/* ---- receiver ---------------------------------------------------------- */

/**
 * Allocate and configure a receiver: one allocation of about 38 kB, or two
 * (6 kB + 32 kB) when the configuration has a ring allocator.  Returns NULL
 * on out of memory.
 */
p25_rx_t *p25_rx_create(const p25_rx_config_t *cfg);

/**
 * Free a receiver.  Safe on NULL.  Every frame callback has returned by the
 * time this returns: the library does no locking and the caller must not call
 * destroy() from inside the callback.
 */
void p25_rx_destroy(p25_rx_t *rx);

/** Drop the symbol clock, the frame grid and every counter. */
void p25_rx_reset(p25_rx_t *rx);

/**
 * Feed n samples of discriminator audio at 48 kHz.
 *
 * Float is full scale 1.0 and is scaled to the int16 domain internally, so
 * p25_rx_process_s16() and p25_rx_process_f32() decode the same signal.  The
 * signal should be the discriminator output before de-emphasis: P25 C4FM is
 * transmitted without pre-emphasis, and the outer deviation is 1.8 kHz, so a
 * strong signal sits around -20 dBFS here.  Any level works (the four-level
 * eye is measured per frame), but leave headroom: the matched filter peaks at
 * about 1.6 times the input scale.
 */
void p25_rx_process_f32(p25_rx_t *rx, const float *audio, size_t n);
void p25_rx_process_s16(p25_rx_t *rx, const int16_t *audio, size_t n);

/**
 * Copy the current status.  May be called from the frame callback or between
 * process calls.  The library does no locking: one receiver belongs to one
 * task at a time.
 */
void p25_rx_get_status(const p25_rx_t *rx, p25_rx_status_t *st);

/* ---- helpers ----------------------------------------------------------- */

/** @return "HDU", "LDU1", ... or "?" (P25Defs.c, ported from OpenRTX). */
const char *p25_duid_name(enum p25Duid duid);

/** @return true for LDU1 and LDU2 (P25Defs.c). */
bool p25_duid_is_voice(enum p25Duid duid);

/** @return the bytes one receiver occupies, for budgeting. */
size_t p25_rx_instance_size(void);

/** @return the component version string. */
const char *p25_rx_version(void);

#ifdef __cplusplus
}
#endif

#endif /* P25_RX_H */
