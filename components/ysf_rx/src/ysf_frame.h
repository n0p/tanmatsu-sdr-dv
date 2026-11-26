/*
 * ysf_frame.h - System Fusion frame layer: FICH, data channel, voice slots.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Port of openrtx/include/protocols/YSF/YsfFrame.h (branch c62/mega).  The
 * decoded-frame snapshots that the radio kept in file-static, PSRAM-backed
 * variables are members of struct ysf_frame_layer here, so the layer is part
 * of the receiver object.
 */
#ifndef YSF_FRAME_H
#define YSF_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#include "ysf_phy.h"
#include "ysf_rx.h"

/** Callsign field width in the data channel, padded with spaces. */
#define YSF_CALLSIGN_LEN 10

/** One voice slot, as bits (one per byte) so both channel formats fit. */
struct ysfVoiceSlot {
    uint8_t nbits;
    uint8_t bits[YSF_RX_VOICE_MAX_BITS];
};

/** Per-transmission state, the same fields the radio shows in its UI. */
struct ysfCallInfo {
    uint8_t fi, cm, bn, bt, fn, ft, dt;
    uint8_t dgidValid, dgid;
    char dest[11];
    char source[11];
    char uplink[11];
    char downlink[11];
    uint16_t frames;
    uint16_t badFich;
    uint16_t voices;
    uint16_t unsupported;
    uint16_t dataBlocks;
};

/** Text message being reassembled from BN = 2 data blocks. */
struct ysfText {
    char text[YSF_RX_TEXT_MAX + 1];
    uint8_t length;
    uint8_t expected;
    uint8_t received;
    bool complete;
    uint16_t messages;
};

/** What one frame produced. */
struct ysfDecoded {
    bool fichOk;
    struct ysfCallInfo call;
    uint8_t voiceCount;
    struct ysfVoiceSlot voice[YSF_RX_VOICE_SLOTS];
    bool textChanged;
    uint8_t dataBlocks;   /**< data-channel blocks decoded in this frame   */
    uint8_t textMessages; /**< messages completed in this frame            */
    uint8_t unsupported;  /**< slots of a mode this build cannot decode    */
};

/** Steps of the rate-1/2 K=5 code, the longest block the layer decodes. */
#define YSF_TRELLIS_MAX_STEPS 200

/** Frame layer state.  One per receiver. */
struct ysf_frame_layer {
    struct ysfDecoded out;
    struct ysfCallInfo call;
    struct ysfText text;
    uint8_t trellisHist[YSF_TRELLIS_MAX_STEPS][16];
};

void ysf_frame_reset(struct ysf_frame_layer *fl);

/**
 * Decode one frame.  Returns the layer's snapshot (valid until the next call)
 * or NULL if `frame` is NULL.  `fich` receives the parsed header, zeroed when
 * the FICH did not verify.
 */
const struct ysfDecoded *ysf_frame_decode(struct ysf_frame_layer *fl,
                                          const struct ysf_phy_frame *frame,
                                          ysf_fich_t *fich);

/** Current per-transmission state (never NULL). */
const struct ysfCallInfo *ysf_frame_call(const struct ysf_frame_layer *fl);

/** Current text message (never NULL). */
const struct ysfText *ysf_frame_text(const struct ysf_frame_layer *fl);

#endif /* YSF_FRAME_H */
