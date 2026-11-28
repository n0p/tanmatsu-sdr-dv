/*
 * D-STAR DV receive PHY: GMSK demodulation of 48 kHz discriminator audio,
 * bit/frame synchronisation, header decoding and 96-bit DV frames.
 *
 * Ported from OpenRTX branch c62/mega,
 * openrtx/include/protocols/DSTAR/DStarPhy.h and
 * openrtx/src/protocols/DSTAR/DStarPhy.c.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * The upstream PHY kept its state in file-scope objects; here it lives in
 * struct dstar_phy, so a receiver is an ordinary object and the component has
 * no mutable BSS.  The DSP is unchanged.
 */
#ifndef DSTAR_RX_PHY_H
#define DSTAR_RX_PHY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dstar_defs.h"
#include "dstar_fec.h"

/** PHY state (values match the public dstar_rx_state_t). */
enum dstar_phy_state {
    DSTAR_PHY_SEARCH = 0,
    DSTAR_PHY_HEADER = 1,
    DSTAR_PHY_DATA = 2
};

/** One decoded DV frame. */
struct dstar_phy_frame {
    uint32_t index;    /**< frame number since the header, 0 is the first */
    bool sync;         /**< carried the resync word instead of slow data */
    uint8_t voice[DSTAR_VOICE_BYTES]; /**< 72 voice bits, air order */
    uint8_t slow[DSTAR_SLOW_BYTES];   /**< 24 slow bits, de-scrambled */
    int8_t level;      /**< mean |soft| of the frame, 0..127 */
};

typedef void (*dstar_phy_header_cb)(void *user, const struct dstar_header *hdr,
                                    int sync_errors);
typedef void (*dstar_phy_frame_cb)(void *user,
                                   const struct dstar_phy_frame *frame);
typedef void (*dstar_phy_eot_cb)(void *user);

struct dstar_phy_callbacks {
    dstar_phy_header_cb on_header;
    dstar_phy_frame_cb on_frame;
    dstar_phy_eot_cb on_eot;
    void *user;
};

/** All demodulator state.  About 3.2 kB, owned by struct dstar_rx. */
struct dstar_phy {
    /* decimating matched filter */
    int16_t inRing[64];
    unsigned inPos;
    unsigned inCount;
    unsigned decPhase;

    /* 24 kHz stream */
    int16_t yRing[512];
    uint32_t yTotal;
    int32_t symPosQ8;
    int32_t dc;       /* carrier offset seen in the 24 kHz stream */

    /* bit and frame state */
    enum dstar_phy_state state;
    uint64_t bitHist; /* 48 bits are needed for the end pattern */
    uint16_t headerBit;
    int8_t headerSoft[DSTAR_CODED_BITS];
    uint16_t frameBit;
    uint8_t frameVoice[DSTAR_VOICE_BYTES];
    uint8_t frameSlow[DSTAR_SLOW_BYTES];
    uint32_t frameIndex;
    unsigned framesSinceSync;
    uint8_t polarity;
    bool lateEntry;   /* in DATA without a header: entered on a resync word */
    int lastSyncErrors;
    uint32_t totalBits;

    /* frame level accumulator */
    int32_t levelSum;
    uint16_t levelCount;
    int8_t lastLevel;

    /* counters */
    uint32_t frames;
    uint32_t framesThisTx;
    uint32_t headers;
    uint32_t headerCrcFail;
    uint32_t resyncs;
    uint32_t eot;

    /* header Viterbi path memory */
    struct dstar_fec fec;
};

/** Initialise (or re-initialise) a PHY object. */
void dstar_phy_init(struct dstar_phy *phy);

/** Drop the sync, timing and frame counter; keep the object usable. */
void dstar_phy_reset(struct dstar_phy *phy);

/**
 * @brief Feed signed 16-bit discriminator audio at 48 kHz.
 *
 * @param cb: callbacks, may be NULL.
 */
void dstar_phy_push(struct dstar_phy *phy, const int16_t *samples, size_t count,
                    const struct dstar_phy_callbacks *cb);

/** @return true while the PHY is receiving 96-bit frames. */
bool dstar_phy_synced(const struct dstar_phy *phy);

/** @return the PHY state (enum dstar_phy_state). */
int dstar_phy_state(const struct dstar_phy *phy);

#endif /* DSTAR_RX_PHY_H */
