/*
 * ysf_phy.h - System Fusion receive PHY (C4FM, 4800 sym/s at 48 kHz).
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Port of openrtx/include/protocols/YSF/YsfPhy.h (branch c62/mega), with the
 * file-static state turned into struct ysf_phy so that a receiver is an
 * object.  The algorithm is unchanged; see ysf_phy.c for the differences.
 */
#ifndef YSF_PHY_H
#define YSF_PHY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ysf_rx.h"

/**
 * Raw-sample ring: one frame (4800 samples) plus 2560 samples of margin, so a
 * frame is always complete inside it.  Not a power of two, so the wrap is a
 * compare (on the write pointer) rather than a mask.
 */
#define YSF_PHY_RING_LEN 7360

/** Samples per symbol at 48 kHz: 48000 / 4800, exactly 10. */
#define YSF_PHY_SPS 10

/** Samples in one frame. */
#define YSF_PHY_FRAME_SAMPLES (YSF_RX_FRAME_SYMBOLS * YSF_PHY_SPS)

/** The PHY's view of a frame: raw dibits plus what the demodulator measured. */
struct ysf_phy_frame {
    uint8_t dibits[YSF_RX_FRAME_DIBITS];
    uint8_t syncErrors;   /**< 0..20 sync symbols that did not match        */
    uint8_t evm;          /**< payload error, percent of the nominal level  */
    uint64_t sampleIndex; /**< input sample of the first sync symbol        */
};

/** Called once per 100 ms frame, from inside ysf_phy_push(). */
typedef void (*ysf_phy_handler)(const struct ysf_phy_frame *frame, void *user);

/** Demodulator state.  One per receiver; no file-static state in the port. */
struct ysf_phy {
    int64_t ringIndex;   /**< total samples written; the last one is n-1     */
    int64_t pos;         /**< next frame's first sync symbol, Q16.16 samples */
    int64_t lastSync;    /**< sample index of the last accepted sync         */
    unsigned write;      /**< ring slot for the next sample (ringIndex % len)*/
    int hunt;            /**< no lock: scan for a sync                       */
    int coast;           /**< frames since the last sync correlation worked  */
    uint8_t errors;      /**< sync errors of the last accepted frame         */
    struct ysf_phy_frame frame;
    int16_t ring[YSF_PHY_RING_LEN];
};

void ysf_phy_init(struct ysf_phy *p);
void ysf_phy_reset(struct ysf_phy *p);
bool ysf_phy_synced(const struct ysf_phy *p);
void ysf_phy_push(struct ysf_phy *p, const int16_t *samples, size_t count,
                  ysf_phy_handler handler, void *user);

#endif /* YSF_PHY_H */
