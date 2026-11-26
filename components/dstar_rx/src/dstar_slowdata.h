/*
 * D-STAR slow-data channel: 1200 bit/s inside the DV frames, carrying the
 * 20-character TX message, copies of the radio header, NMEA and D-PRS
 * position sentences.
 *
 * Ported from OpenRTX branch c62/mega,
 * openrtx/include/protocols/DSTAR/DStarSlowData.h and
 * openrtx/src/protocols/DSTAR/DStarSlowData.c.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * JARL STD-7 only standardises the 24 bits per frame and the resync word every
 * 21st frame.  The 6-byte block layout (type in the high nibble, length in the
 * low nibble, 0x66 padding) and the block types come from G4KLX, "The Format
 * of D-Star Slow Data" (v0.2), and match what Icom radios emit.
 */
#ifndef DSTAR_RX_SLOWDATA_H
#define DSTAR_RX_SLOWDATA_H

#include <stdbool.h>
#include <stdint.h>

#include "dstar_defs.h"

/** A position fix decoded from the slow data. */
struct dstar_fix {
    bool valid;      /**< a sentence was parsed and had a fix */
    bool fromAprs;   /**< came from a D-PRS ($$CRC) line */
    int32_t lat;     /**< latitude, degrees * 1e6, north positive */
    int32_t lon;     /**< longitude, degrees * 1e6, east positive */
    int32_t alt;     /**< altitude, metres (0 when absent) */
    int32_t speed;   /**< speed, km/h (0 when absent) */
    uint16_t course; /**< course, degrees (0 when absent) */
};

/** Accumulator of the slow-data channel. */
struct dstar_slow {
    uint8_t half;                  /**< 0: next 3 bytes start a block */
    uint8_t blk[DSTAR_SLOW_BLOCK]; /**< block being assembled */
    uint8_t last[DSTAR_SLOW_BLOCK];/**< last complete block */
    uint8_t hdr[45];               /**< radio-header copy being assembled */
    uint8_t hdrLen;
    char text[DSTAR_TEXT_LEN + 1]; /**< TX message being assembled */
    uint8_t textMask;              /**< fragments seen, bit per 5 characters */
    char gps[DSTAR_GPS_LEN + 1];   /**< NMEA / D-PRS sentence being assembled */
    uint8_t gpsLen;
    uint8_t lastType;              /**< type of the last complete block */
    uint32_t blocks;               /**< complete blocks since reset */
};

/** Clear the accumulator (new transmission). */
void dstar_slow_reset(struct dstar_slow *sd);

/**
 * @brief Push the 24 slow bits of one frame (already de-scrambled).
 *
 * @return true when a complete 6-byte block was assembled by this call.
 */
bool dstar_slow_push(struct dstar_slow *sd, const uint8_t slow[DSTAR_SLOW_BYTES]);

/** The 20-character message when all four fragments arrived, else NULL. */
const char *dstar_slow_text(struct dstar_slow *sd);

/** A complete NMEA / D-PRS sentence when one just ended, else NULL. */
const char *dstar_slow_sentence(struct dstar_slow *sd);

/** Parse a position sentence (NMEA 0183 or D-PRS), no libm. */
bool dstar_fix_parse(const char *sentence, struct dstar_fix *fix);

/** NMEA checksum of a sentence body ("GPGGA,..." without '$' and '*'). */
uint8_t dstar_nmea_checksum(const char *body, int len);

#endif /* DSTAR_RX_SLOWDATA_H */
