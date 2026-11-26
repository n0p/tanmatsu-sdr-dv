/*
 * D-STAR radio header: packing, CRC-16/X.25, rate-1/2 K=3 convolutional
 * coding, the 24-column interleaver and the PN scrambler (JARL STD-7 Ap1/Ap2).
 *
 * Ported from OpenRTX branch c62/mega,
 * openrtx/include/protocols/DSTAR/DStarFec.h and
 * openrtx/src/protocols/DSTAR/DStarFec.c.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef DSTAR_RX_FEC_H
#define DSTAR_RX_FEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dstar_defs.h"

/** A decoded (or to-be-encoded) radio header, as text. */
struct dstar_header {
    uint8_t flags[3];              /**< flag 1, 2, 3 */
    char rpt2[DSTAR_CALL_LEN + 1]; /**< destination repeater */
    char rpt1[DSTAR_CALL_LEN + 1]; /**< source repeater */
    char ur[DSTAR_CALL_LEN + 1];   /**< other station */
    char my[DSTAR_CALL_LEN + 1];   /**< own callsign */
    char sfx[DSTAR_SUFFIX_LEN + 1];/**< own-callsign suffix */
    bool crcOk;                    /**< P_FCS checked out (decode only) */
    int16_t viterbi;               /**< coded bits the Viterbi changed (decode only) */
};

/**
 * Per-receiver Viterbi path memory.  Keeping it in the instance (instead of a
 * file-scope buffer) makes the decoder re-entrant and keeps the ESP32 build
 * free of a 1.3 kB BSS object.
 */
struct dstar_fec {
    uint8_t path[330][4];
};

/** Clear the path memory (optional; every entry is written before it is read). */
void dstar_fec_init(struct dstar_fec *fec);

/** CRC-16/X.25: reflected 0x8408, init 0xFFFF, final inversion. */
uint16_t dstar_crc16(const uint8_t *data, size_t len);

/** Serialise a header into 41 bytes and append its P_FCS. */
void dstar_header_pack(const struct dstar_header *hdr,
                       uint8_t out[DSTAR_HEADER_BYTES]);

/** Parse a 41-byte header into text fields (does not check the CRC). */
void dstar_header_unpack(const uint8_t in[DSTAR_HEADER_BYTES],
                         struct dstar_header *hdr);

/** True when the P_FCS of a 41-byte header matches. */
bool dstar_header_check(const uint8_t in[DSTAR_HEADER_BYTES]);

/** Code a 41-byte header into the 660 on-air bits (transmission order). */
void dstar_header_encode(const uint8_t hdr[DSTAR_HEADER_BYTES],
                         uint8_t bits[DSTAR_CODED_BITS]);

/**
 * @brief Decode 660 soft bits into a header.
 *
 * @return true when the CRC checked out; the struct is filled either way.
 */
bool dstar_header_decode(struct dstar_fec *fec,
                         const int8_t soft[DSTAR_CODED_BITS],
                         struct dstar_header *hdr);

/** The PN sequence of the scrambler, one bit per byte. */
void dstar_pn_bits(uint8_t *out, size_t len);

#endif /* DSTAR_RX_FEC_H */
