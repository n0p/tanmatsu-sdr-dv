/*
 * D-STAR DV constants (JARL STD-7 ver 7.0).
 *
 * Ported from OpenRTX branch c62/mega,
 * openrtx/include/protocols/DSTAR/DStarDefs.h.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Protocol constants were checked against the public MMDVM DStarDefines.h
 * (g4klx/MMDVM): DSTAR_DATA_SYNC_DATA = 0x00AAB468, DSTAR_END_SYNC_DATA =
 * 0xAAAA135E, DSTAR_SCRAMBLER_BYTES = 70 4F 93.
 */
#ifndef DSTAR_RX_DEFS_H
#define DSTAR_RX_DEFS_H

#include <stdint.h>

/** Symbol rate, bit/s (STD-7 4.1.1). */
#define DSTAR_BAUD 4800

/** One DV frame: 96 bits, 20 ms (STD-7 4.1.2 b). */
#define DSTAR_FRAME_BITS 96
/** Voice bits per frame: AMBE-2020 channel frame (STD-7 4.1.2 b). */
#define DSTAR_VOICE_BITS 72
/** Slow-data bits per frame (STD-7 4.1.2 b). */
#define DSTAR_SLOW_BITS 24
/** Bytes of one voice frame. */
#define DSTAR_VOICE_BYTES 9
/** Bytes of slow data in one frame. */
#define DSTAR_SLOW_BYTES 3
/** Frames between two resynchronisation words (STD-7 4.1.2 c). */
#define DSTAR_SUPERFRAME 21

/** Radio header, on air before coding: 3 flags + 4 calls + suffix + CRC. */
#define DSTAR_HEADER_BYTES 41
/** Information bits of the header, CRC included. */
#define DSTAR_HEADER_INFO_BITS 328
/** Coded header bits on air (rate 1/2, 328 + 2 flush bits). */
#define DSTAR_CODED_BITS 660
/** Bytes needed to hold the coded header (660 bits rounded up). */
#define DSTAR_CODED_BYTES 83

/** Bit sync: 64 bits of "1010..." (STD-7 4.1.1 a). */
#define DSTAR_BITSYNC_BITS 64
/** Bit sync byte, for reference; the pattern is generated, not stored. */
#define DSTAR_BITSYNC_BYTE 0xAA

/** Frame sync, 15 bits "111011001010000" (STD-7 4.1.1 b). */
#define DSTAR_FRAME_SYNC 0x7650u
#define DSTAR_FRAME_SYNC_BITS 15

/** Resynchronisation word, 24 bits "101010101011010001101000"
 *  (STD-7 4.1.2 d): 10-bit bit sync + the 1101000 M-sequence twice. */
#define DSTAR_DATA_SYNC 0xAAB468u
#define DSTAR_DATA_SYNC_BITS 24
/*
 * Two views of the same 24 air bits, 1010101010 1101000 1101000.  MMDVM's
 * DATA_SYNC_DATA (0xAAB468 above) is a shift register with the first bit on
 * air at the top, which is how bitHist holds it.  A frame's slow field is
 * packed first bit = bit 0 of byte 0, as MMDVMHost's DSTAR_DATA_SYNC_BYTES
 * {0x55, 0x2D, 0x16}; read as a little-endian word that is 0x162D55.  The
 * port compared the packed field with 0xAAB468 and its test transmitter sent
 * those bytes, so the two agreed with each other and with no real radio.
 */
#define DSTAR_DATA_SYNC_LE 0x162D55u

/** End pattern, 48 bits: 32 bits of bit sync + "000100110101111" + 0
 *  (STD-7 4.1.2 h), stored as on-air bytes, LSB first per byte. */
#define DSTAR_END_BYTES 6
extern const uint8_t dstarEndPattern[DSTAR_END_BYTES];

/** Slow-data scrambler: first three bytes of the PN sequence (STD-7 Ap1.1). */
extern const uint8_t dstarSlowScrambler[3];

/** Null AMBE frame sent by an idle D-STAR transmitter (air order). */
extern const uint8_t dstarNullVoice[DSTAR_VOICE_BYTES];

/* --------------------------------------------------------------- header --- */

/** Header field offsets (STD-7 4.1.1 c..k). */
#define DSTAR_HDR_FLAGS 0
#define DSTAR_HDR_RPT2 3
#define DSTAR_HDR_RPT1 11
#define DSTAR_HDR_UR 19
#define DSTAR_HDR_MY 27
#define DSTAR_HDR_SFX 35
#define DSTAR_HDR_CRC 39

/** Flag 1 bits (STD-7 4.1.1 c). */
#define DSTAR_FLAG1_DATA 0x80
#define DSTAR_FLAG1_REPEATER 0x40
#define DSTAR_FLAG1_INTERRUPT 0x20
#define DSTAR_FLAG1_CONTROL 0x10
#define DSTAR_FLAG1_EMERGENCY 0x08
#define DSTAR_FLAG1_SUB_MASK 0x07

/* ------------------------------------------------------------ slow data --- */

/** Slow-data block: 6 bytes spanning two frames. */
#define DSTAR_SLOW_BLOCK 6

#define DSTAR_SLOW_TYPE_MASK 0xF0
#define DSTAR_SLOW_LEN_MASK 0x0F

#define DSTAR_SLOW_GPS 0x30
#define DSTAR_SLOW_TEXT 0x40
#define DSTAR_SLOW_HEADER 0x50
#define DSTAR_SLOW_FILLER 0x60
#define DSTAR_SLOW_FAST 0x80
#define DSTAR_SLOW_SQUELCH 0xC0

/** Filler byte of the slow-data channel. */
#define DSTAR_SLOW_FILL 0x66
/** Length of the free-text message, characters. */
#define DSTAR_TEXT_LEN 20
/** Room for one reassembled NMEA / D-PRS sentence. */
#define DSTAR_GPS_LEN 90

/** Own callsign suffix: 4 characters as on air. */
#define DSTAR_SUFFIX_LEN 4
/** Repeater and station callsign: 8 characters as on air. */
#define DSTAR_CALL_LEN 8

/** General call destination. */
#define DSTAR_UR_GENERAL "CQCQCQ  "
/** Destination/source repeater of a simplex (direct) call. */
#define DSTAR_RPT_DIRECT "DIRECT  "

#endif /* DSTAR_RX_DEFS_H */
