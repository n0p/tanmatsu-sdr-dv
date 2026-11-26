/* ax25_gen - build AX.25 UI frames and HDLC bit streams for the host tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#ifndef AX25_GEN_H
#define AX25_GEN_H

#include <stddef.h>
#include <stdint.h>

/* Build one AX.25 UI frame: destination, source, digipeaters, control 0x03,
 * PID 0xf0, information field, FCS. A digipeater name ending in '*' is marked
 * as already repeated (bit 7 of its SSID byte). Returns the frame length
 * including the two FCS bytes, 0 if it does not fit in cap. */
size_t ax25_gen_ui(uint8_t *out, size_t cap, const char *dst, const char *src,
                   const char *const *digis, int n_digis,
                   const char *info, size_t info_len);

/* Append the on-air bit stream of a frame: pre_flags flags, the frame bytes
 * LSB first with HDLC bit stuffing, post_flags flags. Flags already in the
 * stream are reused when pre_flags is 0. Returns the new length of bits, or 0
 * if bits does not have room. */
size_t ax25_gen_bits(uint8_t *bits, size_t cap, size_t pos,
                     const uint8_t *frame, size_t len,
                     int pre_flags, int post_flags);

#endif /* AX25_GEN_H */
