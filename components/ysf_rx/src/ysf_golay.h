/*
 * ysf_golay.h - extended Golay(24,12) decoder used by the FICH.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * OpenRTX's YsfFrame.c calls dmr_golay24_correct() from lib/dmr_vocoder.  This
 * component cannot depend on the vocoder, so the same code lives here: same
 * generator, same semantics, no table.
 */
#ifndef YSF_GOLAY_H
#define YSF_GOLAY_H

#include <stdint.h>

/**
 * Correct one extended Golay word.
 *
 * @param w24: the 24 bits as transmitted, first bit in bit 23
 * @param info12: receives the 12 information bits, first bit in bit 11;
 *                may be NULL
 * @return the number of corrected bits (0..3), or -1 if the word is beyond
 *         the three-bit correction radius
 */
int ysf_golay24_correct(uint32_t w24, uint16_t *info12);

#endif /* YSF_GOLAY_H */
