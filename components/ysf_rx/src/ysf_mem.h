/*
 * ysf_mem.h - where the System Fusion state lives in this port.
 *
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * OpenRTX's YsfMem.h puts the sample ring, the decoded-frame snapshots and the
 * Viterbi survivor history in PSRAM through YSF_EXT_RAM (PSRAM_STATE), because
 * that radio keeps its DSP buffers in internal SRAM and its PSRAM is mapped
 * and cache-coherent.
 *
 * This component is built for the Tanmatsu SDR, which has no PSRAM attribute
 * to inherit and must not depend on ESP headers.  There is exactly one
 * allocation: ysf_rx_create() allocates a single struct ysf_rx that holds the
 * PHY (including the 14.7 kB ring) and the frame layer (including the 3.2 kB
 * Viterbi history), so the port simply drops the attribute and the state lives
 * in that block, wherever the caller's allocator put it.  Nothing in this
 * component is static: two receivers can coexist.
 */
#ifndef YSF_MEM_H
#define YSF_MEM_H

/* No memory-space attribute: the state is part of the instance allocated by
 * ysf_rx_create().  Kept as a named macro so the ported sources read like the
 * originals and a future target that does have a fast/slow memory split can
 * redefine it in one place. */
#define YSF_EXT_RAM

#endif /* YSF_MEM_H */
