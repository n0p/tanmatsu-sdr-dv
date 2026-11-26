/* tetra_ul - TETRA (ETSI EN 300 392-2) uplink receiver, phase 1
 *
 * Input:  complex baseband at 72 000 Hz (4 samples per symbol), one 25 kHz
 *         pi/4-DQPSK *uplink* carrier roughly centred on 0 Hz.
 * Output: one callback per detected uplink burst (type, demodulated soft
 *         bits, channel-decoded blocks and their CRC/parity result) and a
 *         pollable status structure.
 *
 * Phase 1 is the physical and lower-MAC receive chain of the uplink:
 * matched filter, per-burst acquisition on the uplink training sequences,
 * differential demodulation, burst splitting at the uplink offsets, and
 * channel decoding of the blocks that a phase-1 receiver can name:
 *
 *   control uplink burst (CB, training x)      SCH/HU, 92 bits, CRC-16
 *   normal uplink burst, training n            SCH/F, 268 bits, CRC-16
 *                                              or TCH/S full slot, 274 bits,
 *                                              8 parity bits
 *   normal uplink burst, training p            SCH/HD block 1, 124 bits,
 *                                              CRC-16; block 2 as SCH/HD or
 *                                              half-slot TCH/S (detected but
 *                                              not decoded, see README)
 *
 * Not in phase 1: half-slot speech decoding (EN 300 395-2 clause 5.6), any
 * FEC above the block code, the ACELP vocoder, upper MAC / CMCE, and the
 * application. See README.md.
 *
 * No downlink is needed and none is used: the burst layout, the training
 * sequences and the per-burst timing are the uplink ones. The one thing that
 * cannot be discovered on an uplink is the cell scrambling code, so it must
 * be preset with tetra_ul_set_cell(); without it the blocks are decoded
 * unscrambled, which is correct only for a synthetic (test) signal.
 *
 * Memory: one allocation (tetra_ul_create); the instance is 22 128 bytes on
 * RV32 (sizeof(struct tetra_ul)). No heap use after create, no global state,
 * no floating point double.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef TETRA_UL_H
#define TETRA_UL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TETRA_UL_SAMPLE_RATE_HZ 72000
#define TETRA_UL_SYMBOL_RATE_HZ 18000
#define TETRA_UL_SPS 4 /* samples per symbol */

/* EN 300 392-2 Table 9.2 / 9.3 / 9.5 */
#define TETRA_UL_SLOT_SYMBOLS 255
#define TETRA_UL_NUB_SYMBOLS 231 /* normal uplink burst, 462 modulation bits */
#define TETRA_UL_CB_SYMBOLS 103  /* control uplink burst, 206 modulation bits */
#define TETRA_UL_MAX_SOFT 462    /* soft bits of one burst (NUB) */

/* largest decoded block: TCH/S full slot (2 x 137 type-1 bits = 274) */
#define TETRA_UL_MAX_BITS 288
#define TETRA_UL_MAX_BLOCKS 2

typedef struct tetra_ul tetra_ul_t;

/* Burst types. The training sequence is the discriminator, as on the air:
 * n and p are the two normal uplink training sequences, x the extended one
 * of the control uplink burst. */
typedef enum {
	TETRA_UL_BURST_NONE = 0,
	TETRA_UL_BURST_NUB_N = 1, /* normal uplink burst, training sequence n */
	TETRA_UL_BURST_NUB_P = 2, /* normal uplink burst, training sequence p */
	TETRA_UL_BURST_CB = 3     /* control uplink burst, training sequence x */
} tetra_ul_burst_type_t;

/* Logical channel of one decoded block (see README for what is implemented). */
typedef enum {
	TETRA_UL_CH_NONE = 0,
	TETRA_UL_CH_SCH_HU = 1,     /* 92 information bits, CRC-16 */
	TETRA_UL_CH_SCH_F = 2,      /* 268 information bits, CRC-16 */
	TETRA_UL_CH_SCH_HD = 3,     /* 124 information bits, CRC-16 */
	TETRA_UL_CH_TCH_S = 4,      /* full slot speech, 274 type-1 bits, parity */
	TETRA_UL_CH_TCH_S_HALF = 5  /* half slot speech: detected, not decoded */
} tetra_ul_chan_t;

#define TETRA_UL_TRAIN_N 1
#define TETRA_UL_TRAIN_P 2
#define TETRA_UL_TRAIN_X 3

/* One block of a burst. bits[] are one bit per byte, first transmitted bit
 * first; positive soft decisions are bit 0 (same convention as tetra_rx). */
typedef struct {
	uint8_t chan;    /* tetra_ul_chan_t */
	uint8_t decoded; /* 1: bits[] holds the channel-decoded payload */
	uint8_t crc_ok;  /* 1: CRC-16 (SCH) or speech parity check passed */
	uint16_t nbits;  /* payload bits in bits[] */
	uint8_t bits[TETRA_UL_MAX_BITS];
} tetra_ul_block_t;

typedef struct {
	uint8_t type;    /* tetra_ul_burst_type_t */
	uint8_t train;   /* TETRA_UL_TRAIN_N / _P / _X */
	uint8_t slot;    /* relative slot phase 0..3 (see README) */
	uint8_t subslot; /* CB only: 0 = first subslot, 1 = second */
	uint8_t n_blocks;
	uint8_t crc_ok; /* 1 if every decoded block passed its check */

	float sync_score;      /* normalised training correlation, 0..0.707 */
	float freq_offset_hz;  /* carrier offset estimated from the burst */
	float snr_db;          /* symbol SNR estimate */

	int16_t n_soft;         /* soft bits of the whole burst (2 per symbol) */
	const int8_t *soft;     /* valid only during the callback */

	/* blk[0] is the burst's main payload (SCH/HU, SCH/F, TCH/S, or block 1
	 * of a NUB with training p); blk[1] is block 2 of such a NUB. */
	tetra_ul_block_t blk[TETRA_UL_MAX_BLOCKS];
} tetra_ul_burst_t;

/* Synchronous, from inside tetra_ul_process_cf32(). The pointer is owned by
 * the receiver and is only valid until the callback returns. */
typedef void (*tetra_ul_burst_cb_t)(void *user, const tetra_ul_burst_t *burst);

typedef struct {
	tetra_ul_burst_cb_t on_burst;
	void *user;
	uint8_t no_dc_block; /* 0 (default): one pole DC blocker on the input */
	/* Soft value at pi/4 from the decision boundary; 0 selects the default
	 * (40, proportional to the phase error, as in tetra_rx). OpenRTX uses
	 * 200 to saturate, which protects its decoder against discriminator
	 * clicks; an IQ front end has none. */
	float soft_scale;
} tetra_ul_cfg_t;

typedef struct {
	uint8_t locked;     /* a burst was seen in the last 144 slots */
	uint8_t slot_mask;  /* bit n: slot phase n has carried a burst */
	uint8_t last_type;  /* tetra_ul_burst_type_t of the last burst */
	uint32_t bursts;    /* bursts reported to the callback */
	uint32_t crc_ok;    /* blocks with a good CRC / parity check */
	uint32_t crc_fail;  /* blocks with a bad CRC / parity check */
	uint32_t candidates;/* detections over the threshold, before the gates */
	float sync_score;   /* last accepted burst */
	float freq_offset_hz;
	float snr_db;
	float level; /* mean |differential symbol|, running */
} tetra_ul_status_t;

/* Create with one allocation. cfg may be NULL (no callback). Returns NULL on
 * allocation failure. */
tetra_ul_t *tetra_ul_create(const tetra_ul_cfg_t *cfg);
void tetra_ul_destroy(tetra_ul_t *ul);

/* Forget all state (front end, pending burst, lock, statistics). The cell
 * scrambling code set with tetra_ul_set_cell() is kept. */
void tetra_ul_reset(tetra_ul_t *ul);

/* Preset the cell identity so that type-4 bits can be descrambled. Without a
 * BSCH this is the only way to get the scrambling code (EN 300 392-2 8.2.5).
 * Returns 0, or -1 if the instance is NULL. */
int tetra_ul_set_cell(tetra_ul_t *ul, uint16_t mcc, uint16_t mnc, uint8_t colour_code);
void tetra_ul_clear_cell(tetra_ul_t *ul);

/* Feed n complex samples (interleaved I/Q) at 72 000 Hz. Any n, including 0
 * and 1, and any chunking of the stream is allowed. */
void tetra_ul_process_cf32(tetra_ul_t *ul, const float *iq, size_t n);

void tetra_ul_get_status(const tetra_ul_t *ul, tetra_ul_status_t *st);

#ifdef __cplusplus
}
#endif

#endif /* TETRA_UL_H */
