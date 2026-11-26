/* tetra_ul - internal definitions
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef TETRA_UL_INTERNAL_H
#define TETRA_UL_INTERNAL_H

#include <stdint.h>

#include "tetra_ul.h"

#define UL_MAX_SYMBOLS TETRA_UL_NUB_SYMBOLS

/* ---- front end ---------------------------------------------------------- */

#define UL_MF_TAPS 41 /* RRC matched filter, +-5 symbols at 4 samples/symbol */
#define UL_MF_DELAY (UL_MF_TAPS / 2) /* matched filter group delay, samples */
#define UL_DC_ALPHA (1.0f / 2048.0f)

/* Ring of complex differential samples d[n] = y[n] * conj(y[n-1]) at
 * 4 samples/symbol, plus their magnitudes. 1024 samples = 2 slots, enough to
 * replay the first 121 symbols of a burst that was detected at its training
 * sequence and to keep the search window. */
#define UL_RING 1024
#define UL_RING_MASK (UL_RING - 1)

/* ---- ported demodulator (see tetra_ul_demod.c) -------------------------- */

#define UL_DM_HIST 64 /* integrated samples kept, power of two */
#define UL_DM_EQ_TAPS 9

struct ul_dm {
	/* Last four phase samples: the integrate-and-dump window is exactly one
	 * symbol at 4 samples/symbol, so no resampling is needed */
	float in[TETRA_UL_SPS];
	unsigned in_pos;
	float hist[UL_DM_HIST];
	uint32_t written;
	int32_t next_int;
	float next_frac;
	/* Gain and carrier offset, phi = gain * (d - offset) */
	float gain, offset;
	/* 9 tap symbol spaced equalizer, applied centred on the burst */
	float eq[UL_DM_EQ_TAPS];
	/* One integrated phase change per symbol, and the equalized value */
	float d[UL_MAX_SYMBOLS];
	float x[UL_MAX_SYMBOLS];
	float y[UL_MAX_SYMBOLS];
	uint16_t n;      /* symbols collected */
	uint16_t limit;  /* stop after this many (burst length) */
	/* Statistics */
	float err_mean;  /* mean square decision error, rad^2 */
	float phase_err; /* RMS decision error, percent of pi/4 */
	uint8_t done;
};

void ul_dm_init(struct ul_dm *dm);
void ul_dm_start(struct ul_dm *dm, uint16_t nsym, float pos_in);
void ul_dm_feed(struct ul_dm *dm, const float *phase, unsigned n);
int ul_dm_finish(struct ul_dm *dm); /* 0 ok, -1 no usable burst */

/* ---- channel coding (tetra_ul_chan.c) ----------------------------------- */

#define UL_SCRAMB_INIT 3u

uint32_t ul_scramb_init(uint16_t mcc, uint16_t mnc, uint8_t colour_code);
void ul_scramb_bits(uint32_t init, uint8_t *out, unsigned n);
void ul_descramble(int8_t *out, const int8_t *in, const uint8_t *seq, unsigned n);

/* CRC-16 register (initial 0xffff, MSB first) */
uint16_t ul_crc16(const uint8_t *bits, unsigned n);

/* mother-code output of one input symbol (4 bits for CCH, 3 for TCH) */
unsigned ul_cch_out(unsigned state, unsigned bit);
unsigned ul_tch_out(unsigned state, unsigned bit);
unsigned ul_tch_parity(const uint8_t *class2);
int ul_tch_punct(unsigned k, unsigned g);

void ul_deinterleave(unsigned k, unsigned a, const int8_t *in, int8_t *out);

/* the inverse of ul_deinterleave: host transmitter test only */
void ul_interleave(unsigned k, unsigned a, const int8_t *in, int8_t *out);

/* type-4/5 bits of one block -> type-1 bits; returns 1 if the CRC-16 passed */
int ul_decode_sch(struct tetra_ul *ul, const int8_t *soft, const uint8_t *seq,
		  unsigned type345, unsigned type2, unsigned type1, unsigned a,
		  uint8_t *bits);

/* full slot speech: 432 type-4 bits -> 274 type-1 bits; 1 = parity ok */
int ul_decode_tch_full(struct tetra_ul *ul, const int8_t *soft432, uint8_t *bits);

/* ---- receiver ----------------------------------------------------------- */

enum ul_state {
	UL_IDLE = 0,
	UL_COLLECT
};

struct tetra_ul {
	tetra_ul_cfg_t cfg;

	/* front end */
	float dc_i, dc_q;
	float taps[UL_MF_TAPS];
	float mf_i[2 * UL_MF_TAPS], mf_q[2 * UL_MF_TAPS];
	unsigned mf_pos;
	float prev_i, prev_q;
	int have_prev;
	float d_re[UL_RING], d_im[UL_RING], d_mag[UL_RING];
	uint32_t d_wr; /* absolute sample counter */

	/* training references, differential symbols (unit amplitude) */
	float ref_n[11][2], ref_p[11][2], ref_x[15][2];
	uint8_t bits_n[22], bits_p[22], bits_x[30];

	/* energy gate */
	float e_fast, e_long;

	/* burst acquisition */
	uint8_t state;
	struct {
		uint8_t type;
		uint8_t train;
		uint32_t start; /* 4 sps sample index of burst symbol 0 */
		float mu;       /* fractional timing, samples */
		uint16_t nsym;
		float score;
		uint32_t fed_to; /* last 4 sps sample handed to the demod */
	} pend;
	uint32_t hold_until;
	int64_t slot_ref;
	/* burst acquisition: one peak tracker per burst type. The three
	 * training sequences are independent hypotheses and are validated
	 * separately: the 22 bit n sequence is a sub-sequence of the 30 bit x
	 * one (x bits 5..26), so on a control burst an n hypothesis always
	 * reaches 1.0 at a burst start 64 symbols too early, and with a single
	 * shared tracker it would win the peak, fail the coverage test and
	 * take the real burst down with it. */
	struct {
		float peak;
		uint32_t start;
		uint8_t age;
	} acq[3];

	/* demodulator + decode scratch */
	struct ul_dm dm;
	int8_t soft[TETRA_UL_MAX_SOFT];
	int8_t g[TETRA_UL_MAX_SOFT];   /* type-4 block with the training gap closed */
	int8_t ds[TETRA_UL_MAX_SOFT];
	int8_t t3[432];
	int8_t t3dp[4 * 288];
	uint8_t t2[288];
	uint8_t hard[TETRA_UL_MAX_SOFT];
	uint16_t vit_dec[288];
	uint8_t scr[432];
	uint32_t scr_init;
	uint8_t scr_valid;

	/* output */
	tetra_ul_burst_t burst;
	uint32_t last_burst; /* sample index of the last accepted burst */
	uint8_t have_burst;
	tetra_ul_status_t st;
};

/* helpers shared with the tests through the internal header only */
float ul_rrc(float t, float a);
void ul_soft_from_phase(struct tetra_ul *ul, const float *y, unsigned n, int8_t *soft);

#endif /* TETRA_UL_INTERNAL_H */
