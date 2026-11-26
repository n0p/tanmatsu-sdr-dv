/* tetra_ul - TETRA uplink receiver, phase 1: API, front end, burst search
 *
 *   DC block -> RRC matched filter (4 samples/symbol) -> unit differential
 *   samples u[n] = y[n] conj(y[n-1]) / |...| -> per-symbol differential
 *   d4[n] = u[n] u[n-1] u[n-2] u[n-3] = y[n] conj(y[n-4]) / |...| ->
 *   sliding correlation against the uplink training sequences n, p and x at
 *   4 sample phases -> per-burst fractional timing -> ported OpenRTX symbol
 *   demodulator -> soft bits -> uplink block split -> channel decoding
 *   (CRC-16 / speech parity).
 *
 * The correlation runs on d4, not on the one-sample differential: d4 is the
 * phase step of one whole symbol, so at the symbol instant it is exactly the
 * pi/4-DQPSK constellation point, while the one-sample differential is a
 * quarter of a step and is amplitude and ISI modulated by the pulse shape.
 * On the host bench d4 raises a clean burst's training correlation from
 * 0.79-0.80 to 0.94-0.96, which is what gives the 15 symbol CB training
 * sequence the same margin as the 11 symbol n/p ones.
 *
 * The uplink assumptions and their justification are in docs/tetra-ul.md
 * (burst layout, rates, differences from the downlink). In one line: a NUB is
 * 231 symbols with d = 17 and its 22 bit training sequence at symbol 127 of
 * the slot, a CB is 103 symbols with the 30 bit sequence x at symbol 61 (or
 * 188.5 in the second subslot), and there is no q, no AACH, no BSCH and no
 * common symbol clock -- hence a burst search and a per-burst demodulator.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "tetra_ul_internal.h"

#define PI_F 3.14159265f
#define TWO_PI_F 6.28318530717959f
#define SPS TETRA_UL_SPS

/* burst acquisition */
#define UL_TH_ACQ 0.88f       /* per-symbol differential training correlation */
#define UL_TH_REFINE 0.88f    /* same correlation at the refined timing */
#define UL_MAG_GATE 1.5f      /* short/long term energy ratio */
#define UL_TH_PHASE_ERR 55.0f /* percent of pi/4, ported OpenRTX metric */
#define UL_LOCK_SLOTS 144u    /* 8 frames without a burst: unlock */
#define UL_SOFT_NOM 40.0f

/* ---- training sequences, EN 300 392-2 9.4.4.3.2 / 9.4.4.3.3 ------------- */

static const uint8_t n_bits[22] = { 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1,
				    0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0 };
static const uint8_t p_bits[22] = { 0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0,
				    0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0 };
static const uint8_t x_bits[30] = { 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1,
				    0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1 };

/* ---- initialisation ---------------------------------------------------- */

float ul_rrc(float t, float a)
{
	float d = 4.0f * a * t;

	if (fabsf(t) < 1e-6f)
		return 1.0f - a + 4.0f * a / PI_F;
	if (fabsf(fabsf(d) - 1.0f) < 1e-4f)
		return a * 0.70710678f *
		       ((1.0f + 2.0f / PI_F) * sinf(PI_F / (4.0f * a)) +
			(1.0f - 2.0f / PI_F) * cosf(PI_F / (4.0f * a)));
	return (sinf(PI_F * t * (1.0f - a)) + d * cosf(PI_F * t * (1.0f + a))) /
	       (PI_F * t * (1.0f - d * d));
}

static float bessel_i0(float x)
{
	float sum = 1.0f, term = 1.0f, q = x * x * 0.25f;
	int k;

	for (k = 1; k < 24; k++) {
		term *= q / (float) (k * k);
		sum += term;
	}
	return sum;
}

/* The receiver works on differential samples d = y[k] * conj(y[k-1]), so the
 * reference has to be the differential of the training symbols: d[i] for
 * symbols i and i+1 of the sequence. The first symbol of the sequence has no
 * predecessor in the burst that the receiver could know (it belongs to the
 * payload), so it is left out and the reference is one symbol shorter. */
/* reference: the training symbols themselves, as unit constellation points */
static void set_ref(float ref[][2], uint8_t *copy, const uint8_t *bits, unsigned nsym)
{
	unsigned i;

	for (i = 0; i < nsym; i++) {
		/* EN 300 392-2 5.5.2.3: (0,0) +pi/4, (0,1) +3pi/4,
		 * (1,1) -3pi/4, (1,0) -pi/4 */
		ref[i][0] = (bits[2 * i + 1] ? -1.0f : 1.0f) * 0.70710678f;
		ref[i][1] = (bits[2 * i] ? -1.0f : 1.0f) * 0.70710678f;
		copy[2 * i] = bits[2 * i];
		copy[2 * i + 1] = bits[2 * i + 1];
	}
}

static void front_end_init(struct tetra_ul *ul)
{
	float e = 0.0f, i0b = bessel_i0(3.0f);
	int k;

	/* RRC alpha 0.35 over +-5 symbols, Kaiser beta 3: with the transmit
	 * RRC this leaves about -40 dB of ISI and rejects the adjacent 25 kHz
	 * channel by more than 60 dB (same filter as the downlink receiver). */
	for (k = 0; k < UL_MF_TAPS; k++) {
		float x = (float) (k - UL_MF_TAPS / 2) / (float) (UL_MF_TAPS / 2);
		float w = bessel_i0(3.0f * sqrtf(1.0f - x * x)) / i0b;

		ul->taps[k] = w * ul_rrc((float) (k - UL_MF_TAPS / 2) * 0.25f, 0.35f);
		e += ul->taps[k] * ul->taps[k];
	}
	/* sum(h^2) = 1/4: a unit power signal gives unit power symbols */
	e = 0.5f / sqrtf(e);
	for (k = 0; k < UL_MF_TAPS; k++)
		ul->taps[k] *= e;
}

tetra_ul_t *tetra_ul_create(const tetra_ul_cfg_t *cfg)
{
	struct tetra_ul *ul = calloc(1, sizeof(*ul));

	if (!ul)
		return NULL;
	if (cfg)
		ul->cfg = *cfg;
	if (!(ul->cfg.soft_scale > 0.0f))
		ul->cfg.soft_scale = UL_SOFT_NOM;

	front_end_init(ul);
	set_ref(ul->ref_n, ul->bits_n, n_bits, 11);
	set_ref(ul->ref_p, ul->bits_p, p_bits, 11);
	set_ref(ul->ref_x, ul->bits_x, x_bits, 15);
	ul_dm_init(&ul->dm);
	tetra_ul_reset(ul);
	return ul;
}

void tetra_ul_destroy(tetra_ul_t *ul)
{
	free(ul);
}

void tetra_ul_reset(tetra_ul_t *ul)
{
	if (!ul)
		return;
	ul->dc_i = ul->dc_q = 0.0f;
	memset(ul->mf_i, 0, sizeof(ul->mf_i));
	memset(ul->mf_q, 0, sizeof(ul->mf_q));
	ul->mf_pos = 0;
	ul->prev_i = ul->prev_q = 0.0f;
	ul->have_prev = 0;
	memset(ul->d_re, 0, sizeof(ul->d_re));
	memset(ul->d_im, 0, sizeof(ul->d_im));
	memset(ul->d_mag, 0, sizeof(ul->d_mag));
	ul->d_wr = 0;
	ul->e_fast = ul->e_long = 0.0f;
	ul->state = UL_IDLE;
	memset(&ul->pend, 0, sizeof(ul->pend));
	memset(ul->acq, 0, sizeof(ul->acq));
	ul->hold_until = 0;
	ul->last_burst = 0;
	ul->have_burst = 0;
	ul->slot_ref = 0;
	memset(&ul->burst, 0, sizeof(ul->burst));
	memset(&ul->st, 0, sizeof(ul->st));
	ul_dm_init(&ul->dm);
}

int tetra_ul_set_cell(tetra_ul_t *ul, uint16_t mcc, uint16_t mnc, uint8_t colour_code)
{
	if (!ul)
		return -1;
	ul->scr_init = ul_scramb_init(mcc, mnc, colour_code);
	ul_scramb_bits(ul->scr_init, ul->scr, sizeof(ul->scr));
	ul->scr_valid = 1;
	return 0;
}

void tetra_ul_clear_cell(tetra_ul_t *ul)
{
	if (!ul)
		return;
	memset(ul->scr, 0, sizeof(ul->scr));
	ul->scr_init = 0;
	ul->scr_valid = 0;
}

/* ---- burst acquisition -------------------------------------------------- */

static int ul_gate(const struct tetra_ul *ul)
{
	/* Digital silence first: with no signal at all the relative test below
	 * cannot tell anything from nothing, and the first samples of a burst
	 * would look like a perfect training sequence. */
	if (ul->e_fast < 1e-9f)
		return 0;
	if (ul->e_long < 1e-9f)
		return 1; /* first signal in the stream: no floor yet */
	return ul->e_fast > UL_MAG_GATE * ul->e_long;
}

/* The front end stores one-sample differentials u[n]; the product of four
 * consecutive ones telescopes into the differential of one symbol,
 * d4[n] = u[n] u[n-1] u[n-2] u[n-3] = y[n] conj(y[n-4]). Because every u[n]
 * is a unit phasor, d4 has exactly unit magnitude and no level dependence:
 * a weak signal is not lost in the eighth power of its amplitude. */
static void ul_d4(const struct tetra_ul *ul, int32_t s, float *re, float *im)
{
	float pr = 1.0f, pi = 0.0f;
	int i;

	for (i = 0; i < SPS; i++) {
		uint32_t k = (uint32_t) (s - i) & UL_RING_MASK;
		float ar = ul->d_re[k], ai = ul->d_im[k];
		float nr = pr * ar - pi * ai;
		float ni = pr * ai + pi * ar;

		pr = nr;
		pi = ni;
	}
	*re = pr;
	*im = pi;
}

/* normalised correlation of the per-symbol differential samples of the
 * training sequence with its constellation reference, ending at sample 'last' */
static float ul_corr(const struct tetra_ul *ul, uint32_t last, const float ref[][2],
		     unsigned n, float *out_re, float *out_im)
{
	float re = 0.0f, im = 0.0f, energy = 0.0f;
	unsigned i;

	for (i = 0; i < n; i++) {
		uint32_t s = last - 4u * (n - 1u - i);
		float dr, di;

		ul_d4(ul, (int32_t) s, &dr, &di);
		re += dr * ref[i][0] + di * ref[i][1];
		im += di * ref[i][0] - dr * ref[i][1];
		energy += dr * dr + di * di;
	}
	*out_re = re;
	*out_im = im;
	if (energy <= 1e-12f)
		return 0.0f;
	return sqrtf(re * re + im * im) / sqrtf(energy * (float) n);
}

/* cubic interpolation of the differential sample stream */
static void ul_d_frac(const struct tetra_ul *ul, float pos, float *out_re, float *out_im)
{
	int32_t i = (int32_t) floorf(pos);
	float mu = pos - (float) i;
	float c0, c1, c2, c3;
	uint32_t a, b, c, d;

	if (i < 2 || i + 2 >= (int32_t) ul->d_wr) {
		uint32_t s = (uint32_t) (i < 0 ? 0 : i) & UL_RING_MASK;

		*out_re = ul->d_re[s];
		*out_im = ul->d_im[s];
		return;
	}
	c0 = -mu * (mu - 1.0f) * (mu - 2.0f) * (1.0f / 3.0f);
	c1 = (mu + 1.0f) * (mu - 1.0f) * (mu - 2.0f) * 0.5f;
	c2 = -(mu + 1.0f) * mu * (mu - 2.0f) * 0.5f;
	c3 = (mu + 1.0f) * mu * (mu - 1.0f) * (1.0f / 6.0f);
	a = (uint32_t) (i - 1) & UL_RING_MASK;
	b = (uint32_t) i & UL_RING_MASK;
	c = (uint32_t) (i + 1) & UL_RING_MASK;
	d = (uint32_t) (i + 2) & UL_RING_MASK;
	*out_re = c0 * ul->d_re[a] + c1 * ul->d_re[b] + c2 * ul->d_re[c] + c3 * ul->d_re[d];
	*out_im = c0 * ul->d_im[a] + c1 * ul->d_im[b] + c2 * ul->d_im[c] + c3 * ul->d_im[d];
}

/* the four-sample differential at a fractional sample position, for the
 * timing search: the product of the four interpolated one-sample
 * differentials it is built from */
static void ul_d4_frac(const struct tetra_ul *ul, float pos, float *re, float *im)
{
	float pr = 1.0f, pi = 0.0f;
	int i;

	for (i = 0; i < SPS; i++) {
		float ar, ai;
		float nr, ni;

		ul_d_frac(ul, pos - (float) i, &ar, &ai);
		nr = pr * ar - pi * ai;
		ni = pr * ai + pi * ar;
		pr = nr;
		pi = ni;
	}
	*re = pr;
	*im = pi;
}

struct ul_burst_cfg {
	uint8_t type;
	uint8_t train;
	uint8_t off; /* first training symbol of the burst */
	uint8_t len; /* training symbols */
	uint16_t nsym;
};

static const struct ul_burst_cfg ul_types[3] = {
	{ TETRA_UL_BURST_NUB_N, TETRA_UL_TRAIN_N, 110, 11, TETRA_UL_NUB_SYMBOLS },
	{ TETRA_UL_BURST_NUB_P, TETRA_UL_TRAIN_P, 110, 11, TETRA_UL_NUB_SYMBOLS },
	{ TETRA_UL_BURST_CB, TETRA_UL_TRAIN_X, 44, 15, TETRA_UL_CB_SYMBOLS },
};

/* differential reference of the training sequence of ul_types[ti] */
static const float (*ul_train_ref(const struct tetra_ul *ul, unsigned ti))[2]
{
	if (ti == 0)
		return ul->ref_n;
	if (ti == 1)
		return ul->ref_p;
	return ul->ref_x;
}

/*
 * A random access burst starts after a guard band, and the training sequence
 * sits inside the burst.  Two things must hold, and neither of them depends
 * on the absolute level of the input:
 *
 *  - the power at the training symbols must stand well above the power just
 *    before the burst.  Without this a run of noise can reach a high
 *    correlation score, because the per-symbol differential is normalised and
 *    therefore turns the noise floor into unit amplitude "symbols";
 *  - the body of the burst must not be empty, which rejects a training match
 *    on a short spike such as a key-up transient.
 */
static int ul_coverage(const struct tetra_ul *ul, uint32_t start, unsigned nsym)
{
	float head = 0.0f, pre = 0.0f, mid = 0.0f;
	unsigned k;

	for (k = 4; k < 12; k++)
		head += ul->d_mag[(start + 4u * k) & UL_RING_MASK];
	for (k = 0; k < 8; k++)
		pre += ul->d_mag[(start - 48u + 4u * k) & UL_RING_MASK];
	for (k = (nsym - 16u) / 2u; k < (nsym + 16u) / 2u; k++)
		mid += ul->d_mag[(start + 4u * k) & UL_RING_MASK];
	if (head <= 1e-12f)
		return 0;
	if (3.0f * pre >= head)
		return 0;
	return head > 0.3f * (4.0f * mid / 16.0f);
}

static float ul_refine(struct tetra_ul *ul, const struct ul_burst_cfg *t,
		       const float (*ref)[2], uint32_t start, float *out_score)
{
	float best = -1.0f, best_mu = 0.0f;
	int i;

	/* A fractional timing correction of +-1 sample around the coarse peak.
	 * d4 marks the phase step of the symbol ending at its sample, so the
	 * correlation peaks exactly at the symbol instant. */
	for (i = 0; i < 9; i++) {
		float mu = -1.0f + 0.25f * (float) i;
		float re = 0.0f, im = 0.0f, energy = 0.0f, score;
		unsigned j;

		for (j = 0; j < t->len; j++) {
			float dr, di;

			ul_d4_frac(ul, (float) (start + 4u * (t->off + j)) + mu,
				   &dr, &di);
			re += dr * ref[j][0] + di * ref[j][1];
			im += di * ref[j][0] - dr * ref[j][1];
			energy += dr * dr + di * di;
		}
		score = energy > 1e-12f ? sqrtf(re * re + im * im) /
					  sqrtf(energy * (float) t->len) : 0.0f;
		if (score > best) {
			best = score;
			best_mu = mu;
		}
	}
	if (out_score)
		*out_score = best;
	return best_mu;
}

static void ul_feed_range(struct tetra_ul *ul, uint32_t from, uint32_t to);

/* start is the ring index of burst symbol 0, i.e. the matched filter output,
 * not the air interface instant: it is UL_MF_DELAY samples later than that */
static void ul_start_collect(struct tetra_ul *ul, const struct ul_burst_cfg *t,
			     uint32_t start, float mu, float score)
{
	uint32_t s0 = (start > 17u) ? start - 16u : 1u;
	uint32_t s_now = ul->d_wr - 1u;

	ul->pend.type = t->type;
	ul->pend.start = start;
	ul->pend.mu = mu;
	ul->pend.nsym = t->nsym;
	ul->pend.score = score;
	ul->pend.train = t->train;
	ul->pend.fed_to = s0 - 1u;
	ul->state = UL_COLLECT;
	/* the demodulator integrates the phase over one symbol and reads it at
	 * the symbol instant, which is where the refined correlation put
	 * burst symbol 0 */
	ul_dm_start(&ul->dm, t->nsym, (float) (start - s0) + mu);
	memset(ul->acq, 0, sizeof(ul->acq));
	ul_feed_range(ul, s0, s_now);
	ul->pend.fed_to = s_now;
}

static void ul_detect(struct tetra_ul *ul, uint32_t k)
{
	unsigned ti, p;

	if (ul->state != UL_IDLE)
		return;
	if (!ul_gate(ul))
		return;
	if ((int32_t) (ul->d_wr - ul->hold_until) < 0)
		return;

	for (ti = 0; ti < 3; ti++) {
		const struct ul_burst_cfg *t = &ul_types[ti];
		const float (*ref)[2] = ul_train_ref(ul, ti);
		float best = 0.0f;
		uint32_t best_start = 0;
		float rscore = 0.0f;
		float mu;

		for (p = 0; p < SPS; p++) {
			uint32_t last = 4u * k + p;
			float re, im, score;

			if (last < 4u * (t->off + t->len - 1u))
				continue;
			score = ul_corr(ul, last, ref, t->len, &re, &im);
			if (score > best) {
				best = score;
				best_start = last - 4u * (t->off + t->len - 1u);
			}
		}

		/* the sliding correlation over a finite training sequence is
		 * a triangle: wait for its peak instead of taking the first
		 * sample that crosses the threshold, which would be several
		 * symbols early */
		if (best > ul->acq[ti].peak) {
			ul->acq[ti].peak = best;
			ul->acq[ti].start = best_start;
			ul->acq[ti].age = 0;
			continue;
		}
		if (++ul->acq[ti].age < 2)
			continue;
		best = ul->acq[ti].peak;
		best_start = ul->acq[ti].start;
		ul->acq[ti].peak = 0.0f;
		ul->acq[ti].age = 0;
		if (best < UL_TH_ACQ)
			continue;
		/* over the acquisition threshold: count it even if the gates
		 * below throw it away, that is what the status counter is for */
		ul->st.candidates++;
		if (!ul_coverage(ul, best_start, t->nsym))
			continue;
		mu = ul_refine(ul, t, ref, best_start, &rscore);
		if (rscore < UL_TH_REFINE)
			continue;
		ul_start_collect(ul, t, best_start, mu, best);
		return;
	}
}

/* ---- channel decoding and reporting ------------------------------------- */

static int8_t soft_clip(float v)
{
	if (v > 127.0f)
		return 127;
	if (v < -127.0f)
		return -127;
	return (int8_t) v;
}

void ul_soft_from_phase(struct tetra_ul *ul, const float *y, unsigned n, int8_t *soft)
{
	float k = ul->cfg.soft_scale / (PI_F / 4.0f);
	unsigned i;

	for (i = 0; i < n && 2u * i + 1u < TETRA_UL_MAX_SOFT; i++) {
		/* b0 = 1 for a negative phase change, b1 = 1 for |phi| > pi/2;
		 * the sign is inverted because this component reports soft
		 * bits with the osmo-tetra convention (negative = 1). */
		soft[2 * i] = soft_clip(y[i] * k);
		soft[2 * i + 1] = soft_clip(-(fabsf(y[i]) - PI_F * 0.5f) * k);
	}
}

static int ul_tail_ok(const int8_t *soft, unsigned nsym)
{
	/* both bursts end with the tail 1 1 0 0 (ETSI EN 300 392-2, 9.4.2).
	 * Only the tail at the end of the burst is checked: the one in front of
	 * it is decoded while the equaliser is still converging. */
	unsigned t = (nsym == TETRA_UL_CB_SYMBOLS) ? 202u : 458u;
	int m = 0;

	m += soft[t] < 0;
	m += soft[t + 1] < 0;
	m += soft[t + 2] >= 0;
	m += soft[t + 3] >= 0;
	return m >= 3;
}

static int64_t ul_round_slot(int64_t x)
{
	return x >= 0 ? (x + 510) / 1020 : -((-x + 510) / 1020);
}

static void ul_place(struct tetra_ul *ul, uint8_t is_cb, int64_t *slot, uint8_t *subslot)
{
	int64_t s0 = (int64_t) ul->pend.start - UL_MF_DELAY - 4 * 17; /* d = 17 */
	int64_t s1 = (int64_t) ul->pend.start - UL_MF_DELAY - 578;    /* d = 144.5 */
	int64_t e0 = s0 - ul_round_slot(s0) * 1020;
	int64_t e1 = s1 - ul_round_slot(s1) * 1020;
	int64_t start = s0;

	*subslot = 0;
	if (is_cb && (e1 < 0 ? -e1 : e1) < (e0 < 0 ? -e0 : e0)) {
		start = s1;
		*subslot = 1;
	}
	*slot = (int64_t) (((ul_round_slot(start) % 4) + 4) % 4);
}

static void ul_block_add(struct tetra_ul *ul, tetra_ul_block_t *blk, uint8_t chan,
			 int decoded, int crc_ok, unsigned nbits, const uint8_t *bits)
{
	blk->chan = chan;
	blk->decoded = (uint8_t) (decoded != 0);
	blk->crc_ok = (uint8_t) (crc_ok != 0);
	blk->nbits = (uint16_t) nbits;
	if (decoded)
		memcpy(blk->bits, bits, nbits);
	if (decoded) {
		if (crc_ok)
			ul->st.crc_ok++;
		else
			ul->st.crc_fail++;
	}
}

/* the type-4 bits of a burst are not contiguous: the training sequence sits in
 * the middle of them (22 bits for the NUB, 30 for the CB), while the channel
 * interleaver works on one contiguous block, so close the gap first */
static void ul_gather(int8_t *dst, const int8_t *soft, unsigned o1, unsigned n1,
		      unsigned o2, unsigned n2)
{
	memcpy(dst, soft + o1, n1);
	memcpy(dst + n1, soft + o2, n2);
}

static void ul_finish_burst(struct tetra_ul *ul)
{
	struct tetra_ul *u = ul;
	tetra_ul_burst_t *b = &u->burst;
	unsigned nsym = u->pend.nsym, nsoft = nsym * 2u, i;
	int any = 0, all = 1;
	int64_t slot;
	uint8_t subslot;

	u->state = UL_IDLE;
	u->hold_until = u->pend.start + 4u * (u->pend.nsym + 8u);

	if (ul_dm_finish(&u->dm) < 0) {
		u->st.candidates++;
		return;
	}
	if (u->dm.phase_err > UL_TH_PHASE_ERR) {
		u->st.candidates++;
		return;
	}
	ul_soft_from_phase(u, u->dm.y, nsym, u->soft);
	if (!ul_tail_ok(u->soft, nsym)) {
		u->st.candidates++;
		return;
	}

	memset(b, 0, sizeof(*b));
	b->type = u->pend.type;
	b->train = u->pend.train;
	b->crc_ok = 0;
	b->sync_score = u->pend.score;
	b->n_soft = (int16_t) nsoft;
	b->soft = u->soft;
	b->freq_offset_hz = u->dm.offset * (float) TETRA_UL_SYMBOL_RATE_HZ / TWO_PI_F;
	b->snr_db = u->dm.err_mean > 1e-6f ? -10.0f * log10f(u->dm.err_mean) : 60.0f;
	if (b->snr_db > 60.0f)
		b->snr_db = 60.0f;
	ul_place(u, u->pend.type == TETRA_UL_BURST_CB, &slot, &subslot);
	b->slot = (uint8_t) slot;
	b->subslot = subslot;

	switch (u->pend.type) {
	case TETRA_UL_BURST_CB: {
		int ok;

		ul_gather(u->g, u->soft, 4, 84, 118, 84);
		ok = ul_decode_sch(u, u->g, u->scr, 168, 112, 92, 13,
				   b->blk[0].bits);

		ul_block_add(u, &b->blk[0], TETRA_UL_CH_SCH_HU, 1, ok, 92, b->blk[0].bits);
		b->n_blocks = 1;
		any = 1;
		all = ok;
		break;
	}
	case TETRA_UL_BURST_NUB_N: {
		int ok;

		ul_gather(u->g, u->soft, 4, 216, 242, 216);
		ok = ul_decode_sch(u, u->g, u->scr, 432, 288, 268, 103,
				   b->blk[0].bits);

		if (ok) {
			ul_block_add(u, &b->blk[0], TETRA_UL_CH_SCH_F, 1, ok, 268,
				     b->blk[0].bits);
		} else {
			/* the speech block is scrambled like the signalling one */
			ul_descramble(u->ds, u->g, u->scr, 432);
			ok = ul_decode_tch_full(u, u->ds, b->blk[0].bits);
			ul_block_add(u, &b->blk[0], TETRA_UL_CH_TCH_S, 1, ok, 274,
				     b->blk[0].bits);
		}
		b->n_blocks = 1;
		any = 1;
		all = ok;
		break;
	}
	case TETRA_UL_BURST_NUB_P: {
		int ok1 = ul_decode_sch(u, u->soft + 4, u->scr, 216, 144, 124, 101,
					b->blk[0].bits);
		int ok2 = ul_decode_sch(u, u->soft + 242, u->scr, 216, 144, 124, 101,
					b->blk[1].bits);

		ul_block_add(u, &b->blk[0], TETRA_UL_CH_SCH_HD, 1, ok1, 124, b->blk[0].bits);
		if (ok2)
			ul_block_add(u, &b->blk[1], TETRA_UL_CH_SCH_HD, 1, ok2, 124,
				     b->blk[1].bits);
		else
			ul_block_add(u, &b->blk[1], TETRA_UL_CH_TCH_S_HALF, 0, 0, 0, NULL);
		b->n_blocks = 2;
		any = 1;
		/* the second half is either a second SCH/HD block (its CRC is
		 * checked by the loop below) or half slot speech, which this
		 * component only reports as detected */
		all = ok1;
		break;
	}
	default:
		break;
	}

	for (i = 0; i < b->n_blocks; i++) {
		if (b->blk[i].decoded && !b->blk[i].crc_ok)
			all = 0;
	}
	b->crc_ok = (uint8_t) (any && all);

	u->st.bursts++;
	u->st.last_type = b->type;
	u->st.sync_score = b->sync_score;
	u->st.freq_offset_hz = b->freq_offset_hz;
	u->st.snr_db = b->snr_db;
	u->st.level = u->dm.offset;
	if (b->slot < 8)
		u->st.slot_mask |= (uint8_t) (1u << b->slot);
	u->last_burst = u->d_wr;
	u->have_burst = 1;
	u->slot_ref = u->pend.start;

	if (u->cfg.on_burst)
		u->cfg.on_burst(u->cfg.user, b);
}

/* ---- sample processing -------------------------------------------------- */

static void ul_feed_range(struct tetra_ul *ul, uint32_t from, uint32_t to)
{
	float phase[32];
	uint32_t s = from;

	while (s <= to) {
		unsigned n = 0;

		while (s <= to && n < 32) {
			phase[n] = atan2f(ul->d_im[s & UL_RING_MASK],
					  ul->d_re[s & UL_RING_MASK]);
			n++;
			s++;
		}
		ul_dm_feed(&ul->dm, phase, n);
	}
}

static void ul_symbol_tick(struct tetra_ul *ul, uint32_t k)
{
	if (ul->state == UL_COLLECT) {
		uint32_t limit = ul->pend.start + 4u * ul->pend.nsym + 8u;
		uint32_t to = ul->d_wr - 1u;

		if (to > limit)
			to = limit;
		if (to > ul->pend.fed_to) {
			ul_feed_range(ul, ul->pend.fed_to + 1u, to);
			ul->pend.fed_to = to;
		}
		if (ul->dm.n >= ul->pend.nsym) {
			ul_finish_burst(ul);
			return;
		}
		/* the stream ended (or the caller stopped) before the last
		 * symbol was available: drop the burst, do not stay stuck */
		if (ul->pend.fed_to >= limit) {
			ul->state = UL_IDLE;
			ul->hold_until = limit;
			ul->st.candidates++;
		}
		return;
	}
	ul_detect(ul, k);
}

static void ul_sample(struct tetra_ul *ul, float xi, float xq)
{
	const float *t = ul->taps, *bi, *bq;
	float ri, rq, p;
	uint32_t pos;
	int k;

	if (!ul->cfg.no_dc_block) {
		ul->dc_i += (xi - ul->dc_i) * UL_DC_ALPHA;
		ul->dc_q += (xq - ul->dc_q) * UL_DC_ALPHA;
		xi -= ul->dc_i;
		xq -= ul->dc_q;
	}

	pos = ul->mf_pos;
	ul->mf_i[pos] = ul->mf_i[pos + UL_MF_TAPS] = xi;
	ul->mf_q[pos] = ul->mf_q[pos + UL_MF_TAPS] = xq;
	if (++pos == UL_MF_TAPS)
		pos = 0;
	ul->mf_pos = pos;
	bi = ul->mf_i + pos;
	bq = ul->mf_q + pos;
	ri = t[UL_MF_TAPS / 2] * bi[UL_MF_TAPS / 2];
	rq = t[UL_MF_TAPS / 2] * bq[UL_MF_TAPS / 2];
	for (k = 0; k < UL_MF_TAPS / 2; k++) {
		ri += t[k] * (bi[k] + bi[UL_MF_TAPS - 1 - k]);
		rq += t[k] * (bq[k] + bq[UL_MF_TAPS - 1 - k]);
	}

	if (ul->have_prev) {
		uint32_t s = ul->d_wr & UL_RING_MASK;
		float dr = ri * ul->prev_i + rq * ul->prev_q;
		float di = rq * ul->prev_i - ri * ul->prev_q;
		float mag = sqrtf(dr * dr + di * di);

		/* unit phasors: the phase is what the correlator and the
		 * demodulator use, the level is kept separately for the
		 * burst coverage check. d4 is a product of four of these, so
		 * without normalisation it would carry |y|^8. */
		ul->d_mag[s] = mag;
		if (mag > 1e-20f) {
			dr /= mag;
			di /= mag;
		} else {
			dr = di = 0.0f;
		}
		ul->d_re[s] = dr;
		ul->d_im[s] = di;
		p = ri * ri + rq * rq;
		ul->e_fast += (p - ul->e_fast) * (1.0f / 64.0f);
		ul->e_long += (p - ul->e_long) * (1.0f / 16384.0f);
	}
	ul->prev_i = ri;
	ul->prev_q = rq;
	ul->have_prev = 1;
	ul->d_wr++;

	if ((ul->d_wr & 3u) == 0u)
		ul_symbol_tick(ul, ul->d_wr / 4u - 1u);
}

void tetra_ul_process_cf32(tetra_ul_t *ul, const float *iq, size_t n)
{
	size_t i;

	if (!ul || (!iq && n))
		return;
	for (i = 0; i < n; i++)
		ul_sample(ul, iq[2 * i], iq[2 * i + 1]);
}

void tetra_ul_get_status(const tetra_ul_t *ul, tetra_ul_status_t *st)
{
	if (!ul || !st)
		return;
	*st = ul->st;
	st->locked = (uint8_t) (ul->have_burst &&
				(ul->d_wr - ul->last_burst) < UL_LOCK_SLOTS * 255u * 4u);
}
