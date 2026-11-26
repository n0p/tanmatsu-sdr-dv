/* tetra_ul - host test bench: transmitter + receiver round trip
 *
 * The transmitter is part of the test, not of the component: it builds the
 * modulation bits of an uplink burst from a known payload using the encoders
 * of EN 300 392-2 / EN 300 395-2 (CRC-16, convolutional mother code,
 * puncturing, interleaving, scrambling), pi/4-DQPSK modulates them at 4
 * samples/symbol and places the burst 17 symbols into a 255 symbol slot, with
 * optional carrier offset, fractional timing and AWGN.
 *
 * The transmit pulse is the receiver's matched filter (same RRC, alpha 0.35,
 * +-5 symbols), so the pair is exactly matched.
 *
 * Checks: burst type and training detection, BER of the modulation bits, the
 * channel-decoded payload against the transmitted one, CRC/parity, no false
 * bursts on silence or noise, truncated input, chunked feeding.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tetra_ul.h"
#include "tetra_ul_internal.h"

#define PI_F 3.14159265f
#define SPS TETRA_UL_SPS
#define SLOT_SAMPLES (TETRA_UL_SLOT_SYMBOLS * SPS)
#define NSLOTS 6
#define MAXN (NSLOTS * SLOT_SAMPLES)

/* EN 300 392-2 9.4.4.3.2 / 9.4.4.3.3, written out again here on purpose: the
 * test must not take the reference sequences from the code under test. */
static const uint8_t tn_bits[22] = { 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1,
				     0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0 };
static const uint8_t tp_bits[22] = { 0, 1, 1, 1, 1, 0, 1, 0, 0, 1, 0,
				     0, 0, 0, 1, 1, 0, 1, 1, 1, 1, 0 };
static const uint8_t tx_bits[30] = { 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1, 1,
				     0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0, 0, 0, 1, 1 };

static int failures;
static int checks;

#define CHECK(cond, ...)                                                       \
	do {                                                                    \
		checks++;                                                       \
		if (!(cond)) {                                                  \
			failures++;                                             \
			printf("FAIL %s:%d: ", __FILE__, __LINE__);             \
			printf(__VA_ARGS__);                                    \
			printf("\n");                                           \
		}                                                               \
	} while (0)

/* ---- deterministic RNG -------------------------------------------------- */

static uint64_t rng = 0x9e3779b97f4a7c15ull;

static uint32_t rnd(void)
{
	rng ^= rng >> 12;
	rng ^= rng << 25;
	rng ^= rng >> 27;
	return (uint32_t) ((rng * 0x2545f4914f6cdd1dull) >> 32);
}

static float frnd(void)
{
	return (float) (rnd() >> 8) * (1.0f / 16777216.0f);
}

static float grnd(void)
{
	float u = frnd(), v = frnd();

	if (u < 1e-7f)
		u = 1e-7f;
	return sqrtf(-2.0f * logf(u)) * cosf(2.0f * PI_F * v);
}

static void rand_bits(uint8_t *b, unsigned n)
{
	unsigned i;

	for (i = 0; i < n; i++)
		b[i] = (uint8_t) (rnd() & 1u);
}

/* ---- transmitter: channel encoding ---------------------------- */

static int8_t t3buf[432], mubuf[4 * 288];

/* info(type1) -> type-4 bits of an SCH block, scrambled */
static void enc_sch(const uint8_t *info, unsigned type1, unsigned type2,
		    unsigned type345, unsigned a, const uint8_t *seq, int8_t *out)
{
	uint8_t t2[288];
	unsigned k, g, t, st = 0, n = 0, idx = 0;

	memcpy(t2, info, type1);
	{
		uint16_t crc = (uint16_t) (ul_crc16(info, type1) ^ 0xffffu);

		for (k = 0; k < 16; k++)
			t2[type1 + k] = (uint8_t) ((crc >> (15 - k)) & 1u);
	}
	for (k = 0; k < 4; k++)
		t2[type1 + 16 + k] = 0;

	for (t = 0; t < type2; t++) {
		unsigned o = ul_cch_out(st, t2[t]);

		for (g = 0; g < 4; g++)
			mubuf[4 * t + g] = (int8_t) ((o >> g) & 1u);
		st = ((st << 1) | t2[t]) & 0x0fu;
	}
	/* puncture 2/3: keep mother positions {0,1,2,5} of every group of 8 */
	{
		static const unsigned p23[3] = { 0, 1, 4 };

		for (k = 1; k <= type345; k++) {
			unsigned i = k - 1;

			t3buf[k - 1] = mubuf[8 * (i / 3) + p23[i % 3]];
		}
	}
	(void) n;
	(void) idx;
	ul_interleave(type345, a, t3buf, out);
	for (k = 0; k < type345; k++)
		out[k] = (int8_t) (seq[k] ^ (uint8_t) out[k]);
}

/* 274 type-1 bits (2 x 137) -> 432 type-4 bits of a full slot TCH/S */
static void enc_tch(const uint8_t *type1, const uint8_t *seq, int8_t *out)
{
	uint8_t t2[184];
	unsigned k, g, t, st = 0, idx;

	memcpy(t2, type1 + 102, 112);     /* class 1 */
	memcpy(t2 + 112, type1 + 214, 60); /* class 2 */
	{
		unsigned par = ul_tch_parity(type1 + 214);

		for (k = 0; k < 8; k++)
			t2[172 + k] = (uint8_t) ((par >> k) & 1u);
	}
	for (k = 0; k < 4; k++)
		t2[180 + k] = 0;

	for (t = 0; t < 184; t++) {
		unsigned o = ul_tch_out(st, t2[t]);

		for (g = 0; g < 3; g++)
			mubuf[3 * t + g] = (int8_t) ((o >> g) & 1u);
		st = ((st << 1) | t2[t]) & 0x0fu;
	}

	for (k = 0; k < 102; k++)
		t3buf[k] = (int8_t) type1[k];
	idx = 102;
	for (k = 0; k < 184; k++)
		for (g = 0; g < 3; g++)
			if (ul_tch_punct(k, g))
				t3buf[idx++] = mubuf[3 * k + g];

	for (k = 0; k < 24; k++) {
		unsigned c;

		for (c = 0; c < 18; c++)
			out[c * 24 + k] = t3buf[k * 18 + c];
	}
	for (k = 0; k < 432; k++)
		out[k] = (int8_t) (seq[k] ^ (uint8_t) out[k]);
}

/* tail | block1 | training | block2 | tail, EN 300 392-2 Table 9.5 */
static void build_nub(uint8_t *bits, const int8_t *blk1, const int8_t *blk2,
		      const uint8_t *train)
{
	unsigned k;

	bits[0] = 1;
	bits[1] = 1;
	bits[2] = 0;
	bits[3] = 0;
	for (k = 0; k < 216; k++)
		bits[4 + k] = (uint8_t) (blk1[k] & 1);
	for (k = 0; k < 22; k++)
		bits[220 + k] = train[k];
	for (k = 0; k < 216; k++)
		bits[242 + k] = (uint8_t) (blk2[k] & 1);
	bits[458] = 1;
	bits[459] = 1;
	bits[460] = 0;
	bits[461] = 0;
}

/* tail | cb(1..84) | x | cb(85..168) | tail, EN 300 392-2 Table 9.3 */
static void build_cb(uint8_t *bits, const int8_t *blk)
{
	unsigned k;

	bits[0] = 1;
	bits[1] = 1;
	bits[2] = 0;
	bits[3] = 0;
	for (k = 0; k < 84; k++)
		bits[4 + k] = (uint8_t) (blk[k] & 1);
	for (k = 0; k < 30; k++)
		bits[88 + k] = tx_bits[k];
	for (k = 84; k < 168; k++)
		bits[118 + k - 84] = (uint8_t) (blk[k] & 1);
	bits[202] = 1;
	bits[203] = 1;
	bits[204] = 0;
	bits[205] = 0;
}

/* ---- transmitter: modulation ---------------------------------- */

static float mod_i[TETRA_UL_NUB_SYMBOLS * SPS + 64];
static float mod_q[TETRA_UL_NUB_SYMBOLS * SPS + 64];
static float sym_i[TETRA_UL_NUB_SYMBOLS], sym_q[TETRA_UL_NUB_SYMBOLS];

/* pi/4-DQPSK: one phase change per symbol, then RRC with the receiver's
 * matched filter (span +-5 symbols), scaled so the MF output has unit
 * amplitude */
static void modulate(const uint8_t *bits, unsigned nsym, const float *h, unsigned ntaps,
		     float amp, float *oi, float *oq)
{
	unsigned k, j, n = nsym * SPS;
	int t;
	float ph = 0.0f;

	for (k = 0; k < nsym; k++) {
		int b0 = bits[2 * k], b1 = bits[2 * k + 1];

		/* (0,0) +pi/4, (0,1) +3pi/4, (1,1) -3pi/4, (1,0) -pi/4 */
		ph += atan2f((float) (1 - 2 * b0), (float) (1 - 2 * b1));
		sym_i[k] = cosf(ph);
		sym_q[k] = sinf(ph);
	}

	for (j = 0; j < n + ntaps; j++) {
		float ai = 0.0f, aq = 0.0f;

		for (t = 0; t < (int) ntaps; t++) {
			int d = (int) j - t;
			int idx = d / (int) SPS;

			if (d >= 0 && idx >= 0 && idx < (int) nsym && d % (int) SPS == 0) {
				ai += h[t] * sym_i[idx];
				aq += h[t] * sym_q[idx];
			}
		}
		oi[j] = amp * ai;
		oq[j] = amp * aq;
	}
}

/* ---- receiver capture ----------------------------------------- */

struct cap {
	int n;
	struct {
		uint8_t type, train, crc_ok, n_blocks, slot, subslot;
		uint8_t chan[2], blk_ok[2], blk_dec[2], bits[2][288];
		uint16_t blk_n[2];
		int16_t n_soft;
		int8_t soft[TETRA_UL_MAX_SOFT];
		float score, freq, snr;
	} b[4];
};

static void on_burst(void *user, const tetra_ul_burst_t *b)
{
	struct cap *c = user;
	int i, j;

	if (c->n >= 4)
		return;
	i = c->n++;
	c->b[i].type = b->type;
	c->b[i].train = b->train;
	c->b[i].crc_ok = b->crc_ok;
	c->b[i].n_blocks = b->n_blocks;
	c->b[i].slot = b->slot;
	c->b[i].subslot = b->subslot;
	c->b[i].score = b->sync_score;
	c->b[i].freq = b->freq_offset_hz;
	c->b[i].snr = b->snr_db;
	c->b[i].n_soft = b->n_soft;
	if (b->soft && b->n_soft <= TETRA_UL_MAX_SOFT)
		memcpy(c->b[i].soft, b->soft, (size_t) b->n_soft);
	for (j = 0; j < b->n_blocks && j < 2; j++) {
		c->b[i].chan[j] = b->blk[j].chan;
		c->b[i].blk_ok[j] = b->blk[j].crc_ok;
		c->b[i].blk_dec[j] = b->blk[j].decoded;
		c->b[i].blk_n[j] = b->blk[j].nbits;
		if (b->blk[j].decoded)
			memcpy(c->b[i].bits[j], b->blk[j].bits, b->blk[j].nbits);
	}
}

static void run(tetra_ul_t *ul, const float *iq, size_t n, unsigned chunk, struct cap *c)
{
	size_t off = 0;

	memset(c, 0, sizeof(*c));
	/* the capture belongs to the run: the callback user is fixed at
	 * tetra_ul_create(), so rebind it here or both runs of a test would
	 * be recorded into the same struct */
	ul->cfg.user = c;
	if (chunk == 0)
		chunk = (unsigned) n;
	while (off < n) {
		size_t k = n - off < chunk ? n - off : chunk;

		tetra_ul_process_cf32(ul, iq + 2 * off, k);
		off += k;
	}
}

/* ---- signal construction -------------------------------------- */

static float sig_i[MAXN], sig_q[MAXN], tmp_i[MAXN], tmp_q[MAXN];

static void clear_signal(unsigned n)
{
	memset(sig_i, 0, n * sizeof(float));
	memset(sig_q, 0, n * sizeof(float));
}

/* add a burst at slot 'slot', 17 symbols in */
static void add_burst(unsigned slot, const uint8_t *bits, unsigned nsym, const float *h,
		      unsigned ntaps, float amp)
{
	unsigned base = slot * SLOT_SAMPLES + 17u * SPS;
	unsigned n = nsym * SPS + ntaps, j;

	modulate(bits, nsym, h, ntaps, amp, mod_i, mod_q);
	for (j = 0; j < n && base + j < MAXN; j++) {
		sig_i[base + j] += mod_i[j];
		sig_q[base + j] += mod_q[j];
	}
}

/* common carrier offset (Hz) and optional fractional sample delay */
static void impair(float cfo_hz, float frac, float snr_db, unsigned n)
{
	unsigned i;
	float w = 2.0f * PI_F * cfo_hz / (float) TETRA_UL_SAMPLE_RATE_HZ;
	float p = 0.0f, sigma = 0.0f;

	for (i = 0; i < n; i++) {
		float c = cosf(w * (float) i), s = sinf(w * (float) i);
		float ri = sig_i[i] * c - sig_q[i] * s;
		float rq = sig_i[i] * s + sig_q[i] * c;

		sig_i[i] = ri;
		sig_q[i] = rq;
	}
	if (frac != 0.0f) {
		memcpy(tmp_i, sig_i, n * sizeof(float));
		memcpy(tmp_q, sig_q, n * sizeof(float));
		for (i = 0; i < n; i++) {
			float pos = (float) i - frac;
			int j = (int) floorf(pos);
			float mu = pos - (float) j;
			int a = j < 0 ? 0 : j, b = a + 1;

			if (b >= (int) n)
				b = (int) n - 1;
			sig_i[i] = tmp_i[a] * (1.0f - mu) + tmp_i[b] * mu;
			sig_q[i] = tmp_q[a] * (1.0f - mu) + tmp_q[b] * mu;
		}
	}
	if (snr_db > -100.0f) {
		for (i = 0; i < n; i++)
			p += sig_i[i] * sig_i[i] + sig_q[i] * sig_q[i];
		p /= (float) n;
		sigma = sqrtf(p / powf(10.0f, snr_db / 10.0f) * 0.5f);
		for (i = 0; i < n; i++) {
			sig_i[i] += sigma * grnd();
			sig_q[i] += sigma * grnd();
		}
	}
}

/* ---- tests ---------------------------------------------------- */

static tetra_ul_t *make_ul(struct cap *cap, int with_cell, uint32_t *scr_init,
			   uint8_t *seq, const float **taps, unsigned *ntaps)
{
	tetra_ul_cfg_t cfg;

	memset(&cfg, 0, sizeof(cfg));
	cfg.on_burst = on_burst;
	cfg.user = cap;
	{
		tetra_ul_t *ul = tetra_ul_create(&cfg);

		if (!ul)
			return NULL;
		if (with_cell)
			tetra_ul_set_cell(ul, 901, 999, 1);
		*scr_init = ul_scramb_init(901, 999, 1);
		ul_scramb_bits(*scr_init, seq, 432);
		*taps = ul->taps;
		*ntaps = UL_MF_TAPS;
		return ul;
	}
}

static unsigned ber_soft(const int8_t *soft, const uint8_t *bits, unsigned nbits)
{
	unsigned i, err = 0;

	/* symbol 0 has no differential reference (its phase is taken against
	 * the guard), so bits 1 and 2 are not counted */
	for (i = 2; i < nbits; i++)
		if ((soft[i] < 0) != (bits[i] != 0))
			err++;
	return err;
}

static void test_nub_n_sch_f(void)
{
	struct cap cap;
	uint8_t info[268], bits[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4[432];
	tetra_ul_status_t st;

	rand_bits(info, 268);
	enc_sch(info, 268, 288, 432, 103, seq, t4);
	build_nub(bits, t4, t4 + 216, tn_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, bits, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	{
		static float iq[2 * NSLOTS * SLOT_SAMPLES];
		unsigned i;

		for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
			iq[2 * i] = sig_i[i];
			iq[2 * i + 1] = sig_q[i];
		}
		run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);
	}
	tetra_ul_get_status(ul, &st);

	CHECK(cap.n == 1, "SCH/F: %d bursts, expected 1", cap.n);
	if (cap.n == 1) {
		CHECK(cap.b[0].type == TETRA_UL_BURST_NUB_N, "type %u", cap.b[0].type);
		CHECK(cap.b[0].train == TETRA_UL_TRAIN_N, "train %u", cap.b[0].train);
		CHECK(cap.b[0].crc_ok == 1, "crc_ok 0");
		CHECK(cap.b[0].n_blocks == 1 && cap.b[0].chan[0] == TETRA_UL_CH_SCH_F,
		      "chan %u", cap.b[0].chan[0]);
		CHECK(cap.b[0].blk_n[0] == 268, "nbits %u", (unsigned) cap.b[0].blk_n[0]);
		CHECK(memcmp(cap.b[0].bits[0], info, 268) == 0, "payload mismatch");
		CHECK(ber_soft(cap.b[0].soft, bits, 462) == 0, "BER %u",
		      ber_soft(cap.b[0].soft, bits, 462));
		CHECK(fabsf(cap.b[0].score) > 0.6f, "score %f", (double) cap.b[0].score);
		printf("  SCH/F clean: score %.3f snr %.1f dB freq %.0f Hz\n",
		       (double) cap.b[0].score, (double) cap.b[0].snr,
		       (double) cap.b[0].freq);
	}
	CHECK(st.bursts == 1 && st.crc_ok == 1 && st.locked == 1, "status %u/%u/%u",
	      st.bursts, st.crc_ok, st.locked);
	tetra_ul_destroy(ul);
}

static void test_nub_n_tch(void)
{
	struct cap cap;
	uint8_t info[274], bits[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4[432];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	rand_bits(info, 274);
	enc_tch(info, seq, t4);
	build_nub(bits, t4, t4 + 216, tn_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(2, bits, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);

	CHECK(cap.n == 1, "TCH/S: %d bursts", cap.n);
	if (cap.n == 1) {
		CHECK(cap.b[0].chan[0] == TETRA_UL_CH_TCH_S, "chan %u", cap.b[0].chan[0]);
		CHECK(cap.b[0].blk_ok[0] == 1, "parity failed");
		CHECK(cap.b[0].blk_n[0] == 274, "nbits %u", (unsigned) cap.b[0].blk_n[0]);
		CHECK(memcmp(cap.b[0].bits[0], info, 274) == 0, "payload mismatch");
		CHECK(ber_soft(cap.b[0].soft, bits, 462) == 0, "BER %u",
		      ber_soft(cap.b[0].soft, bits, 462));
	}
	tetra_ul_destroy(ul);
}

static void test_cb(void)
{
	struct cap cap;
	uint8_t info[92], bits[206], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4[168];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	rand_bits(info, 92);
	enc_sch(info, 92, 112, 168, 13, seq, t4);
	build_cb(bits, t4);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(3, bits, TETRA_UL_CB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);

	CHECK(cap.n == 1, "CB: %d bursts", cap.n);
	if (cap.n == 1) {
		CHECK(cap.b[0].type == TETRA_UL_BURST_CB, "type %u", cap.b[0].type);
		CHECK(cap.b[0].train == TETRA_UL_TRAIN_X, "train %u", cap.b[0].train);
		CHECK(cap.b[0].chan[0] == TETRA_UL_CH_SCH_HU, "chan %u", cap.b[0].chan[0]);
		CHECK(cap.b[0].crc_ok == 1, "crc failed");
		CHECK(cap.b[0].blk_n[0] == 92, "nbits %u", (unsigned) cap.b[0].blk_n[0]);
		CHECK(memcmp(cap.b[0].bits[0], info, 92) == 0, "payload mismatch");
		CHECK(ber_soft(cap.b[0].soft, bits, 206) == 0, "BER %u",
		      ber_soft(cap.b[0].soft, bits, 206));
	}
	tetra_ul_destroy(ul);
}

static void test_nub_p(void)
{
	struct cap cap;
	uint8_t i1[124], i2[124], bits[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4a[216], t4b[216];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	rand_bits(i1, 124);
	rand_bits(i2, 124);
	enc_sch(i1, 124, 144, 216, 101, seq, t4a);
	enc_sch(i2, 124, 144, 216, 101, seq, t4b);
	build_nub(bits, t4a, t4b, tp_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, bits, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);

	CHECK(cap.n == 1, "NUB p: %d bursts", cap.n);
	if (cap.n == 1) {
		CHECK(cap.b[0].type == TETRA_UL_BURST_NUB_P, "type %u", cap.b[0].type);
		CHECK(cap.b[0].n_blocks == 2, "n_blocks %u", cap.b[0].n_blocks);
		CHECK(cap.b[0].blk_ok[0] == 1 && cap.b[0].blk_ok[1] == 1, "crc %u/%u",
		      cap.b[0].blk_ok[0], cap.b[0].blk_ok[1]);
		CHECK(memcmp(cap.b[0].bits[0], i1, 124) == 0, "block 1 mismatch");
		CHECK(memcmp(cap.b[0].bits[1], i2, 124) == 0, "block 2 mismatch");
	}
	tetra_ul_destroy(ul);
}

/* 3 ppm at 400 MHz = 1200 Hz of carrier offset, a third of a sample of
 * timing offset and noise */
static void test_impaired(void)
{
	struct cap cap;
	uint8_t info[268], bits[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4[432];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	rand_bits(info, 268);
	enc_sch(info, 268, 288, 432, 103, seq, t4);
	build_nub(bits, t4, t4 + 216, tn_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, bits, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	impair(1200.0f, 0.3f, 8.0f, NSLOTS * SLOT_SAMPLES);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);

	CHECK(cap.n == 1, "impaired: %d bursts", cap.n);
	if (cap.n == 1) {
		unsigned ber = ber_soft(cap.b[0].soft, bits, 462);

		CHECK(cap.b[0].crc_ok == 1, "crc failed, ber %u", ber);
		CHECK(ber * 100u < 462u * 2u, "BER %u/462", ber);
		CHECK(fabsf(cap.b[0].freq - 1200.0f) < 250.0f, "freq %.0f Hz",
		      (double) cap.b[0].freq);
		printf("  impaired: score %.3f snr %.1f dB freq %.0f Hz ber %u/462\n",
		       (double) cap.b[0].score, (double) cap.b[0].snr,
		       (double) cap.b[0].freq, ber);
	}
	tetra_ul_destroy(ul);
}

static void test_no_signal(void)
{
	struct cap cap;
	uint8_t seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	tetra_ul_status_t st;

	memset(iq, 0, sizeof(iq));
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);
	tetra_ul_get_status(ul, &st);
	CHECK(cap.n == 0, "silence: %d bursts", cap.n);
	CHECK(st.bursts == 0 && st.locked == 0, "status %u/%u", st.bursts, st.locked);
	tetra_ul_destroy(ul);
}

static void test_noise_only(void)
{
	struct cap cap;
	uint8_t seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 0, &si, seq, &h, &ntaps);
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;
	tetra_ul_status_t st;

	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = 0.05f * grnd();
		iq[2 * i + 1] = 0.05f * grnd();
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);
	tetra_ul_get_status(ul, &st);
	CHECK(cap.n == 0, "noise: %d bursts", cap.n);
	printf("  noise only: %u candidates rejected\n", st.candidates);
	tetra_ul_destroy(ul);
}

static void test_truncated(void)
{
	struct cap cap;
	uint8_t info[268], bits[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4[432];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i, n;

	rand_bits(info, 268);
	enc_sch(info, 268, 288, 432, 103, seq, t4);
	build_nub(bits, t4, t4 + 216, tn_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, bits, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	/* burst starts at 1 * 1020 + 68; stop in the middle of it and again
	 * just before its end */
	n = 1u * SLOT_SAMPLES + 68u + 500u;
	run(ul, iq, n, 0, &cap);
	CHECK(cap.n == 0, "truncated at +500: %d bursts", cap.n);
	tetra_ul_reset(ul);
	n = 1u * SLOT_SAMPLES + 68u + 900u;
	run(ul, iq, n, 0, &cap);
	CHECK(cap.n == 0, "truncated at +900: %d bursts", cap.n);
	tetra_ul_reset(ul);
	/* one sample is valid input too */
	run(ul, iq, 1, 0, &cap);
	CHECK(cap.n == 0, "one sample: %d bursts", cap.n);
	tetra_ul_destroy(ul);
}

static void test_chunked(void)
{
	struct cap cap, cap2;
	uint8_t info[268], bits[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4[432];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	rand_bits(info, 268);
	enc_sch(info, 268, 288, 432, 103, seq, t4);
	build_nub(bits, t4, t4 + 216, tn_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, bits, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);
	tetra_ul_reset(ul);
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 37, &cap2);
	CHECK(cap.n == 1 && cap2.n == 1, "chunked: %d/%d bursts", cap.n, cap2.n);
	if (cap.n == 1 && cap2.n == 1) {
		CHECK(cap.b[0].crc_ok == cap2.b[0].crc_ok, "crc differs");
		CHECK(memcmp(cap.b[0].soft, cap2.b[0].soft, 462) == 0, "soft differs");
		CHECK(memcmp(cap.b[0].bits[0], cap2.b[0].bits[0], 268) == 0,
		      "payload differs");
	}
	tetra_ul_destroy(ul);
}

/* a CB followed by a NUB: the state machine must return to idle and the
 * second, longer burst must not be shadowed by the first */
static void test_two_bursts(void)
{
	struct cap cap;
	uint8_t i1[92], i2[268], b1[206], b2[462], seq[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 1, &si, seq, &h, &ntaps);
	int8_t t4a[168], t4b[432];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	rand_bits(i1, 92);
	rand_bits(i2, 268);
	enc_sch(i1, 92, 112, 168, 13, seq, t4a);
	enc_sch(i2, 268, 288, 432, 103, seq, t4b);
	build_cb(b1, t4a);
	build_nub(b2, t4b, t4b + 216, tn_bits);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, b1, TETRA_UL_CB_SYMBOLS, h, ntaps, 4.0f);
	add_burst(2, b2, TETRA_UL_NUB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);

	CHECK(cap.n == 2, "two bursts: %d", cap.n);
	if (cap.n == 2) {
		CHECK(cap.b[0].type == TETRA_UL_BURST_CB && cap.b[0].crc_ok, "first %u/%u",
		      cap.b[0].type, cap.b[0].crc_ok);
		CHECK(cap.b[1].type == TETRA_UL_BURST_NUB_N && cap.b[1].crc_ok,
		      "second %u/%u", cap.b[1].type, cap.b[1].crc_ok);
		CHECK(memcmp(cap.b[1].bits[0], i2, 268) == 0, "second payload");
		CHECK(cap.b[0].slot != cap.b[1].slot, "slot phase %u/%u", cap.b[0].slot,
		      cap.b[1].slot);
	}
	tetra_ul_destroy(ul);
}

/* no cell set: the scrambling sequence is all zeros, so an unscrambled
 * (synthetic) burst must decode */
static void test_no_cell(void)
{
	struct cap cap;
	uint8_t info[92], bits[206], zero[432];
	const float *h;
	unsigned ntaps;
	uint32_t si;
	tetra_ul_t *ul = make_ul(&cap, 0, &si, zero, &h, &ntaps);
	int8_t t4[168];
	static float iq[2 * NSLOTS * SLOT_SAMPLES];
	unsigned i;

	memset(zero, 0, sizeof(zero));
	rand_bits(info, 92);
	enc_sch(info, 92, 112, 168, 13, zero, t4);
	build_cb(bits, t4);
	clear_signal(NSLOTS * SLOT_SAMPLES);
	add_burst(1, bits, TETRA_UL_CB_SYMBOLS, h, ntaps, 4.0f);
	for (i = 0; i < NSLOTS * SLOT_SAMPLES; i++) {
		iq[2 * i] = sig_i[i];
		iq[2 * i + 1] = sig_q[i];
	}
	run(ul, iq, NSLOTS * SLOT_SAMPLES, 0, &cap);
	CHECK(cap.n == 1 && cap.b[0].crc_ok == 1, "no cell: %d/%u", cap.n,
	      cap.n ? cap.b[0].crc_ok : 0);
	if (cap.n == 1)
		CHECK(memcmp(cap.b[0].bits[0], info, 92) == 0, "payload");
	tetra_ul_destroy(ul);
}

/* API edge cases */
static void test_api(void)
{
	tetra_ul_t *ul = tetra_ul_create(NULL);
	tetra_ul_status_t st;

	CHECK(ul != NULL, "create(NULL) failed");
	if (!ul)
		return;
	tetra_ul_process_cf32(ul, NULL, 0);
	tetra_ul_get_status(ul, &st);
	CHECK(st.bursts == 0 && st.locked == 0, "empty status");
	tetra_ul_reset(ul);
	tetra_ul_clear_cell(ul);
	tetra_ul_process_cf32(NULL, NULL, 0);
	tetra_ul_get_status(NULL, &st);
	tetra_ul_destroy(NULL);
	tetra_ul_destroy(ul);
}

int main(void)
{
	printf("tetra_ul host tests\n");
	test_api();
	test_nub_n_sch_f();
	test_nub_n_tch();
	test_cb();
	test_nub_p();
	test_impaired();
	test_no_cell();
	test_no_signal();
	test_noise_only();
	test_truncated();
	test_chunked();
	test_two_bursts();
	printf("%d checks, %d failures\n", checks, failures);
	return failures ? 1 : 0;
}
