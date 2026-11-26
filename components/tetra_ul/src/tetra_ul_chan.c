/* tetra_ul - channel decoding of the uplink blocks
 *
 * CRC-16, block interleaving, RCPC de-puncturing, the two 16-state Viterbi
 * decoders and the speech parity check of EN 300 392-2 / EN 300 395-2.
 * The algorithms and tables are the ones already proven by components/
 * tetra_rx against off-air downlink traffic (src/tetra_lmac.c,
 * src/tetra_tch.c, src/tetra_viterbi.c and the vendored osmo-tetra lower_mac
 * primitives); they are direction independent, which is why they are reused
 * here in a self-contained copy instead of linking tetra_rx: this component
 * has to stay standalone and must not change the downlink receiver.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdint.h>
#include <string.h>

#include "tetra_ul_internal.h"

/* ---- CRC-16, EN 300 392-2 8.2.3.3 (X.25 / ITU-T, G(X) = 1+X^5+X^12+X^16) */

#define CRC16_POLY 0x1021u
#define CRC16_GOOD 0x1d0fu /* residue of a good block, X.25 FCS */

static uint16_t crc16_bit(uint16_t crc, unsigned bit)
{
	crc ^= (uint16_t) ((bit & 1u) << 15);
	if (crc & 0x8000u)
		crc = (uint16_t) ((crc << 1) ^ CRC16_POLY);
	else
		crc = (uint16_t) (crc << 1);
	return crc;
}

/* CRC register over n bits, initial value 0xffff, MSB first. The transmitted
 * CRC-16 field is ul_crc16(info, n) ^ 0xffff, and the residue over
 * info || crc is 0x1d0f (X.25 FCS). Exposed for the host encoder tests. */
uint16_t ul_crc16(const uint8_t *bits, unsigned n)
{
	uint16_t crc = 0xffffu;
	unsigned i;

	for (i = 0; i < n; i++)
		crc = crc16_bit(crc, bits[i]);
	return crc;
}

/* CRC over n bits (one per byte), CRC field included: 1 if it passed */
static int crc16_ok(const uint8_t *bits, unsigned n)
{
	return ul_crc16(bits, n) == CRC16_GOOD;
}

/* ---- scrambling, EN 300 392-2 8.2.5 ------------------------------------ */

uint32_t ul_scramb_init(uint16_t mcc, uint16_t mnc, uint8_t colour_code)
{
	uint32_t init;

	init = (uint32_t) (colour_code & 0x3fu);
	init |= (uint32_t) (mnc & 0x3fffu) << 6;
	init |= (uint32_t) (mcc & 0x3ffu) << 20;
	return (init << 2) | UL_SCRAMB_INIT;
}

static uint8_t lfsr_bit(uint32_t *lf)
{
	uint32_t s = *lf;
	uint32_t bit;

	bit = ((s >> 31) ^ (s >> 25) ^ (s >> 22) ^ (s >> 21) ^ (s >> 15) ^
	       (s >> 11) ^ (s >> 10) ^ (s >> 9) ^ (s >> 7) ^ (s >> 6) ^
	       (s >> 4) ^ (s >> 3) ^ (s >> 1) ^ (s >> 0)) & 1u;

	*lf = (s >> 1) | (bit << 31);
	return (uint8_t) bit;
}

void ul_scramb_bits(uint32_t init, uint8_t *out, unsigned n)
{
	unsigned i;

	for (i = 0; i < n; i++)
		out[i] = lfsr_bit(&init);
}

void ul_descramble(int8_t *out, const int8_t *in, const uint8_t *seq, unsigned n)
{
	unsigned i;

	for (i = 0; i < n; i++)
		out[i] = seq[i] ? (int8_t) -in[i] : in[i];
}

/* ---- block interleaving, EN 300 392-2 8.2.4.1 -------------------------- */

static unsigned interl(unsigned k, unsigned a, unsigned i)
{
	return 1u + (a * i) % k;
}

void ul_deinterleave(unsigned k, unsigned a, const int8_t *in, int8_t *out)
{
	unsigned i;

	for (i = 1; i <= k; i++)
		out[i - 1] = in[interl(k, a, i) - 1];
}

/* the inverse, used by the host transmitter test */
void ul_interleave(unsigned k, unsigned a, const int8_t *in, int8_t *out)
{
	unsigned i;

	for (i = 1; i <= k; i++)
		out[interl(k, a, i) - 1] = in[i - 1];
}

/* ---- RCPC 2/3, EN 300 392-2 8.2.3.1.3 ---------------------------------- */

/* kept mother symbols within a period of 8 (1-based), osmo-tetra's P_rate2_3 */
static const uint8_t p_rate2_3[4] = { 0, 1, 2, 5 };

static int depunct_23(const int8_t *in, unsigned n, int8_t *out)
{
	unsigned j;

	for (j = 1; j <= n; j++) {
		unsigned i = j;
		unsigned k = 8u * ((i - 1u) / 3u) + p_rate2_3[i - 3u * ((i - 1u) / 3u)];

		out[k - 1] = in[j - 1];
	}
	return 0;
}

/* ---- 16-state Viterbi decoders, EN 300 392-2 8.2.3.1.1 / EN 300 395-2 5.2 */

#define VIT_NEG (-(1 << 28))

/* CCH mother code rate 1/4: G1 = 1+D+D4, G2 = 1+D2+D3+D4,
 * G3 = 1+D+D2+D4, G4 = 1+D+D3+D4 */
unsigned ul_cch_out(unsigned s, unsigned b)
{
	unsigned d1 = s & 1u, d2 = (s >> 1) & 1u, d3 = (s >> 2) & 1u, d4 = (s >> 3) & 1u;
	unsigned g1 = b ^ d1 ^ d4;
	unsigned g2 = b ^ d2 ^ d3 ^ d4;
	unsigned g3 = b ^ d1 ^ d2 ^ d4;
	unsigned g4 = b ^ d1 ^ d3 ^ d4;

	return g1 | (g2 << 1) | (g3 << 2) | (g4 << 3);
}

/* speech mother code rate 1/3: G1 = 1+D+D2+D3+D4, G2 = 1+D+D3+D4,
 * G3 = 1+D2+D4 */
unsigned ul_tch_out(unsigned s, unsigned b)
{
	unsigned d1 = s & 1u, d2 = (s >> 1) & 1u, d3 = (s >> 2) & 1u, d4 = (s >> 3) & 1u;
	unsigned g1 = b ^ d1 ^ d2 ^ d3 ^ d4;
	unsigned g2 = b ^ d1 ^ d3 ^ d4;
	unsigned g3 = b ^ d2 ^ d4;

	return g1 | (g2 << 1) | (g3 << 2);
}

static void viterbi(const int8_t *in, uint8_t *out, int n, uint16_t *dec, int nsym,
		    unsigned (*outf)(unsigned, unsigned))
{
	int32_t pm[16], nm[16], bm[16];
	uint8_t otab[16][2];
	unsigned s, state;
	int t, k;

	for (s = 0; s < 16; s++) {
		otab[s][0] = (uint8_t) outf(s, 0);
		otab[s][1] = (uint8_t) outf(s, 1);
	}
	pm[0] = 0;
	for (s = 1; s < 16; s++)
		pm[s] = VIT_NEG;

	for (t = 0; t < n; t++) {
		const int8_t *r = in + t * nsym;
		unsigned nstates = 1u << nsym;
		unsigned d = 0;

		for (s = 0; s < nstates / 2; s++) {
			int32_t m = 0;

			for (k = 0; k < nsym; k++)
				m += ((s >> k) & 1u) ? -r[k] : r[k];
			bm[s] = m;
			bm[(nstates - 1) ^ s] = -m;
		}
		for (s = 0; s < 16; s++) {
			unsigned p0 = s >> 1, p1 = p0 | 8u, b = s & 1u;
			int32_t m0 = pm[p0] + bm[otab[p0][b]];
			int32_t m1 = pm[p1] + bm[otab[p1][b]];

			if (m1 > m0) {
				nm[s] = m1;
				d |= 1u << s;
			} else {
				nm[s] = m0;
			}
		}
		dec[t] = (uint16_t) d;
		memcpy(pm, nm, sizeof(pm));
	}

	/* the tail bits force the encoder back to state 0 */
	state = 0;
	for (t = n - 1; t >= 0; t--) {
		out[t] = (uint8_t) (state & 1u);
		state = (state >> 1) | (((dec[t] >> state) & 1u) << 3);
	}
}

/* ---- SCH/HU, SCH/F, SCH/HD --------------------------------------------- */

int ul_decode_sch(struct tetra_ul *ul, const int8_t *soft, const uint8_t *seq,
		  unsigned type345, unsigned type2, unsigned type1, unsigned a,
		  uint8_t *bits)
{
	int ok;

	ul_descramble(ul->ds, soft, seq, type345);
	ul_deinterleave(type345, a, ul->ds, ul->t3);
	memset(ul->t3dp, 0, 4u * type2);
	depunct_23(ul->t3, type345, ul->t3dp);
	viterbi(ul->t3dp, ul->t2, (int) type2, ul->vit_dec, 4, ul_cch_out);
	memset(ul->t2 + type2, 0, sizeof(ul->t2) - type2);
	ok = crc16_ok(ul->t2, type1 + 16u);
	memcpy(bits, ul->t2, type1);
	return ok;
}

/* ---- full slot speech, EN 300 395-2 5.5 -------------------------------- */

/* parity bit j = XOR of the class 2 bits i with bit i set in tch_par[j] */
static const uint64_t tch_par[8] = {
	0x0b79cacc1b5d191ull, 0x16f3959836ba322ull, 0x2de72b306d74644ull,
	0x50b79cacc1b5d19ull, 0xa16f3959836ba32ull, 0x42de72b306d7464ull,
	0x85bce5660dae8c8ull, 0xf928b9bbf6cb08full,
};

/* 8 parity bits (7 CRC bits with G(X) = 1+X^3+X^7 plus one overall parity) */
unsigned ul_tch_parity(const uint8_t *c2)
{
	uint64_t w = 0;
	unsigned i, j, p = 0;

	for (i = 0; i < 60; i++)
		w |= (uint64_t) (c2[i] & 1u) << i;
	for (j = 0; j < 8; j++) {
		uint64_t x = w & tch_par[j];

		x ^= x >> 32;
		x ^= x >> 16;
		x ^= x >> 8;
		x ^= x >> 4;
		x ^= x >> 2;
		x ^= x >> 1;
		p |= (unsigned) (x & 1u) << j;
	}
	return p;
}

/* 1 if mother-code bit g of input bit k is transmitted:
 * class 1 rate 8/12 period 6 kept {1,2,4}; class 2 rate 8/18 period 12
 * kept {1,2,3,4,5,7,8,10,11} */
int ul_tch_punct(unsigned k, unsigned g)
{
	if (k < 112u)
		return ((0x0bu >> ((k & 1u) * 3u + g)) & 1u) != 0;
	k -= 112u;
	return ((0x6dfu >> ((k & 3u) * 3u + g)) & 1u) != 0;
}

int ul_decode_tch_full(struct tetra_ul *ul, const int8_t *soft432, uint8_t *bits)
{
	const int8_t *p;
	unsigned r, c, k, g, ok;

	/* matrix de-interleaver: type-3 bit (r, col) of a 24 x 18 matrix
	 * written row by row was transmitted column by column */
	for (r = 0; r < 24; r++)
		for (c = 0; c < 18; c++)
			ul->t3[r * 18 + c] = soft432[c * 24 + r];

	for (k = 0; k < 102; k++)
		bits[k] = (uint8_t) (ul->t3[k] < 0);

	p = ul->t3 + 102;
	for (k = 0; k < 184; k++)
		for (g = 0; g < 3; g++)
			ul->t3dp[3 * k + g] = ul_tch_punct(k, g) ? *p++ : 0;
	viterbi(ul->t3dp, ul->t2, 184, ul->vit_dec, 3, ul_tch_out);

	/* type-2 layout: [0..111] class 1, [112..171] class 2,
	 * [172..179] parity, [180..183] tail */
	ok = 1;
	for (k = 0; k < 8; k++)
		if (ul->t2[172 + k] != ((ul_tch_parity(ul->t2 + 112) >> k) & 1u))
			ok = 0;
	for (k = 0; k < 4; k++)
		if (ul->t2[180 + k])
			ok = 0;
	/* type-1 output: class 0 (unprotected), class 1, class 2 */
	for (k = 0; k < 112; k++)
		bits[102 + k] = ul->t2[k];
	for (k = 0; k < 60; k++)
		bits[214 + k] = ul->t2[112 + k];
	return (int) ok;
}
