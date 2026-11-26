/* tetra_ul - per-burst pi/4-DQPSK symbol demodulator
 *
 * Ported from OpenRTX, openrtx/src/protocols/TETRA/TetraDemod.c
 *   SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors
 *   SPDX-License-Identifier: GPL-3.0-or-later
 *
 * What is kept from that demodulator, because it is the part that is proven
 * on real TETRA signals:
 *
 *  - the integrate-and-dump over one symbol: the running sum of the phase
 *    samples is the phase change of the symbol, which is
 *    what pi/4-DQPSK carries;
 *  - the decision (nearest odd multiple of pi/4) and the wrapped decision
 *    error, and the least-squares model phi = gain * (d - offset) with the
 *    "keep 2 pi clicks" term;
 *  - the 9 tap symbol-spaced NLMS equalizer;
 *  - the soft-bit mapping: b0 = 1 for a negative phase change, b1 = 1 for
 *    |phi| > pi/2 (inverted in sign here, because this component reports
 *    soft bits with the osmo-tetra convention: negative = 1).
 *
 * What is different, and why:
 *
 *  - the polyphase interpolator of the original is not needed: it exists
 *    because its input is 2.667 samples/symbol (48 kHz), while 72 kHz gives
 *    exactly 4 samples/symbol, so the integrate-and-dump window is exactly
 *    four input samples and the fractional timing is a linear interpolation
 *    of the integrated value (the original's sampleAt) instead;
 *  - the input is a phase-difference stream derived from complex 72 kHz IQ
 *    (the radio front end of this project is an IQ dongle, not a
 *    discriminator), so the polarity is defined and the polarity detector,
 *    the context correction and the discriminator "clicks" rationale are not
 *    applicable; the context correction is not ported at all (it models an
 *    artefact of the C62 audio path);
 *  - the demodulator runs per uplink burst: the symbol position comes from
 *    the burst acquisition (tetra_ul.c) instead of a free-running timing
 *    loop, because the loop of the original needs ~2048 symbols to acquire
 *    and an uplink burst is 231 symbols long, transmitted by a different MS
 *    with its own timing;
 *  - gain and offset are estimated over the burst as a block (same estimator
 *    as the original's warm-up moments plus its recursive least-squares fit,
 *    evaluated in one pass) instead of recursively over 1024 symbols;
 *  - the equalizer is applied centred on the symbol: the original's 4-symbol
 *    group delay is absorbed by its continuous stream, a burst has no steady
 *    state in which to absorb it;
 *  - the re-acquisition state machine and the timing loop are replaced by
 *    the burst search of tetra_ul.c; the decision-error metric is kept and
 *    reported as the burst quality.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <string.h>

#include "tetra_ul_internal.h"

#define PI_F 3.14159265f
#define HIST_MASK (UL_DM_HIST - 1)
#define EQ_HALF (UL_DM_EQ_TAPS / 2)

/* ---- ported: decision, decision error ---------------------------------- */

static float wrapf(float phi)
{
	while (phi >= PI_F)
		phi -= 2.0f * PI_F;
	while (phi < -PI_F)
		phi += 2.0f * PI_F;
	return phi;
}

/* nearest constellation point, in units of pi/4: -3, -1, 1 or 3 */
static int decide(float phi)
{
	phi = wrapf(phi);
	if (phi >= PI_F / 2.0f)
		return 3;
	if (phi >= 0.0f)
		return 1;
	if (phi >= -PI_F / 2.0f)
		return -1;
	return -3;
}

/* wrapped decision error, radians */
static float decision_error(float phi)
{
	return wrapf(phi - (float) decide(phi) * (PI_F / 4.0f));
}

/* ---- ported: integrate-and-dump ---------------------------------------- */

void ul_dm_init(struct ul_dm *dm)
{
	int i;

	memset(dm, 0, sizeof(*dm));
	for (i = 0; i < UL_DM_EQ_TAPS; i++)
		dm->eq[i] = (i == EQ_HALF) ? 1.0f : 0.0f;
	dm->gain = 1.0f;
}

void ul_dm_start(struct ul_dm *dm, uint16_t nsym, float pos_in)
{
	unsigned i;

	memset(dm->in, 0, sizeof(dm->in));
	dm->in_pos = 0;
	memset(dm->hist, 0, sizeof(dm->hist));
	dm->written = 0;
	dm->next_int = (int32_t) floorf(pos_in);
	dm->next_frac = pos_in - floorf(pos_in);
	dm->gain = 1.0f;
	dm->offset = 0.0f;
	for (i = 0; i < UL_DM_EQ_TAPS; i++)
		dm->eq[i] = (i == EQ_HALF) ? 1.0f : 0.0f;
	memset(dm->d, 0, sizeof(dm->d));
	memset(dm->x, 0, sizeof(dm->x));
	memset(dm->y, 0, sizeof(dm->y));
	dm->n = 0;
	dm->limit = nsym;
	dm->err_mean = 0.0f;
	dm->phase_err = 0.0f;
	dm->done = 0;
}

/* linear interpolation of the integrated signal at the next symbol */
static float sample_at(const struct ul_dm *dm, int offset)
{
	uint32_t i = (uint32_t) (dm->next_int + offset);
	float f = dm->next_frac;

	return dm->hist[i & HIST_MASK] * (1.0f - f) +
	       dm->hist[(i + 1) & HIST_MASK] * f;
}

void ul_dm_feed(struct ul_dm *dm, const float *phase, unsigned n)
{
	unsigned k, i;

	for (k = 0; k < n; k++) {
		float d = 0.0f;

		/* one symbol of phase change = four samples of the
		 * instantaneous frequency at 4 samples/symbol */
		dm->in[dm->in_pos] = phase[k];
		for (i = 0; i < TETRA_UL_SPS; i++)
			d += dm->in[(dm->in_pos + TETRA_UL_SPS - i) % TETRA_UL_SPS];
		dm->in_pos = (dm->in_pos + 1) % TETRA_UL_SPS;

		dm->hist[dm->written & HIST_MASK] = d;
		dm->written++;

		/* the symbol at next_int - next_frac needs the two neighbouring
		 * integrated values */
		while ((int32_t) dm->written - dm->next_int >= 2) {
			if (dm->n < UL_MAX_SYMBOLS) {
				dm->d[dm->n] = sample_at(dm, 0);
				dm->n++;
			}
			dm->next_int += TETRA_UL_SPS;
		}
	}
}

/* ---- ported: gain, offset, equalizer, soft bits ------------------------ */

int ul_dm_finish(struct ul_dm *dm)
{
	unsigned n = dm->n < dm->limit ? dm->n : dm->limit;
	unsigned k, i, cnt;
	float mean = 0.0f, dev = 0.0f, err = 0.0f, inv;
	int it;

	if (n < 16)
		return -1;

	/* Moments over the burst; symbol 0 is excluded: its differential phase
	 * is taken against the guard before the burst and has no reference. */
	inv = 1.0f / (float) (n - 1);
	for (k = 1; k < n; k++)
		mean += dm->d[k];
	mean *= inv;
	dm->offset = mean;
	for (k = 1; k < n; k++)
		dev += fabsf(dm->d[k] - mean);
	dev *= inv;
	if (!(dev > 1e-6f))
		return -1;
	/* Same seed as the original's warm-up: an ideal phase change of
	 * +-pi/4 has |d - mean| = pi/4, so (pi/2) / mean|dev| maps it to pi/2. */
	dm->gain = (PI_F / 2.0f) / dev;

	/* Least-squares fit t = gain * (d - offset), two passes */
	for (it = 0; it < 2; it++) {
		float sx = 0.0f, sxx = 0.0f, st = 0.0f, sxt = 0.0f, var, g;

		for (k = 1; k < n; k++) {
			float x = dm->gain * (dm->d[k] - dm->offset);
			float t = (float) decide(x) * (PI_F / 4.0f);

			t += 2.0f * PI_F * roundf((x - t) / (2.0f * PI_F));
			sx += dm->d[k];
			sxx += dm->d[k] * dm->d[k];
			st += t;
			sxt += dm->d[k] * t;
		}
		sx *= inv;
		sxx *= inv;
		st *= inv;
		sxt *= inv;
		var = sxx - sx * sx;
		if (var > 1e-12f) {
			g = (sxt - sx * st) / var;
			if (g > 0.0f) {
				dm->gain = g;
				dm->offset = sx - st / g;
			}
		}
	}

	for (k = 0; k < n; k++)
		dm->x[k] = dm->gain * (dm->d[k] - dm->offset);

	/* 9 tap symbol spaced NLMS equalizer, applied centred on the symbol.
	 * Edge symbols keep the unequalized value: they are the ramp and the
	 * tail of the burst, not payload. */
	for (k = 0; k < n; k++)
		dm->y[k] = dm->x[k];
	for (k = EQ_HALF; k + EQ_HALF < n; k++) {
		float y = 0.0f, pow = 1e-3f, e, mu;

		for (i = 0; i < UL_DM_EQ_TAPS; i++) {
			float v = dm->x[k - EQ_HALF + i];

			y += dm->eq[i] * v;
			pow += v * v;
		}
		e = decision_error(y);
		mu = 0.002f * e / pow;
		for (i = 0; i < UL_DM_EQ_TAPS; i++)
			dm->eq[i] -= mu * dm->x[k - EQ_HALF + i];
		dm->y[k] = y;
	}

	/* Ported quality metric: RMS decision error in percent of pi/4 */
	cnt = 0;
	for (k = EQ_HALF; k + EQ_HALF < n; k++) {
		float e = decision_error(dm->y[k]);

		err += e * e;
		cnt++;
	}
	if (cnt == 0)
		return -1;
	dm->err_mean = err / (float) cnt;
	dm->phase_err = 100.0f * sqrtf(dm->err_mean) / (PI_F / 4.0f);
	dm->done = 1;
	return 0;
}
