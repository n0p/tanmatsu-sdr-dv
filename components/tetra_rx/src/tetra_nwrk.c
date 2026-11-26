/* tetra_rx - D-NWRK-BROADCAST: neighbour cell parser and cache
 *
 * A cell advertises its neighbours in D-NWRK-BROADCAST, an MLE PDU
 * (protocol discriminator 101, PDU type 010) that it sends on its main
 * carrier's control channel. Layout: EN 300 392-2 clause 18.4.1.4.1
 * Table 18.2 (the PDU) and 18.5.17 Table 18.64 (one neighbour cell), encoded
 * with the optional-element rules of Annex E.2.1 Table E.15: one O-bit after
 * the last type-1 element of the PDU, one more after the fixed part of every
 * neighbour, and one P-bit in front of each type-2 sub-element. The printed
 * tables do not show the O-bits; without them the same payload either overruns
 * or parses into junk (see docs/tetra-roaming.md 2.1).
 *
 * Validated against the captures in testdata/: the MNC-30 cell sends three
 * PDUs of four neighbours, every one of them ending exactly on the last
 * payload bit (218 of 218), and the two lab captures add the optional TETRA
 * network time, whose 48 bits decode to the recording time to the second.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <string.h>

#include "tetra_ctx.h"

#include <tetra_mle_pdu.h>

/* the "number of CA neighbour cells" field is 3 bits wide */
_Static_assert(TETRA_RX_NEIGHBOURS_MAX == 7, "D-NWRK-BROADCAST count field is 3 bits");

/* ---- bit reader --------------------------------------------------------- */

struct nwrk_br {
	const uint8_t *bits;   /* one bit per byte, MSB first */
	unsigned int n;        /* bits available */
	unsigned int pos;
	int overrun;
};

/* On overrun the position is left alone: every later read fails too, and the
 * PDU is rejected before anything is committed. */
static uint32_t br_get(struct nwrk_br *b, unsigned int n)
{
	uint32_t v = 0;
	unsigned int i;

	for (i = 0; i < n; i++) {
		if (b->pos >= b->n) {
			b->overrun = 1;
			return 0;
		}
		v = (v << 1) | (uint32_t) (b->bits[b->pos++] & 1);
	}
	return v;
}

/* a P-bit or O-bit: 1 = present */
static int br_bit(struct nwrk_br *b)
{
	return (int) (br_get(b, 1) & 1);
}

/* Clause 23.4.3.2 bit deletion: after the last element there is either one
 * '1' fill bit followed by zeros, or (octet aligned PDUs) up to seven zero
 * bits. Anything else means the PDU did not end where its layout says. */
static int nwrk_tail_ok(const uint8_t *bits, unsigned int pos, unsigned int n)
{
	unsigned int i = n;

	while (i > pos && !(bits[i - 1] & 1))
		i--;
	if (i == pos)
		return n - pos <= 7;
	return i == pos + 1;   /* the single fill bit at pos */
}

static int nwrk_fail(struct tetra_rx *rx)
{
	if (rx->nwrk.discarded != UINT32_MAX)
		rx->nwrk.discarded++;
	return 0;
}

int tetra_mle_nwrk_parse(struct tetra_rx *rx, const uint8_t *bits, unsigned int n_bits)
{
	struct nwrk_br b;
	tetra_rx_neighbours_t out;
	tetra_rx_event_t *ev;
	tetra_rx_ev_nwrk_t *n;
	unsigned int i, count = 0;
	uint32_t nt_hi = 0, nt_lo = 0;
	int have_nettime = 0;

	/* Only a PDU that claims to be a D-NWRK-BROADCAST is our business. The
	 * EXTENSION (011) and REMOVE (111 + PDU type extension) variants share
	 * the discriminator and are deliberately not treated as broadcasts. */
	if (!bits || n_bits < 6)
		return 0;
	b.bits = bits;
	b.n = n_bits;
	b.pos = 0;
	b.overrun = 0;
	if (br_get(&b, 3) != TETRA_RX_PD_MLE || br_get(&b, 3) != TMLE_PDUT_D_NWRK_BROADCAST)
		return 0;

	memset(&out, 0, sizeof(out));

	/* Table 18.2: cell re-select parameters (4 x 4 bit) and cell load CA */
	for (i = 0; i < 4; i++)
		out.cell_reselect[i] = (uint8_t) br_get(&b, 4);
	out.cell_load = (uint8_t) br_get(&b, 2);

	/* Annex E.2.1 Table E.15: O-bit, then one P-bit per type-2 element */
	if (br_bit(&b)) {
		if (br_bit(&b)) {              /* TETRA network time */
			nt_hi = br_get(&b, 24);    /* UTC in 2 s steps from 00:00 */
			nt_lo = br_get(&b, 24);    /* sign, offset, year, 11 reserved */
			have_nettime = 1;
		}
		if (br_bit(&b))                /* number of CA neighbour cells */
			count = br_get(&b, 3);
	}
	if (b.overrun)
		return nwrk_fail(rx);
	if (count > TETRA_RX_NEIGHBOURS_MAX)
		return nwrk_fail(rx);

	for (i = 0; i < count; i++) {
		tetra_rx_neighbour_t *c = &out.cell[i];
		uint32_t v;

		/* Table 18.64 fixed part */
		c->cell_id = (uint8_t) br_get(&b, 5);
		c->reselect_types = (uint8_t) br_get(&b, 2);
		c->synchronised = (uint8_t) br_get(&b, 1);
		c->cell_load = (uint8_t) br_get(&b, 2);
		c->main_carrier = (uint16_t) br_get(&b, 12);

		/* Table 18.64 "if absent": the serving cell's values */
		if (rx->cell_valid) {
			c->mcc = rx->mcc;
			c->mnc = rx->mnc;
		}
		if (rx->sid_valid) {
			c->freq_band = rx->last_sid.freq_band;
			c->freq_offset = rx->last_sid.freq_offset;
			c->location_area = rx->last_sid.mle_si.la;
			c->ms_txpwr_max_cell = rx->last_sid.ms_txpwr_max_cell;
			c->rxlev_access_min = rx->last_sid.rxlev_access_min;
		}

		/* O-bit of this neighbour, then its type-2 sub-elements */
		if (br_bit(&b)) {
			if (br_bit(&b)) {          /* main carrier extension */
				v = br_get(&b, 10);
				c->fields |= TETRA_RX_NWRK_F_EXT;
				c->freq_band = (uint8_t) ((v >> 6) & 15);
				c->freq_offset = (uint8_t) ((v >> 4) & 3);
				c->duplex_spacing = (uint8_t) ((v >> 1) & 7);
				c->reverse_operation = (uint8_t) (v & 1);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_MCC;
				c->mcc = (uint16_t) br_get(&b, 10);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_MNC;
				c->mnc = (uint16_t) br_get(&b, 14);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_LOCATION_AREA;
				c->location_area = (uint16_t) br_get(&b, 14);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_MS_TXPWR_MAX;
				c->ms_txpwr_max_cell = (uint8_t) br_get(&b, 3);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_RXLEV_MIN;
				c->rxlev_access_min = (uint8_t) br_get(&b, 4);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_SUBSCRIBER;
				c->subscriber_class = (uint16_t) br_get(&b, 16);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_BSD;
				c->bs_service_details = (uint16_t) br_get(&b, 12);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_TIMESHARE;
				c->timeshare_security = (uint8_t) br_get(&b, 5);
			}
			if (br_bit(&b)) {
				c->fields |= TETRA_RX_NWRK_F_TDMA_OFFSET;
				c->tdma_frame_offset = (uint8_t) br_get(&b, 6);
			}
		}

		/* the frequency needs a band from somewhere: the extension or the
		 * serving cell's SYSINFO */
		if (rx->sid_valid || (c->fields & TETRA_RX_NWRK_F_EXT))
			c->dl_freq_hz = tetra_dl_carrier_hz(c->freq_band, c->main_carrier,
							    c->freq_offset);
	}

	if (b.overrun || !nwrk_tail_ok(bits, b.pos, n_bits))
		return nwrk_fail(rx);

	/* commit: a broadcast replaces the whole cached list */
	out.valid = 1;
	out.count = (uint8_t) count;
	out.have_network_time = (uint8_t) have_nettime;
	if (have_nettime) {
		out.network_time_utc_s = nt_hi * 2u;
		out.network_time_year = (uint8_t) ((nt_lo >> 11) & 0x3f);
		out.network_time_offset_q = (int8_t) ((nt_lo & (1u << 23))
			? -(int8_t) ((nt_lo >> 17) & 0x3f) : (int8_t) ((nt_lo >> 17) & 0x3f));
	}
	out.updates = rx->nwrk.updates + 1;
	out.discarded = rx->nwrk.discarded;
	rx->nwrk = out;

	ev = tetra_rx_ev_begin(rx);
	n = &ev->u.nwrk;
	n->num_cells = out.count;
	n->cell_load = out.cell_load;
	memcpy(n->cell_reselect, out.cell_reselect, sizeof(n->cell_reselect));
	n->have_network_time = out.have_network_time;
	n->network_time_year = out.network_time_year;
	n->network_time_offset_q = out.network_time_offset_q;
	n->network_time_utc_s = out.network_time_utc_s;
	n->cell = rx->nwrk.cell;
	tetra_rx_emit(rx, TETRA_RX_EV_NEIGHBOURS);
	return 1;
}

/* ---- level codes -------------------------------------------------------- */

int16_t tetra_rx_rxlev_dbm(uint8_t code)
{
	return (int16_t) (-125 + 5 * (int) (code & 15));
}

int16_t tetra_rx_ms_txpwr_dbm(uint8_t code)
{
	code &= 7;
	if (!code)                     /* 000 is reserved */
		return TETRA_RX_DBM_UNKNOWN;
	return (int16_t) (10 + 5 * (int) code);   /* 001 = 15 dBm ... 111 = 45 dBm */
}
