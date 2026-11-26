/* tetra_rx - host test of the D-NWRK-BROADCAST neighbour parser and cache
 *
 * Fixtures: the D-NWRK-BROADCAST payloads of the captures in testdata/, taken
 * from the sdu[bits]=hex line that tetra_rx_file prints, MSB first. The
 * expected cells are the ones docs/tetra-roaming.md tabulates for these
 * captures (12 neighbours in three PDUs, 2 neighbours plus network time in
 * the lab PDUs), so the parser is checked against an independent decoding,
 * not against itself.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "tetra_rx.h"
#include "tetra_ctx.h"

static unsigned n_checks, n_failed;
static const char *cur_test = "";

__attribute__((format(printf, 2, 3)))
static void check(int ok, const char *fmt, ...)
{
	va_list ap;

	n_checks++;
	if (ok)
		return;
	n_failed++;
	printf("    FAIL [%s]: ", cur_test);
	va_start(ap, fmt);
	vprintf(fmt, ap);
	va_end(ap);
	printf("\n");
}

static void begin(const char *name)
{
	cur_test = name;
	printf("%s\n", name);
}

/* ---- helpers ----------------------------------------------------------- */

static unsigned put(uint8_t *b, unsigned pos, unsigned n, uint32_t v)
{
	unsigned i;

	for (i = 0; i < n; i++)
		b[pos + i] = (v >> (n - 1 - i)) & 1;
	return pos + n;
}

/* hex digits of an sdu[...]= dump, four bits each, MSB first */
static void hex2bits(const char *hex, uint8_t *bits, unsigned *nbits)
{
	unsigned i, n = 0;

	for (i = 0; hex[i]; i++) {
		unsigned v, k;

		if (hex[i] >= '0' && hex[i] <= '9')
			v = (unsigned) (hex[i] - '0');
		else if (hex[i] >= 'a' && hex[i] <= 'f')
			v = (unsigned) (hex[i] - 'a' + 10);
		else {
			check(0, "bad hex digit '%c'", hex[i]);
			continue;
		}
		for (k = 0; k < 4; k++)
			bits[n++] = (uint8_t) ((v >> (3 - k)) & 1);
	}
	*nbits = n;
}

/* ---- D-NWRK-BROADCAST payloads of the captures -------------------------- */

/* cell testdata/tetra_391262500_ppm-49_72k.cs16, frames 24/15, 25/03, 25/09:
 * four neighbours each, no network time, all 218 payload bits consumed */
static const char nwrk_pdu_a[] =
	"aba088b180e17880ce0281c7f101ac0403872203900b071cc406800";
static const char nwrk_pdu_b[] =
	"aba088b0c0e2f880f60241c4b101bc0203922204100707114407600";
static const char nwrk_pdu_c[] =
	"aba088b040e308810a0141c9110204018384e2042001070cc406600";
#define NWRK_218 218u

/* lab captures testdata/tetra_391387500_ppm-49_72k.cs16: network time
 * 23:41:06 UTC (+60 min local, year 2026) and two neighbours */
static const char nwrk_lab_212[] =
	"a96954f491424235ffe840e4c880185ffffaea0c1cc11003475d4";
#define NWRK_LAB_212 212u
static const char nwrk_lab_196[] =
	"a96954f491428235ffe880e26880223aea141cc11004875d4";
#define NWRK_LAB_196 196u

/* ---- event capture ------------------------------------------------------ */

struct cap {
	unsigned n_sig, n_nwrk;
	unsigned sig_pdu_type;
	const char *sig_pdu_name;
	tetra_rx_ev_nwrk_t nwrk;                     /* last NWRK event */
	tetra_rx_neighbour_t cell[TETRA_RX_NEIGHBOURS_MAX]; /* its copied cell array */
	unsigned n_cell;                             /* entries copied */
};

static void on_event(void *user, const tetra_rx_event_t *ev)
{
	struct cap *c = user;

	switch (ev->type) {
	case TETRA_RX_EV_SIGNAL:
		c->n_sig++;
		c->sig_pdu_type = ev->u.signal.pdu_type;
		c->sig_pdu_name = ev->u.signal.pdu_name;
		break;
	case TETRA_RX_EV_NEIGHBOURS:
		c->n_nwrk++;
		c->nwrk = ev->u.nwrk;
		c->n_cell = ev->u.nwrk.num_cells;
		if (c->n_cell > TETRA_RX_NEIGHBOURS_MAX)
			c->n_cell = TETRA_RX_NEIGHBOURS_MAX;
		if (ev->u.nwrk.cell)
			memcpy(c->cell, ev->u.nwrk.cell, c->n_cell * sizeof(c->cell[0]));
		else
			c->n_cell = 0;
		break;
	default:
		break;
	}
}

/* a receiver that has seen cell 214/30 (band 3, offset +12.5 kHz, LA 101,
 * rxlev code 3, max MS power code 6), as rx_sysinfo() would leave it */
static tetra_rx_t *rx_new(struct cap *c)
{
	tetra_rx_config_t cfg;
	tetra_rx_t *rx;

	memset(c, 0, sizeof(*c));
	memset(&cfg, 0, sizeof(cfg));
	cfg.event_cb = on_event;
	cfg.user = c;
	rx = tetra_rx_create(&cfg);
	if (!rx) {
		printf("tetra_rx_create failed\n");
		exit(2);
	}
	rx->cell_valid = 1;
	rx->mcc = 214;
	rx->mnc = 30;
	rx->colour_code = 7;
	memset(&rx->last_sid, 0, sizeof(rx->last_sid));
	rx->last_sid.freq_band = 3;
	rx->last_sid.freq_offset = 3;
	rx->last_sid.main_carrier = 3650;
	rx->last_sid.ms_txpwr_max_cell = 6;
	rx->last_sid.rxlev_access_min = 3;
	rx->last_sid.mle_si.la = 101;
	rx->sid_valid = 1;
	rx->time.tn = 1;
	rx->time.fn = 15;
	rx->time.mn = 24;
	rx->time_valid = 1;
	return rx;
}

/* ---- MAC-RESOURCE / BL-UDATA carrier ----------------------------------- */

/* MAC-RESOURCE header with an SSI, table 21.55: 43 bits */
static unsigned mac_resource(uint8_t *b, unsigned pos, int fill, unsigned len_ind, uint32_t ssi)
{
	pos = put(b, pos, 2, 0);        /* MAC-RESOURCE */
	pos = put(b, pos, 1, (uint32_t) fill);
	pos = put(b, pos, 1, 0);        /* position of grant */
	pos = put(b, pos, 2, 0);        /* encryption mode */
	pos = put(b, pos, 1, 0);        /* random access flag */
	pos = put(b, pos, 6, len_ind);
	pos = put(b, pos, 3, 1);        /* address type: SSI */
	pos = put(b, pos, 24, ssi);
	pos = put(b, pos, 1, 0);        /* power control flag */
	pos = put(b, pos, 1, 0);        /* slot granting flag */
	pos = put(b, pos, 1, 0);        /* channel allocation flag */
	return pos;
}

/* One SCH/F block: MAC-RESOURCE (SSI = 0xffffff, the broadcast address) with a
 * BL-UDATA TM-SDU around the MLE PDU and the fill bits of clause 23.4.3.2,
 * the shape the captures show (43 bit header + 4 bit LLC + the PDU). */
static void nwrk_block(uint8_t *b, const uint8_t *tl, unsigned nbits)
{
	unsigned tot = 43 + 4 + nbits + 1;   /* header + LLC + PDU + fill bit */
	unsigned octets = (tot + 7) / 8;
	unsigned pos;

	if (octets > 34) {                   /* table 21.59 */
		check(0, "PDU too long for a MAC block: %u octets", octets);
		octets = 34;
	}
	memset(b, 0, 268);
	pos = mac_resource(b, 0, 1, octets, 0xffffff);
	pos = put(b, pos, 4, 2);             /* LLC BL-UDATA */
	memcpy(b + pos, tl, nbits);
	pos += nbits;
	b[pos++] = 1;                        /* fill bit, then zeros */
}

/* ---- tests -------------------------------------------------------------- */

static void test_real_cell(void)
{
	static const struct {
		const char *hex;
		uint8_t id[4];
		uint16_t carrier[4];
		uint16_t la[4];
		uint32_t dl[4];
	} pdu[] = {
		{ nwrk_pdu_a, { 12, 10, 8, 11 }, { 3607, 3647, 3612, 3641 }, { 103, 107, 114, 104 },
		  { 390187500u, 391187500u, 390312500u, 391037500u } },
		{ nwrk_pdu_b, { 6, 9, 4, 7 }, { 3631, 3621, 3656, 3618 }, { 123, 111, 130, 118 },
		  { 390787500u, 390537500u, 391412500u, 390462500u } },
		{ nwrk_pdu_c, { 2, 5, 3, 1 }, { 3632, 3656, 3603, 3609 }, { 133, 129, 132, 102 },
		  { 390812500u, 391412500u, 390087500u, 390237500u } },
	};
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t bits[64 * 4];
	unsigned nbits, p, i;

	begin("D-NWRK-BROADCAST of testdata/tetra_391262500: three PDUs, 12 cells");

	/* what the serving cell's SYSINFO said: the neighbour band/offset default */
	check(rx->last_sid.freq_band == 3 && rx->last_sid.freq_offset == 3, "serving cell setup");

	for (p = 0; p < 3; p++) {
		hex2bits(pdu[p].hex, bits, &nbits);
		/* the dump prints whole hex digits: 2 pad bits after the 218 */
		check(nbits >= NWRK_218 && nbits <= NWRK_218 + 3, "PDU %u: %u bits", p, nbits);
		check(tetra_mle_nwrk_parse(rx, bits, NWRK_218), "PDU %u parsed", p);
		tetra_rx_get_neighbours(rx, &list);
		check(list.valid && list.count == 4, "PDU %u: valid=%u count=%u", p, list.valid, list.count);
		check(list.updates == p + 1 && list.discarded == 0, "PDU %u: updates=%u discarded=%u", p,
		      list.updates, list.discarded);
		check(!list.have_network_time && list.network_time_utc_s == 0, "PDU %u: no network time", p);
		check(list.cell_load == 0, "PDU %u: cell load %u", p, list.cell_load);
		check(list.cell_reselect[0] == 14 && list.cell_reselect[1] == 8 &&
		      list.cell_reselect[2] == 2 && list.cell_reselect[3] == 2,
		      "PDU %u: re-select parameters %u/%u/%u/%u", p, list.cell_reselect[0],
		      list.cell_reselect[1], list.cell_reselect[2], list.cell_reselect[3]);
		for (i = 0; i < 4 && i < list.count; i++) {
			const tetra_rx_neighbour_t *n = &list.cell[i];

			check(n->cell_id == pdu[p].id[i] && n->main_carrier == pdu[p].carrier[i] &&
			      n->location_area == pdu[p].la[i], "PDU %u cell %u: id=%u carrier=%u LA=%u", p, i,
			      n->cell_id, n->main_carrier, n->location_area);
			check(n->dl_freq_hz == pdu[p].dl[i], "PDU %u cell %u: DL=%u", p, i, n->dl_freq_hz);
			/* Table 18.64: no extension, so band/offset are the server's,
			 * and MCC/MNC/rxlev/txpower default to the serving cell */
			check(!(n->fields & TETRA_RX_NWRK_F_EXT) && n->freq_band == 3 && n->freq_offset == 3,
			      "PDU %u cell %u: inherited band/offset", p, i);
			check(n->mcc == 214 && n->mnc == 30, "PDU %u cell %u: MCC/MNC %u/%u", p, i, n->mcc,
			      n->mnc);
			check(n->rxlev_access_min == 3 && n->ms_txpwr_max_cell == 6,
			      "PDU %u cell %u: rxlev/txpwr %u/%u", p, i, n->rxlev_access_min,
			      n->ms_txpwr_max_cell);
			check(n->reselect_types == 0 && n->synchronised == 0 && n->cell_load == 0,
			      "PDU %u cell %u: rsel=%u sync=%u load=%u", p, i, n->reselect_types,
			      n->synchronised, n->cell_load);
			check(!(n->fields & TETRA_RX_NWRK_F_BSD) && n->bs_service_details == 0,
			      "PDU %u cell %u: no BS service details", p, i);
		}
	}

	/* 12 distinct cells over the three PDUs, none repeated */
	{
		unsigned seen[32] = { 0 };
		unsigned ndup = 0;

		for (p = 0; p < 3; p++) {
			hex2bits(pdu[p].hex, bits, &nbits);
			tetra_mle_nwrk_parse(rx, bits, NWRK_218);
			tetra_rx_get_neighbours(rx, &list);
			for (i = 0; i < list.count; i++)
				seen[list.cell[i].cell_id % 32]++;
		}
		for (i = 0; i < 32; i++)
			if (seen[i] > 1)
				ndup++;
		check(ndup == 0, "%u CA cell ids repeated", ndup);
	}

	check(c.n_nwrk == 6, "events: %u NWRK (expected 6: three PDUs, parsed twice)", c.n_nwrk);
	tetra_rx_destroy(rx);
}

static void test_lab_network_time(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t bits[64 * 4];
	unsigned nbits;

	begin("D-NWRK-BROADCAST with TETRA network time (lab capture 391.3875)");

	hex2bits(nwrk_lab_212, bits, &nbits);
	check(nbits == NWRK_LAB_212, "%u bits", nbits);
	check(tetra_mle_nwrk_parse(rx, bits, NWRK_LAB_212) == 1, "parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.valid && list.count == 2, "valid=%u count=%u", list.valid, list.count);
	/* 24 bit UTC field 0xd24509 in 2 s steps: 27560466 s after 1 January,
	 * i.e. day 319 (15 November) 23:41:06 - the recording time */
	check(list.have_network_time, "network time present");
	check(list.network_time_utc_s == 0xd24509u * 2u, "UTC %u s", (unsigned) list.network_time_utc_s);
	check(list.network_time_utc_s / 86400u == 318u &&
	      list.network_time_utc_s % 86400u == 23 * 3600u + 41 * 60u + 6u,
	      "day %u, second of day %u", (unsigned) (list.network_time_utc_s / 86400u),
	      (unsigned) (list.network_time_utc_s % 86400u));
	check(list.network_time_offset_q == 4, "local offset %d x 15 min", list.network_time_offset_q);
	check(list.network_time_year == 26, "year 20%02u", list.network_time_year);
	check(list.cell_reselect[0] == 5 && list.cell_reselect[1] == 10 && list.cell_reselect[2] == 5 &&
	      list.cell_reselect[3] == 5, "re-select 10/20/10/10 dB: %u/%u/%u/%u", list.cell_reselect[0],
	      list.cell_reselect[1], list.cell_reselect[2], list.cell_reselect[3]);
	if (list.count == 2) {
		const tetra_rx_neighbour_t *n = &list.cell[0];

		check(n->cell_id == 2 && n->main_carrier == 3660 && n->location_area == 12,
		      "cell 0: id=%u carrier=%u LA=%u", n->cell_id, n->main_carrier, n->location_area);
		check((n->fields & TETRA_RX_NWRK_F_BSD) && n->bs_service_details == 0xd75,
		      "cell 0: BS service details 0x%03x", n->bs_service_details);
		check((n->fields & TETRA_RX_NWRK_F_SUBSCRIBER) && n->subscriber_class == 32767,
		      "cell 0: subscriber class %u", n->subscriber_class);
		check(n->dl_freq_hz == 391512500u, "cell 0: DL=%u", n->dl_freq_hz);
		n = &list.cell[1];
		check(n->cell_id == 3 && n->main_carrier == 3680 && n->location_area == 13,
		      "cell 1: id=%u carrier=%u LA=%u", n->cell_id, n->main_carrier, n->location_area);
		check(!(n->fields & TETRA_RX_NWRK_F_SUBSCRIBER) && n->subscriber_class == 0,
		      "cell 1: no subscriber class");
	}

	/* and the second lab PDU of that capture, two different neighbours */
	hex2bits(nwrk_lab_196, bits, &nbits);
	check(nbits == NWRK_LAB_196, "%u bits", nbits);
	check(tetra_mle_nwrk_parse(rx, bits, NWRK_LAB_196) == 1, "second PDU parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == 2 && list.cell[0].cell_id == 4 && list.cell[0].main_carrier == 3622 &&
	      list.cell[0].location_area == 17, "second PDU cell 0: %u/%u/%u", list.cell[0].cell_id,
	      list.cell[0].main_carrier, list.cell[0].location_area);
	check(list.cell[1].cell_id == 5 && list.cell[1].main_carrier == 3680 &&
	      list.cell[1].location_area == 18, "second PDU cell 1: %u/%u/%u", list.cell[1].cell_id,
	      list.cell[1].main_carrier, list.cell[1].location_area);
	check(list.network_time_utc_s == 0xd24509u * 2u + 2u, "second PDU UTC %u s",
	      (unsigned) list.network_time_utc_s);
	check(list.updates == 2, "updates=%u", list.updates);

	check(c.n_nwrk == 2, "events: %u NWRK (expected 2)", c.n_nwrk);
	tetra_rx_destroy(rx);
}

static void test_cache_replacement(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t bits[64 * 4];
	unsigned nbits, i;
	int old_present = 0;

	begin("neighbour cache: a broadcast replaces the list, the event copies it");

	hex2bits(nwrk_pdu_a, bits, &nbits);
	check(tetra_mle_nwrk_parse(rx, bits, NWRK_218) == 1, "PDU A parsed");
	check(c.n_nwrk == 1 && c.n_cell == 4, "event: %u NWRK, %u cells", c.n_nwrk, c.n_cell);
	check(c.nwrk.num_cells == 4 && c.nwrk.cell != NULL, "event header: %u cells", c.nwrk.num_cells);
	/* the event points at the cached list, same content */
	tetra_rx_get_neighbours(rx, &list);
	check(c.nwrk.cell == rx->nwrk.cell, "event cell pointer is the cached list");
	check(memcmp(c.cell, list.cell, 4 * sizeof(list.cell[0])) == 0, "event cells equal the cache");
	check(c.cell[0].cell_id == 12 && c.cell[3].cell_id == 11, "event cells: %u..%u",
	      c.cell[0].cell_id, c.cell[3].cell_id);

	hex2bits(nwrk_pdu_c, bits, &nbits);
	check(tetra_mle_nwrk_parse(rx, bits, NWRK_218) == 1, "PDU C parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == 4 && list.updates == 2, "after replacement: count=%u updates=%u", list.count,
	      list.updates);
	check(list.cell[0].cell_id == 2 && list.cell[1].cell_id == 5 && list.cell[2].cell_id == 3 &&
	      list.cell[3].cell_id == 1, "cells of PDU C: %u %u %u %u", list.cell[0].cell_id,
	      list.cell[1].cell_id, list.cell[2].cell_id, list.cell[3].cell_id);
	for (i = 0; i < list.count; i++)
		old_present += list.cell[i].cell_id == 12 || list.cell[i].cell_id == 10 ||
			       list.cell[i].cell_id == 8 || list.cell[i].cell_id == 11;
	check(old_present == 0, "%d cells of PDU A survived the replacement", old_present);
	check(c.n_nwrk == 2 && c.cell[0].cell_id == 2 && c.cell[3].cell_id == 1,
	      "second event: %u NWRK, ids %u..%u", c.n_nwrk, c.cell[0].cell_id, c.cell[3].cell_id);
	tetra_rx_destroy(rx);
}

/* a PDU with every optional element of Table 18.64 present, written out here
 * from the table (not from the parser) */
static unsigned build_full_pdu(uint8_t *b, unsigned count)
{
	unsigned pos = 0, i;

	pos = put(b, pos, 3, TETRA_RX_PD_MLE);
	pos = put(b, pos, 3, 2);                    /* D-NWRK-BROADCAST */
	pos = put(b, pos, 4, 7);                    /* 14 dB: slow above fast */
	pos = put(b, pos, 4, 8);                    /* 16 dB: fast threshold */
	pos = put(b, pos, 4, 1);                    /* 2 dB: slow hysteresis */
	pos = put(b, pos, 4, 1);                    /* 2 dB: fast hysteresis */
	pos = put(b, pos, 2, 1);                    /* cell load CA: low */
	pos = put(b, pos, 1, 1);                    /* O-bit: type-2 elements follow */
	pos = put(b, pos, 1, 1);                    /* network time present */
	pos = put(b, pos, 24, 0xd2450c);            /* UTC 2 s steps: 23:41:12 */
	pos = put(b, pos, 1, 0);                    /* local offset positive */
	pos = put(b, pos, 6, 4);                    /* +60 min */
	pos = put(b, pos, 6, 26);                   /* year 2026 */
	pos = put(b, pos, 11, 0x7ff);               /* reserved, all ones */
	pos = put(b, pos, 1, 1);                    /* number of cells present */
	pos = put(b, pos, 3, count);

	for (i = 0; i < count; i++) {
		pos = put(b, pos, 5, 1 + i);            /* cell identifier CA */
		pos = put(b, pos, 2, 2);                /* reselection types: 10 */
		pos = put(b, pos, 1, 1);                /* synchronised */
		pos = put(b, pos, 2, 3);                /* cell load CA: high */
		pos = put(b, pos, 12, 1000 + i);        /* main carrier number */
		pos = put(b, pos, 1, 1);                /* O-bit of this neighbour */
		pos = put(b, pos, 1, 1);                /* main carrier extension */
		pos = put(b, pos, 4, 4);                /* band 4 */
		pos = put(b, pos, 2, 1);                /* offset +6.25 kHz */
		pos = put(b, pos, 3, 2);                /* duplex spacing index 2 */
		pos = put(b, pos, 1, 1);                /* reverse operation */
		pos = put(b, pos, 1, 1);                /* MCC */
		pos = put(b, pos, 10, 214);
		pos = put(b, pos, 1, 1);                /* MNC */
		pos = put(b, pos, 14, 999);
		pos = put(b, pos, 1, 1);                /* location area */
		pos = put(b, pos, 14, 4242);
		pos = put(b, pos, 1, 1);                /* maximum MS transmit power */
		pos = put(b, pos, 3, 5);
		pos = put(b, pos, 1, 1);                /* minimum RX access level */
		pos = put(b, pos, 4, 12);
		pos = put(b, pos, 1, 1);                /* subscriber class */
		pos = put(b, pos, 16, 0xbeef);
		pos = put(b, pos, 1, 1);                /* BS service details */
		pos = put(b, pos, 12, 0xd65);
		pos = put(b, pos, 1, 1);                /* timeshare cell / security */
		pos = put(b, pos, 5, 0x15);
		pos = put(b, pos, 1, 1);                /* TDMA frame offset */
		pos = put(b, pos, 6, 33);
	}
	return pos;
}

static void test_all_optionals(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t bits[512];
	unsigned n, i;

	begin("D-NWRK-BROADCAST with every optional element present (synthetic)");

	n = build_full_pdu(bits, 2);
	check(n == 6 + 16 + 2 + 1 + 1 + 48 + 1 + 3 + 2 * 127, "PDU is %u bits", n);
	check(tetra_mle_nwrk_parse(rx, bits, n) == 1, "parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == 2, "count=%u", list.count);
	check(list.cell_load == 1, "cell load %u", list.cell_load);
	check(list.cell_reselect[0] == 7 && list.cell_reselect[3] == 1, "re-select %u/%u",
	      list.cell_reselect[0], list.cell_reselect[3]);
	check(list.have_network_time && list.network_time_utc_s == 0xd2450cu * 2u &&
	      list.network_time_offset_q == 4 && list.network_time_year == 26,
	      "network time %u s, offset %d, year %u", (unsigned) list.network_time_utc_s,
	      list.network_time_offset_q, list.network_time_year);
	for (i = 0; i < list.count; i++) {
		const tetra_rx_neighbour_t *x = &list.cell[i];

		check(x->cell_id == 1 + i && x->main_carrier == 1000 + i, "cell %u: id=%u carrier=%u", i,
		      x->cell_id, x->main_carrier);
		check(x->reselect_types == 2 && x->synchronised == 1 && x->cell_load == 3,
		      "cell %u: rsel=%u sync=%u load=%u", i, x->reselect_types, x->synchronised,
		      x->cell_load);
		check((x->fields & TETRA_RX_NWRK_F_EXT) && x->freq_band == 4 && x->freq_offset == 1 &&
		      x->duplex_spacing == 2 && x->reverse_operation == 1, "cell %u: extension", i);
		/* band 4 (400 MHz) + carrier + 6.25 kHz, not the serving cell's band */
		check(x->dl_freq_hz == 400000000u + (1000u + i) * 25000u + 6250u, "cell %u: DL=%u", i,
		      x->dl_freq_hz);
		check(x->mcc == 214 && x->mnc == 999 && x->location_area == 4242,
		      "cell %u: MCC/MNC/LA %u/%u/%u", i, x->mcc, x->mnc, x->location_area);
		check(x->ms_txpwr_max_cell == 5 && x->rxlev_access_min == 12, "cell %u: txpwr=%u rxlev=%u",
		      i, x->ms_txpwr_max_cell, x->rxlev_access_min);
		check(x->subscriber_class == 0xbeef && x->bs_service_details == 0xd65,
		      "cell %u: sc=0x%04x bsd=0x%03x", i, x->subscriber_class, x->bs_service_details);
		check(x->timeshare_security == 0x15 && x->tdma_frame_offset == 33,
		      "cell %u: timeshare=0x%02x offset=%u", i, x->timeshare_security,
		      x->tdma_frame_offset);
		check((x->fields & (TETRA_RX_NWRK_F_MCC | TETRA_RX_NWRK_F_MNC |
				    TETRA_RX_NWRK_F_LOCATION_AREA | TETRA_RX_NWRK_F_MS_TXPWR_MAX |
				    TETRA_RX_NWRK_F_RXLEV_MIN | TETRA_RX_NWRK_F_SUBSCRIBER |
				    TETRA_RX_NWRK_F_BSD | TETRA_RX_NWRK_F_TIMESHARE |
				    TETRA_RX_NWRK_F_TDMA_OFFSET)) ==
		      (TETRA_RX_NWRK_F_MCC | TETRA_RX_NWRK_F_MNC | TETRA_RX_NWRK_F_LOCATION_AREA |
		       TETRA_RX_NWRK_F_MS_TXPWR_MAX | TETRA_RX_NWRK_F_RXLEV_MIN |
		       TETRA_RX_NWRK_F_SUBSCRIBER | TETRA_RX_NWRK_F_BSD | TETRA_RX_NWRK_F_TIMESHARE |
		       TETRA_RX_NWRK_F_TDMA_OFFSET),
		      "cell %u: present mask 0x%03x", i, x->fields);
	}
	tetra_rx_destroy(rx);
}

static void test_no_serving_cell(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t bits[64 * 4];
	unsigned nbits;

	begin("neighbour without extension and without SYSINFO: frequency unknown");

	/* forget the serving cell: nothing can be inherited */
	rx->sid_valid = 0;
	rx->cell_valid = 0;
	memset(&rx->last_sid, 0, sizeof(rx->last_sid));

	hex2bits(nwrk_pdu_a, bits, &nbits);
	check(tetra_mle_nwrk_parse(rx, bits, NWRK_218) == 1, "parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == 4 && list.cell[0].dl_freq_hz == 0, "count=%u DL=%u", list.count,
	      list.cell[0].dl_freq_hz);
	check(list.cell[0].mcc == 0 && list.cell[0].mnc == 0 && list.cell[0].rxlev_access_min == 0 &&
	      list.cell[0].ms_txpwr_max_cell == 0, "nothing inherited: %u/%u/%u/%u", list.cell[0].mcc,
	      list.cell[0].mnc, list.cell[0].rxlev_access_min, list.cell[0].ms_txpwr_max_cell);
	/* the location area is this neighbour's own element */
	check(list.cell[0].location_area == 103, "own LA %u", list.cell[0].location_area);
	tetra_rx_destroy(rx);
}

static void test_malformed(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list, before;
	uint8_t bits[512], pdu[512];
	unsigned nbits, n, i;

	begin("malformed and truncated broadcasts are rejected, the cache survives");

	hex2bits(nwrk_pdu_a, bits, &nbits);
	check(tetra_mle_nwrk_parse(rx, bits, NWRK_218) == 1, "good PDU accepted");
	tetra_rx_get_neighbours(rx, &before);
	check(before.count == 4 && before.updates == 1, "cache filled: %u cells, %u updates",
	      before.count, before.updates);

	/* every truncation short of the last element must fail, and must not
	 * touch the list */
	for (i = 6; i < NWRK_218; i++) {
		int ok = tetra_mle_nwrk_parse(rx, bits, i);

		if (ok) {
			/* only truncations that end exactly on a PDU boundary with
			 * nothing but fill bits left may pass - there is none before
			 * the end of the last cell */
			check(0, "truncated to %u bits was accepted", i);
			break;
		}
	}
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == before.count && list.updates == before.updates &&
	      memcmp(list.cell, before.cell, sizeof(before.cell)) == 0, "cache unchanged after %u cuts",
	      NWRK_218 - 6);
	check(list.discarded == NWRK_218 - 6, "discarded=%u (expected %u)", list.discarded,
	      NWRK_218 - 6);

	/* count field claims 7 neighbours but the payload carries one */
	n = 0;
	n = put(pdu, n, 3, TETRA_RX_PD_MLE);
	n = put(pdu, n, 3, 2);
	n = put(pdu, n, 16, 0);
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 1, 1);              /* O-bit */
	n = put(pdu, n, 1, 0);              /* no network time */
	n = put(pdu, n, 1, 1);              /* count present */
	n = put(pdu, n, 3, 7);              /* 7 neighbours */
	n = put(pdu, n, 5, 3);              /* one cell ... */
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 1, 0);
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 12, 3600);
	n = put(pdu, n, 1, 0);              /* no optionals */
	check(tetra_mle_nwrk_parse(rx, pdu, n) == 0, "count 7 with one cell rejected");

	/* the same with the count corrected: accepted */
	n = 0;
	n = put(pdu, n, 3, TETRA_RX_PD_MLE);
	n = put(pdu, n, 3, 2);
	n = put(pdu, n, 16, 0);
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 1, 1);
	n = put(pdu, n, 1, 0);
	n = put(pdu, n, 1, 1);
	n = put(pdu, n, 3, 1);              /* one neighbour */
	n = put(pdu, n, 5, 3);
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 1, 0);
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 12, 3600);
	n = put(pdu, n, 1, 0);              /* no optionals */
	check(n == 30 + 22 + 1, "one-cell PDU is %u bits", n);
	check(tetra_mle_nwrk_parse(rx, pdu, n) == 1, "one-cell PDU accepted");
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == 1 && list.cell[0].main_carrier == 3600, "new list: %u cells, carrier %u",
	      list.count, list.cell[0].main_carrier);

	/* trailing bits that are neither fill nor padding: the PDU did not end
	 * where its layout says */
	memcpy(pdu, bits, NWRK_218);
	pdu[NWRK_218 + 3] = 1;
	pdu[NWRK_218 + 4] = 1;
	check(tetra_mle_nwrk_parse(rx, pdu, NWRK_218 + 16) == 0, "garbage after the last cell rejected");

	/* count without the O-bit, i.e. Annex E misspelt */
	memcpy(pdu, bits, NWRK_218);
	pdu[24] = 0;                        /* O-bit cleared, the rest stays */
	check(tetra_mle_nwrk_parse(rx, pdu, NWRK_218) == 0, "missing PDU O-bit rejected");

	/* wrong discriminator and the D-NWRK-BROADCAST EXTENSION */
	memcpy(pdu, bits, NWRK_218);
	pdu[2] = 0;                         /* 100: SNDCP */
	check(tetra_mle_nwrk_parse(rx, pdu, NWRK_218) == 0, "wrong discriminator rejected");
	memcpy(pdu, bits, NWRK_218);
	pdu[5] = 1;			/* 011: EXTENSION */
	check(tetra_mle_nwrk_parse(rx, pdu, NWRK_218) == 0, "D-NWRK-BROADCAST EXTENSION rejected");

	/* too short to hold the header */
	check(tetra_mle_nwrk_parse(rx, bits, 5) == 0, "5 bit PDU rejected");
	check(tetra_mle_nwrk_parse(rx, NULL, 0) == 0, "NULL PDU rejected");
	tetra_rx_destroy(rx);
}

static void test_empty_list(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t pdu[64];
	unsigned n = 0;

	begin("a broadcast may advertise no neighbour at all");

	n = put(pdu, n, 3, TETRA_RX_PD_MLE);
	n = put(pdu, n, 3, 2);
	n = put(pdu, n, 16, 0x4210);        /* re-select parameters */
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 1, 1);              /* O-bit */
	n = put(pdu, n, 1, 0);              /* no network time */
	n = put(pdu, n, 1, 1);              /* count present */
	n = put(pdu, n, 3, 0);              /* zero neighbours */
	check(tetra_mle_nwrk_parse(rx, pdu, n) == 1, "parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.valid && list.count == 0, "valid=%u count=%u", list.valid, list.count);
	check(list.cell_reselect[0] == 4 && list.cell_reselect[3] == 0, "re-select %u/%u",
	      list.cell_reselect[0], list.cell_reselect[3]);
	check(c.n_nwrk == 1 && c.nwrk.num_cells == 0, "event: %u NWRK, %u cells", c.n_nwrk,
	      c.nwrk.num_cells);

	/* a PDU with no type-2 elements at all: O-bit 0, so no count either */
	n = 0;
	n = put(pdu, n, 3, TETRA_RX_PD_MLE);
	n = put(pdu, n, 3, 2);
	n = put(pdu, n, 16, 0);
	n = put(pdu, n, 2, 0);
	n = put(pdu, n, 1, 0);              /* no type-2 elements */
	check(tetra_mle_nwrk_parse(rx, pdu, n) == 1, "O-bit 0 parsed");
	tetra_rx_get_neighbours(rx, &list);
	check(list.count == 0 && list.updates == 2, "count=%u updates=%u", list.count, list.updates);
	tetra_rx_destroy(rx);
}

static void test_mac_integration(void)
{
	struct cap c;
	tetra_rx_t *rx = rx_new(&c);
	tetra_rx_neighbours_t list;
	uint8_t bits[64 * 4], block[268];
	unsigned nbits;

	begin("through the MAC: MAC-RESOURCE SSI=0xffffff + BL-UDATA + D-NWRK-BROADCAST");

	hex2bits(nwrk_pdu_a, bits, &nbits);
	nwrk_block(block, bits, NWRK_218);

	tetra_umac_block(rx, block, 268, TETRA_RX_CH_SCH_F);
	check(c.n_sig == 1 && c.n_nwrk == 1, "events: %u SIGNAL, %u NWRK", c.n_sig, c.n_nwrk);
	check(c.sig_pdu_type == 2 && c.sig_pdu_name && !strcmp(c.sig_pdu_name, "D-NWRK BROADCAST"),
	      "signal event keeps the MLE PDU: %u %s", c.sig_pdu_type,
	      c.sig_pdu_name ? c.sig_pdu_name : "(null)");
	tetra_rx_get_neighbours(rx, &list);
	check(list.valid && list.count == 4, "cache: valid=%u count=%u", list.valid, list.count);
	check(list.cell[0].cell_id == 12 && list.cell[0].dl_freq_hz == 390187500u,
	      "cell 0: id=%u DL=%u", list.cell[0].cell_id, list.cell[0].dl_freq_hz);
	check(c.n_cell == 4 && c.cell[2].cell_id == 8, "event cells: %u, [2]=%u", c.n_cell,
	      c.cell[2].cell_id);

	/* the event is emitted after the signal event, not instead of it */
	check(c.n_sig == 1 && c.n_nwrk == 1 && list.updates == 1, "one update per PDU");

	/* a truncated broadcast through the same path: SIGNAL yes, NWRK no */
	c.n_sig = c.n_nwrk = 0;
	nwrk_block(block, bits, 150);
	tetra_umac_block(rx, block, 268, TETRA_RX_CH_SCH_F);
	check(c.n_sig == 1 && c.n_nwrk == 0, "truncated: %u SIGNAL, %u NWRK", c.n_sig, c.n_nwrk);
	tetra_rx_get_neighbours(rx, &list);
	check(list.valid && list.count == 4 && list.updates == 1 && list.discarded == 1,
	      "cache untouched: count=%u updates=%u discarded=%u", list.count, list.updates,
	      list.discarded);

	/* tetra_rx_reset() is a retune: the list goes away with the cell */
	tetra_rx_reset(rx);
	tetra_rx_get_neighbours(rx, &list);
	check(!list.valid && list.count == 0 && list.updates == 0 && list.discarded == 0,
	      "after reset: valid=%u count=%u", list.valid, list.count);
	tetra_rx_destroy(rx);
}

static void test_levels(void)
{
	begin("level codes in dBm (Table 21.65, Table 18.57)");

	check(tetra_rx_rxlev_dbm(0) == -125 && tetra_rx_rxlev_dbm(3) == -110 &&
	      tetra_rx_rxlev_dbm(15) == -50, "RXLEV_ACCESS_MIN: %d %d %d", tetra_rx_rxlev_dbm(0),
	      tetra_rx_rxlev_dbm(3), tetra_rx_rxlev_dbm(15));
	check(tetra_rx_rxlev_dbm(19) == -110, "4 bit field: 19 & 15 = 3");
	check(tetra_rx_ms_txpwr_dbm(0) == TETRA_RX_DBM_UNKNOWN, "reserved code 0");
	check(tetra_rx_ms_txpwr_dbm(1) == 15 && tetra_rx_ms_txpwr_dbm(6) == 40 &&
	      tetra_rx_ms_txpwr_dbm(7) == 45, "max MS power: %d %d %d", tetra_rx_ms_txpwr_dbm(1),
	      tetra_rx_ms_txpwr_dbm(6), tetra_rx_ms_txpwr_dbm(7));
}

int main(void)
{
	test_real_cell();
	test_lab_network_time();
	test_cache_replacement();
	test_all_optionals();
	test_no_serving_cell();
	test_malformed();
	test_empty_list();
	test_mac_integration();
	test_levels();
	if (n_failed)
		printf("test_nwrk: %u of %u checks FAILED\n", n_failed, n_checks);
	else
		printf("test_nwrk: all passed (%u checks)\n", n_checks);
	return n_failed ? 1 : 0;
}
