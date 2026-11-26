# TETRA roaming: neighbour cells, measurement and camping

Status: design. The library part — the D-NWRK-BROADCAST parser, the neighbour cache and
`TETRA_RX_EV_NEIGHBOURS` — is implemented in `components/tetra_rx/src/tetra_nwrk.c`; nothing of the
scanning/camping side is. Scope: the receiver library `components/tetra_rx` and the
application in `main/`. Everything marked **measured** comes from this tree's own captures or from
running this tree's host tools; protocol statements are cited to ETSI EN 300 392-2; the few numbers
that are engineering choices (dwell times, thresholds in relative mode) are flagged where they appear.

The goal: while parked on a TETRA cell, learn the neighbour cells the network broadcasts, measure
them with a single RTL-SDR, and camp on the best one — without breaking the two features that
already exist, TETRA call following (`main/follow.c`) and the uplink toggle (`main/main.c:206`).

---

## 0. Summary

* The cell publishes its neighbours in **D-NWRK-BROADCAST**, an MLE PDU carried as a MAC broadcast
  (`SSI = 0xFFFFFF`) over LLC **BL-UDATA**, on the main carrier's control channel. It contains per
  neighbour: cell id, reselection types, "synchronised" flag, cell load, main carrier number, and
  optionally band/offset, MCC/MNC, LA, MS TX power, RXLEV_ACCESS_MIN, subscriber class, BS service
  details, timeshare/security and TDMA frame offset (ETSI EN 300 392-2 V3.8.1 §18.4.1.4.1 Table
  18.2, p. 519, and §18.5.17 Table 18.64, p. 549).
* So **neighbours do not have to be found by scanning**: the frequencies come for free, one PDU at a
  time. Scanning is only needed to *measure* them, because the receiver can only be on one carrier
  at a time.
* This tree already receives those PDUs and throws them away twice: the library stops at the MLE PDU
  name (`components/tetra_rx/src/tetra_umac.c:346-351`) and the app drops every MLE PDU before it
  reaches the event log (`main/decoder.c:424-427`). The raw bits are, however, already handed to the
  app (`tetra_rx_ev_signal_t.sdu`, `components/tetra_rx/include/tetra_rx.h:301-302`).
* A real capture in `testdata/` advertises **12 neighbour cells, 4 per PDU, three PDUs per
  multiframe** (measured below). That sets the scale: a cycle of the whole list takes ~1 s of air
  time, and a survey of all of them takes ~30 s of receiver time with a 2.5 s dwell.
* The camping rule should follow the standard's own criteria (C1/C2 and the 5 s / 15 s timers of
  §18.3.4.5.5/6, §23.7.1.1/2) rather than an ad-hoc RSSI comparison, because they already encode
  the hysteresis the task is worried about.
* The expensive trap: **every retune resets the whole TETRA receiver** (`main/radio.c:204` →
  `main/decoder.c:657-671` → `tetra_rx_reset`, `components/tetra_rx/src/tetra_rx.c:39-48`). The cell
  database therefore has to live in the app, next to `follow_state`, not inside `tetra_rx`.
* Effort: **13 engineer-days** (§8), with the multi-cell signal generator in `tetra_gen` the item most
  likely to overrun; the PDU layout itself is settled by Annex E.2.1 (§2.1).

---

## 1. What the network publishes

### 1.1 SYSINFO: the serving cell (already parsed)

`MAC-BROADCAST` type `00` on the BNCH carries SYSINFO (EN 300 392-2 §21.4.4.1, Table 21.65, p. 697).
The receiver decodes it into `tetra_rx_ev_sysinfo_t` (`components/tetra_rx/include/tetra_rx.h:92-113`)
at `components/tetra_rx/src/tetra_umac.c:620-659`:

| field | where | use for roaming |
|---|---|---|
| `main_carrier`, `freq_band`, `freq_offset` (12+4+2 bits) | `tetra_rx.h:93-95` | the cell's identity on the band raster; a neighbour without its own extension inherits these |
| `dl_freq_hz`, `ul_freq_hz` | `tetra_rx.h:98-99` | where we are, and the duplex spacing (for the existing Fn+U toggle) |
| `num_secondary_cch` (2 bits: 00 none, 01 TS2, 10 TS2+3, 11 TS2+3+4) | `tetra_rx.h:100` | whether there are more control channels to listen to in this cell |
| `ms_txpwr_max_cell` (3 bits), `rxlev_access_min` (4 bits) | `tetra_rx.h:101-102` | the two terms of C1/C2 (§1.4) |
| `location_area` (14 bits) | `tetra_rx.h:110` | LA boundary detection: a new LA is a reason to re-read the neighbour list |
| `bs_service_details` (12 bits) | `tetra_rx.h:112`, flags `115-125` | `TETRA_RX_BSD_AIR_ENCRYPTION` says whether voice is even listenable; `TETRA_RX_BSD_VOICE`/`SNDCP` say what the cell offers |
| `subscriber_class` (16 bits) | `tetra_rx.h:111` | access class; only interesting if we ever transmit |

The capture used below broadcasts `svc=0xd65`: registration, deregistration, no-minimum-mode,
migration, voice, SNDCP, **no air-interface encryption**, advanced link. That is the good case.

### 1.2 D-NWRK-BROADCAST: the neighbours

Broadcast MLE PDU, `protocol discriminator = 101` (MLE), `PDU type = 010`
(Table 18.85, §18.5.20, p. 557). Layout, from Table 18.2 (§18.4.1.4.1, p. 519):

| element | bits | type |
|---|---|---|
| PDU type | 3 | M |
| Cell re-select parameters | 16 | M |
| Cell load CA | 2 | M |
| TETRA network time | 48 | O |
| Number of CA neighbour cells | 3 | O |
| Neighbour cell information for CA | variable | ×n, **no P-bit before each** |

The standard's note 3 is explicit: *"There shall be no P-bit preceding each 'neighbour cell
information for CA' element"* — the count tells you how many follow, so the element as a whole is not
P-bit prefixed. Its *sub*-elements are a different matter: both tables carry a "Type" column, and
Table 18.64 closes with *"For this information element there shall be a P-bit for each type 2 element
contained within"*. So M ⇒ type 1 (fixed length, no P-bit) and O ⇒ type 2 (one P-bit, then the value
if present). §2.1 explains the O-bit of Annex E, which the printed tables do not show. The per-cell
element (Table 18.64, §18.5.17, p. 549):

| element | bits | type | if absent |
|---|---|---|---|
| Cell identifier CA | 5 | M | — |
| Cell reselection types supported | 2 | M | 00 = forward registration not supported (§18.5.1, Table 18.22) |
| Neighbour cell synchronised | 1 | M | 0 = not synchronised to the serving cell (§18.5.18, Table 18.68) |
| Cell load CA | 2 | M | 00 unknown, 01 low, 10 medium, 11 high (§18.5.3b, Table 18.35, p. 540) |
| Main carrier number | 12 | M | — |
| Main carrier number extension | 10 | O | **same band/offset/duplex/reverse as the serving cell** (note 1) |
| MCC / MNC | 10 / 14 | O | same as the serving cell (note 2) |
| Location Area | 14 | O | same as the serving cell |
| Maximum MS transmit power | 3 | O | same as the serving cell |
| Minimum RX access level | 4 | O | same as the serving cell |
| Subscriber class | 16 | O | — |
| BS service details | 12 | O | — |
| Timeshare cell / security parameters | 5 | O | not discontinuous, same security (note 3) |
| TDMA frame offset | 6 | O | 0 when the cell is synchronised (note 4) |

The extension (10 bits) is the same IE as in SYSINFO: band 4, offset 2, duplex spacing 3, reverse
operation 1 (§18.5.11, Table 18.54, p. 546).

TETRA network time itself is not an epoch counter, which is the classic way to end up with a
timestamp that is off by decades: 24 bits of UTC in 2 s steps counted from 00:00 on 1 January, one
sign bit, a 6-bit local offset in 15-minute steps, a 6-bit year since 2000, and 11 reserved bits that
must be all ones (Table 18.100, §18.5.24, p. 562).

Two more MLE PDUs share the space and must at least be recognised:

* **D-NWRK-BROADCAST EXTENSION** (`PDU type = 011`): channel classes and irregular channels for DA;
  out of scope, but a parser must not treat it as a broadcast.
* **D-NWRK-BROADCAST REMOVE** (`PDU type = 111` + PDU type extension `0001`): tells the MS to forget
  advertised cells and channels (§18.4.1.4.1c, Table 18.5, p. 523; extension table 18.86, p. 557).
  A cell database that ignores it keeps stale entries forever. Today's code has no notion of
  extended PDUs at all (`tetra_umac.c:346-351` reads 3 bits and stops).

### 1.3 Cell re-select parameters (the broadcast thresholds)

The 16-bit "Cell re-select parameters" IE is four 4-bit fields in 2 dB steps (§18.5.4, Table 18.38,
p. 541):

| field | meaning |
|---|---|
| SLOW_RESELECT_THRESHOLD_ABOVE_FAST | how far above the fast threshold the slow threshold sits |
| FAST_RESELECT_THRESHOLD | "radio relinquishable" level above C1 = 0 |
| SLOW_RESELECT_HYSTERESIS | hysteresis for a radio improvable link |
| FAST_RESELECT_HYSTERESIS | hysteresis for a radio relinquishable link |

Our capture broadcasts 28 / 16 / 4 / 4 dB — a normal, sane set, and directly reusable as the
defaults of the camping state machine.

### 1.4 C1, C2 and the reselection criteria (the algorithm's normative basis)

C1 (scanning, §23.7.1.1, eq. 23.12, p. 969) and C2 (monitoring, §23.7.1.2, eq. 23.13, p. 970):

```
C1 = RSSI - RXLEV_ACCESS_MIN - max(0, MS_TXPWR_MAX_CELL - PMSMAX)
C2(n) = RSSI(n) - RXLEV_ACCESS_MIN_MCELL(n) - max(0, MS_TXPWR_MAX_MCELL(n) - PMSMAX(n))
```

with all terms in dB/dBm. RSSI is the averaged received level; for a neighbour, the two cell
selection parameters come **from D-NWRK-BROADCAST**, or from the serving cell's SYSINFO when the
neighbour omits them (exactly the "if absent" column of Table 18.64 and the default rules in
§23.7.1.2, p. 971).

The decision timers that give us anti ping-pong for free:

* **radio improvable** (§18.3.4.5.5, p. 458): serving C2 below SLOW_RESELECT_THRESHOLD **for 5 s**
  *and* some neighbour C2 above serving + SLOW_RESELECT_HYSTERESIS **for 5 s**, *and* no successful
  reselection in the last **15 s**.
* **radio usable** (§18.3.4.5.6, p. 458): neighbour C2 above
  FAST_RESELECT_THRESHOLD + FAST_RESELECT_HYSTERESIS for 5 s, same 15 s rule.

That is: a 5 s confirmation window per candidate and a 15 s floor between cell changes. `follow.c`
already uses the same shape of guard for a different problem ("announced twice within 3 s",
`main/follow.h:11`, `main/follow.c:30-46`), so the code idiom is established in this tree.

### 1.5 Secondary control channels

`num_secondary_cch` (SYSINFO) says how many common SCCHs exist: 00 none, 01 TS2, 10 TS2+3,
11 TS2+3+4 (Table 21.65). They are additional control channels of **the same cell**, not neighbours;
the neighbour list is what points elsewhere. Our capture has `sccch=0`, so everything is on the main
carrier's TN1. For a listener this matters only in that a cell with SCCHs spreads its signalling over
more slots — nothing has to change in the design, but the "is the carrier busy" test must not assume
TN1 is the only control slot.

### 1.6 How the MS would ask — and why we cannot

Support is signalled by the 2-bit "neighbour cell broadcast" IE in D-MLE-SYNC / D-MLE-SYSINFO-Q / -DA
(§18.5.16, Table 18.61, p. 548): `10` = broadcast supported, `01` = enquiry supported, `11` both.
Our capture reports `ncb=2` (`tetra_rx_ev_bsch_t.neighbour_cell_broadcast`,
`tetra_rx.h:86`, parsed at `tetra_umac.c:113`).

A real MS that is in a hurry can prompt the SwMI with a **U-PREPARE** (`cell identifier CA = 00000`)
and wait for the broadcast (§18.3.6.5, p. 515). This receiver is downlink-only — there is no
transmitter (`main/main.c:203-205` even says so for Fn+U) — so it must **wait for the operator's
schedule**. That is a design constraint, not a detail: the broadcast period is not specified, so
every consumer of the list needs a timeout and a fallback.

### 1.7 What the current parser keeps and what it drops

| piece of information | today | where |
|---|---|---|
| MCC, MNC, colour code, sharing mode, `neighbour_cell_broadcast`, `cell_load`, `late_entry` (D-MLE-SYNC) | **kept** | `tetra_rx.h:76-90`, parsed `tetra_umac.c:67-117` |
| main carrier, band, offset, duplex, reverse, LA, num SCCH, MS TX power, RXLEV_ACCESS_MIN, access parameter, RDL timeout, CCK/hyperframe, option field, subscriber class, BS service details | **kept** | `tetra_rx.h:92-113`, filled `tetra_umac.c:630-654` |
| channel allocations: carrier number, band/offset when present, `dl_freq_hz` | **kept** | `tetra_rx.h:176-187`, `tetra_umac.c:236-255` |
| the whole D-NWRK-BROADCAST body: neighbour list, reselect thresholds, network time, per-cell load/LA/power/service | **dropped** | `tetra_umac.c:346-351` reads `pdu_type` and the name only |
| D-NWRK-BROADCAST EXTENSION / REMOVE (extended PDUs) | **dropped silently** | same lines; no `PDU type extension` handling |
| the raw MLE TL-SDU bits | **kept, and given to the app** | `tetra_rx.h:299-302`, `tetra_umac.c:313-318` |
| the app's log/UI: MLE PDUs are `return`ed before any formatting | **dropped on purpose** | `main/decoder.c:424-427` ("The MLE broadcasts repeat every few seconds and say nothing new") |

So the only missing link between "we receive the neighbour list" and "we could use it" is a parser.

---

## 2. Measured: what a real cell actually broadcasts

Capture `testdata/tetra_391262500_ppm-49_72k.cs16` (6.00 s, cs16, 72 kHz), decoded with
`components/tetra_rx/host` `tetra_rx_file --format cs16`:

```
locked=1  freq_offset=-289.6 Hz  timing=+49.2 ppm  level=-18.1 dBFS  snr=23.9 dB
BSCH 311 ok  SB2 311 ok  SCH/HD 42 ok  SCH/F 86 ok  AACH 418 ok
MCC=214 MNC=30 CC=7   SYSINFO: DL=391262500 UL=381262500 LA=101
carrier=3650 band=3 offset=3 duplex=0 rev=0 sccch=0 txpwr=6 rxlev=3 acc=4 rdt=11 svc=0xd65
ncb=2 (neighbour cell broadcast supported)
```

The D-NWRK-BROADCASTs arrive on **TN1, SCH/F, `SSI=16777215`, BL-UDATA**, in frames
`MN/FN = 24/15, 25/03, 25/09, 25/15, 26/03, …` — every 6 frames, i.e. **three PDUs per multiframe
(≈340 ms apart), cycling through three different payloads**. One whole multiframe therefore carries
the complete list.

Decoding all three payloads (bit layout in appendix A) gives **12 distinct neighbour cells**,
cell ids 1…12, four per PDU, no id repeated:

| PDU | cell id | carrier | band 3 + carrier x 25 kHz | LA | rsel | sync | load |
|---|---|---|---|---|---|---|---|
| A | 12 | 3607 | 390.1750 MHz | 103 | 0 | 0 | 0 |
| A | 10 | 3647 | 391.1750 MHz | 107 | 0 | 0 | 0 |
| A | 8 | 3612 | 390.3000 MHz | 114 | 0 | 0 | 0 |
| A | 11 | 3641 | 391.0250 MHz | 104 | 0 | 0 | 0 |
| B | 6 | 3631 | 390.7750 MHz | 123 | 0 | 0 | 0 |
| B | 9 | 3621 | 390.5250 MHz | 111 | 0 | 0 | 0 |
| B | 4 | 3656 | 391.4000 MHz | 130 | 0 | 0 | 0 |
| B | 7 | 3618 | 390.4500 MHz | 118 | 0 | 0 | 0 |
| C | 2 | 3632 | 390.8000 MHz | 133 | 0 | 0 | 0 |
| C | 5 | 3656 | 391.4000 MHz | 129 | 0 | 0 | 0 |
| C | 3 | 3603 | 390.0750 MHz | 132 | 0 | 0 | 0 |
| C | 1 | 3609 | 390.2250 MHz | 102 | 0 | 0 | 0 |

The frequency column is the band-3 base plus the carrier number. Since no neighbour carries a main-carrier
extension, each inherits the serving cell's offset (+12.5 kHz), so the actual downlink is 12.5 kHz higher than
the column: carrier 3607 is 390.1875 MHz, carrier 3656 is 391.4125 MHz (`tetra_dl_carrier_hz(3, 3607, 3)`).

Observations that shape the design:

1. **No main-carrier extension on any of them** → band and offset are the serving cell's (band 3,
   +12.5 kHz), so all twelve sit on the same 25 kHz raster around 390–391.4 MHz, within 1.3 MHz of
   the serving carrier. Good news for a single RX: a survey is a short walk, and several neighbours
   are inside one 1.152 MS/s capture window (§6.2).
2. **No TETRA network time** in any of the three PDUs. The lab captures do carry it, and there it
   decodes to the recording time to the second — which is the check that the whole layout is right
   (§2.1).
3. Every neighbour has `rsel = 00` (no forward registration, no expedited reselection) and
   `sync = 0` (not synchronised). `rsel` must **not** be used as a filter: it is about network
   procedures for a transmitting MS, not about whether the carrier can be heard.
4. `sync = 0` means a probe cannot assume the neighbour's frame numbering: it has to acquire the
   BSCH and read MN/FN from it, which is what the receiver already does.
5. Two entries share carrier 3656 (cell ids 4 and 5, LAs 130 and 129). Either the network lists a
   secondary carrier of a cell, or one of the entries is a database artefact. It is not a parse
   error: this PDU consumes its bits exactly and every other field is sane. Open question (§9).
6. The 5-bit cell identifier CA is **local to the advertising cell, not a global cell identity**.
   The lab captures prove it: carrier 3622 / LA 17 appears as CA id 4 in one cell's list and as CA
   id 3 in another's. Key the database on (carrier, LA) and, once a probe succeeds, on the identity
   read from the BSCH (MCC/MNC/colour code) — never on the CA id alone.

The two lab captures (`tetra_391387500`, `tetra_391887500`, MCC 214 / MNC 999, our own test
transmitters) broadcast two neighbours per PDU plus network time — useful fixtures because they carry
the elements the real network omits. Together they describe a five-cell mesh (CA ids 1…5, carriers
3622/3660/3676/3680, LAs 12/13/15/17/18), and each cell advertises a different pair:

| capture | payloads | nettime (UTC) | CA id | carrier | LA | BS service | subscriber class |
|---|---|---|---|---|---|---|---|
| 391.3875 | 1 | 23:41:06 | 2 | 3660 (391.5000) | 12 | 0xd75 | 32767 |
| 391.3875 | 1 | 23:41:06 | 3 | 3680 (392.0000) | 13 | 0xd75 | 32767 |
| 391.3875 | 2 | 23:41:08 | 4 | 3622 (390.5500) | 17 | 0xd75 | — |
| 391.3875 | 2 | 23:41:08 | 5 | 3680 (392.0000) | 18 | 0xd75 | — |
| 391.8875 | 1 | 23:41:16 | 2 | 3676 (391.9000) | 15 | 0xd75 | — |
| 391.8875 | 1 | 23:41:16 | 3 | 3622 (390.5500) | 17 | 0xd75 | — |
| 391.8875 | 2 | 23:41:18 | 1 | 3660 (391.5000) | 12 | 0xd75 | 32767 |
| 391.8875 | 2 | 23:41:18 | 2 | 3676 (391.9000) | 15 | 0xd75 | — |

The frequencies in brackets follow the same convention as the table above (band base + carrier x 25 kHz):
with the +12.5 kHz offset the serving cell broadcasts (band 3, offset 3), carrier 3660 is 391.5125 MHz.

Both cells broadcast `resel = 10/20/10/10 dB` — less aggressive than the real cell's 28/16/4/4 — and a
local offset of `+60 min`, so the nettime decodes to 23:41 UTC / 00:41 local, which is when the files
were recorded. Two details for the parser: the same neighbour appears with **different CA ids**
depending on who advertises it (rows 3 and 6: carrier 3622, LA 17, once as CA 4 and once as CA 3),
and one CA id (2 in 391.3875, 2 in 391.8875) can point at **different carriers** — more evidence that
the CA id is a local index, not an identity.

### 2.1 The O-bit: why Table 18.2 alone is not enough

The tables above list *which* elements exist; they do not show the **O-bit**, and that is the trap. The
normative encoding is Annex E.2.1, Table E.15 (p. 1313): after the last type-1 element there is a
1-bit "Optional bit" — `0` = no type-2 elements follow, `1` = type-2 elements follow — and only then
one P-bit per type-2 element (the decoding algorithm is spelled out at p. 1314). Annex E also covers
the nesting: an element that itself contains type-2 sub-elements gets **its own O-bit** ("a conditional
information element may contain type 1 and type 2 sub-elements… there shall be an O-bit indicating
whether the element contains any optional type 2 elements", p. 1315). The "neighbour cell information
for CA" element is exactly that case, so every neighbour starts with an O-bit of its own, before the
ten P-bits of its sub-elements.

That is what the captures show, to the bit: the cell array starts at bit 30 (6 pdisc/pdut + 16
re-select + 2 cell load + 1 O-bit + 1 nettime P-bit + 1 count P-bit + 3 count bits), each cell is
47 bits (22 type-1 + 1 O-bit + 10 P-bits + a 14-bit LA), and all four cells end at bit 218 of the
218-bit payload. Drop the per-cell O-bit and the same parse overruns the payload; drop the PDU O-bit
and the count is read from the wrong bit and the array turns to junk (carrier 455, band 14, LA 1024).
The six lab PDUs end exactly at 212 or 196 bits with the same model.

Corroboration:

* Wireshark's ASN.1 module models the PDU-level O-bit as a CHOICE:
  `D-NWRK-BRDADCAST ::= SEQUENCE { pdu-type, cell-re-select-parameters, cell-service-level,
  optional-elements CHOICE { no-type2 NULL, type2-parameters SEQUENCE { tetra-network-time
  CHOICE{none|…}, number-of-neighbour-cells CHOICE{none|…} } } }`
  (`epan/dissectors/asn1/tetra/tetra.asn`, `D-NWRK-BRDADCAST`). It models only the header — Wireshark
  does not dissect the cell array here — so it confirms the first O-bit and says nothing about the
  per-cell one.
* The independent decoder `venglin/tetra-sniffer` implements both: `_parse_mle` reads one bit before
  the nettime/count choices, and `_parse_neighbour` reads one bit before its ten `_type2()`
  sub-elements (`tetrascan/mac.py`). The payloads in §2 parse identically under that code.
* The decisive check is semantic: the lab captures' 48-bit network time decodes to 2026-11-15
  23:41:06 UTC with a +60 min local offset (§18.5.24) — the moment the files were recorded. A
  mis-aligned parse does not produce a plausible timestamp.

Consequence for the implementation: read Annex E.2.1 before writing the parser, then **parse strictly
and validate** — check that the PDU consumes its bits exactly (allow a few fill bits), and prefer the
reading that reaches the end over any hard-coded offset. Two extra bits is the whole difference
between "the network never sends neighbours" and a 12-cell table.

---

## 3. From carrier numbers to frequencies

`tetra_dl_carrier_hz()` and `tetra_ul_carrier_hz()` already exist and are already used by SYSINFO and
by channel allocations:

* `components/tetra_rx/third_party/osmo-tetra/src/tetra_common.c:39-42` — band base = band × 100 MHz
* `:44-49` — offset table {0, +6.25, −6.25, +12.5} kHz
* `:51-57` — `dl = band*100 MHz + carrier*25 kHz + offset`
* `:60-69` — duplex spacing table [duplex code][band] in kHz, `-1` = reserved
* `:71-89` — `ul = dl − spacing` (or `+` when reverse operation is set)

Call sites: `tetra_umac.c:248-252` (channel allocation, extension or last SYSINFO band/offset) and
`tetra_umac.c:637-638` (SYSINFO). For a neighbour cell the rule is the same as for a channel
allocation: use the neighbour's extension when the PDU has one, otherwise the serving cell's band and
offset — which is exactly Table 18.64 note 1.

What is **not** derivable and must be handled:

* **No absolute level.** The RTL-SDR has no RSSI in dBm; the library reports `level_dbfs`
  (dBFS after the matched filter, `tetra_rx.c:82-95`) and `evm_snr_db`. C1/C2 need dBm to compare
  against a threshold "0". Two options: calibrate a per-dongle dBFS→dBm constant once (against a
  signal generator or a known transmitter), or drop the absolute part and use a relative criterion
  ("serving is X dB below the best candidate"). The second is what the app can do today with no new
  hardware; the calibration constant can be a menu field later.
* **DA / QAM cells** (`SYSINFO-DA`, `BSCH-Q`, 150 kHz channels) are a different numerology and are
  out of scope; such neighbours appear in D-NWRK-BROADCAST-DA, which we can ignore as long as we do
  not parse it as a CA broadcast.
* **Reserved band codes.** `tetra_ul_carrier_hz` returns 0 for reserved duplex/band combinations
  (`tetra_common.c:78-79`); the neighbour table should keep such a cell but mark its UL unknown.

Do we need to scan a band at all? Only as a **fallback**: when there is no SYSINFO yet, when
`neighbour_cell_broadcast` says "not supported", or when every advertised neighbour has been probed
and failed. A full band survey with one RTL-SDR is slow: at 2.4 MS/s a retune sees ~2 MHz of usable
spectrum, so a 10 MHz band is five retunes plus five receiver resets, which is why the broadcast list
is the primary source and the band scan is a last resort with a coarse power test (`g_stat.chan_db`,
`main/radio.c:333`) before any attempt to decode.

---

## 4. A camping algorithm for one receiver

### 4.1 Model

Two pieces of state, both in the app (never inside `tetra_rx`, see §5.1):

1. **cell database** — everything learned about each cell, keyed by (carrier, LA) until a probe
   succeeds and by the BSCH identity (MCC/MNC/colour code) afterwards — not by the 5-bit CA id, which
   is only unique within one advertiser (§2 item 6). Each entry holds:
   frequency, LA, MCC/MNC, load, sync, BS service details, plus our own measurements (last level,
   SNR, C2, probe count, failure count, last seen).
2. **scan state machine** — where the receiver should be next: serving carrier, probe candidate, or
   returning.

States:

```
IDLE ──(trigger)──> PROBE_SELECT ──(tune)──> PROBE_DWELL ──(verdict)──> PROBE_EVAL
  ^                                                                        │
  └──────────────── RETURN <──(tune back)──────────────────────────────────┘
```

`PROBE_DWELL` is left early if (a) the receiver is no longer on the probe frequency (the user or the
call follow moved it), (b) a BSCH + SYSINFO for the probe frequency arrived, or (c) the dwell timed
out.

### 4.2 When to scan

| trigger | rule | why |
|---|---|---|
| periodic | every 5 min while camped and idle | the list changes slowly; a survey is expensive |
| serving poor | serving C2 below SLOW_RESELECT_THRESHOLD for 5 s | the standard's own trigger (§18.3.4.5.5) |
| never received a list | 10 s after camping, then every 30 s | some cells broadcast rarely; `ncb` says whether to expect it |
| new LA | SYSINFO LA changed | a new area means a new neighbour list |
| user | key / console command | field use, and testing |
| **never** while a call runs | `g_tetra_dl.activity_ms` younger than 2 s, or `g_follow.active` | a probe drops the audio and can lose a call set-up |
| **never** in the first 3 s after a retune | settle timer | the receiver needs BSCH and SYSINFO before its measurements mean anything |

### 4.3 Dwell and measurement

Measured cold-start behaviour (same capture, `--max` in samples at 72 kHz):

| signal fed | locked | BSCH ok | SYSINFO |
|---|---|---|---|
| 0.1 s | 1 | 2 | 2 |
| 0.3 s | 1 | 12 | 13 |
| 1.0 s | 1 | 49 | 52 |

That is on an **idle** control channel, where every slot may carry the broadcast: on an unallocated
physical channel the downlink blocks are SCH/HD or BSCH and SCH/HD or BNCH in every frame FN 1…18,
with the AACH in each slot's broadcast block (Table 9.32, §9.5.1b, p. 182). The synthetic two-cell
test in this tree measures the same order of magnitude: after a retune to cell B, lock in 0.17 s and
cell identity in 0.18 s (`test_e2e` output, `components/tetra_rx/host/test_e2e.c:1338-1369`).

A **busy** carrier is the bad case: the broadcast is then confined to the control frame — BSCH at
`FN = 18` with `(MN + TN) mod 4 = 3` (eq. 9.17) and BNCH with `(MN + TN) mod 4 = 1` (eq. 9.16), i.e.
**once per multiframe = 1.02 s**, in different slots. So:

* **PROBE_RSSI_MS = 300**: a cheap "is anything here" test on `g_stat.chan_db` / `level_dbfs`;
  abort early and mark the cell empty rather than spend 2.5 s on noise.
* **PROBE_MAX_MS = 2500**: two multiframes, enough for BSCH + BNCH + SYSINFO on a busy carrier with
  one lost frame. Verdict "usable" requires BSCH CRC ok **and** a SYSINFO whose main carrier matches
  the frequency we tuned to (a guard against colour-code collisions and against landing on a
  different cell's traffic carrier).
* Quality of a successful probe: `evm_snr_db`, `train_ber`, and the `chan[].ok/fail` counters from
  `tetra_rx_get_status()` (`tetra_rx.h:377-430`); the SYSINFO's own `rxlev_access_min` and
  `ms_txpwr_max_cell` then give C2.

Cost per probe: 0.3–2.5 s of the serving carrier's signal, plus the retune itself. The retune path
flushes up to 64 × 16 KB of stale samples (`main/radio.c:500-504`, `READ_BYTES = 16384` =
`main/radio.c:37`), i.e. up to ~0.45 s of queued IQ dropped, and resets the receiver (§5.1).

With 12 neighbours that is ~30 s per full survey. Therefore: **probe a ranked subset**, at most
`SCAN_MAX_PROBES_PER_CYCLE = 4`, nearest-in-frequency first (cheap retunes, and the neighbours we are
most likely to hear), and spread the rest over later cycles.

### 4.4 Ranking, hysteresis and the decision to move

Per candidate, after a successful probe:

```
c2_db = rssi_dbfs + K                      // K: dBFS -> dBm calibration, 0 for relative mode
        - rxlev_access_min_dbm              // neighbour's, else serving cell's
        - max(0, ms_txpwr_max_dbm - p_ms_max_dbm)
```

`rxlev_access_min` is encoded as −125 dBm + 5 dB per step (Table 21.65); `ms_txpwr_max` as
15 dBm + 5 dB per step, `000` reserved (§18.5.13, Table 18.57). `p_ms_max` is the handheld's own
maximum — for a receive-only app it is a constant, and the whole term collapses.

Decision (a deliberate simplification of §18.3.4.5.5 that a passive listener can actually evaluate):

```
move if ALL of:
  candidate.c2_db > serving.c2_db + slow_reselect_hysteresis_db      (4 dB in our capture)
  candidate.c2_db > fast_reselect_threshold_db                       (16 dB, optional in relative mode)
  the condition held for >= 5 s                                       (>= 2 surveys)
  candidate passed 2 consecutive probes                               (corruption guard, cf. follow.c)
  now - last_cell_change >= 15 s                                      (standard floor)
  candidate is allowed: same MCC/MNC, not air-encrypted, BSD_VOICE set
```

and the reverse (return) rule:

```
revert if ANY of:
  no SYSINFO from the new cell within 5 s of camping
  new cell's SYSINFO says a different MCC/MNC, or air encryption on, or no voice
  serving C2 lost for 5 s and the previous cell still measures usable
```

The previous cell is kept as `prev_hz` and is **not** subject to the 15 s floor when reverting after
a failed camp: a wrong move must be undone immediately, not after a timer.

Why the standard's numbers and not invented ones: they are the operator's own tuning (the cell
broadcasts them in every D-NWRK-BROADCAST), they already include hysteresis on both sides, and they
prevent the classic ping-pong of "A is 1 dB better than B, B is 1 dB better than A" — 4 dB of
hysteresis plus a 5 s window plus a 15 s floor cannot oscillate.

### 4.5 Interaction with call following

Precedence, from the loudest requirement to the quietest:

1. **A call announcement wins.** `follow.c` reacts to a D-SETUP within one UI frame; a scan is a
   background chore. Implementation: poll order in the UI loop is `follow_poll_app()` **then**
   `scan_poll_app()` (`main/main.c:184-201`); the follow retunes via `app_set_freq()` (which cancels
   the follow, `main/main.c:231-235`), and the scan notices that `cur_hz != probe_hz` and aborts the
   probe. No coupling, same rule the follow itself uses against manual tuning (`follow.c:53-58`).
2. **No scanning while a call is being heard** on the tuned carrier: `g_tetra_dl.activity_ms`
   (`main/app.h:113`) is refreshed by traffic (`main/decoder.c:533`). A probe would blank the audio.
3. **On `FOLLOW_RETURN`** the receiver goes back to `home_hz`, which the follow took from
   `g_tetra_dl.main_hz` (`follow.c:83`) — i.e. the serving cell's main carrier, which is where the
   scan wants to be anyway. The scan's settle timer restarts.
4. **After a camp change**, `g_tetra_dl.main_hz` is refreshed by the new cell's SYSINFO
   (`main/decoder.c:502`), so a later follow uses the new cell as home automatically — no extra
   plumbing, provided the scan's cell change goes through `app_set_freq()` and not around it.
5. A **traffic carrier** a call announces is not a camping candidate: it is a carrier of the same
   cell, and camping there means losing the control channel. Keep it out of the database (or mark it
   "traffic, not a main carrier").

### 4.6 Pseudocode (the shape `main/scan.c` should have)

```c
typedef enum { SCAN_IDLE, SCAN_PROBE_SELECT, SCAN_PROBE_DWELL, SCAN_RETURN } scan_state_t;

typedef struct {
    bool     enabled, tetra, follow_active, call_active;
    uint32_t cur_hz, serving_hz;
    int64_t  now_us;
    bool     probe_ok;            /* BSCH+SYSINFO for probe_hz seen */
    float    level_dbfs, snr_db;
    /* the candidate's SYSINFO, when probe_ok */
    uint16_t mcc, mnc, la; uint8_t air_enc, voice; uint16_t rxlev_min, txpwr_max;
} scan_in_t;

typedef enum { SCAN_NONE = 0, SCAN_TUNE, SCAN_HOME } scan_action_t;

scan_action_t scan_poll(scan_state_t* s, const scan_in_t* in, uint32_t* out_hz);
```

One call per UI frame, no locks, no allocation, no ESP headers — the same contract as `follow.h:1-8`,
so `tests/test_scan.c` can drive it with synthetic inputs and a fake clock.

---

## 5. File-level changes

### 5.1 The reset trap (read this before writing code)

```c
/* main/radio.c:476-505 */ if (hard) { esp_rtl_sdr_retune_hz(...); ...; }
/* main/radio.c:506    */ if (hard || m != cur_mode) dsp_set_mode(m);
/* main/radio.c:173-205 */ static void dsp_set_mode(...) { ...; dec_reset(mode); }
/* main/decoder.c:657-671 */ void dec_reset(...) { tetra_rx_reset(tetra); memset(&tetra_st,0,...); log_clear(); ... }
/* components/tetra_rx/src/tetra_rx.c:39-48 */ tetra_rx_reset() { modem_reset; cell_valid=0; time_valid=0; memset(&st,0); umac_reset; }
```

Any frequency change in TETRA mode is `hard` (`hard |= off != 0`, `main/radio.c:480`), so **every
probe wipes**: burst sync, `cell_valid`, `sysinfo_valid`, the slot/encryption state, the app's
`tetra_st`, and the event log. Anything that must survive a probe — the neighbour list, the serving
cell's identity, the measurement history — lives in the app next to `follow_state`
(`main/main.c:84-86`), or `tetra_rx_reset` must be split into "demodulator reset" and "database
reset". The first is cheaper and matches how call following was built.

### 5.2 Library (`components/tetra_rx`)

| file | change |
|---|---|
| `include/tetra_rx.h` | new `tetra_rx_neighbour_t` (≈28 B) and `tetra_rx_ev_nwrk_t`; `TETRA_RX_EV_NWRK`; `#define TETRA_RX_NEIGHBOURS_MAX 7` (the count field is 3 bits, so a PDU carries at most 7); optionally `TETRA_RX_FLAG_NWRK_EVENTS` — implemented as `TETRA_RX_EV_NEIGHBOURS` (always on, no flag) with `tetra_rx_get_neighbours()` |
| `src/tetra_umac.c` | in `case TETRA_RX_PD_MLE:` (`:346-351`) call the new `tetra_mle_nwrk_parse()` for `pdu_type == 2`, and handle `pdu_type == 7` + PDU type extension 0/1 (DA / REMOVE) by name only; the parser fills the event and `rx->st.nwrk` |
| `src/tetra_nwrk.c` (new, ~200 lines) | the bit parser: resel parameters, network time, count, neighbour elements with P-bits, exact-consumption check, per-cell `dl_freq_hz` via `tetra_dl_carrier_hz()` with the serving band/offset as defaults (`rx->last_sid`, valid since `tetra_umac.c:622-628`) |
| `src/tetra_ctx.h` | a `nwrk` member in `struct tetra_rx` for the status copy (the event union already has room for an unused-until-now member) |
| `host/print_events.c` | print the new event, one line per neighbour, keeping the raw `sdu[...]` line for diagnosis |
| `host/tetra_gen.c` | replace the random payload at `:548-556` with a real encoder driven by new `tetra_gen_cfg_t` fields (a neighbour array, a nettime flag) — required for an end-to-end test |
| `host/test_unit.c` | parser fixtures: the nine real payloads (§2) plus synthetic edge cases |
| `host/test_e2e.c` | a second carrier in the synthetic signal, and checks that the decoded list matches the generator's configuration |

`tetra_rx_emit()` is already generic (`components/tetra_rx/src/tetra_rx.c:101-114`), so no plumbing
there. The event is delivered synchronously from `tetra_rx_process_*`, same as everything else.

### 5.3 Application (`main/`)

| file | change |
|---|---|
| `main/cells.h` / `main/cells.c` (new) | the cell database: merge a decoded PDU, expire entries not seen for N minutes, rank, compute C2, apply REMOVE. Plain C, host-testable |
| `main/scan.h` / `main/scan.c` (new) | the state machine of §4.6, plain C, host-testable (`tests/test_scan.c`, built by hand like `tests/test_follow.c:2`) |
| `main/decoder.c` | handle `TETRA_RX_EV_NWRK` → `cells_merge()`; stop discarding the NWRK PDU (`:424-427`); publish `g_cell` (serving cell + counts) for the UI; do **not** clear the database in `dec_reset()` (`:657-671`) |
| `main/radio.c` | nothing required. Optional: software tuning (see §6.2) |
| `main/main.c` | `scan_poll_app()` right after `follow_poll_app()` (`:184-201`); a menu item + NVS key next to `tfol` (`:125`, `:148`); a key (`Fn+R`) to force a survey |
| `main/app.h` | `volatile bool tetra_roam;`, `MENU_TETRA_ROAM` after `MENU_TETRA_FOLLOW` (`:331`), `extern cell_db_t g_cells;`, `g_cell` snapshot for the UI, `app_cell_next/prev()` for browsing |
| `main/ui.c` | a `ROAM`/`SCN` marker next to the existing `FLW` (`:538`), and a cell list screen reusing the message-list layout (F5) |
| `main/console.c` | `#CELLS` (the database, one line per cell), `#SCAN now|off`, and extend `#FOLLOW` (`:118-122`) with the scan state — the console already exposes exactly this kind of state |
| `main/CMakeLists.txt` | `cells.c`, `scan.c` |
| `tests/test_cells.c`, `tests/test_scan.c` | host tests |

### 5.4 Memory and CPU

| item | cost | source |
|---|---|---|
| receiver state today | **35 296 B**, one allocation, none later | `make bench`, `sizeof(struct tetra_rx)` |
| event growth | +~200 B (7 neighbours × 28 B) in the same single allocation | derived |
| cell database | 32 entries × 24 B ≈ **768 B** `.bss` | derived |
| scan state | < 100 B | derived |
| parser CPU | a 220-bit parse, integer only — far below one channel decode | `make bench`: channel decoding + PDU parsing alone is 8.0 µs/burst, ≈41 ns/sample overall (≈3 ms of CPU per second of signal, ≈340× realtime) |
| scan cost | 0.3–2.5 s of serving signal per probe, plus a receiver reset | §4.3 |

No dynamic allocation after init, no new task, no new stack. The scan runs in the UI task, inside
the existing per-frame budget.

---

## 6. Risks and how to keep them small

### 6.1 Risk register

1. **Bit layout (§2.1).** Resolved by Annex E.2.1 (the O-bit), but the residual risk is a network
   that encodes the cell array differently (a vendor that omits the per-cell O-bit, or sends the DA
   variant). Mitigation: strict parser with an exact-consumption check, both readings attempted, nine
   real payloads as fixtures in `test_unit`, and a `--dump-nwrk` mode in `tetra_rx_file` so a new
   capture can be checked in seconds.
2. **No dBm.** C2 in relative mode; the absolute thresholds stay unused until a calibration constant
   exists. Do not pretend dBFS is dBm in the UI.
3. **State loss on every retune (§5.1).** Database in the app; a unit test that runs
   `dec_reset`-equivalent churn against `cells_*` and checks the list survives.
4. **Encrypted cells.** `TETRA_RX_BSD_AIR_ENCRYPTION` in SYSINFO (`tetra_rx.h:124`) and the per-call
   `e2e_encryption` flag already distinguish them. Camping on an encrypted cell is not useless
   (signalling still tells you who talks) but it should rank below a clear cell of similar quality.
5. **A busy carrier looks empty in 300 ms.** The two-multiframe dwell is the fix; do not shorten it
   to "make scanning fast".
6. **`rsel = 00` everywhere (our capture).** Do not filter on it, or the database will be empty.
7. **A wrong neighbour entry can drag the receiver off a good cell.** The 5 s window, two consecutive
   probes, and the immediate revert rule are the guards; plus `SSI = 0xFFFFFF` broadcasts are not
   authenticated, so a corrupted PDU is always possible (this is the same reasoning as
   `follow.c:27-29`).
8. **Multi-operator airspace.** Filter by MCC/MNC (the capture has MCC 214 MNC 30 next to our own
   MNC 999 test cells); never camp on a foreign network unless the user asks for it.
9. **UX.** The tuned frequency jumps during a survey. Show it (a `SCN` marker and the probe
   frequency), mute the audio while probing, and never scan while the squelch is open on a call.
10. **Time.** 12 neighbours × 2.5 s = 30 s per full survey; that is why the design probes a ranked
    subset and spreads the rest.

### 6.2 Optional: measure neighbours without retuning

Stage 1 decimates 1.152 MS/s by 8 to a 144 kHz IF, designed to keep ±28 kHz clean at 60 dB
(`main/radio.c:125`, `s1_narrow`), and the TETRA channel filter then takes ±19 kHz of that
(`main/radio.c:135`) before the ×2 decimation to the 72 kHz the demodulator wants
(`main/radio.c:330-343`). TETRA carriers are 25 kHz apart, so a neighbour at ±25 kHz is inside stage 1
— just inside its ±28 kHz edge — but outside the channel filter. An NCO between stage 1 and
`cfir_run(&f_72k, …)` would let the receiver measure the immediate neighbours (±1 carrier) **without a
hardware retune**: no PLL settle, no `dec_reset`, no lost serving state. The catch is that at ±25 kHz
the stage-1 response is near its edge, so a few dB of extra attenuation have to be calibrated out, and
±2 carriers does not work at all. Worth ~1 engineer-day and it removes the worst part of the probe
cost, but it is an optimisation: the design works without it.

---

## 7. Test strategy

1. **Parser unit tests** (`host/test_unit.c`): the nine real payloads from §2 with their expected
   tables (12 cells from three PDUs, eight neighbour entries from six lab PDUs), plus synthetic cases:
   no network time, count = 0, extension present, all optionals present, truncated payload, and a
   payload with a wrong pdisc/pdut.
2. **Database unit tests** (`tests/test_cells.c`): merge three PDUs → 12 cells; the same cell in two
   PDUs does not duplicate; a REMOVE drops it; expiry; ranking order.
3. **State-machine unit tests** (`tests/test_scan.c`): the `follow.c` pattern — a fake clock and
   scripted inputs. Cases: no scan during a call; abort on a follow tune; two probes required;
   5 s window; 15 s floor; revert after a camp that yields no SYSINFO.
4. **Generator support** (`host/tetra_gen.c`): encode a real D-NWRK-BROADCAST, including the
   per-neighbour O-bit, from a configured neighbour array. Without this there is no end-to-end test.
5. **End-to-end** (`host/test_e2e.c`): two carriers in one synthetic signal (cell A and cell B,
   the existing cell-A→cell-B retune test at `:1338-1369` is the template), with a neighbour list
   that names B; the scan must find B, camp on it, and report B's SYSINFO identity.
6. **Real captures**: `testdata/tetra_391262500_ppm-49_72k.cs16` (12 neighbours, no nettime), and
   `tetra_391387500_…` / `tetra_391887500_…` (nettime, two neighbours per PDU). A new capture of a
   second real cell is needed to test an actual switch.
7. **Regression**: "no ping-pong" — a 10-minute capture with two cells at similar level must produce
   ≤1 cell change. And the existing suite must stay green: `make -C components/tetra_rx/host test`,
   `make riscv` (warning-free with `-Werror -Wdouble-promotion -Wshadow`), and the app build.

---

## 8. Effort

| work item | days |
|---|---|
| D-NWRK-BROADCAST parser + event API + `print_events` + 9 fixtures | 2.0 |
| `cells.c` database + `scan.c` state machine + host tests | 3.0 |
| App plumbing: decoder integration, NVS setting, menu, UI marker, console commands | 1.5 |
| C2/ranking with the ETSI timers (relative mode) | 1.5 |
| Interaction with `follow.c` (poll order, abort, home update) | 1.0 |
| `tetra_gen` neighbour-list encoder + two-carrier e2e test | 2.0 |
| Real-capture validation and field tuning of dwell/thresholds | 1.5 |
| Docs, console help, warning-free `riscv` build, CI | 0.5 |
| **total** | **13.0** |

Optional: NCO soft tuning (§6.2) +1.0 d; dBm calibration +1.0 d; DA/QAM neighbours out of scope.

---

## 9. Open questions

1. Does any network omit the per-cell O-bit, or otherwise deviate from Annex E.2.1? Everything we have
   follows it exactly, but the only way to know for a new operator is to parse with the
   exact-consumption check and watch for a payload that does not reach its end.
2. Why do CA ids 4 and 5 both claim carrier 3656 with different LAs (§2 item 5)? A secondary carrier
   of one cell, or a network database artefact — the parse itself is exact.
3. Do the three MNC-30 payloads cycle one 12-cell list, or are they three independent lists (e.g.
   three cells sharing the MCCH)? Ids 1…12 with no repeats argue for one list; `sharing_mode = 0`
   (continuous) argues against MCCH sharing.
4. Is D-NWRK-BROADCAST also sent on common SCCHs? The standard allows the broadcast on the common
   control channels, but the captured cell has `sccch = 0`, so this is untested here.
5. How often does a real network repeat the list? Ours: every 6 frames. Nothing in the standard
   bounds it, hence the timeouts in §4.2.
6. Absolute level calibration of the RTL-SDR in this handheld (needed only for the absolute
   C1/C2 thresholds).

---

## Appendix A — the bit layout as validated on the captures

```
D-NWRK-BROADCAST:
  pdisc            3   101
  pdu type         3   010
  cell re-select  16   4 x 4-bit, 2 dB steps
  cell load CA     2
  type-2 present   1   <-- O-bit, Annex E.2.1 Table E.15; see 2.1
  if present:
    nettime P      1
    nettime       48   if P
    count P        1
    count          3   if P
    count x neighbour cell information:
      cell id           5
      reselection types 2
      synchronised      1
      cell load CA      2
      main carrier     12
      type-2 present    1   <-- O-bit, Annex E.2.1 p.1315; see 2.1
      if present:
        ext P 1, ext 10
        mcc P 1, mcc 10
        mnc P 1, mnc 14
        la  P 1, la  14
        max MS power P 1, 3
        min RX level P 1, 4
        subscriber class P 1, 16
        BS service details P 1, 12
        timeshare/security P 1, 5
        TDMA frame offset P 1, 6
```

Validated by consuming the payload to its end: the three PDUs of the real cell end at bit 218 of the
218 payload bits, and the six lab PDUs end exactly at 196 or 212 bits. Without the O-bits the same
payloads either overrun the end or produce junk cells (carrier 455, band 14, LA 1024, §2.1).

## Appendix B — reproducing the measurements

```
cd components/tetra_rx/host && make
./build/tetra_rx_file --format cs16 ../../../testdata/tetra_391262500_ppm-49_72k.cs16
./build/tetra_rx_file --format cs16 --max 7200 ../../../testdata/tetra_391262500_ppm-49_72k.cs16
./build/test_e2e        # cell A -> cell B retune timings
./build/bench           # CPU cost and sizeof(struct tetra_rx)
```

The D-NWRK-BROADCAST payloads themselves are printed by `print_events.c` as `sdu[N]=<hex>`, four
bits per hex digit, MSB first (`host/print_events.c:30-43`).

## Appendix C — references

* ETSI EN 300 392-2 V3.8.1 (2016-08), Terrestrial Trunked Radio (TETRA); Voice plus Data (V+D);
  Part 2: Air Interface (AI):
  <https://www.etsi.org/deliver/etsi_en/300300_300399/30039202/03.08.01_60/en_30039202v030801p.pdf>
  * §9.5.2 BCCH/CLCH mapping, p. 182
  * §18.3.4.4 ranking, p. 455; §18.3.4.5.5 radio improvable, p. 458; §18.3.4.5.6 radio usable, p. 458
  * §18.3.6.5 neighbour cell enquiry (U-PREPARE), p. 515
  * §18.4.1.4.1 D-NWRK-BROADCAST, Table 18.2, p. 519; §18.4.1.4.1a -DA, Table 18.3, p. 520;
    §18.4.1.4.1b EXTENSION, p. 522; §18.4.1.4.1c REMOVE, Table 18.5, p. 523
  * §18.4.2.1 D-MLE-SYNC, Table 18.17, p. 530
  * §18.5.1 cell reselection types, Table 18.22, p. 537; §18.5.3b cell load CA, Table 18.35, p. 540;
    §18.5.4 cell re-select parameters, Table 18.38, p. 541; §18.5.9-18.5.15, p. 545-547;
    §18.5.16 neighbour cell broadcast, Table 18.61, p. 548; §18.5.17 neighbour cell information for
    CA, Table 18.64, p. 549; §18.5.18 synchronised, Table 18.68, p. 551; §18.5.20 PDU type,
    Table 18.85, p. 557; §18.5.20a PDU type extension, Table 18.86, p. 557; §18.5.24 TETRA network
    time, Table 18.100, p. 562
  * §21.4.4.1 SYSINFO, Table 21.65, p. 697
  * §23.6.2 acquiring cell synchronisation, p. 957; §23.7.1.1 C1, p. 969; §23.7.1.2 C2, p. 970;
    §23.7.4 monitoring, p. 987
  * Annex E.2.1 MLE PDU encoding rules — Table E.15 (O-bit and P-bits), p. 1313; decoding algorithm
    and element/sub-element rules, p. 1314-1315
* Wireshark TETRA ASN.1 module (the source the dissector is generated from),
  `D-NWRK-BRDADCAST` with its `optional-elements` CHOICE:
  <https://gitlab.com/wireshark/wireshark/-/blob/master/epan/dissectors/asn1/tetra/tetra.asn>
* tetra-sniffer (independent Python implementation, same nesting):
  <https://github.com/venglin/tetra-sniffer>, `tetrascan/mac.py` (`_type2`, `_parse_mle`,
  `_parse_neighbour`)
* osmo-tetra (vendored here), `third_party/osmo-tetra/src/tetra_common.c` for the frequency maths,
  `tetra_mac_pdu.c` for the SYSINFO field widths
