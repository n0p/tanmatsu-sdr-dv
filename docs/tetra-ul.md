# TETRA uplink reception — design note

**Goal.** Receive the TETRA TMO uplink (MS → BS) and decode clear speech, so that the receiver
is not limited to what the base station transmits.

**Status.** Phase 1 is implemented as the standalone component `components/tetra_ul` and wired into
the application: Fn+U switches the TETRA chain to the uplink receiver and the panel shows the burst
type, training sequence, block CRC and the channel-decoded blocks. The component's `README.md`
states exactly what works, what the tests cover and what it costs: matched filter, per-burst
acquisition on the uplink training sequences, π/4-DQPSK demodulation, uplink burst split, and
channel decoding of SCH/HU (CB), SCH/F and full-slot TCH/S (NUB `n`), SCH/HD (NUB `p`). Still
missing: half-slot speech (EN 300 395-2 clause 5.6) and MAC-U/CMCE. Full-slot TCH/S is converted
to two 137-bit codec frames and handed to `components/tetra_codec`, the same optional ETSI decoder
the downlink uses. This
note is the analysis the component was built from; §5 is the plan it was *not* built with — the
uplink receiver had to stay standalone so that it cannot disturb the downlink one, so the code
lives in its own component instead of being threaded into `tetra_rx`. Written against commit
`22d8eae` ("CI: build for the Tanmatsu only") plus the uncommitted working-tree changes; all
`file:line` references are to that tree.

**Verdict in one paragraph.** The uplink is *not* "the downlink with another training sequence".
Everything that makes the current receiver work — the 255-symbol slot grid, the `q` training
sequence that straddles two slots, the AACH that says whether a slot carries traffic, the BSCH
that gives the frame number and the cell identity — exists only on the downlink. What the uplink
has instead is a 231-symbol burst starting 17 symbols into the slot, one 22-symbol training
sequence, no broadcast block and no frame counter, and each MS arrives with its own timing. The
channel coding of a full-slot speech burst is *identical* to the downlink (`EN 300 392-2`
clause 8.3.1.3.6 defines the bkn1/bkn2 mapping of the 432 type-4 bits without any direction
qualifier, and both directions take them from the same `EN 300 395-2` clause 5.5), which is the
one piece of good news: `tetra_tch_full_slot()` can be reused as it stands. Most of the new work
sits in two places — a per-burst re-acquisition/demodulation path in the modem, and the *half-slot*
speech coding (`EN 300 395-2` clause 5.6) that a transmitting MS uses whenever it steals a half slot
for signalling, a path the current code explicitly does not have (`src/tetra_tch.c:136-147`) — plus
the uplink MAC/CMCE parsing and the app-level "locked means a BSCH" rule (§4, §1.10).
Estimated effort: **28.5 engineer-days** (range 25–35), see §5.7.

---

## 1. What in the current receiver assumes a downlink

The receiver is a *continuous-carrier* design: it locks a free-running symbol clock and a
255-symbol slot grid to a signal that never stops transmitting, and it identifies a slot's content
from a broadcast block that precedes every burst. Both assumptions are false on the uplink.

### 1.1 Slot grid, burst position, training sequences

`slot_measure()` is the heart of burst synchronisation (`src/tetra_modem.c:208-245`). Its single
hypothesis is "symbol 0 of a slot is at ring position `S`", and it tests that hypothesis with
five correlations (`src/tetra_modem.c:213-217`):

| correlator | position | length | what it is |
|---|---|---|---|
| `ref_q` | `S-5` | 11 | training sequence 3 (`q11..q22`), tail of the *previous* slot |
| `ref_q` | `S+250` | 11 | training sequence 3 (`q1..q10`), head of the *next* slot |
| `ref_n` / `ref_p` | `S+122` | 11 | normal training sequence 1 / 2 of the burst |
| `ref_y` | `S+107` | 19 | synchronisation training sequence (first half) |

Those positions *are* the downlink burst layout of `EN 300 392-2` Table 9.4 (normal continuous
downlink burst, `d = 0`, 255 symbols: `q11..q22` at BN 1-12 and `q1..q10` at BN 501-510, BBK at
BN 221-234 / 257-272, `n`/`p` at BN 235-256) — the same layout the vendored builder produces
(`third_party/osmo-tetra/src/phy/tetra_burst.c:232-267`).

On the uplink (`EN 300 392-2` Table 9.2, Table 9.5, Table 9.3):

* the normal uplink burst (NUB) is **231 symbols** with burst delay **d = 17**, so its 22-symbol
  training sequence sits at symbol **127**, not 122;
* there is **no `q`** anywhere: training sequence 3 is defined as "a supplementary training
  sequence spread over two consecutive downlink bursts" (`EN 300 392-2` §9.4.4.3.2, clause
  text after Table 9.13);
* there is **no synchronisation burst** and therefore no `y`;
* the control uplink burst (CB) is **103 symbols**, also `d = 17` in subslot 1 but `d = 144.5`
  in subslot 2 — a *half-symbol* offset (`EN 300 392-2` Table 9.2), and its extended training
  sequence `x` (30 bits, §9.4.4.3.3) sits at symbol 61 (or 188.5).

So `slot_measure()` finds nothing at all on a pure uplink, and if it did, it would be looking five
symbols away from where the uplink training sequence is (symbol 122 vs 127).

### 1.2 Lock and unlock criteria are "this is a downlink" tests

The state machine (`src/tetra_modem.c:32-39`, `:389-428`) needs three consecutive slots above
`TM_TH_CONFIRM` before it declares lock (`TM_CONFIRM_SLOTS 3`), and it *drops* the lock after
`TM_BAD_SLOTS 8` bad slots. Then comes the decisive line (`src/tetra_modem.c:447-452`):

```c
/* A continuous downlink carries at least the BSCH once per multiframe.
 * Training sequences without any decodable block are not a TMO
 * downlink (noise, DMO, uplink, another system): give up the lock. */
```

— after `TM_IDLE_SLOTS 288` slots (four multiframes) without a single CRC-16 pass, the receiver
unlocks. An uplink carrier cannot satisfy that: it carries no BSCH ever, and if only one MS is
talking it is silent in three of four slots. An "uplink lock" therefore needs its own criteria
(§5.3), and the existing ones must not be applied.

### 1.3 Timing recovery is a closed loop on a continuous signal

`sample()` runs a 41-tap RRC matched filter at 4 samples/symbol and a cubic-interpolating strobe
(`src/tetra_modem.c:526-631`). The strobe position `tau` comes from a square-law timing tone in
`|y|²` with an IIR constant of `TM_TIMING_BETA 0.002` per sample (`src/tetra_modem.c:29`,
`:579-596`), i.e. a time constant of ~500 samples ≈ 125 symbols, and a loop gain of
`TM_TIMING_GAIN 0.05` per symbol (`:625`). This works because the downlink transmits *all four
slots of every frame forever* — the timing tone is always there.

Each MS has its own timebase (it derives it from the downlink plus its own clock, and its bursts
arrive with its own propagation delay and its own timing tolerance: "If the MS determines that the
timing difference exceeds 125/9 µs, it shall adjust its timebase in steps of not greater than
125/9 µs", `EN 300 392-2` §7.8 b), i.e. ±0.25 symbol; its carrier is within ±100 Hz of the BS,
§7.8 a)). So on the uplink the "one symbol clock for the whole signal" premise is false. Bursts
must be re-aligned one at a time (§5.3.2).

### 1.4 AACH: the only source of "this slot is traffic"

`rx_bbk()` (`src/tetra_lmac.c:124-149`) decodes the 30-bit broadcast block of every downlink
burst, and `tetra_umac_aach()` (`src/tetra_umac.c:167-235`) turns it into
`rx->cur.is_traffic`, `blk1_stolen`, `blk2_stolen` and the per-timeslot usage table `tn_use[4]`.
`rx->cur.is_traffic` is then the *whole* decision "TCH/S vs SCH/HD vs SCH/F" in
`tp_sap_udata_ind()` (`src/tetra_lmac.c:181-231`).

The uplink burst has no broadcast block: `EN 300 392-2` §9.4.4.2.0 introduces the broadcast block
as one of the three blocks of the *downlink* bursts and then says "The normal uplink bursts
contains two independent blocks, called Block 1 (BKN1) and Block 2 (BKN2)". Consequently an
uplink receiver must decide traffic-vs-signalling by *trying* the two decoders (§5.4.1) or by
carrying the decision over from the downlink's AACH (§4.5).

### 1.5 No AACH, no BSCH ⇒ no TDMA time

`rx->time` is advanced one slot per downlink slot, and only while `time_valid`
(`src/tetra_lmac.c:265-271`); `time_valid` is set by the BSCH (`tetra_umac_bsch()`,
`src/tetra_umac.c:68-121`) or restored by the flywheel after a short loss
(`src/tetra_modem.c:406-418`). Everything downstream keys on it:

* `tetra_lmac.c:171-172` — "everything else needs the scrambling code and the frame number":
  `if (!rx->cell_valid || !rx->time_valid) return;`
* `src/tetra_umac.c:699` — `struct tetra_fragslot *fs = &rx->frag[(rx->time.tn - 1) & 3];`
  fragments are reassembled per timeslot;
* `src/tetra_umac.c:740` — the same, at slot end;
* the app uses `ev->time.tn` to choose which slot goes to the speaker (`main/decoder.c:521`,
  `:539`).

On the uplink there is no BSCH (`EN 300 392-2` §9.2.3.2: the BCCH is "a uni-directional channel
for common reception by all MSs", and the synchronisation burst that carries the BSCH exists only
as a downlink burst, Table 9.2), so `fn`, `mn` and even an absolute `tn` are unknowable. The best
a stand-alone uplink receiver can produce is "one of four slot phases" counted from its own first
burst.

### 1.6 The burst splitter is downlink-only, on purpose

`tetra_burst_rx_cb()` (`third_party/osmo-tetra/src/phy/tetra_burst.c:349-390`) turns a 510-bit
downlink burst into BBK/SB1/block1/block2 at fixed downlink offsets, and the last case says it
plainly (`:383-385`):

```c
case TETRA_TRAIN_NORM_3:
case TETRA_TRAIN_EXT:
        /* uplink training sequences, should not be encountered, ignore */
```

The enum exists (`.../phy/tetra_burst.h:26-32`) and even the tail bits are documented as
"uplink only, unused by the downlink builders below" (`tetra_burst.c:76`), so nothing but the
case bodies is missing — but nothing in the current call path can produce an uplink burst in the
first place.

### 1.7 Scrambling needs the cell identity, which only the BSCH provides

`tetra_lmac_set_cell()` builds the scrambling sequence from MCC/MNC/colour code
(`src/tetra_lmac.c:50-60`, `third_party/osmo-tetra/src/lower_mac/tetra_scramb.c:87-99`), and it
is called from the BSCH handler only. The uplink uses *the same* extended colour code
(`EN 300 392-2` §8.2.5.2), so no new scrambling maths is needed — but a receiver that parks on
the uplink needs the identity to be *preset*, because it can no longer learn it there.

### 1.8 The MAC layer has no direction

`tetra_umac_block()` (`src/tetra_umac.c:697-735`) dispatches on the 2-bit MAC PDU type with no
notion of direction:

| type | downlink meaning (implemented) | uplink meaning (missing) |
|---|---|---|
| `00` | MAC-RESOURCE → `rx_resource()` (`:398-503`) | MAC-DATA — different header (`EN 300 392-2` Table 21.46) |
| `01` | MAC-FRAG / MAC-END (`:504-577`) | same PDUs, different address/length rules (`Table 21.48`, `21.50`) |
| `10` | MAC-BROADCAST (`:661-696`) | not used on uplink |
| `11` | MAC-D-BLCK (`:598-617`) or MAC-U-SIGNAL on STCH (`:587-595`) | MAC-U-BLCK (`Table 21.52`) or MAC-U-SIGNAL on STCH |

`rx_suppl()` even hardcodes the STCH interpretation as MAC-U-SIGNAL (`src/tetra_umac.c:587-595`),
which is correct on the downlink (only U-plane signalling uses STCH there) but wrong on the
uplink, where the STCH carries MAC-DATA for C-plane signalling (`EN 300 392-2` Table 21.46,
last paragraph: "This MAC-DATA PDU shall also be used for C-plane signalling using the STCH on
the uplink").

### 1.10 The app equates "locked" with "a cell broadcast was decoded"

One more downlink assumption sits above the library. `main/decoder.c:485-490`:

```c
case TETRA_RX_EV_SYNC:
        /* The burst search also locks onto noise for a moment now and then, so a lock only
         * counts (and its loss is only reported) once a cell broadcast was decoded with it. */
        if (!e->u.sync.locked && tetra_cell) log_event("signal lost");
        tetra_cell = false;
        break;
```

so `tetra_cell` can only become true again through a BSCH (`:491-497`). An uplink receiver
produces no BSCH, therefore: no `tetra_cell`, no MCC/MNC in the log, no `rec_note_plmn()` for the
recording directory (`:545`), and the "signal lost" line can never fire. Any uplink mode has to
change this app-level definition of "locked" (§5.6), independently of what the library reports.

### 1.11 Summary

| # | downlink assumption | where | uplink reality |
|---|---|---|---|
| 1 | 255-symbol slot, symbol 0 = slot start | `tetra_modem.c:26` (ctx), `:205-217` | NUB 231 sym at d=17; CB 103 sym at d=17 / 144.5 |
| 2 | `q` straddles slot boundaries | `tetra_modem.c:213-214, 239-241` | no `q` on uplink |
| 3 | `n`/`p` at symbol 122 | `tetra_modem.c:215-216` | at symbol 127 (NUB), `x` at 61/188.5 (CB) |
| 4 | `y` sync burst at symbol 107 | `tetra_modem.c:217` | no SB on uplink |
| 5 | lock = 3 good slots; unlock after 288 slots without CRC-16 | `tetra_modem.c:32-39, 389-428, 447-460` | intermittent bursts, never a BSCH |
| 6 | one symbol clock for the whole signal | `tetra_modem.c:579-627` | per-MS timing, per-burst re-alignment |
| 7 | 510 soft bits, `BBK`+2×216 | `tetra_modem.c:328-335` | 462 bits (NUB) or 206 bits (CB), no BBK |
| 8 | AACH decides traffic/stolen | `tetra_lmac.c:124-149, 181-221` | no AACH |
| 9 | burst split at downlink offsets | `tetra_burst.c:349-390` | different offsets; TS case ignored (`:383-385`) |
| 10 | `time` from BSCH + flywheel | `tetra_umac.c:68-121`, `tetra_modem.c:406-418` | no frame/multiframe number |
| 11 | fragments keyed by `time.tn` | `tetra_umac.c:699, 740` | no TN |
| 12 | cell identity from BSCH | `tetra_lmac.c:50-60` | must be preset |
| 13 | gate `cell_valid && time_valid` | `tetra_lmac.c:171-172` | `time_valid` never true |
| 14 | stolen half slot → BFI, soft bits only | `tetra_tch.c:136-147` | that half slot is the *normal* case for uplink speech |
| 15 | MAC dispatch has no direction | `tetra_umac.c:697-735` | type `00` = MAC-DATA, `11`/0 = MAC-U-BLCK |
| 16 | app: "locked" only counts after a BSCH (`tetra_cell`) | `main/decoder.c:485-490` | never true on an uplink |

---

## 2. What an uplink burst is

### 2.1 Physical channel and duplex

A TETRA physical channel is a pair of carriers plus a timeslot: "A physical channel is defined by
a pair of radio carrier frequencies (downlink and uplink) and a TN. There shall be 4 physical
channels per pair of radio frequencies." (`EN 300 392-2` §9.4.1). The uplink carrier of a cell is
`downlink ∓ duplex spacing`, spacing index in SYSINFO (`tetra_rx_ev_sysinfo_t.duplex_spacing`,
`include/tetra_rx.h:96`) and the table in `third_party/osmo-tetra/src/tetra_common.c:59-88`
(TS 100 392-15 Table 2; `reverse_operation` flips the sign). Typical spacing in the 380–400 MHz
bands is 10 MHz.

The app already knows this: it stores `g_tetra_dl.ul_freq_hz` from SYSINFO
(`main/decoder.c:503`, `main/app.h:110`) and Fn+U retunes there with the comment "The decoder
itself is downlink-only, so on the uplink there is nothing to hear yet"
(`main/main.c:201-223`).

### 2.2 Frame structure and the two-slot offset

* TDMA frame = 4 timeslots, 170/3 ms ≈ 56.67 ms; 18 frames = one multiframe (1.02 s); 60
  multiframes = hyperframe (61.2 s) (`EN 300 392-2` §9.3.2-9.3.8).
* **The uplink frame is delayed by exactly two timeslots** (`EN 300 392-2` §9.3.9), which is why
  "the ACCESS-ASSIGN PDU in a downlink slot conveys access rights to the corresponding uplink
  slot, which is two slots later" (§23.5.1.4.2 note).
* A subslot is 85/12 ms ≈ 7.08 ms = 127.5 symbols (`EN 300 392-2` §9.3.5); an uplink slot has two
  of them, and a CB may be sent in either.
* An MS transmits only the slot(s) it was allocated — one, or up to four for a multi-slot
  terminal ("In the case of multi-slot transmission, up to four low bit rate traffic channels
  shall be multiplexed", §8.3.1.3.1).
* Frame 18 carries no traffic in either direction: "Traffic mode applies only to frames 1 to 17.
  Both MS and BS are in signalling mode on frame 18" (§19.4.4 note, page 589). Expect a speech gap
  of one frame (56.7 ms) every 18 frames; the app already has a jitter/spurt rule that tolerates
  it (`main/decoder.c:347-348`).

### 2.3 Normal uplink burst (NUB), π/4-DQPSK

`EN 300 392-2` Table 9.5, 462 modulation bits = 231 symbols, π/4-DQPSK (2 bits/symbol):

| bits BN | symbols | length | field |
|---|---|---|---|
| 1–4 | SN1–SN2 | 4 | tail bits `t1..t4` |
| 5–220 | | 216 | block 1 (`bkn1`) |
| 221–242 | SN111–SN121 | 22 | normal training sequence `n` or `p` |
| 243–458 | | 216 | block 2 (`bkn2`) |
| 459–462 | SN230–SN231 | 4 | tail bits |

with `d = 17`: the first symbol is 17 symbol periods after the slot start, leaving 7 symbols of
guard at the end of the 255-symbol slot (`EN 300 392-2` §9.4.3.4, Table 9.2). The tail bits are
`(t1..t4) = (1,1,0,0)` for every π/4-DQPSK burst (§9.4.4.3.5, eq. 9.12), which is a free
sanity check in the demodulator.

**The training sequence is a 1-bit type flag** and it means the same in both directions — §9.4.4.3.2
says the first two sequences "shall be used on the π/4-DQPSK normal uplink and downlink bursts"
and "the type of training sequence shall be used as a flag indicating the presence of one or two
logical channels on the blocks 1 and 2 of the burst" (Table 9.13):

| TS | meaning |
|---|---|
| `n` (NTS1, §9.4.4.3.2 eq. 9.4) | one logical channel on the burst: TCH, or SCH/F |
| `p` (NTS2, eq. 9.5) | two logical channels: STCH+TCH, STCH+STCH, SCH/HD+SCH/HD, SCH/HD+BNCH |

That is a free hint for the receiver: `n` ⇒ "try SCH/F, else TCH/S"; `p` ⇒ "block 1 is SCH/HD
coded (STCH), block 2 is either half-slot speech or a second signalling block".

### 2.4 Control uplink burst (CB)

`EN 300 392-2` Table 9.3, 206 bits = 103 symbols:

| bits BN | length | field |
|---|---|---|
| 1–4 | 4 | tail |
| 5–88 | 84 | `cb(1..84)` |
| 89–118 | 30 | extended training sequence `x` (§9.4.4.3.3, eq. 9.9) |
| 119–202 | 84 | `cb(85..168)` |
| 203–206 | 4 | tail |

`d = 17` (subslot 1) or `d = 144.5` (subslot 2). The CB carries SCH/HU — 92 information bits,
which is enough for a MAC-ACCESS PDU with an SSI address and 56–62 bits of TM-SDU, explicitly
including "CMCE U-SETUP ... within a π/4-DQPSK subslot" (`EN 300 392-2` Table 21.42, NOTE 4).
This is the channel on which a scanning receiver can watch MSs *initiate* calls, and on which it
sees MM location updates from every MS in range.

### 2.5 What the receiver can know without a downlink

| quantity | available on uplink? | how |
|---|---|---|
| cell scrambling code | no | must be preset from an earlier downlink lock |
| frame / multiframe number | no | not transmitted |
| which of the 4 TNs | only relative | count slot phases from the first burst |
| slot type (traffic / signalling) | yes | training-sequence flag + trial decode (§5.4.1) |
| transmitting subscriber (SSI) | **yes**, better than downlink | source address of MAC-DATA/MAC-ACCESS |
| call identity / usage marker | not directly | only from the downlink AACH or a previous MAC-RESOURCE |
| encryption state | yes | `encrypted flag` of the uplink MAC PDU |

The last two rows are the reason a pure-uplink receiver is a *supplement*, not a replacement:
it can hear the talker but cannot associate the burst with a call unless it carries the AACH
information over from a prior downlink lock.

### 2.6 Level, SNR and what an RTL-SDR can do

Power classes (`EN 300 392-2` Table 6.1/6.2): BS 28–46 dBm per carrier (44 dBm = 25 W is common);
MS 27.5–45 dBm, i.e. class 3 = 3 W (35 dBm) or class 4 = 1 W (30 dBm) for a handportable, and
adaptive power control down to 15 dBm in 5 dB steps (Table 6.3). Receiver reference sensitivity,
π/4-DQPSK: BS −115 dBm static / −106 dBm dynamic, MS −112 dBm static / −103 dBm dynamic
(§6.6.2.4, §6.6.2.2; the dynamic figures are also quoted in §4.10).

The asymmetry that matters for a listener: the BS transmits 44 dBm into a sector antenna with
~15 dBi gain and diversity reception; the MS transmits 30–35 dBm into a 0 dBi whip. At the same
distance, the uplink is therefore 15–25 dB weaker at a third-party receiver than the downlink,
and it is radiated from a different place (the MS, not the site). Practical consequence: a
scanner that hears a cell's downlink at 10–20 km will hear its mobiles at a few hundred metres to
a few kilometres, and mostly the ones nearby.

RTL-SDR feasibility, with numbers:

* The app runs the dongle at 1.152 MS/s, 8 bit, LO parked 288 kHz below the channel, then
  /8 → 144 kHz → /2 → 72 kHz (`README.md:322-326`, `main/radio.c:330-341`). That is the right
  front end for uplink too; the ±8 kHz carrier search limit (`TM_FREQ_MAX`,
  `src/tetra_modem.c:41`) applies unchanged, so **ppm calibration is mandatory** — at 400 MHz a
  bare crystal (±20–50 ppm) is ±8–20 kHz, i.e. at or beyond the limit. The app has the setting
  (`main/radio.c:441-486`).
* 8-bit quantisation gives ≈ 6.02·8 + 1.76 ≈ 50 dB SNR over fs/2. Spread over the 576 kHz the
  dongle delivers, that is ≈ 50 + 15 = 65 dB below full scale inside an 18 kHz channel. With full
  scale at roughly −30 dBm at the antenna (typical for an R820T2 at high gain) the 8-bit noise
  floor in-channel is therefore ≈ −95 dBm — 30 dB above the thermal floor of a 5 dB noise figure
  (−126 dBm). So the dongle, not the demodulator, sets the sensitivity: expect clean bursts from
  about −90 dBm at the antenna (±5 dB), marginal ones down to −95 dBm, and note that the figure
  degrades further if a strong local signal forces the gain down. The demodulator itself is not
  the limit: it decodes 8-bit input down to 1 LSB rms
  (`components/tetra_rx/README.md:121`) and reaches a message error rate of 2·10⁻³ at 6 dB Eb/N0
  (`:116-117`).
* The modulation needs no equaliser for a static channel, but a moving MS in a city gives
  Rayleigh fading with deep nulls at 400 MHz; the component has no equaliser and no fading model
  (`README.md:163`), so expect dropouts while a MS is moving. This is the same limitation the
  downlink has, but it bites harder because a burst lasts only 12.8 ms.

---

## 3. Channel coding: uplink versus downlink

### 3.1 TCH/S, full slot: identical, reusable

`EN 300 392-2` clause 8.3.1.3.6 defines the mapping of the 432 type-4 bits of `EN 300 395-2`
clause 5.5.3 into `bkn1`/`bkn2` and says nothing about direction; `EN 300 395-2` clause 5 has no
uplink/downlink subclauses at all (only "full slot" vs "half slot with frame stealing"). The
parameters in the existing decoder (`src/tetra_tch.c:28-33`) match the standard:

| quantity | value | source |
|---|---|---|
| class 0 | 2 × 51 = 102 bits, unprotected | `EN 300 395-2` §5.5.1 |
| class 1 | 2 × 56 = 112 bits, rate 8/12 (= 2/3) | §5.5.2.1 |
| class 2 | 2 × 30 = 60 bits + 8 parity + 4 tail, rate 8/18 | §5.5.1, §5.5.2.2 |
| parity | G(X) = 1 + X³ + X⁷ over the 60 class-2 bits, 7 bits + 1 overall parity | §5.5.1 eq. 50 |
| interleaver | (432, 103), 24 × 18 matrix transpose, C4(i·24+j) = C3(j·18+i) | §5.5.3 eq. 52 |
| bits per slot | 432 type-4 = 2 × 137-bit speech frames | §5.5.1 |

The existing implementation (matrix de-interleave at `src/tetra_tch.c:99-103`, de-puncture and one
Viterbi run over 184 encoder inputs at `:108-113`, parity check at `:115-122`) is therefore
**correct for the uplink as it stands** — it only needs the 432 descrambled soft bits of an
uplink burst handed to it. No interleaving across frames, no interleaving over N blocks (that
exists only for the data channels TCH/4.8 and TCH/2.4, §8.2.4.2).

### 3.2 TCH/S with frame stealing: **different**, and not implemented

This is the part that matters, because on the uplink it is the way an MS sends signalling during a
call — and a transmitting MS has something to signal far more often than a BS does (TX demand,
TX ceased, SDS, short data).

`EN 300 392-2` §8.3.1.3.6, NOTE:

> It is considered that the MS is not stealing from a full slot speech channel but the MAC first
> informs the speech channel encoder which discards the type-1 bits of speech frame A and then
> uses half slot speech channel encoding for the type-1 bits of speech frame B.

so the uplink slot looks like:

| block | content | coding |
|---|---|---|
| `bkn1` | STCH (C-plane or U-plane signalling) | SCH/HD: 124 info + 16 CRC + 4 tail, RCPC 2/3, (216,101) interleaver |
| `bkn2` | **one** speech frame, half-slot coding | 216 type-3 bits, `EN 300 395-2` §5.6 |

and `EN 300 392-2` §8.3.1.3.7 fixes the mapping: `bkn2(k) = b5(k)`, k = 1..216, scrambled with the
cell sequence, "The MAC does not use block-1 for half slot speech transmission".

The half-slot coding differs from the full-slot coding in **every** parameter
(`EN 300 395-2` §5.6.1-5.6.3):

| quantity | full slot (§5.5) | half slot (§5.6) |
|---|---|---|
| speech frames | 2 (A and B) | 1 |
| type-1 bits | 137 × 2, A/B interleaved | 137 |
| class 0 | 2 × 51 = 102 | **51** |
| class 1 | 2 × 56 = 112 @ 8/12 | **56 @ 8/12** |
| class 2 | 2 × 30 = 60 | **30** |
| parity | 8 bits, G = 1 + X³ + X⁷ (+ overall parity) | **4 bits, G = 1 + X + X⁴** |
| tail | 4 | 4 |
| type-2 bits | 286 | **145** |
| RCPC | 8/12 then 8/18 | 8/12 then **8/17** |
| punctures | P = {1,2,4} period 6; {1,2,3,4,5,7,8,10,11} period 12 | **{1,2,4} period 6; {1,2,3,4,5,7,8,10,11,13,14,16,17,19,20,22,23} period 24** |
| type-3 bits | 432 | **216** |
| interleaver | (432, 103) | **(216, 101)** — the STCH/`SCH-HD` interleaver |
| bit order | Table 5 (A/B pairs) | **Table 6** (single frame, 51/56/30 positions) |

The current code does not implement any of this: `tetra_tch_half_slot()`
(`src/tetra_tch.c:136-147`) exists only to mark the remaining half of a *downlink* stolen slot as
a bad frame —

```c
/* First half slot stolen. The single speech frame in the second half slot
 * uses a different (shorter) coding that could not be verified; it is
 * reported as a bad frame, the soft bits are passed on. */
```

and the README records the same (`components/tetra_rx/README.md:151-155`). On the downlink that
is defensible (a BS stealing a block keeps the *other* block in full-slot coding, so only the
stolen half is lost). On the uplink, this exact path is where half of every signalling-bearing
speech slot's audio lives — a uplink receiver that does not implement §5.6 loses one of the two
speech frames whenever the MS sends anything, which for a PTT call is at every over.

**Everything else needed is already present**: the (216,101) de-interleaver is the same call as
for SCH/HD (`block_deinterleave(216, 101, ...)`, used at `src/tetra_lmac.c:76-77` with
`blk_hd = {216, 144, 124, 101}`, `:40`), the Viterbi decoder is the same rate-1/3 mother code
(`tetra_viterbi_tch()`), and de-puncturing is table-driven. What is new is the 145-bit type-2
layout (Table 6), the 17-coefficient puncture table with period 24, the 4-bit CRC, and the
137-entry reordering table from type-2 order to codec order.

### 3.3 SCH/HU and SCH/F on the uplink

| logical channel | burst | type-1 | CRC | type-2 | type-3 | interleaver | source |
|---|---|---|---|---|---|---|---|
| SCH/HU | CB (103 sym) | 92 | 16 | 112 | 168 | (168, 13) | §8.3.1.4.3 |
| SCH/F | NUB, TS = n | 268 | 16 | 288 | 432 | (432, 103) | §8.3.1.4.5 |
| SCH/HD (STCH) | NUB block 1, TS = p | 124 | 16 | 144 | 216 | (216, 101) | §8.3.1.4.1 |

The existing `struct tetra_blk_param {type345, type2, type1, a}` and `decode_cch()`
(`src/tetra_lmac.c:32-42`, `:72-85`) are fully generic over exactly these four numbers, so SCH/HU
is **one new table entry** plus a burst splitter:

```c
static const struct tetra_blk_param blk_hu = { 168, 112, 92, 13 };
```

and the scrambler sequence is already 432 bits long (`rx->scr_cell[432]`,
`src/tetra_ctx.h:109`), enough for a 168-bit block. `EN 300 392-2` §8.3.1.4.3 confirms the whole
chain (92 type-1 → (108,92) block code → 112 type-2 → RCPC 2/3 → 168 type-3 → (168,13) → 168
type-4, `cb(k) = b5(k)`), and tlm-solutions implements it exactly this way, with `a = 13` and a
CRC over 108 bits (`include/l2/lower_mac.hpp:282-298`).

### 3.4 What the component has, what it lacks

*Written before `components/tetra_ul` existed, so "today" and the `file:` column refer to
`tetra_rx`. The uplink component now has its own copies of the primitives it needs (CRC-16,
scrambler, interleaver, RCPC depuncturing, Viterbi, SCH/HU and TCH/S decoding) and `tetra_rx`
was left untouched; see `components/tetra_ul/README.md` for the current state.*

| piece | state today | file |
|---|---|---|
| π/4-DQPSK differential demod, RRC, soft bits | downlink layout only | `src/tetra_modem.c:294-360` |
| SCH/HU channel decoding | **missing** (one table entry) | `src/tetra_lmac.c:40-42` |
| SCH/F, SCH/HD, BSCH decoding | present, direction-agnostic | `src/tetra_lmac.c:72-85` |
| full-slot TCH/S | present, direction-agnostic | `src/tetra_tch.c:92-134` |
| half-slot TCH/S | **missing** (`bfi=1`, soft bits only) | `src/tetra_tch.c:136-147` |
| scrambler | present, cell-based | `third_party/.../tetra_scramb.c:87-99` |
| CRC-16 / RCPC / interleaver primitives | present | `third_party/.../lower_mac/` |
| uplink MAC PDUs | **missing** (§4) | `src/tetra_umac.c:697-735` |
| uplink CMCE/MM parsing | **missing** (§4.6) | `src/tetra_cmce.c:255-472` |

### 3.5 Prior art

Checked on 2026-11-26; all of these are downlink-first and none is a drop-in.

* **osmo-tetra** (the component's ancestor, `master` @ `59fb603`, see
  `components/tetra_rx/third_party/osmo-tetra/NOTICE`): downlink only. The vendored burst parser
  drops the uplink training sequences with the comment quoted in §1.6
  (<https://gitea.osmocom.org/tetra/osmo-tetra>), and the NOTICE lists the demodulator itself as
  "not vendored". As of 2026-11-26 no uplink demodulator or uplink MAC path is published in the
  project.
* **tlm-solutions/tetra-decoder** (<https://github.com/tlm-solutions/tetra-decoder>, `master` @
  2026-11-04): recognises three uplink burst types (`ControlUplinkBurst`, `NormalUplinkBurst`,
  `NormalUplinkBurstSplit`, `include/burst_type.hpp:16-18`) and slices them at exactly the offsets
  this note derived — CB block 1 at `frame[4]`, CB block 2 at `frame[118]`, NUB block 1 at
  `frame[4]`, NUB block 2 at `frame[242]` (`include/l2/lower_mac.hpp:282-300, 330`) — but it has no
  TCH/S decode on the uplink at all: the NUB is forced to SCH/F ("this can either be a SCH_H or a
  TCH, depending on the uplink usage marker, but the uplink and downlink processing are seperated.
  We assume a SCH_H here", `:307-309`) and the raw descrambled bits are handed on as
  `kTrafficChannel` with `crc_ok = true` (`:322-326`). It also states "We do not have any time
  handling for uplink processing" (`:58`). Useful as an independent confirmation of the burst
  offsets, not as a speech decoder.
* **sp5wwp/libtetra** (<https://github.com/sp5wwp/libtetra>, `main` @ `6fc088c`, 2026-11-19): the
  only implementation found that does the whole job — `TETRA_UPLINK_DETECT` and
  `TETRA_UPLINK_DECODE` build options (`README.md:338, 362`), control and normal uplink bursts
  with SCH/HU, SCH/F and STCH and a U-plane/C-plane/encryption-reporting decode
  (`README.md:14-16`), per-burst re-acquisition ("re-acquires at each burst, so TMO uplink and
  DMO recordings work too", `README.md:384`), and the same "preset the cell, then resync" flow
  this note proposes: "To listen to the uplink of a cell, synchronise to its downlink first, or
  call `tetra_tmo_set_uplink_cell()`, then tune to `cell->ul_freq_hz` and call `tetra_tmo_resync()`.
  Uplink events have `ev->uplink` set" (`README.md:104-106`). It is the best cross-check for this
  design — and its existence is evidence that the approach is sound — but it is a whole separate
  library (its own demodulator, its own state machine, 32-bit-MCU oriented, ~24 KB flash for the
  core receiver per `README.md:332`), not a patch we can apply.

---

## 4. MAC-U and the signalling needed to find and follow an uplink

### 4.1 PDU typing on the uplink

`EN 300 392-2` Table 21.38/21.39/21.40. The first two bits are the same field as on the downlink
but mean different PDUs:

| type | uplink PDU | where used |
|---|---|---|
| `00` | MAC-DATA | SCH/F, STCH (C-plane), SCH-P8/F, QAM |
| `01` | MAC-FRAG (`p[2]=0`) / MAC-END (`p[2]=1`) | continuation / last fragment |
| `10` | — (broadcast is downlink only) | — |
| `11` + subtype `0` | MAC-U-BLCK | SCH/F |
| `11` (+ STCH) | MAC-U-SIGNAL | STCH (U-plane signalling) |

and for a **half slot** (Table 21.40) the first bit alone decides: `0` = MAC-ACCESS, `1` =
MAC-END-HU.

Header sizes and limits (`EN 300 392-2` §21.4.2/21.4.3, Tables 21.42-21.54):

| PDU | header | max TM-SDU | notes |
|---|---|---|---|
| MAC-ACCESS | 16 / 22 / 30 / 36 bits | 56–76 bits on SCH/HU | address = event label or SSI/USSI/SMI, optional length indication |
| MAC-END-HU | 7 bits | 85 bits on SCH/HU (Table 21.45) | ends a random-access PDU sequence |
| MAC-DATA | **37 bits** (SSI/USSI/SMI) or 23 (event label) | 231 / 245 bits on SCH/F, 87 / 101 on STCH | 2 type + fill + enc + 2 addr type + 24 addr + 1 LI/CR + 6 LI |
| MAC-FRAG (uplink) | — | 264 bits on SCH/F (Table 21.49) | fragments over two half slots only on STCH |
| MAC-END (uplink) | — | 258 bits on SCH/F, 114 on STCH (Table 21.51) | last fragment |
| MAC-U-BLCK | **19 bits** | 249 bits on SCH/F (Table 21.54) | event label, reservation requirement |
| MAC-U-SIGNAL | 3 bits | 121 bits on STCH | U-plane signalling, "only be sent on STCH" (Table 21.38 note) |

Two consequences for the design:

1. **The MAC-ACCESS/MAC-END-HU pair is a complete, self-contained random-access message.** It
   carries the MS's SSI (or USSI/SMI/event label) and up to 56–76 bits of LLC/MLE payload — enough
   for MM location updating and, per NOTE 4 of Table 21.42, for a U-SETUP. So a receiver parked
   on the uplink control channel can list the MSs in the cell and their call attempts without
   any help from the downlink.
2. **The STCH tells you whether block 2 is speech.** MAC-DATA's length indication has two escape
   values (`Table 21.47`): `111110` = "Second half slot stolen on STCH" (for subsequent C-plane
   or U-plane signalling) and `111111` = "Start of fragmentation on STCH" — the prose below the
   table spells out that in both cases the second half slot carries signalling (a MAC-END
   fragment, further MAC-DATA, or MAC-U-SIGNAL). If neither value is set and no other PDU
   follows in block 1, block 2 of that slot is the half-slot speech frame of §3.2. That turns
   "is block 2 speech?" into a deterministic decision instead of a guess.

### 4.2 Usage markers: from the downlink, not from the uplink

There is no usage marker on the uplink. The **uplink usage marker lives in the downlink AACH**
(`EN 300 392-2` Table 21.82, 6 bits, header `112`, field 2):

* value `000000` = unallocated (UMx),
* any other value = a traffic usage marker UMt, assigned by the MAC-RESOURCE that allocated the
  channel (`EN 300 392-2` §23.5.5: "A traffic usage marker is a 6-bit MAC label ... assigned in the
  MAC-RESOURCE PDU which allocated the channel"),
* in frame 18 the same field moves to field 1 (Table 21.83).

So "which uplink slot is carrying a call, and which call" is a *downlink* fact. Two ways to use
it:

* **with a prior downlink lock** (recommended, §5.1): remember `tn_use[4]` from the AACH, then
  retune to the uplink. The app already has the machinery (`src/tetra_umac.c:167-235`,
  `tn_use[4]` at `src/tetra_ctx.h:133-136`) but it does not survive a retune, because
  `tetra_rx_reset()` clears it.
* **without one**: rely on the training-sequence flag and trial decoding (§5.4.1). The receiver
  then knows "this slot is traffic" but not "which call", and `usage_marker` in the traffic event
  must be reported as unknown.

`tetra_rx_ev_traffic_t.usage_marker` is documented as "traffic usage marker from the AACH (4..63)"
(`include/tetra_rx.h:311`) and the app uses it for the log line and the encryption lookup
(`main/decoder.c:517-534`, `tetra_usage()` at `:561`). On the uplink it must be 0/unknown.

### 4.3 Addressing: the uplink gives the talker's SSI

On the downlink, MAC-RESOURCE addresses the *called* party. On the uplink, MAC-DATA and
MAC-ACCESS carry the *source* address (SSI, USSI, SMI or event label, `EN 300 392-2` Table 21.46).
For a monitoring receiver this is a genuine gain: the downlink tells you who is being called, the
uplink tells you who is talking, without waiting for a CMCE PDU.

### 4.4 What can be reused above the MAC

| layer | reuse | caveat |
|---|---|---|
| LLC (`third_party/.../tetra_llc_pdu.c`) | yes, direction-agnostic | — |
| MLE (`tetra_mle_pdu.c`) | yes | the uplink carries MLE only in MM/CMCE payloads and in the random-access path |
| MM (`tetra_mm_pdu.c`) | yes | the interesting uplink PDUs (MM-LOCATION-UPDATE-DEMAND) are addressed by the MAC, not by MM |
| CMCE (`src/tetra_cmce.c`) | **numbers, not layouts** | see below |
| fragment reassembly (`src/tetra_umac.c:361-397`) | logic yes, keying no | keyed by `time.tn`; uplink has no TN |

CMCE is the one trap. `EN 300 392-2` §14.8.28: "The PDU type information element shall have
separate definitions in the uplink and downlink directions as defined in table 14.66". The
numbers mostly coincide (00000 D-ALERT / U-ALERT, 00111 D-SETUP / **U-SETUP**, 01001 D-TX CEASED
/ U-TX CEASED, 01111 D-SDS-DATA / U-SDS-DATA) but several do not — `01010` is D-TX CONTINUE on
the downlink and **U-TX DEMAND** on the uplink, `00001`/`00011`/`01011`-`01101` are Reserved
uplink. And U-SETUP's element layout is not D-SETUP's (a "transmitting party" instead of a
"calling party", plus the request-to-transmit element). `tetra_cmce.c:255-472` switches on the
raw number and applies downlink layouts, so an uplink PDU would be silently mis-parsed (or
`parse_ok = 0`) rather than crash. A direction parameter plus ~7 uplink layouts is needed.

### 4.5 Fragmentation

Uplink SDUs larger than one block use MAC-FRAG/MAC-END with a "fragmentation flag" and a
reservation requirement (`Table 21.48`/`21.50`), and — on STCH only — can span the two half slots
(`EN 300 392-2` §21.4.2.3: "It shall only be possible to fragment SDUs over the two halves of a
full slot on the STCH"). The existing reassembly buffer is 4096 bits per timeslot
(`TETRA_RX_MAX_SDU_BITS`, `include/tetra_rx.h:27`; `struct tetra_fragslot` at `src/tetra_ctx.h:91-97`),
which is enough, but it must be keyed by
something other than `tn` on the uplink: `(slot phase, address)` is the natural key, with
`TETRA_N203` ageing as today.

---

## 5. Implementation plan

### 5.1 Architecture decision

A TETRA receiver has one tuner, and downlink and uplink are 10 MHz apart. The app's front end
covers ±576 kHz at 1.152 MS/s (`README.md:322-326`), so **downlink and uplink cannot be received
at the same time** — a second dongle would be needed, and the driver/board bring-up does not
support one. The design is therefore:

> **Uplink mode**: one carrier, one receiver, no downlink. The cell identity (MCC/MNC/colour
> code) and, optionally, the per-slot usage markers are carried over from the last downlink lock;
> everything else is discovered from the uplink itself.

Rationale: the only thing that cannot be discovered on the uplink is the scrambling code, and
that is a 30-bit constant per cell. Everything else (slot type, talker, speech) is in the bursts.

Consequences:

* the existing Fn+U key becomes the mode switch, not a "listen to noise" key
  (`main/main.c:201-223`);
* the user flow is: lock the downlink (learn cell + UL frequency) → Fn+U → hear the mobiles;
* if the receiver is switched on while already on an uplink carrier, it has no scrambling code and
  must say so (or take it from a config/`TETRA_RX_FLAG_UPLINK` parameter set by the app from the
  last known cell).

Rejected alternative: time-multiplexing DL/UL (e.g. 1 s / 3 s). It costs a re-lock (3 slots,
170 ms) and the AACH bookkeeping at every switch, and it breaks the speech stream anyway; not
worth the complexity.

**Not the plan that was followed.** The reasoning above still holds (one tuner, DL 10 MHz away,
cell identity carried over from the last downlink lock), and `tetra_ul_set_cell()` is exactly
that hand-over. But the code went into a standalone component, `components/tetra_ul`, rather
than into `tetra_rx`: the requirement was that the uplink receiver must not be able to disturb
the downlink one. The API items below that talk about `tetra_rx_*` are therefore history; the
component's own header is the contract.

### 5.2 Public API changes

| change | why |
|---|---|
| `TETRA_RX_FLAG_UPLINK (1u << 5)` in `include/tetra_rx.h:371-375` | select the uplink demodulator/slot machine |
| `tetra_rx_set_cell(rx, mcc, mnc, cc)` | preset the scrambling code without a BSCH (today only `tetra_lmac_set_cell()`, internal, `src/tetra_lmac.c:50-60`) |
| `tetra_rx_ev_traffic_t`: `uint8_t uplink; uint8_t slot;` | `time.tn` is meaningless on the uplink but the app needs a slot number for `voice_gate()` (`main/decoder.c:521,539`) |
| `tetra_rx_ev_signal_t.sig`: reuse for "uplink burst found, no cell" | mirrors libtetra's `TETRA_SIG_TMO_UPLINK` |
| `tetra_rx_chan_t`: `TETRA_RX_CH_SCH_HU` before `COUNT` | statistics for the CB |
| `tetra_rx_status_t.time_valid` stays 0 in uplink mode; `st.locked` means "slot grid of at least one MS tracked" | nothing in `main/*.c` reads `time.fn`/`time_valid` today, so only the log/UI wording changes |

All of these are additive; the app is built from the same tree, so no ABI concern.

### 5.3 Modem (`src/tetra_modem.c`, `src/tetra_ctx.h`)

**5.3.1 Reuse the differential ring for 4-sample/symbol history.** The modem keeps
`dr[1024]`, `di[1024]`, `dm[1024]` of *differential symbols* — 12 KB of `struct tetra_modem`
(`src/tetra_ctx.h:24, 50`), written once per symbol in `symbol()` (`src/tetra_modem.c:485-493`),
i.e. four slots of history, which is what `slot_measure()` needs to see the `q` tail of the
previous slot. In uplink mode the same 12 KB are better spent on 1024 *complex matched-filter
samples at 4 samples/symbol* — exactly one slot — because a burst has to be re-strobed at its own
timing and the differential is then computed on demand over the burst window only. State size
stays flat (12 KB → 8 KB), which matters because the decoder state is allocated from internal RAM
when it fits and falls back to PSRAM otherwise (`main/decoder.c:132-137`), and PSRAM is slower for
per-sample data.

**5.3.2 Per-burst acquisition.** For each of four slot phases keep `{absolute_sample,
fractional_offset, last_seen, quality}` (≈ 40 bytes). Procedure:

1. *Search* (per phase, ±1 symbol around the prediction, and blind per-symbol until the first
   burst): differential-correlate the 22-bit `n` and `p` sequences at symbol offset 127 of the
   candidate slot, plus the tail bits `1100` at each end (§9.4.4.3.5, eq. 9.12) as a sanity
   check. Cost is the same order as the existing `slot_measure()` (`src/tetra_modem.c:208-245`),
   i.e. ~60 complex MACs per hypothesis.
2. *Refine*: evaluate the correlation at the four 4-sps strobe phases (μ = 0, 0.25, 0.5, 0.75
   through the existing cubic in `src/tetra_modem.c:602-607`) and keep the best; that bounds the
   residual timing error to ±1/8 symbol (≤ 0.2 dB with a 0.35 RRC) without a second interpolator.
3. *Demodulate*: 231 symbols at that phase, differential detect, soft bits with the *existing*
   scaling logic (`src/tetra_modem.c:317-335`), but with the amplitude/noise estimate restricted
   to the burst (17..248), not the whole slot.
4. *CB*: two candidate positions, symbol 17 (subslot 1) and symbol 144.5 (subslot 2, i.e. strobe
   phase + 0.5 symbol) — the latter is exactly what step 2's phase search provides.
5. *Carrier*: estimate the rotation from the training sequence correlation (as today,
   `src/tetra_modem.c:386`) and keep a smoothed per-carrier value with the same ±8 kHz limit;
   `TM_FREQ_MAX` (`:41`) is unchanged. No carrier loop: each burst is independent, and a MS's
   carrier error is stable to a few Hz over one over.

**5.3.3 Slot state machine.** Replace the "3 good slots ⇒ lock, 8 bad ⇒ unlock, 288 idle ⇒
unlock" rules (`src/tetra_modem.c:389-428, 447-460`) by, in uplink mode: "lock" = at least one
slot phase with a burst in the last 4 frames; "unlock" = nothing for 144 slots (8 frames); no
BSCH/CRC requirement. Emit `TETRA_RX_EV_SYNC` with `locked` transitions only (the app shows the
lock indicator).

**5.3.4 What stays untouched.** The NCO/DC block, the RRC, the 4-sps front end and the
`sample()` loop run in both modes; only the strobe source and the burst dispatch differ.

### 5.4 Lower MAC (`src/tetra_lmac.c`)

**5.4.1 Burst splitter and slot-type decision.** New `tetra_lmac_ul_slot(rx, soft462_or_206,
type, nbits)`:

```
if (type == NORM_1)            /* n: one logical channel */
        try SCH/F (blk_f, CRC-16)  -> if ok: signalling block, done
        else try TCH/S full slot   -> if parity+tail ok: traffic
        else                        -> nothing (or a second TCH/S attempt next burst)
if (type == NORM_2)            /* p: two logical channels */
        decode block 1 as SCH/HD (blk_hd, CRC-16)
        if ok:
                parse the MAC-DATA/U-SIGNAL header
                if LI == 111110/111111  -> block 2 is signalling: decode as SCH/HD too
                else                    -> block 2 is half-slot TCH/S: decode (5.5)
        else: drop the slot (do not guess block 2)
if (type == EXT / CB)          /* x: control uplink */
        decode 168-bit block as SCH/HU (blk_hu, CRC-16) -> MAC-ACCESS / MAC-END-HU
```

The `n`-case ordering matters: SCH/F is protected by CRC-16, TCH/S only by 8 parity + 4 tail
bits, so trying SCH/F first minimises false traffic. A random 432-bit block passes the TCH/S
check with p ≈ 2⁻¹²; at 70 bursts/s that is one bogus frame per minute, so require **two
consecutive** good frames in the same slot phase before treating it as traffic (and drop after
two failures) — p ≈ 2⁻²⁴ per attempt pair, i.e. one event per ~3 days of continuous full-rate
traffic.

Note the AACH-free case needs `rx->cur.is_traffic` to be *derived*, not read; the existing field
can keep its meaning ("traffic, usage marker unknown") so `tp_sap_udata_ind()`'s callers do not
change.

**5.4.2 New offsets.** No change to the vendored `tetra_burst.c` is needed (and none should be
made — it is third-party code with provenance in `NOTICE`): the uplink splitter is ~40 lines in
`src/tetra_lmac.c`, indexed directly.

**5.4.3 Scrambling.** `decode_cch()` already takes the sequence as a parameter
(`src/tetra_lmac.c:72-75`); the uplink passes `rx->scr_cell` exactly like the traffic path does
(`:217, :228`). No new code.

### 5.5 Half-slot TCH/S (`src/tetra_tch.c`)

New `tetra_tch_half_slot_decode(rx, soft216)`:

1. de-interleave (216, 101) — same primitive as SCH/HD;
2. take `type-3 = [51 class0 | 56 class1 | 30 class2 | 4 parity | 4 tail]` (145 type-2 bits);
3. de-puncture with the 17/24 table of `EN 300 395-2` §5.6.2.1, Viterbi with the existing
   `tetra_viterbi_tch()` (same mother code polynomials);
4. check the 4-bit CRC `G(X) = 1 + X + X⁴` over the 30 class-2 bits and the 4 tail bits;
5. reorder the 137 type-1 bits to codec order with **Table 6** (`EN 300 395-2`, "in case of frame
   stealing") — a new 137-entry table; `tetra_acelp_type2_to_codec()` in
   `third_party/.../tch_reordering.c` implements the *full-slot* Table 5 order and cannot be
   reused for this.

Emit it as the existing event with `stolen[0] = 1`, `bfi[0] = 1`, `frame[1]` = decoded,
`bfi[1] = !crc_ok`, `n_frames = 2` — the app then conceals frame A and plays frame B
(`main/decoder.c:546-552`), which is exactly the intended semantics.

Risk: the 4-bit CRC gives a 1/16 false-accept on garbage, but this path is only entered after a
SCH/HD block **passed its CRC-16** and its MAC-DATA length indication said "second half not
stolen", so the effective false-accept is ~2⁻²⁰. The remaining risk is an implementation error in
the Table 6 permutation; the ETSI reference code in the repo root
(`en_30039502v010301p0.zip`, `C-CODE/SUB_CD.C`, `Channel_Decoding(first_pass, Frame_Stealing=1,
...)`) is a bit-exact oracle (see §5.8, T2).

### 5.6 Upper MAC, CMCE, app

* `src/tetra_umac.c`: add a direction argument (or a `rx->cur.uplink` flag set per slot) to
  `tetra_umac_block()`; implement `rx_data()` (Table 21.46), `rx_u_blck()` (Table 21.52),
  `rx_access()` (Table 21.41/21.42), `rx_end_hu()` (Table 21.44); route STCH by PDU type instead
  of assuming MAC-U-SIGNAL (`:587-595`); key fragments by `(slot phase, address)` in uplink mode
  (`:699, :740`).
* `src/tetra_cmce.c`: add a direction; add U-SETUP, U-TX-DEMAND, U-STATUS, U-SDS-DATA,
  U-DISCONNECT, U-RELEASE, U-INFO, U-CONNECT layouts and names; `parse_ok` stays the contract.
* `main/decoder.c`: map `ev->uplink`/`ev->slot` into the existing voice gate and log lines
  (`:517-554`); fix the "locked means a cell was decoded" rule (`:485-490`, §1.10) so an uplink
  lock is reported; label the log line "UL"; keep recording (`rec_feed`) unchanged — it only sees
  PCM.
* `main/main.c`: Fn+U keeps its job but now switches the decoder mode; the notice changes from
  "decoder is downlink-only" to "receiving the uplink".

### 5.7 Memory, CPU, effort

**Memory** (estimates, from the structures in `src/tetra_ctx.h:28-149`):

| item | bytes |
|---|---|
| no growth: differential ring reused as matched-filter ring | 0 |
| per-phase trackers (4) + uplink slot state | ~200 |
| uplink burst soft bits | reuse `m->soft[510]` |
| half-slot decoder tables (137 + 216 + 145 entries, flash) | ~600 (flash) |
| fragment keying change | 0 |
| **state growth** | **< 1 kB** — the struct stays at today's 35 248 bytes on RV32 (`components/tetra_rx/README.md:140`) and keeps fitting internal RAM |

**CPU** (basis: `components/tetra_rx/README.md:144-145` — 40 ns/sample locked on x86-64,
7.8 µs per burst for channel decoding, 25–26 % of one ESP32-P4 core):

| item | x86-64 | ESP32-P4 (est.) |
|---|---|---|
| burst search while no burst is tracked | same as today's searching state, 48 ns/sample (`components/tetra_rx/README.md:145`) | ≈ today's 25–26 % of a core |
| burst search once 4 phases are tracked (3 hypotheses/phase/slot) | negligible | < 1 % |
| demodulate + decode one burst (Viterbi ×1–2) | 8–16 µs | 0.1–0.2 ms |
| worst case, all 4 slots busy, all traffic (70.7 bursts/s) | 1.1 ms/s = 0.1 % | ≈ 1.5 % of a core |

So the receiver gets *cheaper* while nothing is transmitting (no continuous timing loop) and
slightly more expensive per burst.

**Effort**, in engineer-days, for one developer who knows the component:

| # | work | files | days |
|---|---|---|---|
| 1 | uplink burst search, 4-phase tracking, per-burst demod, CB subslots | `src/tetra_modem.c`, `src/tetra_ctx.h` | 5 |
| 2 | uplink burst splitter, `blk_hu`, slot-type decision, traffic/trial-decode gating | `src/tetra_lmac.c` | 3 |
| 3 | half-slot TCH/S decoder (Table 6, 8/17 punctures, 4-bit CRC) | `src/tetra_tch.c` | 3 |
| 4 | uplink MAC PDUs and fragment keying | `src/tetra_umac.c` | 4 |
| 5 | uplink CMCE/MM layouts and names | `src/tetra_cmce.c` | 2 |
| 6 | API, app glue, UI, recording labels | `include/tetra_rx.h`, `main/*.c` | 3 |
| 7 | synthetic uplink generator + unit/e2e tests + oracle harness | `host/*` | 4 |
| 8 | field validation and threshold tuning (false alarms, timing, level) | — | 3 |
| 9 | documentation, benchmarks, device measurements | `components/tetra_rx/README.md`, `docs/` | 1.5 |
| | **total** | | **28.5** |

Range 25–35: the spread is items 1 and 8 (timing robustness and off-air behaviour), which cannot
be estimated well without a real uplink recording in hand.

### 5.8 Risks and unknowns

| risk | impact | mitigation |
|---|---|---|
| per-burst timing on a fading/multi-MS channel | high — this is the whole design | 4-phase strobe search + per-phase trackers; measure on real recordings before tuning thresholds |
| false "traffic" detections | medium — audible noise bursts | 2-consecutive-frames rule; keep `TETRA_RX_FLAG_NO_TRAFFIC` |
| half-slot codec bit order (Table 6) | medium — garbled but valid-looking speech | bit-exact oracle test against `C-CODE/SUB_CD.C` (T2) |
| no colour code when starting on an uplink | blocks everything | `tetra_rx_set_cell()`; app remembers the last cell; otherwise report a signal event |
| uplink level 15–25 dB below the downlink | low — coverage, not code | state it in the UI ("UL is local traffic"); no fix possible |
| PTT: only one of four slots carries speech, 2 frames per 56.7 ms | low | the existing jitter/spurt logic already handles it (`main/decoder.c:347-348`) |
| frame 18 gap | low | same |
| 8-bit dongle + moving MS | medium on real networks | document; the downlink has the same issue |
| RTL-SDR ppm error > 8 kHz | blocks acquisition | the app's ppm setting is mandatory; measure and document |

Unknowns that need measurement, not more reading:

* how often real networks actually use frame stealing on uplink speech slots (determines how much
  the half-slot decoder matters in practice);
* the real distribution of MS timing offsets seen at a scanner that is *not* at the BS (the MS
  locks to the downlink, so at a listener near the MS the offset should be small — but this is
  reasoning, not evidence);
* whether any network in range uses `reverse_operation` (UL above DL) — the table handles it, the
  UI must not assume "UL = DL − 10 MHz".

### 5.9 Test strategy

**T1 — synthetic uplink (no hardware).** Extend the existing generator (`host/tetra_gen.c`,
1235 lines, already produces downlink slots with real CRC/RCPC/interleaver/scrambler) with:

* `tetra_gen_ul_nub(bits[462], bkn1[216], bkn2[216], ts)` — tail, block 1, `n`/`p`, block 2, tail,
  following `EN 300 392-2` Table 9.5 exactly (the downlink counterpart is
  `build_norm_c_d_burst()` at `third_party/.../tetra_burst.c:232-267`);
* `tetra_gen_ul_cb(bits[206], cb[168])` — Table 9.3;
* an uplink slot assembler: 255 symbols with the burst at symbol 17 (or 144.5 for a CB in
  subslot 2), per-burst timing offset, optional ramp;
* a "cell" mode with four independent MSs, each with its own timing offset (±0.5 symbol) and
  carrier offset (±200 Hz), one of them transmitting in one slot.

Then e2e sweeps in the style of the existing `test_awgn()`/`test_cfo()`
(`host/test_e2e.c:1005, 1045`): AWGN from 4 to 10 dB Eb/N0, CFO ±8 kHz, timing offsets, 8-bit
quantisation, an adjacent carrier at ±25 kHz, and two MSs in adjacent slots.

**T2 — bit-exact oracle for the half-slot decoder.** The ETSI reference channel codec is already
in the repository (`en_30039502v010301p0.zip`, `C-CODE/SUB_CC.C` / `SUB_CD.C`, functions
`Channel_Encoding` / `Channel_Decoding` with the `Frame_Stealing` flag). `components/tetra_codec/prepare.py`
already unpacks it for the build. Host test: random 137-bit frames → `Channel_Encoding(FS=1)` →
216 bits → our decoder → compare 137 bits and BFI; then flip bits/puncture erasures and compare
against `Channel_Decoding(FS=1)`'s own BFI. This is the only way to be sure of Table 6 and the
4-bit CRC. Licence note: that archive is ETSI copyright and must not be redistributed — the test
must skip when the archive is absent (`tetra_codec_available()` pattern).

**T3 — unit tests** (`host/test_unit.c`): burst splitter offsets, SCH/HU CRC, MAC-DATA header
variants (SSI/event label, LI vs capacity request, LI = 111110/111111), MAC-ACCESS/END-HU,
dispatcher direction, fragment keying, and a **false-alarm test**: feed 60 s of noise and
10 000 random 216-bit blocks, assert zero accepted traffic frames.

**T4 — real uplink recording.** None exists today: `testdata/` has downlink captures only
(`tetra_391262500_raw_1152k_lo-288k.cu8` and friends). Capture with the app's own capture path
(`main/capture.c`, cu8 at 1.152 MS/s, LO −288 kHz) while parked on the uplink with Fn+U, then
replay offline:

```
host/build/tetra_rx_file --format cu8 --rate 1152000 --shift -288000 \
        --uplink --cell 262:1:7 capture_ul.cu8
```

(`tetra_rx_file` already resamples arbitrary rates to 72 kHz and has `--shift`,
`host/tetra_rx_file.c:63-92`; `--uplink` and `--cell` are options this work adds.) Compare
against a simultaneous downlink recording of the same call
to check the talker's SSI and the number of decoded frames.

**T5 — on-device**: CPU share of the DSP core before/after (the app reports
`g_stat.dec_permille`, `main/app.h:89`), plus a soak test on a live network.

**Test gates** (proposed): AWGN at 6 dB Eb/N0 → ≥ 95 % of half-slot frames decoded with correct
CRC; two-MS test → no cross-slot confusion; noise test → zero false traffic frames in 10 minutes;
real recording → speech intelligible with the same codec as the downlink.

---

## 6. What is *not* in scope

* DMO (direct mode) — different synchronisation (no BS), discontinuous bursts
  (`EN 300 392-2` Table 9.2: NDB discontinuous, `d = 5`), and `EN 300 396`; the component's README
  already excludes it.
* π/8-D8PSK and QAM uplinks (TEDS) — different modulation, different training sequences, different
  coding (Tables 9.6/9.14, §8.3.2).
* Transmitting anything. This is a receiver.
* Decryption. Unchanged policy: encrypted PDUs are reported, not decrypted
  (`components/tetra_rx/README.md:147-163`).
* Following a call from downlink to uplink automatically (would need two receivers or a
  time-multiplexed retune; see §5.1).

## Appendix A — numbers used in this note

| quantity | value | source |
|---|---|---|
| symbol rate / bit rate (π/4-DQPSK) | 18 000 sym/s / 36 000 bit/s | `EN 300 392-2` §9.4.3 |
| slot | 255 symbols = 510 bits = 14.167 ms | §9.3.2-9.3.4 |
| subslot | 127.5 symbols = 7.08 ms | §9.3.5 |
| frame / multiframe / hyperframe | 4 slots / 18 frames / 60 multiframes = 56.67 ms / 1.02 s / 61.2 s | §9.3.2-9.3.8 |
| uplink frame offset | 2 timeslots | §9.3.9 |
| NUB | 231 symbols, d = 17 | Table 9.2, Table 9.5 |
| CB | 103 symbols, d = 17 / 144.5 | Table 9.2, Table 9.3 |
| NDB (downlink) | 255 symbols, d = 0 | Table 9.2, Table 9.4 |
| MS timing tolerance | ±125/9 µs ≈ ±0.25 symbol (carrier ±100 Hz) | §7.8 a), b) |
| TCH/S full slot | 137×2 bits → 432 type-3, (432,103) | `EN 300 395-2` §5.5 |
| TCH/S half slot | 137 bits → 216 type-3, (216,101) | `EN 300 395-2` §5.6 |
| SCH/HU | 92 bits → 168 type-3, (168,13) | `EN 300 392-2` §8.3.1.4.3 |
| SCH/F | 268 bits → 432 type-3, (432,103) | §8.3.1.4.5 |
| SCH/HD, STCH | 124 bits → 216 type-3, (216,101) | §8.3.1.4.1 |
| MS power classes | 27.5 … 45 dBm (class 4L … 1) | Table 6.2 |
| BS reference sensitivity (π/4-DQPSK) | −115 dBm static / −106 dBm dynamic | §6.6.2.4, §6.6.2.2 |

## Appendix B — references

* ETSI EN 300 392-2 V3.8.1 (2016-08), *Terrestrial Trunked Radio (TETRA); Voice plus Data
  (V+D); Part 2: Air Interface (AI)* — <https://www.etsi.org/deliver/etsi_en/300300_300399/30039202/>
  (clauses cited by number; page/line numbers above are from the local text extraction used while
  writing this note).
* ETSI EN 300 395-2 V1.3.3 (2025-02), *TETRA; Speech and data coding; Part 2: TETRA speech
  channel coding* — <https://www.etsi.org/deliver/etsi_en/300300_300399/30039502/>; the reference C
  code is the archive `en_30039502v010301p0.zip` (not redistributable).
* ETSI TS 100 392-15, duplex spacing table (as vendored in
  `components/tetra_rx/third_party/osmo-tetra/src/tetra_common.c:59-88`).
* osmo-tetra — <https://gitea.osmocom.org/tetra/osmo-tetra> (vendored subset, commit `59fb603`,
  see `components/tetra_rx/third_party/osmo-tetra/NOTICE`).
* sp5wwp/libtetra — <https://github.com/sp5wwp/libtetra> (commit `6fc088c`): the only open
  implementation found with a complete TMO uplink receive path.
* tlm-solutions/tetra-decoder — <https://github.com/tlm-solutions/tetra-decoder> (uplink burst
  types, block 1 only, no uplink timing).
