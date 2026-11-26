# Digital modes beyond DMR and TETRA: feasibility

Status: feasibility study, 2026-11-26. No code was written for this document and
no existing file was changed. The working tree, however, is ahead of the last
commit: it carries uncommitted work (a TETRA follow mode, an RDS decoder in
`components/wfm_rds`, and an APRS receiver in `components/aprs_rx`), and §3.1
reflects that — APRS is already written and only needs integrating. All
"engineer-days" and CPU/RAM figures for modes that do not exist yet are
estimates; the method behind them is in [§9](#9-how-the-estimates-were-made),
and the summary table marks them `(est.)`.

Scope: receive-only decoding of **APRS**, **D-STAR DV**, **System Fusion (YSF)**,
**NXDN**, **P25 Phase 1**, **P25 Phase 2** and **M17** on the Tanmatsu
(ESP32-P4, 360 MHz, single-precision FPU, 768 kB internal SRAM of which about
50 kB is free in the current build, 16 MB flash with a 2 MB OTA slot,
RTL-SDR front end). The app has no transmitter, so no mode needs an encoder,
a beacon scheduler or a network stack; that removes roughly half of what the
reference implementations contain.

---

## 1. Where the receiver stands today

### 1.1 The DSP chain and the decoder seam

```
RTL2832U 1.152 MS/s cu8, LO parked 288 kHz below the channel
  -> fs/4 shift + FIR, /8            144 kHz complex   (narrow spectrum, WFM)
  -> FIR, /3                          48 kHz complex   NFM, AM, DMR
       -> FM discriminator            48 kHz real      -> dmr_rx
  -> FIR, /2                          72 kHz complex   TETRA (4 samples/symbol)
       -> tetra_rx
```

Source: the chain diagram at `README.md:319-327`, channel bands at
`main/radio.c:140-171`, TETRA feed at `main/radio.c:335`, DMR feed at
`main/radio.c:383`. The DMR path is a **real FM
discriminator at 48 kHz** (`main/radio.c:377`, `fmdisc_run` in `main/dsp.h`);
TETRA is **complex baseband at 72 kHz**.

That seam is the single most important fact for this document: every 4FSK mode
in the list (DMR, NXDN, YSF, P25 P1) and the binary GMSK of D-STAR can be fed
from the same 48 kHz discriminator stream that `dmr_rx` already consumes, and
APRS can be fed from it too. Only P25 Phase 2 needs a complex baseband input,
like TETRA.

Two decoders are wired in, and both are one-allocation libraries with a C API
(a third — APRS — exists in the tree and is not wired yet, §3.1):

| Component | Input | State (RV32) | Licence | Test evidence |
|---|---|---|---|---|
| `components/dmr_rx` | 48 kHz real discriminator | 17 904 B, 26 832 B with voice (`components/dmr_rx/README.md:269-270`) | AGPL-3.0-only + GPL-2.0-or-later + ISC vendored | 22 recordings vs dsd-fme, 289 host checks |
| `components/tetra_rx` | 72 kHz complex | 35 248 B (`components/tetra_rx/README.md:140`) | AGPL-3.0-or-later | osmo-tetra cross-check, 1024 unit checks |

`main/decoder.c` is the glue: it creates both at start (`main/decoder.c:640-655`),
prefers internal RAM and falls back to PSRAM (`main/decoder.c:133-140`), and
routes decoded 8 kHz PCM through a per-slot gate to the 48 kHz audio path
(`main/decoder.c:107-129`, `main/decoder.c:256-267`).

Adding a mode touches, at minimum: `demod_mode_t` (`main/app.h:22-30`),
`mode_is_digital()` (`main/app.h:74-75`), `mode_names[]` (`main/radio.c:56`),
`mode_band_hz()` (`main/radio.c:140-171`), the feed call in `radio.c`
(`main/radio.c:383`), a `dec_*_feed()` in `main/decoder.h`, the create/glue
code in `main/decoder.c`, the key map (`main/main.c:727-732`) and the UI panel.
That plumbing is **1–2 days per mode** and is included in every estimate below.

### 1.2 The vocoder: one of the four MBE variants

`components/dmr_rx/third_party/mbelib` is a single-precision, per-instance,
allocation-free port of **one** mbelib variant: AMBE 3600x2450, the 49-bit
"AMBE+2" half-rate frame (`components/dmr_rx/third_party/mbelib/NOTICE.md:8-11`).
It is 4 460 bytes of state per timeslot and 13 µs per frame on the host
(`components/dmr_rx/README.md:279-284`, `:315-317`).

Upstream mbelib has four relevant decoders (`mbelib.h:51-96` in the upstream
repository, not the vendored subset, which keeps only the 2450 entry points):

| mbelib source | Frame | Voice bits | Used by | In this tree |
|---|---|---|---|---|
| `ambe3600x2450.c` | 72 bit | 49 | DMR, dPMR, NXDN48, YSF, P25 Phase 2 | **yes**, ported |
| `ambe3600x2400.c` | 72 bit | 48 | D-STAR DV | no |
| `imbe7200x4400.c` | 144 bit | 88 | P25 Phase 1 | no |
| `imbe7100x4400.c` | 168 bit | 88 | some P25 Phase 1 variants | no |

Sizes upstream: `ambe3600x2400.c` 747 lines / 19 kB, `imbe7200x4400.c`
584 lines / 13 kB plus a 41 kB constant table. All ISC.

**A second AMBE+2 decoder exists in the reference tree.** OpenRTX's
`lib/dmr_vocoder` is an independent pure-C reimplementation of the same 2450
decode, derived from OpenDMR/mbelib-neo (GPL-2.0-or-later for the core,
GPL-3.0-or-later for the thin API): 8.5 KiB of state, 38 680 B of flash,
113 370 instructions per 20 ms frame on an emulated Cortex-M33, 803/1000 frames
bit-exact against OpenDMR's decoder with the rest 1 LSB (SNR 106 dB), and fuzzed
with 21 000 frames under ASan/UBSan (`docs/DMR_VOCODER.md:14-26`, `:112-135`,
`:181-215`, `:259-266`). It is not needed here — our mbelib port is smaller
(4 460 B) and faster on the host — but it is a **third independent decoder for
conformance tests**: the same 72-bit frame can be decoded by our port, by
upstream mbelib in double, and by this one, and the PCM compared. That is the
cross-check that makes the DMR vocoder trustworthy today, and it costs a host
test, not a device. It also confirms the cost model: 113 k instructions per
20 ms frame is 5.7 M instructions per second of audio, 1.6 % of a 360 MHz core.

The practical consequence: **three of the six voice modes in this study carry
the same 49-bit AMBE+2 frame we already decode**, protected by the same two Golay
codes (24,12 extended and 23,12) and differing only in bit order, interleaving
and sometimes a PN scrambler. Porting a new vocoder is only needed for D-STAR
(2400) and P25 Phase 1 (IMBE 4400).

### 1.3 Budget

| Resource | Now | Headroom |
|---|---|---|
| App image | 1 169 616 B (`build/tanmatsu/application.bin`) | 2 MB OTA slot → ~900 kB |
| Internal SRAM | DMR+TETRA state ~62 kB, ~50 kB free (`README.md:353-354`) | **the binding constraint** |
| DSP core | 60 % TETRA (65 % with voice), 70 % DMR during a call, decoder is 1/4–1/3 of that (`README.md:351-353`) | ~30 % |
| PSRAM | only the audio buffer today (`README.md:353-354`) | large, but slower; `dec_alloc` can fall back to it (`main/decoder.c:133-140`) |

So flash is effectively free (50–70 kB per mode is noise), and **RAM and the DSP
core are what a new mode has to fit into**. A mode that needs 15 kB of internal
RAM and 30 % of a core is a real decision; one that needs 5 kB and 10 % is not.

---

## 2. The modes at a glance

"Complexity" is receive-only, 1 = a correlator and a parser, 5 = the hardest
thing in this document. "Reuse" names the code that exists and is
licence-compatible; details per mode are in §3. Memory and CPU are estimates for
one decoded call, see §9.

| Mode | Modulation | Baud / FEC | Vocoder | RX complexity | Reusable code (ours / OpenRTX / mbelib) | Licence implications for an AGPL-3.0 app | RAM / flash / CPU (est.) | Main risks | Eng. days | Order |
|---|---|---|---|---|---|---|---|---|---|---|
| **APRS** | AFSK Bell 202, 1200 Bd, mark 1200 / space 2200 Hz, NRZI + HDLC | 1200 Bd; CRC-16/X.25 only, no FEC; AX.25 UI | none | **1** — tone correlators + HDLC + AX.25/APRS parser | **`components/aprs_rx` already in the tree** (uncommitted: demod, HDLC, AX.25, APRS info; 3 152 B state; 262 host checks; 8737× real time). Remaining: CMake, `main/` feed, panel, real-recording validation. OpenRTX read as the design reference. mbelib: none | our code, AGPL-3.0-only. No patents, no codec, no third-party code | 3.2 kB / ~12 kB / <1 % | no test against a real over-the-air recording yet; channel filter must be the NFM ±7.5 kHz one; no TX (beacon, messages) | 1–3 (integration) | **1** |
| **NXDN** | 4FSK, 2 bit/sym; 2400 sym/s (12.5 kHz) or 4800 sym/s (6.25 kHz) | 4800 bps (NXDN48) / 9600 bps (NXDN96); FSW 20 bit, LICH 16 bit, K=5 rate-1/2 convolutional + puncture, CRC, PN95 | AMBE+2 3600x2450, 72-bit frame with NXDN permutation + PRNG | **3** — new symbol rate, Viterbi, but the voice frame is DMR's | ours: DMR 4FSK front end (re-parameterised), Golay codes, AMBE+2 decoder. mbelib: 2450, already vendored. MMDVMHost: `NXDNConvolution`, `NXDNLICH`, `NXDNSACCH`, `NXDNFACCH1`, `NXDNAudio`, `NXDNCRC` | AMBE+2 half-rate frame reads on US 8,359,197 (active to 2028-05-20): **same exposure the DMR voice already has**. MMDVMHost GPL-2.0-or-later is compatible | 7–9 kB / 18–24 kB / 10–14 % | few public recordings; NXDN48 vs NXDN96; 80 ms SACCH superframe; the 15-bit voice scrambler must be detected and muted | 14–18 | **2** |
| **YSF** | C4FM (4FSK, ~±1.6/±4.8 kHz), 4800 sym/s = 9600 bps, 12.5 kHz FDMA | 100 ms frame = 960 bit: 40-bit sync, 200-bit FICH (K=5 Viterbi + Golay(24,12) + CRC-16), 5 × 144-bit sub-frames; VD1 / VD2 / VFR | AMBE+2 3600x2450, 72-bit frame | **3** — front end identical to DMR, four voice modes above it | ours: DMR front end (same symbol rate, same RRC, level fit absorbs deviation), Golay, vocoder. mbelib: 2450. MMDVMHost: `YSFFICH`, `YSFConvolution`, `YSFPayload`, `YSFControl`, `Golay24128` | AMBE+2 as above. MMDVMHost GPL-2.0-or-later is compatible | 8–10 kB / 20–26 kB / 15–20 % | four voice modes; VD2's extra FEC is partly undocumented (dsd-fme reconstructs it by majority vote); five sync patterns; FICH Viterbi | 10–14 after the shared core (16–20 alone) | **3** |
| **D-STAR DV** | GMSK, BT ≈ 0.5, h ≈ 0.5, 4800 bps, ~6–10 kHz occupied | 96 bit / 20 ms: 72 voice bits (48 AMBE + 24 FEC) + 24 slow-data bits; 21-frame / 420 ms superframe | **AMBE 2400** — mbelib `ambe3600x2400`, 48 voice bits, 72-bit frame | **3** — simple binary demod, but no per-frame sync and a new vocoder | ours: discriminator path, timing/interpolation from `dmr_demod.cpp`, vocoder wrapper pattern. mbelib: `ambe3600x2400.c` (ISC, 747 lines, new port). MMDVMHost: `DStarHeader`, `DStarSlowData` | mbelib ISC. The 2.4 kbps frame is **not** the 49-bit/3600 frame claimed in US 8,359,197, so that patent does not read on it; the expired MBE family covers the synthesis. Lower but not zero exposure | 8–10 kB / 18–24 kB / 8–12 % | sync only once per 21 frames (acquisition up to 420 ms); 2400 vocoder port; low deviation; narrow 6.25 kHz signal | 14–18 | **4** |
| **P25 Phase 1** | C4FM (4FSK, ±0.6/±1.8 kHz), 4800 sym/s = 9600 bps, 12.5 kHz FDMA | LDU 1728 bit / 180 ms: 48-bit sync, 64-bit NID (BCH(63) + parity), 9 × 144-bit IMBE (4×Golay(23,12) + 3×Hamming(15,11) + 7 raw), 6 × 40-bit LC/ES (Hamming(10,6,3) inner + RS outer), 2 × 16-bit LSD, 24 status symbols; TSBK 196 bit, rate-1/2 trellis + CRC-16 | **IMBE 7200x4400**, 88 bits | **4** — many frame types and three new block codes | ours: 4FSK front end, Golay/Hamming/CRC. mbelib: `imbe7200x4400.c` (ISC, 584 lines + 41 kB table, new port). MMDVMHost: `P25NID`, `P25Trellis`, `P25LowSpeedData`, `P25Audio`, `P25Data`, `Golay24128` | **cleanest voice mode**: the full-rate MBE/IMBE patents expired 2010–2015, the middle generation by 2023 (`US 6,912,495` expired 2023-11-28). MMDVMHost GPL-2.0-or-later is compatible | 9–12 kB / 30–40 kB / 18–24 % | sheer breadth (HDU/LDU1/LDU2/TDU/TDULC/TSBK/MAC); BCH NID; trellis; IMBE port; trunking is out of scope | 22–28 | **5** |
| **M17** | 4FSK, RRC, 4800 sym/s = 9600 bps, 9 kHz | 384 bit / 40 ms frame: 16-bit sync + 368-bit payload; LSF Golay(24,12) + punctured Viterbi; stream voice has no FEC | **Codec 2 3200** (LGPL-2.1) | **2** — 4FSK like DMR, no FEC on voice, but a new codec | ours: 4FSK front end. OpenRTX: `M17/Demodulator.cpp`, `FrameDecoder.cpp`, `Golay.cpp`, `LinkSetupFrame.cpp`, `Callsign.cpp` + codec2 subproject. mbelib: none | GPL-3.0-or-later → AGPL-3.0 OK. Codec2 is **LGPL-2.1-only**: static linking into the firmware needs the LGPL §6 relink provision (ship objects or a rebuild recipe). No patents | 10–14 kB / 50–70 kB / 12–18 % | codec2 size and licence mechanics; few users; LSF reassembly; no FEC on stream voice | 12–16 | **6** |
| **P25 Phase 2** | H-CPM / H-DQPSK, 6000 sym/s = 12 000 bps, 2-slot TDMA, 12.5 kHz | 360 ms superframe = 4320 bit / 2160 symbols; ISCH; 44-bit LFSR descramble seeded with WACN+SysID+NAC; RS + trellis FACCH; 72-bit AMBE+2 per slot per 20 ms | AMBE+2 3600x2450 | **5** — new modem class, TDMA, external state needed to descramble | ours: TETRA complex modem as template, AMBE+2 decoder, slot gating. mbelib: 2450. MMDVMHost: nothing. dsd-fme/OP25: reference only | AMBE+2 as above. Reference code GPL-3.0 is compatible but should be read, not copied | 14–18 kB / 35–45 kB / 28–38 % | H-CPM demodulation; superframe/ISCH sync; **the LFSR seed needs WACN and SysID, which come from a control channel**; encryption is common; almost no public recordings | 30–40 | **7** |

Read the "order" column together with §8: 2 and 3 are a pair (one shared 4FSK +
AMBE+2 core), and the second of the two is much cheaper than the first.

---

## 3. Mode by mode

### 3.1 APRS — already written in this tree; only the integration is left

**What it is.** Bell 202 AFSK at 1200 Bd, mark 1200 Hz / space 2200 Hz,
continuous phase, NRZI line code, HDLC framing, AX.25 UI frames carrying APRS
information fields (`!`/`=` position, `:` messages, `>` status). No FEC: a
CRC-16/X.25 FCS and the HDLC abort/flag rules are all the protection there is.
Reference: APRS101 and AX.25 v2.2.

**What already exists here.** `components/aprs_rx` is in the working tree
(uncommitted at the time of writing, AGPL-3.0-only): `include/aprs_rx.h` plus
six C files — `aprs_demod.c` (non-coherent mark/space correlator over a
one-bit window, zero-crossing bit-clock DPLL, DC blocker, 48 kHz in with
decimation to 9.6 kHz), `aprs_hdlc.c`, `aprs_ax25.c`, `aprs_info.c` (position,
Mic-E, weather, messages, status, telemetry), `aprs_format.c`, `aprs_rx.c`.
Measured on the host:

- **3 152 B** of state in one allocation (`sizeof(struct aprs_rx)`), no
  allocation after `aprs_rx_create()`;
- `test_parse` **181 checks / 0 failures** and `test_rx` **81 checks / 0
  failures** — synthetic AFSK with level ramps, noise, DC offset, ±0.3 % clock
  error, back-to-back frames, a corrupted frame rejected, float and int16
  entry points;
- `bench`: **419 Msample/s, 8737× real time at 48 kHz**, 200 frames decoded,
  0 bad FCS.

What it does **not** have: a `CMakeLists.txt`, any reference from `main/`, a
README, and any test against a real over-the-air recording — its generator is
its own (`host/afsk_gen.c`), so the tests prove self-consistency, not
conformance. The design was written against APRS101/AX.25 v2.2 with OpenRTX's
implementation read as a cross-check (`aprs_demod.c:24-26`, `aprs_hdlc.c:12-14`,
`aprs_ax25.c:11-12`, `aprs_info.c:14-17`), so it is our code, not a port.

For reference, OpenRTX's version of the same thing measures 196 instructions per
24 kHz sample ("under 2 % of the M33", `docs/APRS.md:232-239`) and 23 124 B
flash / 12 520 B RAM for the whole feature including the transmitter, six
screens and a mailbox (`docs/APRS.md:27`, `:253`).

**What remains.** Integration and validation only:

- a `CMakeLists.txt` for the ESP-IDF build, and the feed from `main/radio.c`
  (48 kHz discriminator, float or int16 — both entry points exist);
- mode/UI: either a squelch-side decoder that always runs in NFM, or a mode of
  its own; a station list (callsign, last heard, position, comment), a received
  message view (reuse `main/msglog.c`), and a position setting since the
  Tanmatsu has no GPS (OpenRTX does the same, `docs/APRS.md:471-472`);
- validation against direwolf and the five OpenRTX captures, including the
  over-the-air packet QSO (`docs/APRS.md:168-221`);
- README and NOTICE-style provenance note.

**Estimate.** 1–3 days: 0.5 for the CMake/feed, 0.5–1 for the panel and
message list, 0.5–1 for the real-recording validation, 0.5 for docs. RAM
3.2 kB (measured), flash ~12 kB (est.), CPU well under 1 % of a P4 core.

**Risks.** Low. Our channel filter must be the NFM one (±7.5 kHz,
`main/radio.c:174-177`) rather than DMR's ±6.25 kHz — APRS deviation is ~3 kHz
and the DMR filter would clip the sidebands; and the real-recording validation
has not been done, so the correlator thresholds (which the component inherits in
spirit from OpenRTX but with its own values) are the thing to check first.

**Why first anyway.** It is nearly free now, needs no vocoder and no patent
analysis, and it puts a second, simpler decoder through the same
component/host-test/integration pipeline that NXDN and YSF will use.

### 3.2 NXDN — the cheapest *voice* mode, because it is DMR's voice frame

**What it is.** Icom IDAS / Kenwood NEXEDGE. FDMA, 4-level FSK, 6.25 kHz
(9600 bps, 4800 sym/s) or 12.5 kHz (4800 bps, 2400 sym/s), AMBE+2, per the NXDN
Forum's own table. One frame is 384 bits = 192 symbols: 20-bit FSW
(`0xCD 0xF5 0x9x`), 16-bit LICH, then a 348-bit payload. On a voice channel the
payload is four 72-bit voice frames (288 bits) plus 60 bits of SACCH; a FACCH
takes the payload over either as two 144-bit halves or as one 348-bit block
(`NXDN_FRAME_LENGTH_BITS = 384`, `NXDN_FSW_BYTES`, `NXDN_LICH_LENGTH_BITS` in
MMDVMHost `NXDNDefines.h`). A frame is 80 ms at 4800 bps (NXDN48, 2400 sym/s)
and 40 ms at 9600 bps (NXDN96, 4800 sym/s).

**The key finding.** NXDN's voice frame is the *same* 72-bit AMBE+2 frame as
DMR: 24 bits → Golay(24,12) → 12, 23 bits → Golay(23,12) → 12, 25 bits raw,
49 parameter bits in total, with a PN sequence applied to the B field and a
different bit permutation. MMDVMHost's `NXDNAudio.cpp` is the proof: it splits
the 72 bits into A (24), B (23), C (25), Golays A and B, XORs B with
`PRNG_TABLE[a]`, and emits 49 bits. Our `dmrrx::ambe_frame_decode()`
(`components/dmr_rx/src/dmr_fec.h:61-67`) and the whole vocoder therefore carry
over unchanged; only the permutation tables and the PRNG differ.

**What exists.** MMDVMHost (GPL-2.0-or-later, already vendored for DMR) has
`NXDNConvolution.cpp` (K=5, 16 states, rate 1/2, M=4 — the same code DSDcc
uses), `NXDNLICH.cpp`, `NXDNSACCH.cpp`, `NXDNFACCH1.cpp`, `NXDNAudio.cpp`,
`NXDNCRC.cpp`, `NXDNControl.cpp` (the call/ID message layer) and a 130 kB
channel-name CSV we would not want.

**What is new.** A 2400 sym/s front end (the DMR one is 4800 sym/s at 5
samples/symbol; NXDN48 wants 8 samples/symbol at 19.2 kHz or 4 at 9.6 kHz, same
RRC), the LICH/SACCH/FACCH layering, the K=5 Viterbi with NXDN's puncture
pattern, the 80 ms superframe bookkeeping, and the call/ID text.

**Estimate.** 14–18 days: 4–5 front end parameterisation and symbol/timing
work, 5–6 FEC and frame layer, 3 voice path and permutation, 3 tests/UI/docs.
RAM 7–9 kB, flash 18–24 kB, CPU 10–14 %.

**Risks.** Fewer public recordings than DMR (this is the biggest practical
risk: the DMR component was validated on 22 recordings, an equivalent NXDN set
does not exist and would have to be collected); NXDN96's 7200 bps codec rate is
a different vocoder that mbelib does not implement — do NXDN48 only; the 15-bit
digital scrambler must be detected (LICH) and the audio muted, as DMR does with
its privacy bit.

### 3.3 System Fusion (YSF) — the front end is already written

**What it is.** Yaesu C4FM: 4FSK at 4800 sym/s = 9600 bps in 12.5 kHz, FDMA.
A frame is 120 bytes = 960 bits = 100 ms: 40-bit sync (20 symbols), a 200-bit
FICH, then five 144-bit sub-frames of 20 ms each
(`YSF_FRAME_LENGTH_BYTES = 120`, `YSF_SYNC_LENGTH_BYTES = 5`,
`YSF_FICH_LENGTH_BYTES = 25`, `YSF_FRAME_TIME = 100` in MMDVMHost
`YSFDefines.h`; DSDcc's `ysf.cpp` states it as "frame is 480 dibits and sync is
20 dibits"). The sub-frames carry voice in one of three ways: VD1 (72 voice
bits + 72 data bits), VD2/"DN" (40 data bits + 104 VeCH bits from which 72 AMBE
bits are recovered after de-interleaving, PN95 de-whitening and a majority
reconstruction), VFR (144 bits = 72 AMBE + 72 FEC).

**What exists.** The DMR front end is a direct fit: same symbol rate, same
5 samples/symbol at 24 kHz, same RRC α = 0.2, and the sync correlator's
least-squares level fit (`components/dmr_rx/README.md:66-79`) absorbs the
larger deviation — YSF's outer symbols are at ±4.8 kHz against DMR's
±1.944 kHz, but the detector never needs to know the absolute scale. On top of that: our Golay code,
our AMBE+2 decoder, and MMDVMHost's `YSFFICH.cpp`, `YSFConvolution.cpp` (K=5
punctured Viterbi), `YSFPayload.cpp` (interleave, PN95, VD1/VD2/VFR extraction),
`YSFControl.cpp` and `Golay24128.cpp`.

**What is new.** Five sync patterns, the FICH chain (Viterbi → Golay(24,12) →
CRC-16 → PN95), the VD2 reconstruction, the DCH text (callsign, GPS, messages),
and the four-mode state machine.

**Estimate.** 10–14 days if the shared 4FSK/AMBE core from NXDN exists, 16–20
standalone. RAM 8–10 kB, flash 20–26 kB, CPU 15–20 %.

**Risks.** Four voice modes to get right (do VD2 first — it is the default "DN"
mode — then VFR, then VD1); the VD2 "FEC" is obscure enough that dsd-fme
implements it as a majority vote over three bits with a comment saying it does
not understand how it is forward error correction (dsd-fme `src/ysf.c:901-903`), so expect
to spend time there; the FICH Viterbi is a second K=5 decoder with a different
puncture pattern.

### 3.4 D-STAR DV — simple physics, a new vocoder, and a sync problem

**What it is.** GMSK (BT ≈ 0.5, h ≈ 0.5, ~6–10 kHz occupied — narrower than
DMR), 4800 bps. A 20 ms frame is 96 bits: 72 voice bits (48 AMBE payload + 24
Golay/Hamming FEC) plus 24 slow-data bits; 21 frames make a 420 ms superframe
and the 21st slow-data slot carries the sync pattern. Voice is AMBE at
2400 bps, "FEC at 3.6 kbps" per the JARL specification, which is exactly
mbelib's `ambe3600x2400` (72-bit frame, 48 voice bits). Slow data carries
callsigns, a 20-character message and GPS sentences.

**What exists.** Our 48 kHz discriminator chain, the timing/interpolation and
level-fit code from `components/dmr_rx/src/dmr_demod.cpp`, and the vocoder
wrapper pattern from `dmr_voice.cpp`. MMDVMHost has `DStarHeader.cpp` (the
41-byte header) and `DStarSlowData.cpp` (the 24-bit blocks, text, GPS). mbelib
upstream has the decoder (ISC).

**What is new.** A binary GMSK detector (a discriminator plus an
integrate-and-dump matched filter is enough — DSDcc does exactly this on
discriminator audio), bit-clock recovery, the 96-bit frame, and the 21-frame
superframe acquisition: there is **no per-frame sync word**, so you must find
the frame phase by correlating the 24-bit sync that appears once per 420 ms.
Then: the AMBE 2400 port (747 lines + 31 kB of tables, single-precision-ised
the same way the 2450 port was, and verified against upstream double the same
way), and the slow-data text.

**Estimate.** 14–18 days, of which 4–6 are the 2400 vocoder port and its
verification, 4–5 the demodulator and superframe acquisition, 3 the slow
data/header, 3 UI/tests/docs. RAM 8–10 kB, flash 18–24 kB, CPU 8–12 %.

**Risks.** Acquisition is the interesting one: until the first superframe sync
you get bits but no frame alignment, so first audio can take up to 420 ms and
metadata arrives only after that; D-STAR's deviation is the smallest of the
modes here, so the RTL-SDR's 8-bit quantisation and the 48 kHz discriminator's
noise floor matter more; and the 2400 vocoder port is a real, if
well-understood, chunk of work.

### 3.5 P25 Phase 1 — the legally cleanest voice, and the most paperwork

**What it is.** APCO Project 25 FDMA: C4FM (±0.6/±1.8 kHz, essentially DMR's
deviation), 4800 sym/s = 9600 bps, 12.5 kHz. A voice channel alternates LDU1
and LDU2, each 1728 bits = 180 ms: 48-bit sync (`55 75 F5 FF 77 FF`), a 64-bit
NID (12-bit NAC + 4-bit DUID through a BCH(63) code plus a parity bit), nine
144-bit IMBE codewords (88 information bits each: 4 × Golay(23,12) + 3 ×
Hamming(15,11) + 7 unprotected), six 40-bit link-control or encryption-sync
blocks (24 Hamming(10,6,3) codewords each, under an outer RS(24,12,13) for LC
or RS(24,16,9) for ES), two 16-bit low-speed-data blocks, and 24 status symbols
woven through the frame — the interleave order is load-bearing and is the usual
place a new decoder stutters on every second subframe
(<https://gophertrunk.org/reference/p25-logical-data-unit/>). Signalling is
TSBK: 196 bits, 98 interleaved dibits, rate-1/2 trellis with a 16-state FSM and
CRC-16. Voice is IMBE 7200x4400, 88 bits per 20 ms.

**What exists.** Our 4FSK front end, our Golay/Hamming/CRC code, MMDVMHost's
`P25NID.cpp`, `P25Trellis.cpp`, `P25LowSpeedData.cpp`, `P25Audio.cpp`,
`P25Data.cpp`, `Golay24128.cpp`, and mbelib's `imbe7200x4400.c` (ISC) for the
vocoder.

**What is new.** The BCH(63) NID decoder, the trellis TSBK decoder and CRC, the
LDU assembly with status symbols and LSD, the HDU/TDU/TDULC frame types, the
MAC/PDU layer if we want IDs and text (not just voice), and the IMBE port
(584 lines + a 41 kB constant table, plus its 8×23-bit frame assembly).

**Estimate.** 22–28 days: 5–6 IMBE port and verification, 6–8 frame/FEC layer,
5–6 PDU/MAC, 4 tests/UI/docs. RAM 9–12 kB, flash 30–40 kB, CPU 18–24 %.

**Risks.** Breadth rather than depth: eight frame types and three block codes,
each with its own tables; P25's "status symbol" interleaving is easy to get
subtly wrong; and the TSBK/MAC layer is where the IDs and text live, so a
voice-only MVP is possible but the panel would be empty. Trunking (control
channel following, talkgroup grants) is a separate project and is **not**
included.

**Why it is still worth doing.** It is the only voice mode here whose patents
have clearly expired (see §5.2), and it is the standard for public-safety
traffic in North America.

### 3.6 M17 — the patent-free one, gated on Codec 2

**What it is.** 4FSK with RRC, 4800 sym/s = 9600 bps, 9 kHz channel. A frame is
384 bits = 40 ms: 16-bit sync + 368-bit payload; the link setup frame (LSF)
carries callsigns encoded base-40 with Golay(24,12) and a punctured
convolutional code, stream voice carries Codec 2 at 3200 bps with no additional
FEC.

**What exists.** OpenRTX has a complete implementation in
`openrtx/src/protocols/M17/`: `Demodulator.cpp` (24 kHz baseband, RRC,
correlation sync, 8-symbol sync words), `FrameDecoder.cpp` (punctured Viterbi
for LSF/packet at `:135`, Golay(24,12) LICH at `:226-241`), `Golay.cpp`,
`LinkSetupFrame.cpp`, `Callsign.cpp`, plus the codec2 subproject
(`meson.build:129-148`). Sync words are in `Constants.hpp:23-31`. Our DMR 4FSK
front end is an alternative starting point.

**What is new.** codec2 as a component (LGPL-2.1), the LSF/lich/callsign layer,
and the stream/packet state machine.

**Estimate.** 12–16 days: 4–6 codec2 integration and size work, 4 frame layer,
2–3 UI/tests, 2 docs. RAM 10–14 kB, flash 50–70 kB, CPU 12–18 %.

**Risks.** Codec 2's licence mechanics (LGPL-2.1-only, see §5.1) and its flash
footprint; very few M17 repeaters, so the feature will rarely light up; no FEC
on stream voice means weak signals sound worse than DMR rather than failing
cleanly.

### 3.7 P25 Phase 2 — the hard one, and it needs the control channel

**What it is.** Two-slot TDMA in 12.5 kHz, H-CPM (H-DQPSK is the linear
approximation) at 6000 sym/s = 12 000 bps. A 360 ms superframe is 4320 bits
(2160 symbols); the ISCH at the start tells each slot what it carries; each
slot carries 72-bit AMBE+2 frames (2450 bps voice + FEC) plus RS/trellis
protected MAC and SACCH. The whole superframe is scrambled by a 44-bit LFSR
whose seed is `WACN(20) << 24 | SysID(12) << 12 | NAC(12)`.

**What exists.** Little that is directly reusable: TETRA's complex modem
(`components/tetra_rx/src/tetra_modem.c`) is the right *shape* (carrier/timing
loops, RRC, differential detection) but a different modulation; our AMBE+2
decoder is right; `voice_gate()` in `main/decoder.c:107-129` already handles
choosing between two slots. MMDVMHost has no Phase 2. dsd-fme and OP25
(GPL-3.0) are the references.

**What is new.** An H-CPM/H-DQPSK demodulator at 2 samples/symbol (a new modem,
not a re-parameterisation), superframe/ISCH synchronisation, the LFSR
descrambler, RS and trellis decoding for the MAC, and two slot pipelines.

**Estimate.** 30–40 days. RAM 14–18 kB, flash 35–45 kB, CPU 28–38 %.

**Risks.** Three of them are structural, not effort:

1. **The seed.** WACN and SysID are broadcast on the control channel, not on the
   voice channel. Scanning a Phase 2 voice channel cold cannot descramble the
   superframe. dsd-fme makes the user type the values in. Doing this properly
   means following the control channel (a P25 trunking feature, another
   15–20 days) or caching what was seen earlier.
2. **Encryption.** Phase 2 traffic in the field is very often encrypted; the
   clear-audio payoff is smaller than for Phase 1.
3. **Test material.** There is no MMDVMHost encoder for Phase 2 and very few
   public recordings, so the "independent encoder" test strategy used for DMR
   does not exist here. This is the mode most likely to be "written but
   unverifiable".

Recommendation: do not start Phase 2 before Phase 1 ships and before there is
a plan for the control channel.

---

## 4. Reuse matrix

| Source | Licence | What to take | What not to take |
|---|---|---|---|
| `components/dmr_rx` (ours) | AGPL-3.0-only | 4FSK front end, sync correlator/level fit, Golay(24,12)/(23,12), Hamming, CRC-16, AMBE+2 decoder, per-instance vocoder pattern, host-test harness style | DMR-specific slot tracker, CACH/TACT, BPTC, CSBK |
| `components/tetra_rx` (ours) | AGPL-3.0-or-later | complex modem (NCO, RRC, timing/carrier loops, differential detector) as the template for P25 P2 | π/4-DQPSK specifics, TETRA MAC |
| `main/dsp.c`, `main/dsp.h` (ours) | AGPL-3.0-only | decimators, FFT, `fmdisc_run`, biquads | — |
| `components/aprs_rx` (ours, in the tree) | AGPL-3.0-only | the whole APRS receiver: AFSK demod, HDLC, AX.25, APRS information fields | — |
| OpenRTX `protocols/APRS` | GPL-3.0-or-later | design reference (correlator + DPLL structure), the five test recordings, the measured cost figures | its modulator, beacon scheduler, mailbox TX, screens |
| OpenRTX `lib/dmr_vocoder` | GPL-2.0-or-later core, GPL-3.0-or-later wrapper | an independent AMBE+2 decoder for conformance tests; an FFT-based synthesiser if the recurrence-oscillator one is ever replaced | the wrapper layer, unless our port is being replaced wholesale |
| OpenRTX `protocols/M17` | GPL-3.0-or-later | `Demodulator.cpp`, `FrameDecoder.cpp`, `Golay.cpp`, `LinkSetupFrame.cpp`, `Callsign.cpp` | modulator, OpenRTX audio-path plumbing |
| mbelib `ambe3600x2450.c` | ISC | already vendored | — |
| mbelib `ambe3600x2400.c` | ISC | D-STAR voice (new port) | — |
| mbelib `imbe7200x4400.c` | ISC | P25 P1 voice (new port) | — |
| MMDVMHost | GPL-2.0-or-later | YSF/NXDN/P25/D-STAR frame + FEC classes and `Golay24128` | its symbol recovery and modem layer (the DMR experience: reuse the block codes, rewrite the front end) |
| DSDcc / dsd-fme | GPL-2.0 / GPL-3.0 | **behaviour reference and test recordings only** | code, unless a file is ISC (the original DSD files) |

The MMDVMHost point is not hypothetical: the DMR component already did exactly
this split (`components/dmr_rx/README.md:103-121`), and it is why the DMR
decoder beats dsd-fme on symbol errors while reusing MMDVMHost's block codes.

---

## 5. Licences and patents

### 5.1 Copyright

The app is **AGPL-3.0-only** (`LICENSE`), and the existing components already
set the pattern: own code AGPL, vendored GPL-2.0-or-later and ISC in
`third_party/`, with a `NOTICE.md` per directory.

| Upstream licence | Can it go into this app? | How |
|---|---|---|
| ISC (mbelib) | yes | keep the copyright notice; the port already does this per file |
| GPL-2.0-or-later (MMDVMHost) | yes | upgrade to GPL-3.0, which GPLv3 §13 allows to combine with AGPL-3.0; keep notices, state the changes |
| GPL-3.0-or-later (OpenRTX) | yes | GPLv3 §13 explicitly permits linking with AGPL-3.0; the combined work is distributed under AGPL-3.0, the GPL files keep their notices |
| LGPL-2.1-only (Codec 2) | yes, with a condition | LGPL-2.1 §6: the recipient must be able to relink the library. For a statically linked ESP-IDF image that means shipping the codec2 objects or an exact rebuild recipe. This is the only licence in this document that needs action, not just a notice |
| ETSI ACELP reference (TETRA) | **no** | the ETSI licence forbids redistribution; this is why `components/tetra_codec` builds it from a user-supplied archive (`components/tetra_rx/README.md:69-72`) |

Two practical rules that follow:

1. **Keep voice optional at build time**, as `DMR_RX_WITH_VOICE` and the TETRA
   codec already are. It keeps the patent surface and the flash cost separable,
   and it lets a distributor ship a metadata-only build.
2. **One `NOTICE.md` per vendored directory**, with upstream commit, licence
   and a list of changes — the standard this repo already holds itself to.

### 5.2 Patents

This is a summary of the public record, **not legal advice**; patents are
territorial and expiry dates computed by databases can be wrong.

The MBE family, which is what actually synthesises the speech, is old:

- Full-rate MBE/AMBE (phase synthesis, voicing, amplitude quantisation, channel
  coding): US 5,081,681, 5,216,747, 5,247,579, 5,630,011, 5,701,390, 5,715,365,
  5,754,974, 5,826,222, 5,870,405 — **all expired between 2010 and 2015**.
- The "middle generation" that separates AMBE+2 from 1990s IMBE
  (multi-subframe quantisation, three-state excitation, transcoding):
  US 6,161,089, 6,199,037, **6,912,495** (expired 2023-11-28), 7,634,399,
  7,957,963, 7,970,606 — **all expired**.
- **Still in force:** US 8,359,197, "Half-rate vocoder", assigned to DVSI,
  filed 2003-04-01, granted 2013-01-22, shown active with expiry **2028-05-20**
  (term adjustment). Its claims cover *both* encoding and decoding of a
  3600 bps, 72-bit-per-20 ms frame carrying 49 bits (7 pitch, 5 voicing,
  37 magnitude) protected by one [24,12] extended Golay and one [23,12] Golay,
  with 25 bits unprotected. That is structurally the frame used by DMR, dPMR,
  NXDN and YSF's narrow modes, and by P25 Phase 2. Decoder-only is **not**
  outside the claims: they describe extracting FEC codewords, error-control
  decoding them, reconstructing pitch/voicing/gain and synthesising samples.
- US 8,036,886 ("Estimation of pulsed speech model parameters", expiry
  2029-10-02) is **encoder-side analysis only**; a decoder does not practise it.
  Relevant only if an encoder is ever added.
- IMBE (P25 Phase 1) is the full-rate 7200x4400 codec; the IMBE patent is
  reported expired, and its channel coding is US 5,870,405 (expired 2012).

What this means per mode:

| Mode | Vocoder | Patent position |
|---|---|---|
| APRS | none | none |
| D-STAR | AMBE 2400, 72-bit/48-bit frame | the 2.4 kbps frame is not the 49-bit/3600 frame of US 8,359,197; the synthesis patents are expired. Lowest exposure of the AMBE modes, but DVSI's portfolio is broader than the patents summarised here |
| NXDN48, YSF, P25 P2 | AMBE+2 3600x2450 | reads on US 8,359,197 until 2028-05-20 — **the same exposure the shipped DMR voice already has** |
| P25 P1 | IMBE 7200x4400 | expired full-rate patents; cleanest voice mode |
| M17 | Codec 2 | no patents (Codec 2 was designed patent-free); LGPL-2.1 copyright only |

Two honest conclusions:

1. **This project already takes the AMBE+2 risk** by shipping DMR voice with
   mbelib. Adding NXDN, YSF or P25 P2 does not change the legal character of
   what is distributed; it widens the surface and makes the exposure harder to
   argue away as incidental. The mitigation that is actually available is the
   one the repo already uses: keep the decoder in a separate, clearly marked
   component with its own NOTICE, make voice a build option, and do not ship
   an encoder.
2. **P25 Phase 1 is the only voice mode where the patent question is settled in
   our favour.** If the project wants a defensible "clear voice" mode, that is
   the one.

mbelib itself is ISC and its author distributes it without a DVSI licence; ISC
disclaims warranties and says nothing about patents. Nothing in the mbelib
licence grants patent rights, and DVSI has never licensed mbelib.

### 5.3 What the app must not do

- No transmitter: no APRS beacon, no D-STAR callsign routing, no M17 encoder.
  This also keeps the app out of the "unknown digital code" rules that apply to
  transmitting a proprietary codec on the amateur bands in some countries.
- No decryption code, ever. All modes flag encrypted traffic and mute it, as
  `dmr_rx` and `tetra_rx` already do (`components/dmr_rx/README.md:55-57`,
  `components/tetra_rx/README.md:47-50`).
- No code from ETSI reference codecs, and no code from dsd-fme/OP25 unless the
  file is ISC.

---

## 6. What can be tested without hardware

The repo's own standard is the answer: host tests with an **independent
encoder** plus real recordings, never a decoder tested only against itself
(`components/dmr_rx/README.md:119-121`, `:207-253`).

| Mode | Independent encoder for synthetic tests | Real recordings | Vocoder reference | Can it be fully validated on the host? |
|---|---|---|---|---|
| APRS | **already done**: our own `host/afsk_gen.c` (262 checks pass); add direwolf `gen_packets` (GPL-2.0) for a second opinion | **missing, and the main gap**: OpenRTX's five captures incl. an over-the-air packet QSO (`docs/APRS.md:168-221`), any 1200 Bd APRS wav | n/a | almost — only the real-recording validation is outstanding |
| NXDN | MMDVMHost `NXDNAudio::encode`, `NXDNLICH`/`NXDNSACCH` encoders (already the pattern used by `dmr_gen`) | scarce: a few sigidwiki/YouTube-derived samples; collecting 5–10 is part of the work | upstream mbelib in double, embedded in the test (as `test_voice.cpp` does), plus OpenRTX's independent decoder | mostly — synthetic proves self-consistency, real recordings prove conformance |
| YSF | MMDVMHost `YSFPayload::encode`, `YSFFICH` encoders | DSDcc `samples/ysf_f5zoo.dis` (public), plus dsd-fme reference output | same + OpenRTX's decoder | mostly |
| D-STAR | write a GMSK modulator + frame builder (small); MMDVMHost `DStarHeader`/`DStarSlowData` have the encoders | DSDcc `samples/dstar_f1zil_1.dis`, `dstar_f1zil_2.dis` (public) | same, for the 2400 port | mostly |
| P25 P1 | MMDVMHost `P25Audio::encode`, `P25NID`, `P25Trellis` (the DMR generator already reuses MMDVMHost encoders) | many public P25 recordings (OP25/dsd-fme test sets, sigidwiki) | same, for the IMBE port | **yes**, better than any other voice mode |
| P25 P2 | none in MMDVMHost; would have to be written (H-CPM + superframe), which risks "decoder run backwards" | almost none public | same | **no** — this is the weak spot |
| M17 | official M17 test vectors; OpenRTX's own unit tests (`tests/unit/M17_*.cpp`) | recorded M17 transmissions exist but are few | codec2's own test vectors | **yes** |

What cannot be tested without hardware, for any mode: deviation/adjacent-channel
behaviour on a real receiver, the RTL-SDR's AGC and 8-bit quantisation at low
deviation (matters for D-STAR), multipath/fading, and the actual P4 timing
(every CPU figure here is a scaled host estimate). The device already has the
capture path to close that gap later: `testdata/*.cu8` are raw 1.152 MS/s
captures with a JSON sidecar, produced by the app's own capture command
(`main/console.c:176-181`, `main/capture.c:1-8`), so once a signal is in range, capture → host decode →
compare is a five-minute loop.

---

## 7. Integration cost common to every mode

Independent of the air interface, each mode needs:

| Piece | Where | Cost |
|---|---|---|
| mode enum, name, digital flag | `main/app.h:22-30`, `:74-75`, `main/radio.c:56` | hours |
| channel band and filter | `main/radio.c:140-171`, `:174-200` | hours (APRS wants the NFM ±7.5 kHz band, not DMR's ±6.25 kHz) |
| DSP feed | `main/radio.c:335` / `:377-383`, `main/decoder.h:15` | 0.5 day |
| decoder create/reset/status glue | `main/decoder.c:640-655`, `dec_reset` | 0.5 day |
| audio path and slot choice | `main/decoder.c:107-129`, `:256-267` | 0.5 day (already generic) |
| panel lines, log, messages | `main/decoder.c` (`dec_get_lines`), `main/msglog.c`, `main/ui.c:588` | 1–2 days |
| key binding and help | `main/main.c:727-732`, `main/ui.c:588` | hours |
| NVS settings (slot, mode options) | `main/app.h` settings struct, `main/main.c` | 0.5 day |
| README, component README, NOTICE | — | 0.5–1 day |

That is the 1–2 days already counted in every estimate, except that a mode with
a new UI concept (APRS station list) adds another 1–2.

A refactor worth doing once, before NXDN: **extract the 4FSK front end** (RRC,
timing, level fit, sync correlation) out of `dmr_demod.cpp` into a
parameterised piece (symbol rate, RRC α, sync words, samples/symbol). It costs
3–5 days and is paid back by NXDN, YSF, P25 P1 and M17; without it, each of
those copies 500 lines of subtle DSP. The DMR slot tracker, CACH and BPTC stay
where they are.

---

## 8. Recommended order

**First: finish the APRS integration (1–3 days, the decoder is written), then
start NXDN48.**

| # | Mode | Why this position | Depends on |
|---|---|---|---|
| 1 | **APRS integration** | The receiver is already in the tree and passes 262 host checks; what is left is a CMakeLists, the `main/` feed, a panel and the real-recording validation (1–3 days). It is also the cheapest possible rehearsal of the "new component → `main/` → on-air" route that every mode below needs. | nothing |
| 2 | **NXDN48** | The cheapest *voice* mode: the 72-bit AMBE+2 frame, both Golay codes and the vocoder already exist, so only the 2400 sym/s front end, the LICH/SACCH layer and a K=5 Viterbi are new. It also forces the shared 4FSK/AMBE core into existence, which is what makes #3 cheap. | the front-end refactor (§7) |
| 3 | **YSF** | Same front end as DMR, same vocoder, and the second user of the shared core: 10–14 days instead of 16–20. Highest marginal utility in Europe after DMR/D-STAR. | #2's core |
| 4 | **D-STAR** | Large installed base (Icom), simple physics, but a new 2400 vocoder port and the 21-frame acquisition problem. Good value once the front end is shared. | 2400 port |
| 5 | **P25 Phase 1** | The legally cleanest voice mode and a big public-safety install base, but the most code: IMBE port, BCH, trellis, eight frame types. | IMBE port |
| 6 | **M17** | Fully patent-free and technically simple, but needs codec2 (50–70 kB, LGPL mechanics) and has few repeaters. A good "clean room" showcase, not an urgent one. | codec2 component |
| 7 | **P25 Phase 2** | The hardest modem, and structurally blocked without control-channel following (WACN/SysID) and with little test material. Do it after Phase 1 and after a trunking plan. | #5 + trunking |

If the goal is **maximum on-air utility in Spain/Europe** rather than minimum
effort, swap #2 and #3 (YSF first): the front end is the same, and YSF's voice
path is simpler than NXDN's frame layer even though its FICH is more work. The
important part is that whichever of NXDN/YSF goes first pays for the shared
core, and the other one then costs about a third less.

If the goal is **legal defensibility of the voice feature**, then after the
APRS integration the order becomes P25 P1 → M17 → the AMBE+2 modes, because
those two are the voice modes whose patents are expired or absent. That is a
product decision, not an engineering one.

Rough total: NXDN + YSF + D-STAR ≈ 38–50 engineer-days (the two vocoder ports
and the shared 4FSK core are what make the second and third cheaper than the
first); APRS adds 1–3 because the decoder already exists; P25 P1 adds 22–28;
M17 12–16; P25 P2 30–40.

---

## 9. How the estimates were made

- **CPU.** Anchored on two measured points: `tetra_rx` costs 40 ns per 72 kHz
  complex sample on the host (`components/tetra_rx/README.md:144`) and 25–26 %
  of a P4 core in the app (`:145`); `dmr_rx` costs 32–34 ns per 48 kHz sample,
  66 ns with one voice call and 100 ns with two, on the host
  (`components/dmr_rx/README.md:256-267`, `:315-323`). The app measures 70 % of
  the DSP core in DMR during a call with the decoder at 1/4–1/3 of that
  (`README.md:351-353`). Each mode was estimated by comparing its sample rate,
  symbols per second, filter length and block-code work with DMR or TETRA, then
  rounded to a range wide enough to cover the uncertainty (roughly ±40 %). The
  DMR/TETRA figures themselves are host measurements scaled, not on-device
  measurements of the new code. A third anchor for the vocoder specifically:
  OpenRTX's independent AMBE+2 decoder costs 113 370 instructions per 20 ms
  frame on a Cortex-M33 (`docs/DMR_VOCODER.md:20-26`), 1.6 % of a 360 MHz core,
  the same order as our 13 µs/frame scaled 15×.
- **A measured point for APRS.** 3 152 B of state and 8737× real time on the
  host for the receiver already in the tree (§3.1) — the only numbers in this
  document that are measured rather than estimated for a mode that is not yet
  in the app.
- **RAM/flash.** DMR is 26.8 kB of state with the vocoder and 4.46 kB of that
  is the vocoder (`components/dmr_rx/README.md:269-270`, `:284`); TETRA is
  35 kB (`components/tetra_rx/README.md:140`); the 2450 decoder port is 13 kB of
  code plus tables. New modes were estimated as "DMR's state minus the DMR
  specifics, plus the new frame buffers, plus one vocoder instance (4.5 kB) or
  a bigger one for IMBE". Codec2 is the one estimate with a wide bar: 50–70 kB
  including tables.
- **Engineer-days.** Calibrated against the two decoders that are wired in
  (DMR and TETRA): 3.9 klOC
  of production C++ plus 5.2 klOC of host tests for DMR, 2.8 + 5.3 klOC for
  TETRA, each with a 20+-recording validation campaign behind it. The day
  counts assume one experienced embedded/DSP engineer, host tests included,
  on-device integration included, RF/hardware validation **not** included.

---

## 10. Risk register

| # | Risk | Affects | Mitigation |
|---|---|---|---|
| 1 | Internal RAM (≈50 kB free) is exhausted by multi-mode state | P25 P2, M17 | one decoder allocated at a time, like the current mode switch; `dec_alloc` can spill to PSRAM (`main/decoder.c:133-140`) but not for per-sample state |
| 2 | DSP core (60–70 % busy) cannot take another 20–30 % mode | P25 P1/P2, YSF | measure on device before committing; the shared 4FSK core and a 2400 sym/s NXDN are the cheap end; P25 P2 is the expensive end |
| 3 | US 8,359,197 (AMBE+2 half-rate, to 2028-05-20) | DMR, NXDN, YSF, P25 P2 | already accepted for DMR; keep voice a build option, keep the NOTICE, do not add an encoder; P25 P1 is the patent-clean alternative |
| 4 | No/poor public test material | NXDN, P25 P2 | collect recordings before writing code; for NXDN use MMDVMHost encoders for synthetic tests; for P25 P2 accept that validation will be weak |
| 5 | D-STAR superframe acquisition (no per-frame sync) | D-STAR | budget 2 days for acquisition alone; test with the two DSDcc recordings |
| 6 | YSF VD2's undocumented extra FEC | YSF | implement VD2 first and compare against dsd-fme on `ysf_f5zoo.dis`; fall back to VFR/VD1 if VD2 proves unreliable |
| 7 | P25 P2 descrambling needs WACN/SysID from a control channel | P25 P2 | either follow the control channel (a separate project) or cache/enter the values; document the limitation |
| 8 | Codec2 LGPL-2.1 static-link condition | M17 | ship the codec2 objects or a rebuild recipe next to the firmware; or make M17 metadata-only in the default build |
| 9 | Scope creep into trunking (P25 TSBK/MAC, NXDN Type-C, YSF WIRES-X) | all voice modes | voice + channel identity + IDs first; trunking is a separate document |

---

## 11. Open questions

1. **Which networks are actually on the air near the user?** The answer changes
   the order (YSF vs NXDN vs P25). A week of captures with the existing
   `capture` command would settle it.
2. **Is voice the point, or metadata?** APRS, D-STAR slow data, YSF DCH, NXDN
   SACCH and P25 TSBK all give callsigns/IDs/text without a vocoder. A
   metadata-first build would let four modes ship for the price of one and a
   half, and defer every patent question.
3. **Is P25 Phase 2 worth it without trunking?** With the seed problem, a
   Phase 2 receiver that cannot follow a control channel will hear encrypted
   or undesrambleable traffic most of the time.
4. **Should `dmr_rx` be refactored into a generic 4FSK/AMBE+2 core now?** It is
   the difference between NXDN costing 14–18 days and 20–25.

---

## Appendix A: sources

Air interfaces and frame formats:

- APRS 1.0.1: <http://www.aprs.org/doc/APRS101.PDF>; AX.25 v2.2:
  <https://www.tapr.org/pdf/AX25.2.2.pdf>
- OpenRTX APRS implementation and measurements:
  `openrtx/include/protocols/APRS/afsk.h`, `hdlc.h`; `docs/APRS.md`
- P25 overview, Phase 1 bit budget (4400 voice / 2800 FEC / 2400 signalling,
  4800 baud, 2 bit/symbol): <https://en.wikipedia.org/wiki/Project_25>
- P25 Phase 1 LDU (1728 bits, 9 × 144-bit IMBE, 180 ms):
  <https://gophertrunk.org/reference/p25-logical-data-unit/> and
  <https://patrick.lidstone.net/wiki/protocols/p25/>
- P25 Phase 2 H-DQPSK/H-CPM, 6000 sym/s, 12 kbps, 360 ms superframe:
  <https://gophertrunk.org/reference/p25-phase-2-hdqpsk/> and
  <https://gophertrunk.org/blog/deep-dives/p25-end-to-end-07-phase2-tdma/>
- P25 C4FM deviation levels (±0.6/±1.8 kHz):
  <https://personal.utdallas.edu/~kamran/SDR.pdf>
- NXDN Forum technical specifications (FDMA, 4FSK, 4800/9600 bps, AMBE+2):
  <https://www.nxdn-forum.com/what-is-nxdn/technical-specifications-of-nxdn/>
- System Fusion: <https://gophertrunk.org/reference/system-fusion-ysf/>;
  Yaesu C4FM and occupied bandwidth:
  <https://utahvhfs.org/c4fm_channel_spacing.html>
- D-STAR section 10, "The D-STAR frame on the air" (96 bits/20 ms, 72 voice
  bits, 24 slow data, 21-frame 420 ms superframe, JARL spec, AMBE 2020 at
  2.4 kbps):
  <https://rcludwick.github.io/how-ambe-works/10-the-dstar-frame/>;
  D-STAR overview: <https://en.wikipedia.org/wiki/D-STAR>
- M17: <https://en.wikipedia.org/wiki/M17_(amateur_radio)>,
  <https://spec.m17project.org/>, and `openrtx/include/protocols/M17/Constants.hpp`

Code:

- mbelib (ISC): <https://github.com/szechyjs/mbelib> — `mbelib.h:51-96` for the
  four decoder families, `ambe3600x2400.c`, `imbe7200x4400.c`
- MMDVMHost (GPL-2.0-or-later): <https://github.com/g4klx/MMDVM-Host> —
  `NXDNDefines.h`, `NXDNAudio.cpp`, `NXDNConvolution.cpp`, `YSFDefines.h`,
  `YSFPayload.cpp`, `YSFFICH.cpp`, `P25Defines.h`, `P25NID.cpp`,
  `P25Trellis.cpp`, `P25Audio.cpp`, `DStarHeader.cpp`, `DStarSlowData.cpp`,
  `Golay24128.cpp`
- OpenRTX (GPL-3.0-or-later): <https://github.com/OpenRTX/OpenRTX> —
  `openrtx/src/protocols/APRS/*`, `openrtx/src/protocols/M17/*`, and
  `lib/dmr_vocoder/` (AMBE+2, measured in `docs/DMR_VOCODER.md`)
- DSDcc (GPL-2.0), public discriminator recordings:
  <https://github.com/f4exb/dsdcc> — `samples/dstar_f1zil_1.dis`,
  `dstar_f1zil_2.dis`, `ysf_f5zoo.dis`
- dsd-fme (GPL-3.0), behaviour reference: <https://github.com/lwvmobile/dsd-fme>
- Codec 2 (LGPL-2.1): <https://rowetel.com/codec2.html>,
  <https://github.com/drowe67/codec2>

Patents and licences:

- Patent landscape summary (status as of 2026-08-10):
  <https://rcludwick.github.io/how-ambe-works/16-patents/>
- US 8,359,197 "Half-rate vocoder" (active, expiry 2028-05-20):
  <https://patents.google.com/patent/US8359197B2>
- US 8,036,886 "Estimation of pulsed speech model parameters" (encoder-side):
  <https://patents.google.com/patent/US8036886B2>
- US 6,912,495 (three-state excitation, expired 2023-11-28):
  <https://patents.google.com/patent/US6912495B2>
- MBE/IMBE/AMBE background and "the patent for IMBE has expired":
  <https://en.wikipedia.org/wiki/Multi-Band_Excitation>
- GPLv3 §13 (use with the AGPL):
  <https://www.gnu.org/licenses/gpl-3.0.html#section13>

## Update 2026-11-26: the reference code already exists on `c62/mega`

`master` of `n0p/OpenRTX-c62` only has APRS, DMR, M17 and TETRA. The
implementations of the modes this document evaluates are on **`c62/mega`** and
on the per-mode branches (`c62/rx-p25`, `c62/rx-nxdn`, `c62/rx-dstar`,
`c62/rx-fusion`, `c62/dstar-voice`, `c62/imbe`). Worktree used for the port:
`/home/n0p/src/OpenRTX-c62-mega`.

Port these, not the whole firmware:

| Mode | PHY / FEC | Vocoder | Host harness |
| --- | --- | --- | --- |
| NXDN48 | `openrtx/{include,src}/protocols/NXDN/{NxdnDefs,NxdnFec,NxdnPhy}` | `lib/dmr_vocoder` (AMBE+2) | `tests/platform/c62_nxdn_host.c` |
| P25 P1 | `openrtx/{include,src}/protocols/P25/{P25Defs,P25Fec,P25Phy,P25Tables}` | `lib/imbe_vocoder` (IMBE 7200x4400) | `tests/host/p25_phy_host` |
| D-STAR | `openrtx/{include,src}/protocols/DSTAR/{DStarDefs,DStarFec,DStarPhy,DStarSlowData}` | `lib/dstar_vocoder` (AMBE 3600x2400) | `tests/host/dstar` |
| YSF | `openrtx/{include,src}/protocols/YSF/{YsfPhy,YsfFrame,YsfMem}` | `lib/dmr_vocoder` (AMBE+2) | `tests/host/ysf_host` |

The PHY files take 48 kHz discriminator audio as `int16_t`, the same stream
the C62 audio path delivers; `core/psram_state.h` is the only non-protocol
dependency and becomes a local stub in the ESP32-P4 components. The C62
platform, RTX, UI and TX code are not portable and stay out.

Licensing: the PHY/FEC files are GPL-3.0-or-later; the IMBE and D-STAR
vocoders are GPL-2.0-or-later. Both can be combined with this AGPL-3.0-only
application under GPLv3 §13, keeping the original SPDX headers and recording
the provenance. `libtetra` is GPL-3.0-or-later, with its AGPL crypto part
disabled upstream.
