# tetra_ul

TETRA (ETSI EN 300 392-2) **uplink** (mobile station to base station) receive
chain, phase 1: complex baseband in, uplink bursts and channel-decoded blocks
out. Standalone by design — it shares no state and no source file with the
downlink receiver `../tetra_rx`, and the two can be enabled independently. No
dependencies besides libm. Licence: AGPL-3.0-or-later; the per-burst
demodulator is a port of OpenRTX `openrtx/src/protocols/TETRA/TetraDemod.c`
(GPL-3.0-or-later), see *Design*.

## API (`include/tetra_ul.h`)

```c
tetra_ul_cfg_t cfg = { .on_burst = on_burst, .user = ctx };
tetra_ul_t *ul = tetra_ul_create(&cfg);          /* the only allocation */
tetra_ul_set_cell(ul, mcc, mnc, colour_code);    /* needed for descrambling */
tetra_ul_process_cf32(ul, iq, n_complex);        /* any block size */
tetra_ul_get_status(ul, &st);                    /* from the callback too */
tetra_ul_reset(ul);                              /* after retuning */
tetra_ul_destroy(ul);
```

Input: interleaved I,Q at 72 000 Hz (4 samples per symbol), one 25 kHz uplink
carrier within about ±3 kHz of 0 Hz, any block size, any scale. The library
does the matched filtering (RRC, alpha 0.35), level gating, burst acquisition
and timing, so a loose pre-filter is enough; whatever decimates to 72 kHz must
suppress carriers at ±75 kHz, which alias to ∓3 kHz.

The burst callback (synchronous, valid during the call only) carries the burst
type and training sequence, the relative slot phase, sync score, carrier
offset and SNR, the demodulated soft bits, and one or two blocks with their
logical channel, decoded payload bits and CRC / parity result. Nothing above
the lower MAC is parsed.

The uplink carries no cell identity, so the scrambling code cannot be learned
from it: without `tetra_ul_set_cell()` blocks are decoded unscrambled, which is
correct only for a synthetic signal.

## What is implemented

| stage | what |
|---|---|
| front end | 41-tap RRC matched filter, optional one-pole DC blocker, one-sample differentials normalised to unit phasors |
| acquisition | per-symbol differential `d4[n] = y[n]·conj(y[n-4])` correlated against the three uplink training sequences, one peak tracker per burst type, pre-burst/head power coverage gate, ±1 sample timing refinement |
| demodulation | integrate-and-dump over one symbol, LS gain/offset fit, 9-tap symbol-spaced NLMS equaliser, soft bits, phase error, carrier offset |
| burst split | CB (103 symbols, `x` at 44), NUB with `n` (231, `n` at 110), NUB with `p` (231, `p` at 110) |
| channel decoding | descrambling (cell identity required), de-interleaving, RCPC 2/3 depuncturing + 16-state Viterbi, CRC-16 (SCH blocks); TCH/S full slot: 24×18 de-interleaving, depuncturing, Viterbi, 8-bit speech parity check |

Reported blocks per burst:

| burst | block 1 | block 2 |
|---|---|---|
| CB (`x`) | SCH/HU, 92 bits, CRC-16 | — |
| NUB (`n`) | SCH/F, 268 bits, CRC-16, or TCH/S full slot, 274 bits, parity | — |
| NUB (`p`) | SCH/HD, 124 bits, CRC-16 | SCH/HD, 124 bits, CRC-16, or half-slot TCH/S: **detected, not decoded** |

## What is missing (phase 2)

- **Half-slot speech decoding** (EN 300 395-2 clause 5.6): the burst is
  detected and named, the 274 type-1 bits are not produced. The downlink
  component does not have it either.
- **Vocoder**: full-slot speech stops at the 274 channel-decoded type-1 bits.
  The ACELP codec (EN 300 395-2 reference source) is not redistributable and
  is not in this repository; `../tetra_codec` builds it when the user supplies
  the ETSI archive.
- **Frame stealing** on a stolen half slot, and encryption: blocks are decoded
  as clear, an encrypted block simply fails its CRC.
- **Upper MAC / CMCE**: no MAC-U PDU parsing, no addressing, no reassembly.
- **No uplink slot grid and no AACH/BSCH** (neither exists on the uplink), so
  `slot` is a relative phase derived from the burst timing, and there is no
  TDMA time reference; timing and carrier offset are estimated per burst, there
  is no tracking loop across bursts.
- **Application**: the component is not wired into `main/` yet, by design for
  phase 1. `components/tetra_ul` is registered in the ESP-IDF build, nothing
  else builds it.

## Design

| part | file | origin |
|---|---|---|
| front end, acquisition, burst split, block decoding glue, status | `src/tetra_ul.c` | written for this component |
| per-burst pi/4-DQPSK demodulator: integrate-and-dump, decision, LS gain/offset fit, 9-tap NLMS equaliser, soft bits | `src/tetra_ul_demod.c` | port of OpenRTX `openrtx/src/protocols/TETRA/TetraDemod.c`, `SPDX-FileCopyrightText: Copyright 2020-2026 OpenRTX Contributors`, `GPL-3.0-or-later`. Adapted to 4 samples/symbol complex IQ instead of 2.667 samples/symbol discriminator output; the polyphase interpolator is replaced by a linear interpolation of the integrated value |
| CRC-16, scrambler, interleaver, RCPC 2/3 depuncturing, Viterbi, TCH/S parity and puncturing | `src/tetra_ul_chan.c` | written for this component, algorithms and tables from EN 300 392-2 clause 8.3 and the same ones `tetra_rx` uses (`src/tetra_tch.c`, `src/tetra_viterbi.c`), which come from osmo-tetra |

All state is in one `struct tetra_ul`; the hot path is single-precision float
only, and `-Wdouble-promotion` is on for both the host and the IDF build.

### Why the acquisition looks the way it does

- Correlating the *one-sample* differential is wrong: it is a quarter of a
  symbol step modulated by the pulse shape, and the score of a clean burst
  peaks at 0.79. The product of four consecutive one-sample differentials
  telescopes to `y[n]·conj(y[n-4])`, which at the symbol instant is the
  pi/4-DQPSK constellation point itself: 0.94 to 1.00 on the same signals.
- The differentials are stored as unit phasors, so `d4` has exactly unit
  magnitude and the score does not depend on the input level; the raw level is
  kept separately for the coverage gate.
- The 22-bit `n` sequence is a sub-sequence of the 30-bit `x` sequence
  (`n == x[5..26]`), so an `n` hypothesis over a control burst scores 1.0 at a
  burst start 71 symbols early. With one global peak that phantom wins, fails
  the coverage gate and the real burst is lost; hence one peak tracker per
  burst type, each validated on its own.
- Unit-phasor differentials turn the noise floor into unit-amplitude symbols,
  so a 22-symbol correlation over noise can reach 0.85. The coverage gate
  therefore requires the power at the training symbols to stand 3× above the
  power just before the burst, which is what a random access burst does (it
  arrives after a guard band) and a noise run does not.

## Tests

```
make -C host test     # round-trip tests, no files needed
make -C host riscv    # compile check with the ESP32-P4 toolchain, -Werror
```

The host tests synthesise the three uplink bursts (pi/4-DQPSK + RRC, encoded
with the same channel coding), put them in a slot structure and check the
decoded bits: `53 checks, 0 failures`.

- clean NUB `n` / SCH/F: sync score 1.000, SNR 31.7 dB, carrier offset −2 Hz,
  payload recovered bit-exactly
- impaired (+1200 Hz, AWGN at 20 dB): score 0.992, offset 1201 Hz, BER 0/462
- CB / SCH/HU, NUB `p` / SCH/HD, TCH/S full slot, cell identity set and unset,
  digital silence, noise only, truncated bursts, 37-sample chunks (`tetra_ul_process_cf32`
  called with odd block sizes must give the same bits), two bursts in one buffer

An out-of-tree sweep of the same generator (AWGN, 20 bursts per point) gives
20/20 burst detection down to Eb/N0 = −4 dB, CRC-clean blocks from 6 dB, and
**no false alarm in 240 slots** of noise at any level from digital silence to
sigma 0.1.

The generator shares the tables with the decoder, so these tests prove
self-consistency and robustness, not conformance: no uplink recording was
available to check against.

## Cost

| | |
|---|---|
| heap | one block, `sizeof(struct tetra_ul)` = 22 128 bytes on RV32 |
| static | .data 0, .bss 0 (constant tables are built at create) |
| code | 11 060 bytes of text on RV32 at -O2 (three objects, before linker garbage collection) |
| stack | `tetra_ul_process_cf32` 192 bytes, `viterbi` 272, `ul_feed_range` 160 (RV32 `-fstack-usage`) |
| host CPU (x86-64) | 33 ns per sample searching (417 × real time); a burst costs about 290 µs including demodulation and channel decoding |

## Limits

- TMO uplink, pi/4-DQPSK, 25 kHz only. No DMO, no TEDS, no uplink packet data.
- One burst at a time: while a burst is being demodulated nothing else is
  searched, which is what the uplink needs (one MS per timeslot) but means two
  overlapping bursts are not separated.
- Acquisition assumes the burst is preceded by a guard band, as a random access
  burst is. A burst that starts on top of another transmission is not found.
- The scrambling code must come from a downlink decode; the uplink cannot
  learn it.
- Tested with static channels only (AWGN, carrier offset, level changes, block
  sizes); no fading model, no multipath beyond the per-burst 9-tap equaliser.
