# dstar_rx

D-STAR **DV** receiver, phase 1: 48 kHz discriminator audio in, decoded radio
header and 96-bit DV frames out. Plain C11, no ESP-IDF headers in the component,
no allocation after `dstar_rx_create()`. Scope follows
`docs/digital-modes.md` §3.4 (D-STAR DV, phase 1: PHY, header, frames and slow
data; vocoder and application integration are out of scope).

This is a port of the OpenRTX D-STAR protocol code from branch `c62/mega`
(`openrtx/include/protocols/DSTAR/{DStarDefs,DStarFec,DStarPhy,DStarSlowData}.h`
and `openrtx/src/protocols/DSTAR/{DStarFec,DStarPhy,DStarSlowData}.c`), with the
DSP and protocol logic unchanged. The host transmitter fixture is a port of
`DStarTx.c` from the same branch, used only by the tests; the test harness is
based on `tests/host/dstar/dstar_host.c` (the FEC self-test, the
transmitter-to-receiver loopback and the slow-data checks). No files outside
`components/dstar_rx/` were modified: `main/` and the top-level `CMakeLists.txt`
are untouched.

* SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
* SPDX-License-Identifier: GPL-3.0-or-later

## Input and output

Input is **real discriminator audio at 48 kHz**, the same tap the DMR receiver
uses: GMSK baseband before de-emphasis, full scale `+-1.0` for `float` or
`+-32768` for `int16`. Positive deviation is a 1 by default; an inverted
discriminator is detected from the first header and corrected.

Output:

* one callback per radio header with a good P_FCS: flags, RPT2, RPT1, UR, MY,
  suffix (8/8/8/8/4 characters, trimmed and NUL terminated), Viterbi error
  count and frame-sync error count;
* one callback per 96-bit DV frame: frame index, resync flag, the 72 raw AMBE
  3600x2400 channel bits (9 bytes, air order, LSB first), the 24 de-scrambled
  slow-data bits and a level estimate;
* one callback per complete 6-byte slow-data block, with the 20-character text
  or NMEA/D-PRS sentence when that block completed one, and the repeated header
  copy when it passes its CRC;
* an end-of-transmission callback for the 48-bit end pattern (or the 42-frame
  resync timeout).

## What works

| Piece | State |
|---|---|
| GMSK 4800 Bd demodulation from 48 kHz discriminator audio | works: Gaussian matched filter (BT 0.5), 2:1 decimation to 24 kHz, 5 samples/symbol, block timing (64 symbols, 3 phases x 3 fractional offsets) |
| Frame sync | works: 15-bit `111011001010000`, Hamming distance <= 2, both polarities |
| Header | works: 660 soft bits, rate-1/2 K=3 Viterbi, 24-column de-interleave, PN de-scramble, CRC-16/X.25 (P_FCS), callsign/repeater fields |
| DV frames | works: 96 bits = 72 voice + 24 slow, 21-frame superframe, resync word `101010101011010001101000` with <= 2 errors |
| Voice payload | works: the 72-bit AMBE channel frame is delivered byte for byte; no vocoder (see below) |
| Slow data | works for the Icom/G4KLX block layout: 20-character text, NMEA GGA/RMC, D-PRS position (`$$CRC`), repeated header copy (CRC checked), filler ignored |
| Polarity | works: header decoded in both polarities; the CRC selects one and the choice is latched |
| End of transmission | works: exact 48-bit `AAAA...135E` end pattern after a 64-bit history fix, plus the resync-loss timeout |
| Allocation | one allocation in `dstar_rx_create()` (3,480 bytes on rv32; 3,528 on the x86_64 host), zero in `process_*()`; verified with `--wrap=malloc,free,calloc,realloc` |
| Portability | no ESP headers, no PSRAM attributes, no mutable BSS, no libm in the signal path; builds with the ESP32-P4 `riscv32-esp-elf-gcc` |

The host tests synthesise complete transmissions with the OpenRTX GMSK
transmitter (bit sync, frame sync, coded header, 60 frames, resync words, slow
data, end pattern) and assert:

* the header fields, CRC, sync errors and Viterbi errors;
* every voice frame against the D-STAR null AMBE frame;
* resync frames at indices 0, 21 and 42, and the end pattern;
* the 20-character message and the repeated header copy;
* FEC decoding with 0, 6 and 20 channel bit errors, and rejection of random
  soft bits;
* an inverted discriminator (decoded, polarity latched);
* a second of discriminator noise before the carrier and a 480 Hz carrier
  offset, in both polarities (header and every frame);
* noise-only and destroyed-header cases (no header; the frames after the
  first resync word arrive through late entry);
* the slow-data unit paths (text, NMEA, D-PRS) and allocation accounting.

## Changes against upstream: on-air compatibility

The upstream receiver and its test transmitter (`host/dstar_tx.c`) agreed
with each other and with no real radio, so every host test passed and nothing
sent by a real radio decoded.  Both were found on 2026-11-28 with an MMDVM
hotspot (WPSD) replaying recorded DCS traffic into the Tanmatsu:

* **Data sync word.**  The resync word of every 21st frame is
  `1010101010 1101000 1101000` on air, packed as `{0x55, 0x2D, 0x16}` (first
  bit = bit 0 of byte 0, as MMDVMHost's `DSTAR_DATA_SYNC_BYTES`).  The port
  compared the packed slow field with `0xAAB468`, which is the same word in
  MMDVM's shift-register order, and the test transmitter sent those bytes.
  Real transmissions never resynchronised; now `DSTAR_DATA_SYNC_LE` is used
  for the packed field and `DSTAR_DATA_SYNC` for the bit history.
* **Header interleaver.**  `nextSlot()` gives, for air bit *j*, the coded bit
  it carries.  The port used it the other way round in both the encoder and
  the decoder.  A real header (`testAirHeader`, 660 bits demodulated from the
  hotspot) now decodes with 2 Viterbi corrections and re-encodes to the air
  bits; the old code got about 80 and a CRC failure.

## Changes against upstream for an SDR front end

The C62 radio delivers a calibrated, squelched discriminator. An SDR delivers
noise between transmissions and a carrier that is rarely exactly on frequency,
and the upstream PHY lost almost every header that way:

* **Carrier offset.** Bits were sliced at zero; 500 Hz off (40 % of the
  deviation) lost everything. Each 64-symbol block now takes its mean as the
  DC estimate while hunting (during the 1010 bit sync that is exactly the
  offset) and follows it over ~200 ms inside a transmission.
* **Frame sync.** The 15-bit sync with two errors in either polarity matched
  noise about 35 times a second, and each false match spent the 137 ms of a
  header outside the hunt. The match now includes the last 16 bits of the bit
  sync (31 bits, three errors): about one false match a minute.
* **Late entry.** In the hunt the 24-bit data sync word (every 21st frame)
  also starts frame delivery, header or not; it has to match exactly, and one
  missed resync word ends a late entry.
* **Lost carrier.** Without an end pattern the PHY now goes back to the hunt
  after two missed resync words (840 ms) instead of 42.

## What is missing

* **AMBE vocoder.** The frame callback delivers the 72-bit AMBE 3600x2400
  channel frame, not audio. Decoding it needs an AMBE-2020 / `ambe3600x2400`
  vocoder (mbelib has one) plus the AMBE FEC that lives inside those 72 bits.
  The `dmr_rx` component's mbelib copy is the 2450 variant, so it cannot be
  reused as-is. There is no PCM output, no jitter buffer and no audio path.
* **Full slow data / CRC.** Fast data (`0x8n`) and code squelch (`0xCn`) are
  delivered as raw 6-byte blocks but not interpreted. The text is the
  20-character label only. The D-PRS parser handles position (`!`, `=`, `/`,
  `@`) but not every APRS extension (D-PRS course/speed/altitude fields are
  not decoded; NMEA RMC speed/course are). D-STAR defines no CRC at the
  slow-data block layer and no sequence number in the repeated header copy:
  the copy is validated with the header P_FCS and retried on the next repeat
  cycle, so one lost block can cost a cycle.
* **Application integration.** Nothing in `main/` or the top-level
  `CMakeLists.txt` was touched: there is no mode entry, UI, audio routing,
  de-emphasis/AGC, squelch or transmitter. The receiver is a component only.
* **D-STAR DD / DV fast data.** Only DV voice frames are handled.
* **Late entry.** The PHY hunts the 15-bit header frame sync, not the 24-bit
  data resync, so it must catch the start of a transmission. The repeated
  header copy in the slow data is a second copy after a valid coded header,
  not a way to join a call that is already in progress.
* **Off-air validation.** The tests use synthetic GMSK and the OpenRTX host
  transmitter. No D-STAR capture is checked into this repository, so real
  discriminator levels, clock drift and multipath are not covered by an
  automated test here. The demodulator normalises per timing block, but the
  input must not clip.
* **Thread safety.** One receiver belongs to one task. Callbacks run inline in
  the task that pushes samples and must be short; there are no locks.

## API

```c
#include "dstar_rx.h"

static void on_header(void *user, const dstar_rx_header_t *h)
{
    printf("%s -> %s via %s (%s)\n", h->my, h->ur, h->rpt1, h->sfx);
}

static void on_frame(void *user, const dstar_rx_frame_t *f)
{
    /* f->voice is the 72-bit AMBE 3600x2400 channel frame. */
    queue_ambe(f->index, f->voice, f->sync);
}

void start(void)
{
    dstar_rx_config_t cfg = { 0 };
    cfg.on_header = on_header;
    cfg.on_frame = on_frame;

    dstar_rx_t *rx = dstar_rx_create(&cfg);   /* one allocation */
    if (rx == NULL)
        return;

    /* for every block of discriminator audio at 48 kHz */
    dstar_rx_process_f32(rx, audio, n);       /* or dstar_rx_process_s16() */
}
```

`dstar_rx_reset()` drops sync, timing and counters but keeps the callbacks.
`dstar_rx_get_status()` returns samples, bits, frames, headers, CRC failures,
resyncs, EOTs, slow-data counters, polarity and state. `dstar_rx_instance_size()`
returns the allocation size (3,480 bytes on rv32; 3,528 on the x86_64 host).
`cfg.alloc`/`cfg.free`
replace `malloc`/`free` for a static pool; a mismatched pair falls back to the
system pair.

## Build and test

```sh
cd components/dstar_rx/host
make test      # builds and runs the host test binary
make riscv     # compile-only with the ESP-IDF riscv32 gcc, prints size
```

Host compiler flags are the requested ones:
`-std=c11 -O2 -Wall -Wextra -Werror -Wdouble-promotion`. The target build uses
`riscv32-esp-elf-gcc` (`esp-15.2.0_20251204`) with
`-march=rv32imafc_zicsr_zifencei -mabi=ilp32f -std=gnu17 -O2 -Wall -Wextra
-Werror -Wdouble-promotion`.

Measured on 2026-11-26:

```
$ make riscv
   text    data     bss     dec     hex filename
   3923       0       0    3923     f53 build/riscv/dstar_fec.o
   2490       0       0    2490     9ba build/riscv/dstar_phy.o
   2068       0       0    2068     814 build/riscv/dstar_rx.o
   3762       0       0    3762     eb2 build/riscv/dstar_slowdata.o
  12243       0       0   12243    2fd3 (TOTALS)
```

* Code: **12,243 bytes**, data **0**, BSS **0** (the instance is heap-allocated).
* Instance: **3,480 bytes on rv32** (3,528 on the x86_64 host), one allocation.
* Maximum stack frame from `-fstack-usage`: **560 bytes**
  (`dstar_header_decode`); `dstar_rx_process_f32` uses 304 bytes.

### Protocol verification

Constants were checked against JARL STD-7 ver 7.0 and the public MMDVM
`DStarDefines.h` (`DSTAR_DATA_SYNC_DATA = 0x00AAB468`,
`DSTAR_END_SYNC_DATA = 0xAAAA135E`, `DSTAR_SCRAMBLER_BYTES = 70 4F 93`). The
slow-data block layout and types follow G4KLX, *The Format of D-Star Slow Data*
(v0.2). The ported encoder's 660 on-air bits are bit-exact against
`DStarFec.c` from OpenRTX `c62/mega` for the same header, and the decoder
returns the same fields for the same soft bits.

## Port notes

Changes made while moving the OpenRTX code into this component:

* file-scope PHY/FEC state moved into `struct dstar_rx`; `PSRAM_STATE` and
  `core/psram_state.h` are gone, and no `dmr_golay.h` is needed (only the
  OpenRTX vocoder used it, and the vocoder is out of scope);
* `DStarSpeech.c` was not ported: phase 1 delivers the raw 72-bit AMBE
  channel frame, so no speech-layer helper is needed until a vocoder is
  integrated;
* the header decoder no longer builds 660-entry interleave and PN arrays on the
  stack; it derives the interleave position and PN bit on the fly, so its stack
  frame is 560 bytes instead of several kilobytes;
* `bitHist` is 64-bit: the upstream end-pattern check asked for 48 bits from a
  32-bit history (`(bitHist >> 16) == 0xAAAAAAAA` could never match), so the
  EOT callback never fired; the port checks the full `0xAAAAAAAA135E`;
* the Viterbi error counter is 16-bit (upstream used `int8_t` and clamped at
  127, which hides the real error count on a garbage header): a decoded header
  can report up to 660 changed channel bits;
* the absolute Q8 timing position is rebased by a multiple of the 512-sample
  ring before it can overflow `int32_t` (upstream would stop after about six
  minutes of continuous operation); ring indices and symbol timing are unchanged;
* the D-PRS longitude parser reads the 8-character `DDDMM.mm` field; the
  upstream code read seven characters and used the last decimal as the
  hemisphere;
* the slow-data accumulator keeps the last complete block for the callback and
  the repeated header copy is CRC-checked and retried;
* `dstar_rx_process_f32()` clips to `+-1.0` and converts to `int16` in 128-sample
  blocks; `dstar_rx_process_s16()` bypasses the conversion.

## Files

```
include/dstar_rx.h          public API
src/dstar_defs.h            JARL STD-7 constants (internal)
src/dstar_fec.h/.c          header pack/CRC/convolutional code/interleave/PN
src/dstar_phy.h/.c          GMSK demodulator, sync, header and frame state machine
src/dstar_slowdata.h/.c     slow-data blocks, text, NMEA/D-PRS, header copies
src/dstar_rx.c              public wrapper, callbacks, float/int16 input
host/dstar_tx.h/.c          OpenRTX GMSK transmitter fixture (tests only)
host/test_dstar_rx.c        unit, loopback and negative tests
host/Makefile               make test / make riscv
CMakeLists.txt              ESP-IDF component
```

## License

GPL-3.0-or-later. The ported files retain the OpenRTX copyright and SPDX
headers; see each file. This component is a derivative work of OpenRTX.
