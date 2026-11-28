# nxdn_rx — NXDN48 receiver (phase 1)

NXDN48 (Icom IDAS, Kenwood NEXEDGE) physical layer for the Tanmatsu receiver:
48 kHz discriminator audio in, 4800 bps / 2400 sym/s 4FSK out as raw voice and
data frames.

This component is **a port of the NXDN PHY already written for OpenRTX**, not a
new implementation:

    openrtx/include/protocols/NXDN/{NxdnDefs,NxdnFec,NxdnPhy}.h
    openrtx/src/protocols/NXDN/{NxdnDefs,NxdnFec,NxdnPhy}.c

    SPDX-FileCopyrightText: 2026 OpenRTX Contributors
    SPDX-License-Identifier: GPL-3.0-or-later

Those six files are kept as close to the original as the port allows: the only
source edits are the `phy` object moving from a static `PSRAM_STATE` instance
to a heap allocation (`nxdnPhy_create()`/`nxdnPhy_destroy()`), the accessor
signatures that follow from it, and the `#include` paths. `src/core/psram_state.h`
is a local stub of the one upstream header they depend on. `OpMode_NXDN.cpp`,
`NxdnTx`, `NxdnSpeech`, `NxdnStatus` and the vocoder are **not** copied.

The test material also comes from OpenRTX: `tests/platform/c62_nxdn_host.c` as
the reference harness and `tests/unit/assets/nxdn_air_frame.wav` as the air
capture (`host/assets/`).

## Status

Phase 1: demodulation and framing. It decodes frames, it does not produce audio.

### What works

* **Input**: signed 16 bit 48 kHz discriminator samples (`nxdn_rx_process_s16`)
  or float in the −1…+1 range (`nxdn_rx_process_f32`), any block size, no
  alignment requirement. No AGC, no de-emphasis, no DC blocker: the same
  contract as `dmr_rx`, so it takes the output of `fmdisc_run()` directly.
* **Matched filter**: 161 tap root-raised-cosine, α = 0.2, evaluated at 24 kHz
  and applied to the 2× decimated stream.
* **Symbol timing**: acquisition searches the sample phase over ±1 symbol,
  then tracks the grid frame by frame; 100 ppm of clock error is tracked
  indefinitely (test covers 100 ppm over 4 frames plus a fractional sample
  delay).
* **Level estimation**: DC and a linear drift term plus a 4-means fit, so a
  static frequency offset and a slow DC ramp are handled. Measured on a
  2600 LSB deviation: 200 LSB of DC (7.7% of the outer level) decodes 4/4
  frames with at most one wrong dibit, 400 LSB still syncs but 13–33% of the
  dibits slice wrong, and from 600 LSB frames start to be lost. A DC blocker
  in front of the component is worth having.
* **Frame sync**: NXDN FSW `CDF59` (10 symbols, 20 bits) with a 1 bit error
  budget and a sign-only score gate. Both discriminator signs are tried; the
  caller can force one (`nxdn_polarity_t`). `NXDN_POLARITY_AUTO` starts on the
  PHY's native sign and flips after three consecutive clean frames (EVM at
  most 0.18) with a bad LICH parity. It never latches and has no trial limit:
  it used to latch on the first frame that passed, and on an open channel that
  was a false sync on noise (they pass the 4-bit parity half the time), so a
  TS 1-A signal after noise never decoded. The wrong sign still passes the
  parity now and then, so AUTO can take a transmission or two; a front end
  whose sign is known should set it (an SDR's discriminator is TS 1-A:
  `NXDN_POLARITY_INVERTED`).
* **LICH**: 8 dibits, 7 control bits, even parity over the top 4. Reported with
  the raw byte, the parity result, RF channel type, USC, steal and direction.
* **Scrambler**: 9 bit LFSR (`X⁹+X⁴+1`, seed from TS 1-A table 4.6-1),
  reset per frame, 182 dibits, FSW/guard/preamble untouched.
* **SACCH**: 60 bits, K = 5 rate 1/2 convolutional code (G1 = 1+D³+D⁴,
  G2 = 1+D+D²+D⁴), the `111111`/`110110` puncture, depth 5 interleave and
  CRC-6. Reported as 8 SR bits + 18 layer-3 bits plus an `ok` flag.
* **VCH**: four 72 bit voice blocks per frame, unpacked into four 9 byte
  AMBE+2 3600×2450 frames (the bit layout is the DMR one, as in the standard).
* **UDCH**: the 348 raw payload bits of a data frame.
* **Status**: counters for decoded/dropped frames, LICH errors, voice frames,
  AMBE frames, SACCH blocks, sync acquired/lost, plus the last frame's sync
  error count, score, EVM and symbol position.
* **Several receivers** can coexist: all state is one heap block per instance,
  nothing is static. No allocation after `nxdn_rx_create()`.

### What is missing

* **FEC and interleaving beyond the SACCH.** The LICH has parity only and the
  VCH has no air-interface FEC at all (the standard leaves it to the vocoder),
  so a single wrong dibit corrupts an AMBE+2 frame. FACCH1 (144 bits) and
  FACCH2 (348 bits) payloads are delivered as raw bits: their de-interleaving,
  CRC and layer-3 parsing are not implemented. The 4-frame SACCH superframe
  (4 × 18 bits = 72 bits of layer-3) is not assembled either; upstream does it
  in `OpMode_NXDN::onFrame`, out of scope here.
* **AMBE+2 vocoder.** No audio. The component hands out the 9 byte frames and
  stops there; `components/dmr_rx` already carries mbelib
  (`ambe3600x2450`) if a later phase wants to reuse it.
* **Application integration.** `main/` is untouched: no mode entry, no UI, no
  squelch, no `dec_*` hook in `main/radio.c`, no RAN filter, no alias/L3
  decoding.
* **NXDN96** (4800 sym/s, 9600 bps). Only NXDN48 is implemented.
* **Transmit.** Nothing.
* **Equaliser.** None, and the matched filter is truncated at ±4 symbols, so
  the residual EVM on a clean signal is around 0.07–0.09 and roughly one frame
  in two carries 1–2 wrong dibits out of 182. The LICH and the SACCH survive
  that (parity and coding), the VCH does not.

### Polarity

The ported PHY keeps the OpenRTX front end's sign convention, which is the
negation of TS 1-A Table 3.3-1 (`01` = +1050 Hz … `11` = −1050 Hz). A signal
generated to the letter of the standard therefore decodes through the negated
hypothesis; `nxdn_rx.h` exposes `NXDN_POLARITY_NORMAL` / `_INVERTED` /
`_AUTO` and the delivered frame carries `inverted`. The default, `_AUTO`,
handles both signs without help. The ported sources were left as they are so
that their output stays byte-comparable with the OpenRTX reference dump.

## API

```c
#include "nxdn_rx.h"

nxdn_rx_config_t cfg;
nxdn_rx_config_default(&cfg);
cfg.on_frame = my_cb;          /* may be NULL */
cfg.user     = my_ctx;
nxdn_rx_t *rx = nxdn_rx_create(&cfg);   /* the only allocation */

nxdn_rx_process_s16(rx, pcm48k, n);     /* from fmdisc_run() */
nxdn_rx_destroy(rx);
```

`nxdn_frame_t` carries the frame type (`CONTROL`, `VOICE`, `VOICE_FACCH`,
`DATA`, `IDLE`), the LICH fields, `lich_parity_ok`, `sacch_ok` +
`sacch_sr`/`sacch_bits[]`, the four AMBE+2 frames, the 348 payload bits and the
demodulator quality (`score`, `evm`, `sync_errors`, `symbol`, `inverted`).

`nxdn_rx_status_t` is a pollable snapshot; `nxdn_rx_state_size()` reports the
size of the single allocation.

By default frames whose LICH parity fails are dropped (`cfg.drop_bad_lich = 1`),
the way `OpMode_NXDN` does before handing a frame to the vocoder: a bad LICH
means the frame type and the voice position are unknown, and a false sync on
noise almost always lands there. Clear the flag to see everything the
correlator emits.

## Tests

    make -C host test     # builds and runs host/build/test_nxdn
    make -C host bench    # throughput

`host/` is plain C11 with no ESP-IDF and no external dependency beyond libm.
`host/nxdn_gen.c` is a NXDN48 transmitter written for the tests: FSW, LICH
(parity), SACCH (convolutional code, puncture, interleave, CRC-6), the
scrambler and RRC pulse shaping with a configurable channel (noise, DC,
fractional sample delay, clock error, sign).

The suite ends with a summary line; the current output is

    1261 checks, 0 failed

It covers, in this order:

* `[constants]` — FSW, the TS 1-A symbol map, the scrambler's 182 bit mask, and
  round trips of the LICH, SACCH and VCH codecs.
* `[air capture]` — `assets/nxdn_air_frame.wav` (1.5 s of real NXDN48 off the
  air) must decode to 18 frames, 72 AMBE frames, 18 good SACCHs, and every
  field and AMBE frame must match `assets/nxdn_air_frame.ref.txt`, a dump
  produced by the *unmodified* OpenRTX sources.
* `[synthetic]` — frames generated from scratch:
  * one clean voice frame, compared exactly: type, LICH, SACCH (SR + 18 bits),
    and the four AMBE+2 frames;
  * one clean UDCH frame, 348 payload bits (one bit of this particular random
    payload lands on a slicer boundary; the test allows one and prints the
    count);
  * control channel and idle superframe classification, and the steal variants;
  * six frames back to back, symbol spacing checked to be exactly 192;
  * a static frequency offset (200 LSB of DC on a 2600 LSB deviation);
  * noise 700 LSB + 200 LSB DC + 0.37 sample delay + 100 ppm at once: 4/4
    frames, LICH and SACCH intact, ≤ 16/182 dibits wrong in the raw VCH;
  * a weak signal (100 LSB deviation, 6 LSB of noise);
  * polarity: native, TS 1-A through `NXDN_POLARITY_INVERTED`, and `_AUTO`
    learning the sign (the first three frames are dropped, the rest decode);
  * chunk sizes 1, 7, 480, 960 and 4800 samples give identical results;
  * negative cases: noise only, DC only, silence, half a frame, a destroyed
    sync word, a broken LICH parity (dropped by default, delivered and flagged
    with `drop_bad_lich = 0`), a destroyed SACCH (flagged, the voice still
    comes out) and a destroyed VCH;
  * API: NULL pointers and NULL/empty buffers, NaN and infinity in the input,
    no callback at all, and `reset()` dropping the state while keeping the
    callback.

## Throughput and size

Host, `-O2`, x86-64 (`make -C host bench`, best of 50 runs):

    synthetic : 30.4 Msample/s   633 x real time   2.8 us per 48 kHz block (300 frames)
    air       : 31.5 Msample/s   656 x real time   2.5 us per 48 kHz block (900 frames)

riscv32, ESP-IDF toolchain `riscv32-esp-elf-gcc 15.2.0`, ESP32-P4 flags
(`-march=rv32imafc_zicsr_zifencei -mabi=ilp32f -O2 -ffunction-sections`),
`-Wall -Wextra -Werror -Wdouble-promotion`:

    NxdnDefs.o     text 153   data 0   bss 0
    NxdnFec.o      text 2617  data 0   bss 0
    NxdnPhy.o      text 5318  data 0   bss 0
    nxdn_rx.o      text 1684  data 0   bss 0
    total          text 9772  data 0   bss 0

`text` includes `.rodata` (the FSW and the 23 byte scrambler table). BSS is
zero: the whole receiver is one 12 440 byte heap block taken by
`nxdn_rx_create()`, so `.data`, `.bss` and PSRAM all stay untouched and the
component can be built with or without PSRAM.

## Building

    idf.py build

The component's `CMakeLists.txt` registers the four sources and forces `-O2`
and `-Wdouble-promotion` on them; there are no dependencies on other
components.

## Licence

GPL-3.0-or-later, inherited from OpenRTX: the ported files keep their
original `SPDX-FileCopyrightText: 2026 OpenRTX Contributors` headers and the
facade is under the same terms. `host/` (the harness, the synthetic
transmitter and the bench) is new code, also GPL-3.0-or-later for simplicity.
`host/assets/nxdn_air_frame.wav` is the OpenRTX test capture and
`host/assets/nxdn_air_frame.ref.txt` was dumped from the unmodified OpenRTX
sources with `tests/platform/c62_nxdn_host.c`.
