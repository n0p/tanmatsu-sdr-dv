# ysf_rx

Yaesu System Fusion (C4FM) **receive-only** decoder, phase 1: 48 kHz FM
discriminator in, raw System Fusion frames out. Plain C11, no dependency
beyond libc / libm, no ESP-IDF header included by the sources.

This is a port of the System Fusion receive chain of
[OpenRTX](https://github.com/OpenRTX/OpenRTX) as it stands in the `c62/mega`
branch (`openrtx/src/protocols/YSF/YsfPhy.c`, `YsfFrame.c` and the headers
`YsfPhy.h`, `YsfFrame.h`, `YsfMem.h`). The PHY, the sync search, the frame
clock and the frame layer are theirs; the C API, the float input path, the
single-allocation instance, the stand-alone Golay decoder and the host tests
are new here. `YsfTx.c`, `YsfSpeech.c` and the vocoder were deliberately not
ported.

Licence: **GPL-3.0-or-later**, Copyright 2026 OpenRTX Contributors and the
Tanmatsu contributors. Every file carries an SPDX tag and the attribution.
The application that links this component is AGPL-3.0-only; AGPLv3 section 13
allows combining it with GPLv3 code, and the GPL part stays GPL.

## What works

* **C4FM demodulation** at 4800 sym/s (10 samples per symbol), four levels.
  The inner/outer levels and the DC offset are estimated from each frame's own
  statistics, so gain, offset and input scale do not need calibration; the
  input may be any consistent scale of the discriminator output (nominally
  radians, `+-pi`, as `fmdisc_run()` in `main/dsp.h` produces).
* **RRC(0.2) matched filter** on the input, 81 taps, unity DC gain. OpenRTX
  can omit it because the radio's IF filter has already shaped the signal; an
  SDR has nothing after the channeliser, and without it the residual ISI of an
  unmatched RRC limits the slicer even at high SNR.
* **Sync**: the 20-symbol pattern `D471C9634D` (40 bits, section 4.1(3) of the
  standard), correlated on symbol sign, up to 3 of 20 symbols may differ. A
  second pass verifies levels and bits so noise does not acquire. When locked,
  the next sync is searched +-8 samples around the prediction and the timing is
  coasted for up to 3 frames; 10 frames without sync drop the lock and the
  receiver hunts again in 5-sample steps.
* **Frames**: 480 dibits / 960 bits / 100 ms, delivered as 480 dibits and as
  120 packed bytes, with the sample index of the first sync symbol, the sync
  error count and an EVM percentage.
* **FICH**: Viterbi K=5 R=1/2 (`0x19` / `0x17`), four Golay(24,12) codewords
  (generator `0xC75`, up to 3 bit errors each) and the CRC-16 (`0x1021`, init
  0, final inversion). Every field of the 32 information bits is exposed: FI,
  CS, CM, BN, BT, FN, FT, the reserved bit, Dev (wide/narrow deviation), MR,
  VoIP, DT, SQL type and the 7-bit SC / DG-ID. Frames whose FICH fails are
  still delivered, with `fich.valid = 0`, and carry the Viterbi metric and the
  Golay error count so the failure can be classified.
  (The phase-1 brief mentions "DTX" and "HN" fields. The published FICH,
  table 4-1 of the standard, has no such fields; the 32 bits are the ones
  listed above and all of them are decoded.)
* **Data channel**: the four callsigns (destination, source, uplink, downlink,
  trimmed to 10 characters), text messages in 10- and 20-character blocks with
  block reassembly and a completion flag, per-block CRC-16, and per-slot
  PN(9,5) whitening (`0x1C9`).
* **Voice slots**, raw bits, no vocoder:
  * V/D mode 1 (DT 0): 36 dibits CSD + 36 dibits voice per 20 ms slot, the
    72-bit AMBE+2 channel frame;
  * V/D mode 2 (DT 2): 20 dibits DCH (40 bits, two characters) + 52 dibits
    voice per slot, from which a 49-bit AMBE+2 payload is reconstructed with
    the majority vote and reordering of the original code.
* **Status**: sync state, last sync errors / EVM, frames, FICH ok/bad, voice
  slots, unsupported slots, data blocks, text messages.
* **One allocation** in `ysf_rx_create()` and nothing afterwards; `process`
  is allocation-free (proved with `--wrap=malloc` in the tests). Two receivers
  can coexist: all state is inside the instance, nothing is `static`.

Verified on synthetic C4FM and on two real recordings (see *Verification*).

## What is missing

* **FEC on the voice channel is not applied.** The slots are handed over as the
  72 raw bits (V/D 1) or the reconstructed 49 bits (V/D 2) that the air
  carries; no attempt is made to correct them. A 49-bit AMBE+2 payload has no
  external FEC in this layer, and the 72-bit V/D 1 frame keeps whatever
  protection its own layout has. Expect a raw bit error rate, not clean voice.
* **No AMBE+2 vocoder.** Decoding 2450 bps AMBE+2 to PCM is patent-encumbered
  (see `docs/digital-modes.md`, MBE patents) and is out of scope, as is
  `YsfSpeech.c` from the original tree. The component stops at bits.
* **No transmit path** (`YsfTx.c` not ported), no Wires-X / relay control, no
  DG-ID filtering (the DG-ID is decoded and exposed, not acted upon), no AFC,
  no squelch or audio output.
* **Voice FR (DT 3) is not decoded**: 144 bits per slot are counted in
  `unsupported` and skipped.
* **Text messages have never been seen over the air** in any capture used
  here; the block layout follows the original code and is exercised only by
  the synthetic encoder. Treat `text` as unverified on real signals.
* **No application integration**: `main/` is untouched, no `demod_mode_t`
  entry, no UI, no CMake change outside this component. That is deliberate for
  phase 1.
* **No PSRAM placement**: the original's `YSF_EXT_RAM` (which put the sample
  ring in PSRAM on the C62) is defined empty in `src/ysf_mem.h`; the whole
  instance is a normal allocation.
* No diversity, no dual watch, no metadata beyond the FICH/DCH fields above.

## API

```c
#include "ysf_rx.h"

static void on_frame(void *user, const ysf_frame_t *f)
{
    if (f->fich.valid && f->fich.dt == YSF_DT_VD_MODE2)
        for (unsigned i = 0; i < f->voice_count; i++)
            play_or_store(f->voice[i].bits, f->voice[i].nbits);
}

ysf_rx_config_t cfg = { .frame_cb = on_frame };
ysf_rx_t *rx = ysf_rx_create(&cfg);       /* the only allocation */

ysf_rx_process_f32(rx, samples, n);       /* 48 kHz, float, any block size  */

ysf_rx_status_t st;
ysf_rx_get_status(rx, &st);
ysf_rx_reset(rx);                         /* after a retune                */
ysf_rx_destroy(rx);
```

`ysf_rx_config_t` also takes optional `alloc` / `free` callbacks, used once in
`create` and once in `destroy`. The callback runs synchronously inside
`ysf_rx_process_f32`, in the caller's task; the library does no locking.

The first four symbols after `create()` or `reset()` fall inside the matched
filter warm-up and are not usable. A continuous stream never notices; a stream
that starts exactly on a frame boundary may lose that one frame's sync (the
next frame is 100 ms later).

## Signal chain and constants

```
float 48 kHz --> RRC(0.2) matched filter --> ring (7360 samples)
     --> hunt / track 20-symbol sync --> slice 480 symbols at 10 sps
     --> 480 dibits --> FICH (deinterleave, Viterbi, Golay, CRC)
                    --> payload by DT: CSD/DCH (PN95, CRC) + voice slots
```

| Constant | Value | Source |
|---|---|---|
| Symbol rate | 4800 sym/s, 2 bits/symbol, 9600 bit/s | standard, section 3 |
| Frame | 480 symbols / 960 bits / 100 ms | standard, section 4 |
| Sync | 40 bits `D471C9634D`, 20 symbols | standard, section 4.1(3) |
| C4FM map | 00 -> +1, 01 -> +3, 10 -> -1, 11 -> -3 | standard, table 3-1 |
| Deviation (wide) | +-900 Hz (inner), +-2700 Hz (outer), max +-4950 Hz | table 3-1, section 3.3(8) |
| Deviation (narrow) | +-450 Hz / +-1350 Hz (Dev = 1) | table 3-1 |
| FICH | 32 info + 168 check bits = 200 | section 4.1(4), table 4-1 |
| FICH check | CRC-16 `0x1021` -> 4x Golay(24,12) `0xC75` -> K=5 R=1/2 | section 4.5(1) |
| DCH | 360 bits/frame, PN(9,5) `0x1C9`, CRC-16 per block | sections 4.1(5), 4.5(2) |
| Voice | V/D 1: 72 bits/slot; V/D 2: 49 bits/slot; Voice FR: 144 bits/slot | sections 4.1(7), 4.2.2(7) |

The slicer never uses the absolute deviation: it estimates the inner and outer
levels per frame, so the same code works for wide and narrow deviation, and for
any discriminator gain. The Dev bit is reported, not used.

Note for readers of `docs/digital-modes.md`: that study quotes +-1.8 kHz and
+-5.4 kHz for YSF. The published standard (table 3-1) says +-0.9 kHz and
+-2.7 kHz for wide deviation, half of that for narrow, and +-4.95 kHz maximum;
the port follows the standard and, in any case, does not depend on the values.

## Verification

### Host tests

```
$ cd host && make test
...
154 checks, 0 failures        # test_fec
...
47 checks, 0 failures         # test_rx
```

`test_fec` checks the codec blocks in isolation against independent
implementations: all 4096 Golay codewords with every single-bit error
(98 304 cases), all 10 626 four-bit error patterns rejected, a sample of
weight-2/3 patterns corrected, CRC-16 against a bit-by-bit reference over 200
messages, the convolutional encoder impulse response, the 20x5 and 20x9
interleavers round trip, FICH clean / one-dibit / heavy damage, and the DCH
callsign and voice-slot layouts.

`test_rx` drives the public API end to end with a separate C4FM encoder (own
CRC, Golay, convolutional code, PN95, interleaver and an RRC(0.2) modulator)
and a `--wrap=malloc` pair that fails the test if `process` allocates or if a
receiver costs more than one allocation. Cases: a clean frame; noise + DC
offset + gain + 150 ppm clock; three back-to-back frames; 14 dB SNR; 2 s of
noise only (no frame may be delivered); damaged sync (3 bad symbols acquire,
4 do not); a destroyed FICH (frame delivered, `valid = 0`); reset in the middle
of a frame; text reassembly over two blocks; callsigns and status counters;
and the allocation count (1 malloc, 1 free).

The tests also pass under `-fsanitize=address,undefined` (no reports).

### Real signals

`host/testdata/Yaesu_sys_fusion.wav` is a 9.30 s recording from sigidwiki
(`https://www.sigidwiki.com/images/2/26/Yaesu_sys_fusion.wav`), 16-bit stereo
48 kHz, fed as-is (the CLI takes the left channel):

```
$ ./build/ysf_rx_file testdata/Yaesu_sys_fusion.wav --quiet
446590 samples (9.30 s), 91 frames, 87 FICH ok, 4 FICH bad
424 voice slots, 86 data blocks, 0 text messages, synced=1

$ ./build/ysf_rx_file testdata/Yaesu_sys_fusion.wav | sed -n '7p'
#7 t=0.80s sync=0 evm=3% FI=1 CS=2 CM=1 BN=0 BT=0 FN=1 FT=7 Dev=0 MR=2 VoIP=1 \
   DT=2 SQL=0 DGID=0 (DG-ID) DEST="*****F0XHI" SRC="N8KDR-TERY" voice=5
```

The four bad FICH frames are the first ones after the receiver settles; from
frame 6 on the decoder stays locked with 0 sync errors and 3-4 % EVM, recovers
the destination and source callsigns and V/D mode 2 voice slots.

A second, independent capture (dsdcc's `samples/ysf_f5zoo.dis`, raw int16
48 kHz, 44 s, not shipped) gives 340 frames, 326 FICH ok, 711 voice slots and
327 data blocks.

What this does **not** prove: that the voice bits are intelligible (no
vocoder), that the text messages are right (never seen on the air), or that
the bit error rate is low enough for a real vocoder at sensitivity. Those need
an AMBE+2 decoder and a known-good transmitter.

### Target build

```
$ make riscv
   text    data     bss     dec     hex filename
   3586       0       0    3586     e02 build/riscv/ysf_frame.o
    456       0       0     456     1c8 build/riscv/ysf_golay.o
   3696       0       0    3696     e70 build/riscv/ysf_phy.o
   2220       0       0    2220     8ac build/riscv/ysf_rx.o
   9958       0       0    9958    26e6 (TOTALS)
```

9 958 bytes of code, no `.data`, no `.bss`: all state lives in the instance,
which is 20 840 bytes (`sizeof(struct ysf_rx)`: 14 720 for the sample ring,
3 788 for the frame layer, 1 072 for the frame handed to the callback, 648 for
the matched filter). Worst-case stack, from `-fstack-usage`: 2 112 bytes in
`emit()` (frame assembly), plus 640 in `ysf_frame_decode()`, 1 040 in the DCH
decoder and 576 in `ysf_rx_process_f32()`; the deepest chain is about 4.6 kB.

The RISC-V build uses `-march=rv32imafc_zicsr_zifencei -mabi=ilp32f -O2
-Wall -Wextra -Werror -Wdouble-promotion`; it is a compile and size check, not
a run (no hardware here).

## Differences from the original

* State is per instance (`struct ysf_phy`, `struct ysf_frame_layer` inside
  `struct ysf_rx`) instead of file-scope statics, so two receivers work and the
  library is reentrant per instance.
* The sample position is Q16.16 in an `int64_t` instead of a `float`; a float
  is exact only to 2^24 samples (5.8 minutes at 48 kHz) and the error grows
  with the stream length.
* The ring is addressed from the write pointer, which keeps the index 32-bit
  on the target.
* `YSF_EXT_RAM` is empty (see above).
* Golay(24,12) is a local, table-free decoder (`src/ysf_golay.c`) instead of a
  call into the DMR vocoder tree.
* `snapshot()` is defined in the active branch; in the original it sits inside
  the `#else` of `CONFIG_YSF`, so a build without the flag would not link.
* The input gets the RRC matched filter described above.
* The FICH failure path reports the Viterbi metric and the Golay error count.
* Fixed-width counters wrap explicitly and every buffer bound is checked
  against the frame size, so a truncated frame cannot read past the ring.

## Files

```
include/ysf_rx.h        public API
src/ysf_rx.c            float input, matched filter, frame assembly, API
src/ysf_phy.c/.h        sync, timing, slicing (port of YsfPhy.c)
src/ysf_frame.c/.h      FICH, DCH, voice slots (port of YsfFrame.c)
src/ysf_golay.c/.h      Golay(24,12) decoder
src/ysf_mem.h           YSF_EXT_RAM
host/ysf_gen.c/.h       independent C4FM frame builder and modulator
host/test_fec.c         codec unit tests
host/test_rx.c          end-to-end API tests, allocation wrappers
host/ysf_rx_file.c      WAV / raw int16 file decoder (CLI)
host/testdata/          one real recording (sigidwiki, CC-BY-SA)
```

`make` builds the library, both test binaries and the CLI; `make test` runs the
tests; `make riscv` compiles for the ESP32-P4 and prints the sizes; `make
clean` removes `build/`.
