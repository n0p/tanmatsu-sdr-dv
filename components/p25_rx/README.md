# p25_rx — P25 Phase 1 receiver

Receive-only decoder for **P25 Phase 1** (C4FM, 9600 bit/s, 4800 symbol/s,
12.5 kHz FDMA). It takes the radio's flat **48 kHz discriminator audio** — the
same stream `dmr_rx` and `aprs_rx` take — and reports frames: NAC and data unit
ID, link control, TSBK blocks and the 88 IMBE parameter bits of every 20 ms
voice frame.

It is not a scanner and not a voice decoder: there is no vocoder, no trunking,
no encryption and no Phase 2.

This is a **port of the OpenRTX P25 receive PHY** (branch `c62/mega`,
`openrtx/src/protocols/P25`), not a re-implementation. The demodulator, the
frame decode, all the FEC and the bit-position tables are that code; what is new
here is the object API, the instance-owned state, the host generator/tests and
the file decoder. See [Provenance](#provenance) for the file-by-file mapping.

## What works

Verified by `make test` in `host/` (see [Tests](#tests) for the numbers); the
whole chain is exercised both on a **real off-the-air LDU1** and on frames
synthesized here.

| Stage | What it does | State |
|---|---|---|
| C4FM demodulator | RRC α = 0.2 matched filter (81 taps) at 48 kHz, decimation to 24 kHz (5 samples/symbol), symbol clock at 4800 sym/s: 5 interpolated sub-phases plus a 21-step ±0.5-symbol refinement, 4-point Lagrange interpolation | works; decodes the real capture at **all 40** sub-sample phases of a symbol period (1/40 symbol steps), and with an inverted discriminator, a residual carrier offset, half amplitude and noise |
| Frame sync | 24-symbol `0x5575F5FF77FF` correlation, both polarities, aperture gate, ≤ 3 sign errors | works; 0 sign errors on the real capture |
| Slicing | four-level eye measured *per frame* from the sync field (DC + outer level), then refined | works |
| NID | 64 bits = 12-bit NAC + 4-bit DUID + BCH(63,16) + per-DUID parity bit; BCH corrects up to 11, the receiver **accepts up to 4 and reports the count**, rejects 5+ and rejects a wrong DUID parity | works; 1..4 injected bit errors are corrected and counted, 5 are refused, the real capture gives NAC `0x293` with 0 corrections |
| Frame dispatch | HDU, TDU, LDU1, LDU2, TSBK, PDU, TDULC | works (PDU and TDULC are identified and counted, not parsed) |
| LDU1 / LDU2 voice | 9 × 144-bit IMBE codewords: 4 × Golay(23,12) + 3 × Hamming(15,11) + 7 raw bits, PN descrambled, packed to **88 bits** | works; 9/9 codewords with 0 corrected bits on the real capture, and a synthetic 88-bit pattern round-trips byte for byte |
| LDU1 link control | 24 × Hamming(10,6) → RS(24,12) → 9 LC bytes; format, service options, talkgroup, source | works; talkgroup 1 / source 1 on the real capture, `RS 0` errors |
| TSBK | 196-bit block: de-interleave + rate-1/2 4-state Viterbi (hard decision) + CRC-16/CCITT; the **first** block that checks out is reported with its 12 bytes and the header fields | works on synthesized blocks, incl. the CRC refusing a corrupted block |
| TSBK header | opcode = `tsbk[0] & 0x3F`, manufacturer id = `tsbk[1]`, last-block flag = `tsbk[0] & 0x80` (TIA-102.AABF) | works |
| Status | counters (frames per type, rejects, IMBE frames/bits, LC, TSBK), `synced` (a frame in the last 300 ms), last NAC/DUID, inverted flag | works |

## What is missing

- **IMBE vocoder.** No audio comes out. The receiver stops at the 88 parameter
  bits per 20 ms frame (7200 bit/s on the air, 4400 bit/s of parameters). That
  is deliberate: it is the piece with the licence and patent history, and it is
  a separate component (mbelib `imbe7200x4400` would be the reference).
- **TSBK completeness.** Only the *first* block of a frame whose CRC checks out
  is reported (`break` in `decodeTsbk`, kept from the port, whose UI shows one
  block per frame); the other two blocks of the frame are not even decoded.
  Beyond the 3-byte header there is **no field parsing**: no channel
  id/number, no talkgroup/source of a grant, no MFID-specific bodies.
- **Trellis.** Hard-decision Viterbi with the ported 4-state tables; no soft
  decisions, no erasures, no PDU reassembly. The TSBK slot arithmetic is
  validated only against this component's own encoder (there is no real TSBK
  capture in the tree), so a table-level error shared by both would not be
  caught — unlike the LDU path, which the real capture pins down.
- **HDU fields.** The 36 × Golay(18,6) + RS(36,20) path is ported and runs, but
  no HDU capture exists to validate the algorithm-id / key-id / talkgroup
  extraction: treat `hduAlgid`, `hduKeyid`, `hduGroup` as unverified.
- **LDU2 encryption sync** is not parsed (only the voice frames are).
- **Hamming(10,6) quirk, kept as ported:** `p25Fec_ham10Decode` returns −1 for a
  single error in data bits 4 and 5 (`hmg1063Corr[]` holds 16 and 32 as
  corrections and the guard rejects them). The LC path keeps the received
  symbol in that case and the RS(24,12) above absorbs the resulting symbol
  error, so the link control still decodes; it is pinned by a test rather than
  silently "fixed", because that would change the ported decoder.
- **No integration.** The component is *not* wired into the firmware: not in
  the project's or `main/CMakeLists.txt`, no `demod_mode_t` entry, no
  `radio.c` feed, no decoder/UI hook, no key map. `docs/digital-modes.md` §1.1
  lists that plumbing.
- No P25 Phase 2 (H-DQPSK), no trunking / control-channel following, no
  encryption, no error concealment, no transmit path.

## API

```c
#include "p25_rx.h"

static void on_frame(void *user, const p25_rx_frame_t *f)
{
    if (f->duid == P25_DUID_LDU1 && f->lcValid)
        printf("%03X tg %u src %u\n", f->nac, f->talkgroup, (unsigned)f->source);
    for (int n = 0; n < f->voiceCount; n++)      /* 88 bits, 11 bytes */
        if (f->voiceValid[n])
            send_to_vocoder(f->voice[n]);
}

p25_rx_config_t cfg = { .frame_cb = on_frame };
p25_rx_t *rx = p25_rx_create(&cfg);             /* one allocation, 38 784 B */

/* discriminator audio at 48 kHz, in the blocks the radio delivers */
p25_rx_process_s16(rx, samples, count);         /* or _f32(), 1.0 = full scale */

p25_rx_status_t st;
p25_rx_get_status(rx, &st);
p25_rx_destroy(rx);
```

- `p25_rx_process_*()` never allocates and never enters the heap.
- One receiver belongs to one task; there is no locking.
- The frame passed to the callback is only valid during the call — copy it.
- The instance is 38 784 B, dominated by the 32 KiB matched-filter ring
  (`P25_RING_LEN` int16 at 24 kHz, ~3.8 frames). `p25_rx_config_t` takes an
  `alloc`/`free` pair, so on the device it can live in PSRAM; OpenRTX puts the
  same buffers in a PSRAM section for the same reason.
- `p25_rx_process_f32()` scales by 32768: float and int16 input decode
  identically (there is a test for that).
- Building with `-DP25_PHY_TRACE` turns on the upstream trace hook: sync search,
  NID and HDU words to `stderr`. It is off by default and the component writes
  nothing to any stream unless it is defined.

## Numbers

Host (x86-64, gcc 16.2, `-O2`):

```
make test   -> 30768 checks, 0 failures   (FEC, trellis vector, tables)
               1098 checks, 0 failures    (end to end)
make bench  -> instance 38784 bytes
               audio 30.0 s in 0.045-0.052 s of CPU
               throughput 565-664 x realtime, 27-32 Msample/s
               frames 166 (166 ldu1, 0 rejects)
```

Target (`make riscv`, `riscv32-esp-elf-gcc` from ESP-IDF v6.0 tools,
`-march=rv32imafc_zicsr_zifencei -mabi=ilp32f -std=gnu17 -O2`):

```
   text    data     bss     dec   filename
    278       0       0     278   P25Defs.o
   5802       0     193    5995   P25Fec.o
   5022       0       0    5022   p25_phy.o
    387       0       0     387   p25_rx.o
   4612       0       0    4612   P25Tables.o
  16101       0     193   16294   (TOTALS)
```

- **Code 16 101 B, data 0, BSS 193 B** (the GF(64) log/antilog tables, built on
  first use). The 38 784 B instance is *not* BSS: `create()` allocates it, so a
  build that never enables the mode pays nothing.
- Peak stack (from `-fstack-usage`, `build/riscv/*.su`): **2 704 B** in
  `p25Fec_bchDecode` (Berlekamp-Massey, `int elp[24][22]`), then 512 B in
  `p25Fec_rsDecode` and 416 B in `tryFrame`. Budget **≥ 3.5 KiB** of stack for
  the task that feeds it.
- `docs/digital-modes.md` estimated 9–12 kB of state and 30–40 kB of code for
  this mode. The code is smaller (16 kB); the state is larger because the
  32 KiB ring is part of it here (the estimate assumed PSRAM, which is what the
  `alloc` hook is for) and depends on `P25_RING_LEN`.
- The host throughput is an upper bound for the ESP32-P4 (no host-class FPU):
  the number to compare against the radio's budget is the instruction count per
  sample, not the realtime factor.

## Tests

```
make -C components/p25_rx/host test     # both suites
make -C components/p25_rx/host bench    # throughput
make -C components/p25_rx/host riscv    # target compile + size
make -C components/p25_rx/host          # also builds p25_rx_file
./components/p25_rx/host/build/p25_rx_file capture.wav 960
```

`host/test_fec.c` — every code, encode → decode → corrupt:

- BCH(63,16): round trip over all NAC/DUID combinations sampled, 1..11 bit
  errors corrected and counted, the zero word maps to zero, and the "4 is
  accepted, 5 is refused" policy.
- Golay(23,12) and the (18,6) HDU word (all 64 symbols), Hamming(15,11) and
  Hamming(10,6) (including the data-bit-4/5 limitation above).
- RS(24,12) and RS(36,20): systematic, up to t symbol errors corrected, the
  information preserved.
- Trellis + interleaver + CRC-16: round trip, channel-bit errors, the CRC
  rejecting a modified block, and a known-answer vector of the 196 transmitted
  bits taken from MMDVM-Host's `encode12()`.
- The four bit-position tables: no position out of the frame, no bit used
  twice, the NID where the standard puts it, one status symbol every 36
  symbols, the last one closing the frame; the HDU words checked separately
  (an HDU is a different frame type).

`host/test_rx.c` — end to end through `p25_rx_process_*()`:

- **The real capture** (`p25_gen_real_ldu1`, from
  `samples/P25-C4FM-VC_AF.wav` via OpenRTX `tests/unit/p25_frame_bits.h`) at 40
  sub-sample phases: exactly one frame, NAC `0x293`, LDU1, LC valid with 0 RS
  errors, talkgroup 1, source 1, 9 IMBE frames, 0 bad, 0 corrected bits, 0 sync
  errors. This is the test that pins the bit tables and the FEC to the air
  interface, because it shares no encoder with the receiver.
- The same capture inverted, and with a residual carrier offset, half amplitude and
  noise (the defaults of the generator already carry 15 % residual carrier).
- Two frames back to back (the grid prediction must find the second one).
- A synthesized LDU1 with NAC `0x2A7`, talkgroup `0xBEEF`, source `0x010203` and
  nine distinct 88-bit IMBE patterns: every byte must come back, and the LC
  bytes too.
- NID BCH: 1, 2, 3 and 4 injected bit errors → one frame, correct NAC/DUID,
  `bchErrors` = the count; 5 errors → no frame, one reject.
- DUID parity: LDU1 with its parity bit cleared and TDU with it set → no frame.
- One bit of a link-control Hamming word → still decodes (the Hamming absorbs
  it, RS stays at 0 errors).
- TSBK: three blocks with distinct opcodes → the first is reported with its
  opcode, MFID, last-block flag and all 12 bytes; first block with a stale CRC
  → the second one is reported instead; all three with a stale CRC → the frame
  decodes but `tsbkValid` is false.
- Negatives: one second of noise → 0 frames, `synced` false; `p25_rx_create(NULL)`
  and `destroy(NULL)`; a mixed alloc/free pair is refused.
- Allocation: with `-Wl,--wrap=malloc,...`, `create()` costs exactly one
  allocation, processing and `reset()` cost none, `destroy()` one free.

## Protocol constants, checked against public sources

- **NID**: BCH(63,16) whose generator has degree 47 and 27 terms, octal
  `6331 1413 6723 5453` = `0xCD930BDD3B2B` (bit *i* = coefficient of *x^i*),
  the value TIA-102.BAAA-B gives. Re-derived here: over GF(64) with the
  primitive polynomial *x*⁶ + *x* + 1 its roots are α¹..α²², i.e. *t* = 11,
  which is exactly what `p25Fec_bchEncode()` uses (`BCH_GENERATOR` in
  `src/P25Fec.c`). The 64th NID bit is not part of the code: it is the fixed
  per-DUID flag (1 for LDU1/LDU2, 0 for the rest), and `decodeFrame()` checks
  it against the DUID it just decoded.
- **TSBK trellis**: the 196 transmitted bits of `p25Fec_trellisEncode()` are
  **bit for bit identical** to MMDVM-Host's `CP25Trellis::encode12()` — the
  same 4-state rate-1/2 table (`ENCODE_TABLE_12`), the same 98-entry
  interleaver and the same 49 steps of four bits — for several blocks, and the
  sixteen (state, dibit) outputs agree one by one. `test_fec.c` pins one of
  those vectors as a known answer, so a drift in the ported tables fails the
  test even though a round trip through the ported decoder would not notice.
- Frame geometry (1728 bits / 864 symbols / 180 ms, 48-bit sync
  `0x5575F5FF77FF`, 24 status symbols one every 36 symbols, 9 × 144-bit IMBE,
  196-bit TSBK, 24 × 10-bit low-speed-data words) is the one documented by
  TIA-102.BAAA and used by op25, MMDVM-Host and dsd; the tables that implement
  it are op25's (see Provenance) and the real capture exercises them.

## Provenance

Upstream: [OpenRTX](https://github.com/OpenRTX/OpenRTX), branch `c62/mega`
(a local clone), `openrtx/`. Licence GPL-3.0-or-later.

| Local file | Upstream | Change |
|---|---|---|
| `include/P25Defs.h` | `include/protocols/P25/P25Defs.h` | Unmodified. |
| `src/P25Defs.c` | `src/protocols/P25/P25Defs.c` | Include path only. |
| `src/P25Fec.h` | `include/protocols/P25/P25Fec.h` | Include path only. |
| `src/P25Fec.c` | `src/protocols/P25/P25Fec.c` | Include path only. |
| `src/P25Tables.c` | `src/protocols/P25/P25Tables.c` | Include path only. The tables are op25's `op25_imbe_frame.h` via OpenRTX (GPL-3.0-or-later, KA1RBI / Norbury, from Michael Ossmann's Wireshark dissector work). |
| `src/p25_phy.c` | `src/protocols/P25/P25Phy.c` | The PHY. State moved from file statics into `struct p25_rx`; `p25Phy_*()` → `p25_phy_*()` with an explicit instance; the PSRAM section attribute dropped (the caller picks the allocator); `int16_t` and `float` entry points; status counters; TSBK opcode/MFID/last-block extracted; `frames` counted once per frame instead of twice; `synced` needs a frame. |
| `src/p25_rx.c` | — | New: the object API (`create`/`destroy`/`reset`/`process`/`get_status`), allocator pairing, status copy. |
| `include/p25_rx.h` | `include/protocols/P25/P25Phy.h` | New public header: the frame struct keeps the upstream field names (so the two can be diffed) inside a `p25_rx_frame_t`, plus the status and the configuration. |
| `host/p25_gen.c/.h` | `tests/unit/p25_phy.cpp`, `tests/host/p25_phy_host/gen_stream.py`, `tests/unit/p25_frame_bits.h` | New C version: RRC/C4FM modulator with phase, DC, amplitude and noise; frame builders (sync, NID, IMBE, LC, TSBK, CRC) that are the inverse of the receiver; the 216 bytes of the real captured LDU1. |
| `host/test_rx.c` | `tests/unit/p25_phy.cpp`, `tests/host/p25_phy_host/main.c` | New C tests on the component API, plus the synthesized frames, the negative cases and the allocation check. |
| `host/test_fec.c` | — | New: the FEC and table unit tests. |
| `host/p25_rx_file.c` | `tests/host/p25_phy_host/main.c` | WAV / raw s16le file decoder on the component API. |
| `host/bench.c` | — | New. |
| `host/Makefile` | `components/aprs_rx/host/Makefile` (this repo) | Same targets and flags. |

Not ported, on purpose: `P25Speech.*`, `P25Status.*`, `P25Tx.*`,
`P25Vocoder.*` (vocoder, status symbols as text, transmitter).

## Licence

The ported files keep their SPDX header, **GPL-3.0-or-later**, and the
copyright of the OpenRTX contributors; the files written for this component
carry the same licence so the component is uniform. The firmware around it is
**AGPL-3.0-only** (`LICENSE` at the top of the tree): AGPL-3.0 §13 explicitly
permits combining a covered work with GPLv3 code, and the combined work is
distributed under the AGPL — the GPL parts stay GPL-3.0-or-later. That is a
statement of what the licences say, not legal advice; whoever ships a binary
should confirm it with whoever signs off the licence of the firmware.

Patents (`docs/digital-modes.md` §5.2): P25 Phase 1 voice is IMBE 7200x4400,
whose full-rate patents are reported expired (its channel coding, US 5,870,405,
expired 2012), which makes it the cleanest voice mode in that study. This
component does not implement the vocoder at all, so it does not practise the
synthesis patents either way.
