# aprs_rx

APRS receiver for 1200 Bd AFSK (Bell 202) packet radio, plain C11, no
dependencies beyond libc and libm. Portable: the same sources build for the
ESP32-P4 target and for the host, where the unit tests run.

Input is **real discriminator audio**, 48 kHz nominal, `int16_t` or `float`:
the output of the FM demodulator before de-emphasis, which is the tap
`main/radio.c` already uses for the DMR receiver. 1200 Bd packet radio is
transmitted without pre-emphasis, so de-emphasising first would tilt the
mark/space amplitudes.

Output is one callback per valid AX.25 UI frame, with the APRS 1.0.1
information field decoded and the raw field kept.

## What is decoded

| Information field | Reported as | Fields |
|---|---|---|
| `!` `=` position | `APRS_INFO_POSITION` | lat/lon, table, symbol, comment |
| `/` `@` position with timestamp | `APRS_INFO_POSITION_TS` | + raw timestamp |
| compressed position (base 91) | `APRS_INFO_POSITION` (`.compressed`) | lat/lon, course, speed, altitude, range |
| `` ` `` `'` `0x1c` Mic-E | `APRS_INFO_MIC_E` | lat, lon, course, speed, altitude, message bits |
| `:` message | `APRS_INFO_MESSAGE` | addressee, text, message number |
| `:` `ack` / `rej` | `APRS_INFO_ACK` / `APRS_INFO_REJ` | addressee, message number |
| `>` status | `APRS_INFO_STATUS` | status text |
| `_` or the `_` symbol | `APRS_INFO_WEATHER` | wind, gust, temperature, rain 1 h/24 h/midnight, humidity, pressure, luminosity |
| `T#` telemetry | `APRS_INFO_TELEMETRY` | sequence, five analog channels, eight digital bits |
| anything else | `APRS_INFO_OTHER` | raw information field |

Weather fields present in a report are flagged in `aprs_weather_t.valid`
(`APRS_WX_*`), so "not sent" and "sent as zero" are different things.
`aprs_format_packet()` renders a packet as one line:

```
EA4ABC-9>APRS,WIDE1-1,WIDE2-2: POS 40.43333N 3.70000W /> "Test beacon"
EA4WX-13>APRS: WX 10090556 wind=220/4kt gust=5kt temp=77F rain1h=0.00in ... pres=990.0hPa
N1ZZN-9>T2SP0W: MIC-E 42.50117N 71.12633W /k In Service crs=276 spd=12kt alt=112ft "Jeff Mobile_%"
```

## Chain

1. **AFSK demodulator** (`src/aprs_demod.c`). The input is decimated to
   9600 Hz (8 samples per bit at 1200 Bd) and mixed with quadrature local
   oscillators at mark (1200 Hz) and space (2200 Hz). Both products are summed
   over a sliding one-bit window; the energies give the soft metric
   `(E_mark - E_space) / (E_mark + E_space)`. Because the metric is
   normalised, the detector is level independent and needs no AGC: a signal
   that fades over 20 dB decodes the same. A one-pole DC blocker removes the
   discriminator offset. The bit clock comes from the zero crossing of the
   metric (the middle of a transition) driving a DPLL with a proportional
   phase term and an integral rate trim of up to ±8 %. Bits are decided by
   integrating the metric over the last 40 % of each bit.
2. **NRZI and HDLC** (`src/aprs_hdlc.c`). A 0 bit flips the level, a 1 keeps
   it. HDLC: `0x7e` flags, a zero stuffed after five ones, seven or more ones
   abort a frame, bytes least significant bit first, FCS low byte first. Good
   frames leave the CRC-CCITT residue `0xF0B8`. The run-of-ones state machine
   holds ones back until the next zero decides flag / stuffed zero / abort,
   which makes the flag test exact at the cost of one bit of latency.
3. **AX.25** (`src/aprs_ax25.c`). Destination, source and up to eight
   digipeaters with SSID; the C bit of each digipeater SSID is APRS's "has
   been repeated" marker (`digi_used`). Only UI frames (control `0x03`, the
   poll bit masked off) are accepted. PID is reported; `APRS_RX_FLAG_STRICT_PID`
   drops everything that is not `0xF0`.
4. **APRS** (`src/aprs_info.c`, `src/aprs_format.c`). Table above.

## API

```c
#include "aprs_rx.h"

static void on_packet(void *user, const aprs_packet_t *pkt)
{
    char line[256];

    aprs_format_packet(pkt, line, sizeof(line));
    printf("%s\n", line);
}

void start(void)
{
    aprs_rx_config_t cfg = { 0 };

    cfg.packet_cb = on_packet;
    /* cfg.sample_rate_hz = 48000; 0 selects the default */
    aprs_rx_t *rx = aprs_rx_create(&cfg);

    /* for every block of discriminator audio, before de-emphasis */
    aprs_rx_process_s16(rx, audio, n);   /* or aprs_rx_process_f32() */
}
```

* `aprs_rx_create()` makes **one** allocation (about 3 kB) and the
  `aprs_rx_process_*()` calls never allocate; they also do not take locks, so
  one receiver belongs to one task.
* `cfg.alloc` / `cfg.free` replace malloc/free if the app has its own
  allocator; a mismatched pair is ignored in favour of the system pair.
* `aprs_rx_process_levels()` bypasses the demodulator and takes NRZI levels
  (0 = space, 1 = mark) at 1200 Bd, for tests or an external demodulator.
* `aprs_rx_get_status()` returns the counters (`samples`, `bits`, `frames`,
  `bad_fcs`, `aborts`, `overflows`, `short_frames`, `parse_errors`,
  `dropped_pid`, `flags`, per-type `type_count[]`) plus `dcd`, `locked`,
  `level_dbfs` and `timing_trim`.
* `aprs_parse_frame()` and `aprs_fcs16()` / `aprs_fcs_ok()` work on a frame
  buffer without a receiver, e.g. for frames from the network.

Sample rates must be a multiple of 1200 Hz; a multiple of 9600 Hz is
decimated to 9600 Hz first (48 kHz → 5:1 → 8 samples per bit).

## Host build and tests

```sh
cd components/aprs_rx/host
make            # library, tests, CLI decoder, benchmark
make test       # unit + end to end tests
./build/bench   # throughput
make riscv      # compile-only check with riscv32-esp-elf-gcc
make clean
```

`make test` runs two programs:

* `test_parse` (4182 checks) — FCS check value and corruption, HDLC framing
  (single frame, two frames sharing a flag, bad FCS, abort, oversized frame),
  and every parser branch against known packets: uncompressed and compressed
  positions (APRS101 chapter 9 example: 49 30.00 N 72 45.00 W), Mic-E from the
  APRS Mic-E test set, weather with and without a position, messages, ack,
  rej, status, telemetry, malformed frames, and the exact formatter output.
  4000 of the checks are pseudo random information fields, which must never
  crash the parser or overrun the formatter.
* `test_rx` (81 checks) — builds AX.25 frames, modulates them with a
  continuous-phase Bell 202 generator, and feeds the receiver in 257 sample
  chunks: a 19 dB level ramp with noise and DC offset, a clean message, Mic-E
  in noise, two frames back to back, a corrupted frame (rejected on the FCS),
  two seconds of noise only (no packets), a transmitter 0.3 % fast at
  -43 dBFS, and the float input path. `malloc`/`free` are wrapped at link
  time to prove that `process()` does not allocate and that a receiver costs
  exactly one allocation.

`aprs_rx_file` decodes a raw capture:

```sh
./build/aprs_rx_file capture.raw          # mono s16le, 48 kHz
./build/aprs_rx_file --rate 9600 -v capture.raw
```

## Performance

`make bench`, one core of the development machine (x86-64, -O2): about
300 Msample/s, i.e. 6500 times real time at 48 kHz, one frame per burst. On
the ESP32-P4 the demodulator is a handful of multiplies and table lookups per
sample at 9600 Hz after decimation, so a 1200 Bd receiver costs well under 1 %
of the CPU; measure with `idf.py size-components` and the app's own profiling
before quoting numbers.

## Limits

| Name | Value |
|---|---|
| `APRS_RX_MAX_FRAME` | 400 bytes, FCS included |
| `APRS_RX_MAX_INFO` | 256 bytes kept (APRS maximum) |
| `APRS_MAX_DIGIS` | 8 |
| `APRS_TEXT_MAX` | 72 bytes (comment, status, message text) |
| `APRS_CALL_LEN` | 10 bytes ("CALL-SSID" and NUL) |

## References

Written from the specifications; the implementations below were read for
orientation only and no code was copied from them.

* APRS Protocol Reference 1.0.1, chapters 8 (position), 9 (compressed),
  10 (Mic-E), 12 (messages), 13 (status), 14 (telemetry), 16 (weather).
* AX.25 v2.2, sections 2.3 (address field) and 3.5 (UI frames); ISO/IEC 3309
  for the FCS.
* Dire Wolf `src/decode_aprs.c` — Mic-E digit masks and longitude windows, the
  base-91 compressed position trailer, the Mic-E altitude bias (metres minus
  10000) and the weather tag order.
* OpenRTX `openrtx/src/protocols/APRS/afsk.c` — the non-coherent FSK detector
  with a zero-crossing bit clock, used as a cross check for the demodulator
  structure.

## License

AGPL-3.0-only, like the rest of the application. Every file carries an SPDX
header.
