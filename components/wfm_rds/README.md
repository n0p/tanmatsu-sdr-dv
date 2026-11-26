# wfm_rds — FM stereo + RDS decoder

Portable C11 decoder that turns a demodulated FM multiplex signal into stereo audio and
RDS metadata.  No ESP-IDF dependency: the same code builds for the badge and for a host
test (`host/`), and it is allocation free and single precision throughout, because the
ESP32-P4 has no double precision FPU.

Status: **stereo and RDS decode end to end on synthetic MPX; 61/61 host checks pass.**

## What it does

```
mpx 288 kHz real float
      |
      +-- 19 kHz pilot PLL (type 2, quadrature) --> cos/sin t, 2t, 3t
      |        |
      |        +-- pilot canceller (subtract amp*cos t) --> xa
      |        +-- 38 kHz  = cos 2t  --> product detector for L-R
      |        +-- 57 kHz  = cos 3t  --> mixer for RDS
      |
      +-- xa ------> [96 tap 15 kHz LPF, 6:1] --> L+R -----> L,R = (L+R) +- (L-R)
      +-- xa*cos2t -> [same filter, 6:1]     --> L-R
                                                  |
                                                  +--> de-emphasis --> int16 @ 48 kHz

      +-- xa*cos3t/57k --> [6:1] --> [RRC matched filter, 2:1] --> 24 kHz baseband
                              |
                              +-- carrier recovery (squaring loop, BPSK)
                              +-- biphase correlator y(t) - y(t+Td/2)
                              +-- 8 phase acquisition + Mueller & Mueller timing loop
                              +-- differential decode, block sync, CRC-10, groups
```

## API

See `include/wfm_rds.h`.  Short version:

```c
wfm_rds_init(288000);                            // 192k/240k/288k/384k
int frames = wfm_rds_process(mpx, n, left, right, max_out, &info);
wfm_rds_reset();
```

* `mpx` — real float, full scale ~1.0 = full deviation, FM already demodulated.
* `left`, `right` — separate int16 arrays, `max_out` frames, 48 kHz.
* `info` — PI, PS, RadioText, PTY, TP/TA, M/S, clock time, alternative frequencies, plus
  `stereo`, `rds_sync`, `pilot` and a block error rate.

De-emphasis is on by default (50 us).  The caller must not apply a second one.

## Building and testing

```sh
cd components/wfm_rds/host
make                 # -std=c11 -O2 -Wall -Wextra -Werror -Wdouble-promotion
./build/test_wfm_rds
```

The test builds a synthetic multiplex itself (`host/mpx_gen.c`): 1 kHz left, 2 kHz right,
19 kHz pilot, 38 kHz DSB suppressed carrier, 57 kHz RDS with real groups (4 x 0A with PS
and AF, 2A with radio text, 4A with clock time), and checks stereo separation, silence,
pilot-only mono, a mono station with no pilot, and RDS decoding at 0 ppm, +50 ppm and
with the RDS subcarrier in quadrature with the pilot.

## Design notes

* **Pilot and 38 kHz.** A type 2 quadrature PLL at 19 kHz tracks the pilot's *current*
  phase, so the recovered 38 kHz has no static phase error and separation is set by the
  arithmetic, not by a filter: 103 dB measured.  Deriving 38 kHz from a band-passed copy
  of the pilot instead would leave a phase error and leak the opposite channel.
* **Pilot canceller.** After the PLL has locked, the pilot is subtracted from the
  composite (`x - amp*cos t`) before the dematrix.  The 15 kHz interpolator alone only
  attenuates 19 kHz by ~24 dB; cancellation takes it to below the noise floor (measured
  174 LSB -> 0.02 LSB of 19 kHz in the difference channel) and costs one multiply.
* **RDS subcarrier.** 3x the pilot phase while the pilot is locked, which keeps it
  exactly on frequency even with a 50 ppm crystal error.  A mono station has no pilot but
  still carries RDS, so the decoder falls back to a free running NCO at exactly 57 kHz.
  The phase is then recovered from the signal itself by squaring the baseband.
* **RDS matched filter.** EN 50067 1.7 specifies *root* raised cosine shaping of the
  biphase symbol, so the receiver has to apply the same RRC.  Integrate and dump does not
  work on a root shaped signal: the eye stays closed (0.41 BER measured without it, 0
  with it).  64 taps at 288 kHz cannot implement a 2.4 kHz cutoff (the frequency
  resolution is ~4.5 kHz), so the filter lives at 48 kHz after a first 6:1 decimation.
* **Bit timing.** A biphase data bit is `y(t) - y(t + Td/2)`: two impulses of opposite
  sign half a bit apart.  That correlator has a real eye, but the *envelope* of the
  biphase stream is nearly constant, so an early-late gate on |y| carries no timing
  information (it locks anywhere).  Timing is therefore acquired by probing |correlator|
  at eight phases over one bit and then tracked with a Mueller and Mueller detector.
  The clock must trail the sample ring by more than the correlator span, otherwise it
  reads samples that have not been written yet.
* **Fixed point vs float.** Float everywhere.  `wr_atan2f` is a polynomial, so no
  `atan2` double promotion sneaks in under `-Wdouble-promotion`.
* **State.** One static structure of 7.7 KiB - three FIRs (96/64/64 taps, two channels
  of history each), the pilot PLL, the RDS decoder and the info snapshot; measured with
  `sizeof()`.  Nothing is allocated after `wfm_rds_init()`.

## References

* EN 50067:1998 / NRSC-4-B, *Specification of the Radio Data System*: 1.1 (57 kHz
  subcarrier and pilot relation), 1.2 (subcarrier phase tolerance), 1.6 (differential
  encoding), 1.7 (biphase symbol shaping), 2.1 (baseband coding), annex B (offset words
  A 0x0FC, B 0x198, C 0x168, C' 0x350, D 0x1B4 and the CRC-10 generator 0x5B9),
  3.1.5.3 (clock time), 3.2.1.6 (alternative frequencies), annex F (programme types).
* ITU-R BS.450, *Transmission standards for FM sound broadcasting*: pre-emphasis and
  deviation (pilot 9 %, RDS 2-4 %).

## Known limitations

* Group 14A is parsed only for the "other network" variant; 15A/15B (fast PS) and
  enhanced radio text (RT+) are ignored.
* Alternative frequencies use method A lists (up to 25) plus the LF/MF indicator; method
  B (the pair-of-frequencies variant used in some countries) is not implemented.
* Block sync keeps the last good PI and PS across a dropout, so a station change takes a
  few groups to show up.
