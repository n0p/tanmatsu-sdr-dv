# m17_rx

M17 receiver for the Tanmatsu SDR: 4FSK demodulation of the FM discriminator
(48 kHz, radians per sample), frame sync, and the data link layer of the
[M17 specification](https://spec.m17project.org) in stream and packet mode.

* **Stream mode**: Link Setup Frame (callsigns, TYPE, CAN, META), every
  stream frame (frame number, end flag, 16-byte payload = two Codec 2 3200
  frames or Codec 2 1600 + data), late entry with the LSF rebuilt from the six
  LICH chunks, META text (up to four 13-byte blocks), GNSS position and
  extended callsign data (repeater / reflector).
* **Packet mode**: packets up to 823 bytes reassembled from their frames and
  checked with the CRC; the protocol byte says what they are (0x05 SMS).
* **BERT mode**: the PRBS9 bit error rate test of the spec. Each frame goes
  through the Viterbi decoder and the self-synchronising PRBS9 receiver of
  the spec appendix (lock on 18 good bits, relock after more than 18 errors in
  128); the receiver reports the BER after FEC and, by re-encoding the decoded
  bits, the channel BER before it. The counters of a run carry on across a
  dropout of up to a second.
* **End of transmission**: the EoT marker, the end flag of the last stream
  frame or packet, or two missed syncs.

What it does not do: transmit, decryption (an encrypted stream is
reported, the application does not play it), signed-stream verification.

## Structure

`src/m17_rx.c` is written for this application from the specification:

* matched filter: root raised cosine, alpha 0.5, 81 taps at 10 samples per
  symbol (libm17's `rrc_taps_10`, at unity DC gain);
* sync search: at every sample, the 8 symbols one symbol apart that end there
  are fitted by least squares to each sync burst (LSF, stream, packet, BERT) as
  `y = a·b + d`, which gives the outer level `a`, the carrier offset `d` and an
  RMS residual in symbol units; the best sample within half a symbol is taken;
* a hunt candidate is followed only if its frame decodes (LSF CRC; LICH or
  Viterbi metric of a stream frame; Viterbi metric of a packet frame), and
  otherwise the hunt resumes after it from samples kept in the ring: a false
  sync on noise costs a Viterbi decode, never a transmission;
* inside a transmission each next sync is looked for one frame (1920 samples)
  on, ±3 samples, which follows the sample clock of the dongle and the
  transmitter; `a` and `d` of each sync normalise the payload to the
  {−3, −1, +1, +3} that the soft slicer expects.

Polarity is fixed (`M17_POLARITY_NORMAL` = +3 is a positive output, spec
table "Dibit Symbol Mapping"): the stream sync is the LSF sync negated and the
BERT sync the packet sync negated, so it cannot be told from the bursts.

`libm17/` is [libm17](https://github.com/M17-Project/libm17) v1.4.3, the M17
Project's reference library, **unmodified** (`libm17/VERSION`): soft slicer,
derandomizer, deinterleaver, Viterbi with the P1/P2/P3 puncturers, Golay(24,12)
for the LICH, CRC, callsigns, META helpers.

Memory: one allocation of about 20 kB (`m17_rx_instance_size()`), none while
processing. CPU on a desktop: about 440× real time on noise.

## Tests

`host/` (`make test`):

* `test_m17` — the vendored libm17 against the specification's own vectors
  (CRC table, callsign example `AB1CD` = `0x9FDD51`, dibit example `0xB4`,
  sync burst table, randomizer); end to end through a simulated FM channel
  (`host/m17_tx.c`: modulator written from the specification with a
  continuous-time RRC pulse, noise, carrier offset, sample clock error,
  channel filter, phase discriminator): stream with LSF and META text over
  ±2 kHz, ±150 ppm, 70–130 % deviation, CNR down to 12 dB and an inverted
  discriminator; late entry; SMS packets of one and several frames;
  a transmission lost without EoT followed by another; BERT (clean run,
  lost frame, one-second dropout, BER before and after FEC from 8 to 3 dB,
  with the spec's PRBS9 generator); two minutes of noise (nothing may come
  out); allocation and NULL safety.
* `xcheck` — libm17's encoder against an independent decoder,
  Mobilinkd's `M17FrameDecoder` from
  [m17-tools](https://github.com/M17-Project/m17-tools): LSF, stream frames,
  LSF from LICH, packet frames and BERT frames must all agree, and
  m17-tools' own PRBS9 receiver must lock on our PRBS9 with no errors. Without this, a mistake
  shared by libm17's encoder and decoder would pass every other test.
* `xcheck_demod` — the test modulator against m17-tools' demodulator (the
  one of `m17-demod`, which reads `rtl_fm` output: positive frequency =
  positive sample) at its default polarity: it must decode the test signal,
  and must not decode it inverted. This pins the sign and scale conventions
  that the tests and the receiver share.

The cross-checks need `reference/m17-tools` (`git clone
https://github.com/M17-Project/m17-tools reference/m17-tools`); only its
decoder and demodulator are used, as its modulator follows an older
revision of the specification (CRC in stream frames, source before
destination in the LSF). OpenRTX's M17 implementation is not used as a
reference.

`host/m17_rx_file` decodes a discriminator capture (signed 16 bit, π rad =
32767, the `fm` tap of `tools/tsdr.py cap`; `-f32` for float radians; `V=1`
lists every frame).

Measured on the host (100 frames × 4 seeds, ±6.25 kHz channel, CNR in
12.5 kHz), frames with the right payload:

| CNR | 14 dB | 10 dB | 7 dB | 6 dB | 5 dB | 4 dB | 3 dB |
|---|---|---|---|---|---|---|---|
| m17_rx | 100 % | 100 % | 100 % | 100 % | 99 % | 79 % | 29 % |

(Measured before the hunt threshold went from 0.55 to 0.80 for BERT; BERT
transmissions are now followed down to about 3 dB: 95 % of the frames at
4 dB, 83 % at 3.5 dB, 29 % at 3 dB. Ten minutes of noise give no false
acquisition.)
| m17-tools demodulator | 88 % | 84 % | 81 % | 85 % | 73 % | 41 % | 4 % |

The channel band of the application (±5.5 kHz, `main/radio.c`) was chosen
with `tests/test_m17_band.c`, which runs this receiver behind the
application's own channel filter and discriminator.

## Licence

`src/`, `include/`, `host/`: AGPL-3.0-only, like the application.
`libm17/`: GPL-2.0-or-later (`libm17/LICENSE`), combined with the
AGPL-3.0-only application under GPLv3 §13.
