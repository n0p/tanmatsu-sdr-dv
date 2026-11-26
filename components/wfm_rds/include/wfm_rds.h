// SPDX-License-Identifier: AGPL-3.0-only
// WFM stereo decoder with RDS, for a 288 kHz real-valued MPX input.
//
// The input is the composite (multiplex) signal of an FM broadcast station after
// frequency demodulation: a real signal, sampled at 288 kHz, where 1.0 corresponds to
// the full channel deviation (+-75 kHz).  The pilot therefore sits at about 0.09.
//
//     m(t) = (L+R)/2 + (L-R)/2 * cos(2 pi 38 kHz t)
//                   + A_pilot * cos(2 pi 19 kHz t)
//                   + A_rds   * biphase(t) * cos(2 pi 57 kHz t)
//
// The decoder recovers the 19 kHz pilot with a quadrature PLL, derives the 38 kHz and
// 57 kHz subcarriers from it (2x and 3x), dematrixes L/R and decodes the RDS group
// stream.  Output is stereo at 48 kHz (6:1 decimation), int16.
//
// Everything is single precision float and allocation free after init: the whole
// decoder lives in one static structure of 7.7 KiB (three FIRs, two PLLs, the RDS
// group assembly and the info snapshot) - measured with sizeof().

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WFM_RDS_PS_LEN 8   // programme service name, characters
#define WFM_RDS_RT_LEN 64  // radio text, characters
#define WFM_RDS_AF_MAX 25  // alternative frequencies in one method A list

// Snapshot of everything decoded so far.  Filled in by wfm_rds_process(); fields are
// only valid when the matching *_valid flag is set.
typedef struct {
    // --- station identity ---------------------------------------------------------
    uint16_t pi;        // programme identification (country/area/programme), 0x0000..0xFFFF
    bool     pi_valid;  // at least one block A passed the CRC
    uint8_t  pty;       // programme type, 0..31 (EN 50067 annex F, European table)
    bool     tp;        // traffic programme
    bool     ta;        // traffic announcement
    bool     music;     // music/speech switch (M/S), group 0A/0B

    // --- text ---------------------------------------------------------------------
    char ps[WFM_RDS_PS_LEN + 1];  // 8 characters, NUL terminated
    bool ps_valid;
    char rt[WFM_RDS_RT_LEN + 1];  // up to 64 characters, NUL terminated
    bool rt_valid;

    // --- clock time (group 4A) ----------------------------------------------------
    bool     ct_valid;
    uint16_t ct_year;    // full year, e.g. 2024
    uint8_t  ct_month;   // 1..12
    uint8_t  ct_day;     // 1..31
    uint8_t  ct_hour;    // 0..23, local time as transmitted (UTC + offset)
    uint8_t  ct_minute;  // 0..59
    int16_t  ct_offset;  // local time offset from UTC in minutes, -720..+720

    // --- alternative frequencies (group 0A block C, group 14A) --------------------
    bool     af_valid;
    uint8_t  af_count;
    uint16_t af_mhz10[WFM_RDS_AF_MAX];  // 876 = 87.6 MHz, 1079 = 107.9 MHz
    bool     af_other_valid;            // group 14A: AFs of another network
    uint16_t af_other_pi;
    uint16_t af_other_mhz10[2];

    // --- receiver state -----------------------------------------------------------
    bool  stereo;      // pilot locked, stereo dematrix active
    bool  rds_sync;    // block synchronisation established
    float pilot;       // measured pilot amplitude, 0..1 (0.09 nominal)
    uint8_t bler;      // block error rate of the last 100 blocks, percent
    uint16_t blocks_ok;
    uint16_t blocks_bad;
} wfm_rds_info_t;

// Initialise the decoder for an input rate.  Supported: 192000, 240000, 288000 and
// 384000 Hz (any multiple of 48000 from 192 kHz up).  Returns false on a bad rate.
// The decoder is a singleton: there is one instance per process.
bool wfm_rds_init(int rate);

// Drop all state (filters, PLLs, RDS group assembly, info) and start over.
void wfm_rds_reset(void);

// Decode n input samples.  Writes up to max_out frames of stereo as two separate
// arrays, left[] and right[] (mono is duplicated), and returns the number of frames
// written.  max_out must be at least (n + decim - 1) / decim, i.e. n/6 at 288 kHz,
// otherwise the tail of the input is dropped.
//
// info may be NULL.  When given it is refreshed from the decoder state.
int wfm_rds_process(const float *mpx, int n, int16_t *left, int16_t *right, int max_out,
                    wfm_rds_info_t *info);

// 50 us / 75 us de-emphasis on the stereo output.  On by default with 50 us, matching
// the European/African standard; the app must not apply a second one.
void wfm_rds_set_deemphasis(bool enable, float tau_us);

// Force mono (L = R = L+R) regardless of the pilot.  For weak or noisy stations.
void wfm_rds_set_force_mono(bool force);

// Stereo engages when the pilot exceeds on_level and disengages below off_level
// (both as a fraction of full deviation).  Defaults 0.02 / 0.01.
void wfm_rds_set_pilot_threshold(float on_level, float off_level);

// Name of a programme type, European table (EN 50067:1998 annex F).  Never NULL.
const char *wfm_rds_pty_name(unsigned pty);

#ifdef __cplusplus
}
#endif
