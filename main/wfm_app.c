// SPDX-License-Identifier: AGPL-3.0-only
// WFM stereo + RDS: the application glue between the mode contract in mode_ext.h and the
// portable decoder in components/wfm_rds.
//
// The receiver hands us the composite multiplex (real, 288 kHz, 1.0 = full deviation)
// *before* de-emphasis; the component does the 50 us de-emphasis itself, on the stereo
// output, so radio.c must not apply a second one on this path.
//
// No ESP-IDF headers here: this file builds unchanged for the badge and for the host test.

#include <stdio.h>
#include <string.h>

#include "mode_ext.h"
#include "wfm_rds.h"

// Frames of stereo produced per internal slice.  wfm_rds_process() wants one scratch array
// per channel with room for ceil(n / decim) frames, so the input is cut to this many output
// frames instead of trusting the caller's n.  1024 frames is 6144 samples at 288 kHz, well
// above the receiver's block size; the bound only matters if a caller passes a long buffer.
#define WFM_APP_CHUNK_FRAMES 1024

static bool  s_ready;
static int   s_decim;  // MPX rate / 48000

static wfm_rds_info_t s_info;  // newest snapshot from wfm_rds_process()
static int16_t        s_left[WFM_APP_CHUNK_FRAMES];
static int16_t        s_right[WFM_APP_CHUNK_FRAMES];

// ---- contract -----------------------------------------------------------------------------------

bool wfm_app_init(int mpx_rate) {
    s_ready = false;
    s_decim = 0;
    memset(&s_info, 0, sizeof s_info);

    if (!wfm_rds_init(mpx_rate)) return false;

    // 50 us, the European/African standard and the component default.  Set explicitly so
    // that the app cannot inherit a 75 us setting from a previous mode or init.
    wfm_rds_set_deemphasis(true, 50.0f);

    s_decim = mpx_rate / 48000;
    if (s_decim < 1) return false;  // wfm_rds_init() only accepts multiples of 48 kHz
    s_ready = true;
    return true;
}

void wfm_app_reset(void) {
    memset(&s_info, 0, sizeof s_info);
    wfm_rds_reset();
}

int wfm_app_process(const float *mpx, int n, int16_t *interleaved, int max_frames) {
    if (!s_ready || !mpx || n <= 0 || !interleaved || max_frames <= 0) return 0;

    int done = 0;
    int pos  = 0;
    while (pos < n && done < max_frames) {
        // Never ask the decoder for more frames than the caller still has room for: a short
        // max_out makes wfm_rds_process() drop the tail of the block, which would leave a
        // gap in the audio.
        int budget = max_frames - done;
        if (budget > WFM_APP_CHUNK_FRAMES) budget = WFM_APP_CHUNK_FRAMES;
        int blk = budget * s_decim;
        if (blk > n - pos) blk = n - pos;

        int cap = (blk + s_decim - 1) / s_decim;  // <= budget
        int got = wfm_rds_process(mpx + pos, blk, s_left, s_right, cap, &s_info);
        for (int i = 0; i < got; i++) {
            interleaved[2 * (done + i)]     = s_left[i];
            interleaved[2 * (done + i) + 1] = s_right[i];
        }
        done += got;
        pos += blk;
    }
    return done;
}

// ---- decoder panel ------------------------------------------------------------------------------

// Alternative frequencies, method A list; the panel is 95 characters, so a long list is
// cut with a "+N" count instead of relying on the label clipping.
static void panel_af(char *line) {
    if (!s_info.af_valid || s_info.af_count == 0) {
        if (s_info.af_other_valid) {
            snprintf(line, MODE_PANEL_LEN, "AF none here   other network PI %04X: %u.%u / %u.%u MHz",
                     (unsigned)s_info.af_other_pi, s_info.af_other_mhz10[0] / 10u,
                     s_info.af_other_mhz10[0] % 10u, s_info.af_other_mhz10[1] / 10u,
                     s_info.af_other_mhz10[1] % 10u);
        } else {
            snprintf(line, MODE_PANEL_LEN, "AF none received");
        }
        return;
    }

    int o = snprintf(line, MODE_PANEL_LEN, "AF (MHz)");
    int shown = 0;
    for (int i = 0; i < s_info.af_count && i < WFM_RDS_AF_MAX; i++) {
        char     item[16];
        unsigned f = s_info.af_mhz10[i];
        int      n = snprintf(item, sizeof item, " %u.%u", f / 10u, f % 10u);
        if (o + n > MODE_PANEL_LEN - 1 - 8) break;  // keep room for " +NN"
        memcpy(line + o, item, (size_t)n + 1u);
        o += n;
        shown++;
    }
    if (shown < (int)s_info.af_count) {
        snprintf(line + o, (size_t)(MODE_PANEL_LEN - o), " +%d", (int)s_info.af_count - shown);
    }
}

void wfm_app_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]) {
    if (!lines) return;

    if (!s_ready) {
        snprintf(lines[0], MODE_PANEL_LEN, "WFM stereo/RDS decoder not available");
        for (int i = 1; i < MODE_PANEL_LINES; i++) lines[i][0] = '\0';
        return;
    }

    // 1. Station identity: PI and the 8-character programme service name.
    if (s_info.pi_valid) {
        if (s_info.ps_valid) {
            snprintf(lines[0], MODE_PANEL_LEN, "PI %04X   PS \"%.8s\"", (unsigned)s_info.pi,
                     s_info.ps);
        } else {
            snprintf(lines[0], MODE_PANEL_LEN, "PI %04X   PS (waiting)", (unsigned)s_info.pi);
        }
    } else {
        snprintf(lines[0], MODE_PANEL_LEN, "PI ----   PS (no RDS)");
    }

    // 2. RadioText.
    if (s_info.rt_valid) {
        snprintf(lines[1], MODE_PANEL_LEN, "RT \"%.64s\"", s_info.rt);
    } else {
        snprintf(lines[1], MODE_PANEL_LEN, "RT (none received)");
    }

    // 3. Programme type and the traffic flags.  M/S is the music/speech switch of group 0A.
    if (s_info.pi_valid) {
        snprintf(lines[2], MODE_PANEL_LEN, "PTY %2u  %-.16s  TP %s  TA %s  M/S %s",
                 (unsigned)s_info.pty, wfm_rds_pty_name(s_info.pty), s_info.tp ? "on" : "off",
                 s_info.ta ? "on" : "off", s_info.music ? "music" : "speech");
    } else {
        snprintf(lines[2], MODE_PANEL_LEN, "PTY --  no programme type  TP -  TA -");
    }

    // 4. Receiver state.  The pilot is printed from an integer per-mille so the panel does
    //    not need floating point printf, which the badge's newlib may not have.
    int pm = (int)(s_info.pilot * 1000.0f + 0.5f);
    if (pm < 0) pm = 0;
    if (pm > 9999) pm = 9999;
    snprintf(lines[3], MODE_PANEL_LEN,
             "Stereo %s   pilot %d.%03d   RDS sync %s   BLER %u%%   blocks %u ok, %u bad",
             s_info.stereo ? "on" : "off", pm / 1000, pm % 1000,
             s_info.rds_sync ? "yes" : "no", (unsigned)s_info.bler, (unsigned)s_info.blocks_ok,
             (unsigned)s_info.blocks_bad);

    // 5. Alternative frequencies.
    panel_af(lines[4]);
}
