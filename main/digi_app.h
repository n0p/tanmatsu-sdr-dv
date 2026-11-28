// SPDX-License-Identifier: AGPL-3.0-only
// Glue for the digital receivers that take the 48 kHz discriminator: NXDN48, P25 Phase 1, D-STAR
// and YSF (derived from OpenRTX) and M17 (components/m17_rx).
//
// Each component owns its demodulator and channel decoder; this file only selects the one that
// matches the current mode, feeds it the 48 kHz discriminator stream and turns its status into the
// five decoder-panel lines. Voice goes through the AMBE+2, IMBE, AMBE 3600x2400 or Codec 2 decoder
// that matches the mode; the components still stop at the channel frames. M17 SMS go to msglog.

#pragma once

#include "app.h"
#include "mode_ext.h"

// Create the panel lock. Called once from dec_init().
void digi_app_init(void);

// Select the receiver for `mode` (destroying the previous one) and reset it. Called on every mode
// change; a non-digital mode tears the current receiver down.
void digi_app_select(demod_mode_t mode);

// Feed 48 kHz discriminator samples (radians, as returned by fmdisc_run()).
void digi_app_feed(demod_mode_t mode, const float* disc, int n);

// Fill the five decoder-panel lines for `mode`.
void digi_app_panel(demod_mode_t mode, char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]);
