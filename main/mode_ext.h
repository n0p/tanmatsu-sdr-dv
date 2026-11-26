// SPDX-License-Identifier: AGPL-3.0-only
// Integration contract for the optional mode modules.
//
// Each module lives in its own .c file under main/ and is wired into the app through these
// functions only. mode_ext.c holds no-op versions so that the tree builds before a module lands;
// when the real file is added the matching stubs are removed and the file goes into
// main/CMakeLists.txt. Modules must not edit app.h, radio.c, decoder.c, ui.c or main.c.

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Five lines of 95 characters, the decoder panel in ui.c.
#define MODE_PANEL_LINES 5
#define MODE_PANEL_LEN   96

// ---- APRS (main/aprs_app.c) ---------------------------------------------------------------------
// Fed with the 48 kHz FM discriminator output *before* de-emphasis. The receiver itself lives in
// components/aprs_rx. Decoded packets go to msglog_put("APRS", ...), so they appear in F5 and in
// the SDS log like the TETRA ones.
void aprs_app_init(void);
void aprs_app_reset(void);
void aprs_app_feed(const float *disc, int n);
void aprs_app_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]);

// ---- WFM stereo + RDS (main/wfm_app.c) ----------------------------------------------------------
// Input: the composite multiplex at 288 kHz, real, 1.0 = full deviation. Output: 48 kHz stereo
// frames interleaved L,R in `interleaved` (room for max_frames pairs); returns the number of frames
// written. The component does its own 50 us de-emphasis: radio.c must not apply another one.
bool wfm_app_init(int mpx_rate);
void wfm_app_reset(void);
int  wfm_app_process(const float *mpx, int n, int16_t *interleaved, int max_frames);
void wfm_app_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]);

// ---- Call history (main/calllog.c) --------------------------------------------------------------
// Keeps the last CALLLOG_KEEP calls of both protocols in RAM. The decoder opens and closes them;
// the UI reads them newest first. Timestamps are wall-clock microseconds since the epoch, supplied
// by the caller so the module stays free of ESP headers and can be tested on the host.
#define CALLLOG_KEEP     64
#define CALLLOG_KIND_LEN 8
#define CALLLOG_NAME_LEN 24

typedef enum {
    CALLLOG_DMR = 0,
    CALLLOG_TETRA,
} calllog_sys_t;

typedef struct {
    uint8_t  sys;        // calllog_sys_t
    uint8_t  slot;       // DMR timeslot 1/2, 0 when unknown
    uint8_t  encrypted;
    uint8_t  emergency;
    uint8_t  group;      // 1 group call, 0 individual
    uint32_t call_id;
    uint32_t src;
    uint32_t dst;
    uint32_t freq_hz;
    int64_t  start_us;
    int64_t  end_us;     // 0 while the call is open
    char     kind[CALLLOG_KIND_LEN];  // "voice", "data", "sds"
    char     name[CALLLOG_NAME_LEN];  // talker alias, when one arrived
} calllog_entry_t;

void calllog_init(void);
void calllog_open(const calllog_entry_t *e);
void calllog_close(uint32_t call_id, int64_t end_us);
void calllog_update_name(uint32_t call_id, const char *name);
int  calllog_count(void);
bool calllog_get(int back, calllog_entry_t *out);  // 0 = newest
size_t calllog_format(const calllog_entry_t *e, char *out, size_t cap);
void calllog_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]);
