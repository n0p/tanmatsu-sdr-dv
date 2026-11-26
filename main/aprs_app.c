// SPDX-License-Identifier: AGPL-3.0-only
// APRS mode: the 1200 Bd receiver from components/aprs_rx, its packets to the message log and the
// decoder panel. Fed with the 48 kHz FM discriminator output before de-emphasis (main/radio.c).
//
// The receiver is allocated lazily by the first aprs_app_feed() call. aprs_app_panel() uses static
// and stack storage only, and this file includes no ESP headers: the host test tests/test_aprs_app.c
// builds it against a stub msglog_put().

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "aprs_rx.h"
#include "mode_ext.h"

// From app.h; declared here so the file does not pull in the ESP application header.
void msglog_put(const char* sys, bool plmn, unsigned mcc, unsigned mnc, const char* from, const char* to,
                const char* kind, const char* text);

#define APRS_HISTORY  2   // packets kept for the panel
#define APRS_PATH_LEN 48  // "SRC>DST,DIGI,..." as aprs_format_packet() renders it, cut for the panel
#define APRS_KIND_LEN 8   // aprs_info_type_name()
#define APRS_TEXT_LEN 92  // information field text that fits after the panel's three-space prefix

typedef struct {
    char path[APRS_PATH_LEN];
    char kind[APRS_KIND_LEN];
    char text[APRS_TEXT_LEN];
} aprs_last_t;

static bool             inited;              // aprs_app_init() has run, rx may still be NULL
static aprs_rx_t*       rx;                  // NULL until init, or if the allocation failed
static aprs_rx_status_t status;              // snapshot taken in the feed task: aprs_rx does no locking
static aprs_last_t      last[APRS_HISTORY];  // newest first
static int              last_n;

// Copy src into dst, cutting it at cap - 1 bytes. No snprintf: a long packet must not make the
// compiler warn about a truncation it cannot rule out, and the copy has to be allocation free.
static void copy_cut(char* dst, size_t cap, const char* src) {
    size_t n = 0;

    if (cap == 0) return;
    while (n + 1 < cap && src[n] != '\0') {
        dst[n] = src[n];
        n++;
    }
    dst[n] = '\0';
}

static void on_packet(void* user, const aprs_packet_t* pkt) {
    char        line[APRS_RX_MAX_INFO + 160];
    const char* kind;
    char*       body;
    char*       colon;

    (void)user;
    if (pkt == NULL) return;

    // "SRC>DST,DIGI: BODY". The log keeps the addresses in their own columns, so it gets the body.
    kind = aprs_info_type_name(pkt->type);
    aprs_format_packet(pkt, line, sizeof(line));
    body  = line;
    colon = strchr(line, ':');
    if (colon != NULL) {
        *colon = '\0';
        body   = colon + 1;
        while (*body == ' ') body++;
    }
    msglog_put("APRS", false, 0, 0, pkt->src, pkt->dst, kind, body);

    // pkt and everything it points to are only valid during this call: keep what the panel shows.
    memmove(&last[1], &last[0], sizeof(last[0]) * (APRS_HISTORY - 1));
    copy_cut(last[0].path, sizeof(last[0].path), line);
    copy_cut(last[0].kind, sizeof(last[0].kind), kind);
    copy_cut(last[0].text, sizeof(last[0].text), body);
    if (last_n < APRS_HISTORY) last_n++;
}

static void ensure_rx(void) {
    aprs_rx_config_t cfg;

    if (rx != NULL) return;
    memset(&cfg, 0, sizeof(cfg));
    cfg.packet_cb = on_packet;
    cfg.flags     = APRS_RX_FLAG_STRICT_PID;  // APRS is PID 0xF0 and nothing else
    rx            = aprs_rx_create(&cfg);
    aprs_rx_get_status(rx, &status);  // NULL safe: without a receiver the panel says so
}

void aprs_app_init(void) {
    // The receiver is small, but every internal byte counts before the USB host is installed.
    // Start it on the first APRS block instead of in dec_init().
    memset(&status, 0, sizeof(status));
    last_n = 0;
    memset(last, 0, sizeof(last));
    inited = true;
}

void aprs_app_reset(void) {
    if (rx != NULL) {
        aprs_rx_reset(rx);
        aprs_rx_get_status(rx, &status);
    } else {
        memset(&status, 0, sizeof(status));
    }
    // The panel starts empty again as well: the packets it showed were from before the reset.
    last_n = 0;
    memset(last, 0, sizeof(last));
}

void aprs_app_feed(const float* disc, int n) {
    if (disc == NULL || n <= 0) return;
    ensure_rx();
    if (rx == NULL) return;
    aprs_rx_process_f32(rx, disc, n);
    // The receiver does no locking: sample the status here, in the task that feeds it, and let the
    // panel read the copy.
    aprs_rx_get_status(rx, &status);
}

void aprs_app_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]) {
    if (rx == NULL) {
        snprintf(lines[0], MODE_PANEL_LEN, "APRS: %s",
                 inited ? "receiver starts on the first APRS block" : "not initialised");
        for (int i = 1; i < MODE_PANEL_LINES; i++) lines[i][0] = '\0';
        return;
    }

    snprintf(lines[0], MODE_PANEL_LEN, "APRS 1200 Bd  DCD %s  clock %s  level %6.1f dBFS  trim %+.2f",
             status.dcd ? "on" : "off", status.locked ? "locked" : "unlocked", (double)status.level_dbfs,
             (double)status.timing_trim);
    snprintf(lines[1], MODE_PANEL_LEN, "frames %u  bad FCS %u  aborts %u  drop %u  parse %u", (unsigned)status.frames,
             (unsigned)status.bad_fcs, (unsigned)status.aborts, (unsigned)status.dropped_pid,
             (unsigned)status.parse_errors);

    if (last_n <= 0) {
        snprintf(lines[2], MODE_PANEL_LEN, "1  -  no packets yet");
        lines[3][0] = '\0';
        snprintf(lines[4], MODE_PANEL_LEN, "2  -");
        return;
    }
    snprintf(lines[2], MODE_PANEL_LEN, "1 %.40s [%s]", last[0].path, last[0].kind);
    snprintf(lines[3], MODE_PANEL_LEN, "   %.92s", last[0].text);
    if (last_n < 2) {
        snprintf(lines[4], MODE_PANEL_LEN, "2  -");
    } else {
        snprintf(lines[4], MODE_PANEL_LEN, "2 %.32s [%s] %.38s", last[1].path, last[1].kind, last[1].text);
    }
}
