// SPDX-License-Identifier: AGPL-3.0-only
// Call history: the last CALLLOG_KEEP calls of both protocols, newest first.
//
// The decoder opens a call when its set-up is decoded, closes it when the call ends and hands in the
// talker alias when one arrives; the UI lists them newest first. Nothing is allocated: the entries
// live in a ring in .bss, call n is ring[n % CALLLOG_KEEP], and an entry is only ever overwritten
// (never shifted, compacted or re-sorted), so a line read out of the log stays a faithful copy of
// that call until CALLLOG_KEEP further calls have been opened.
//
// Timestamps are wall-clock microseconds since the epoch, supplied by the caller: the module has no
// ESP dependencies and builds on the host. A call is open while end_us is zero.
//
// The identity of a call is its call id together with the system, when the id is known. The DMR
// decoder keys its two timeslots as call ids 1 and 2 (main/decoder.c), which collide with the low
// TETRA call ids, hence the system in the key. With no id a set-up is matched on system, source and
// destination, and only against a call that is still open: a closed call with the same key is
// history, and a new one is a new entry.
//
// One line, as calllog_format() writes it and the panel shows it:
//
//   HH:MM:SS SYS KIND SLOT SRC>DST id ID DURATION [ENC] [EMER] ["ALIAS"]
//
//   22:13:20 TETRA voice TS1 123>456 id 42 12.5s ENC EMER "ALEX"
//   22:13:20 DMR   data  TS- 2260123>91 id 0 open
//
// The duration is end minus start in seconds with one decimal (truncated), or "open". The clock is
// local time, as everywhere else in the UI; before the first time sync it reads 00:00:00.
// calllog_format() returns the number of characters written (never more than cap - 1) and always
// leaves a terminated string; the panel lines are cut the same way at MODE_PANEL_LEN - 1.
//
// The decoder is the only writer (it runs in the DSP task) and the UI only reads: an entry can be
// updated while it is being copied, which at worst shows a half-updated line for one frame. There is
// no allocation and no free, so a reader can never see a dangling entry.

#define _POSIX_C_SOURCE 200809L  // localtime_r

#include <stdio.h>
#include <string.h>
#include <time.h>
#include "mode_ext.h"

static calllog_entry_t ring[CALLLOG_KEEP];
static uint32_t        head;  // calls opened so far; the newest is head - 1
static uint32_t        kept;  // calls in the ring, at most CALLLOG_KEEP

static void copy_str(char* dst, size_t cap, const char* src) {
    if (cap == 0) return;
    snprintf(dst, cap, "%s", src != NULL ? src : "");
}

static bool is_open(const calllog_entry_t* e) {
    return e->end_us == 0;
}

// Back 0 is the newest. A kept entry never changes place in the ring, so the same call is always at
// the same index until it is overwritten.
static calllog_entry_t* entry_at(int back) {
    if (back < 0 || (uint32_t)back >= kept) return NULL;
    return &ring[(head - 1u - (uint32_t)back) % CALLLOG_KEEP];
}

static void store(calllog_entry_t* dst, const calllog_entry_t* src) {
    memset(dst, 0, sizeof *dst);
    dst->sys       = src->sys;
    dst->slot      = src->slot;
    dst->encrypted = src->encrypted;
    dst->emergency = src->emergency;
    dst->group     = src->group;
    dst->call_id   = src->call_id;
    dst->src       = src->src;
    dst->dst       = src->dst;
    dst->freq_hz   = src->freq_hz;
    dst->start_us  = src->start_us;
    dst->end_us    = src->end_us;
    copy_str(dst->kind, sizeof dst->kind, src->kind);
    copy_str(dst->name, sizeof dst->name, src->name);
}

static calllog_entry_t* find_open(const calllog_entry_t* e) {
    for (uint32_t back = 0; back < kept; back++) {
        calllog_entry_t* c = entry_at((int)back);
        if (!is_open(c)) continue;
        if (e->call_id != 0) {
            if (c->call_id == e->call_id && c->sys == e->sys) return c;
        } else if (c->sys == e->sys && c->src == e->src && c->dst == e->dst) {
            return c;
        }
    }
    return NULL;
}

void calllog_init(void) {
    memset(ring, 0, sizeof ring);
    head = 0;
    kept = 0;
}

void calllog_open(const calllog_entry_t* e) {
    if (e == NULL) return;
    calllog_entry_t* c = find_open(e);
    if (c != NULL) {
        // A repeat of the set-up (or a later update of the same call): the entry keeps its place and
        // its start time, and an alias or a kind that already arrived is not lost when the repeat
        // leaves it out.
        int64_t start = c->start_us != 0 ? c->start_us : e->start_us;
        char    kind[CALLLOG_KIND_LEN];
        char    name[CALLLOG_NAME_LEN];
        copy_str(kind, sizeof kind, c->kind);
        copy_str(name, sizeof name, c->name);
        store(c, e);
        if (e->kind[0] == '\0') copy_str(c->kind, sizeof c->kind, kind);
        if (e->name[0] == '\0') copy_str(c->name, sizeof c->name, name);
        c->start_us = start;
        c->end_us   = 0;
        return;
    }
    // When the ring is full this is the oldest entry: it goes, the new one takes its place.
    calllog_entry_t* slot = &ring[head % CALLLOG_KEEP];
    store(slot, e);
    slot->end_us = 0;
    head++;
    if (kept < CALLLOG_KEEP) kept++;
}

void calllog_close(uint32_t call_id, int64_t end_us) {
    for (uint32_t back = 0; back < kept; back++) {
        calllog_entry_t* c = entry_at((int)back);
        if (!is_open(c)) continue;
        if (call_id != 0 && c->call_id != call_id) continue;
        // end_us == 0 means "open" all over the module, so a close without a time falls back to the
        // start of the call and reads as a zero-length one instead of an eternal call.
        c->end_us = end_us > 0 ? end_us : (c->start_us > 0 ? c->start_us : 1);
        return;
    }
}

void calllog_update_name(uint32_t call_id, const char* name) {
    if (name == NULL) return;
    calllog_entry_t* hit = NULL;
    // The alias belongs to the call in progress; only then look at the calls that are already over.
    for (uint32_t back = 0; back < kept && hit == NULL; back++) {
        calllog_entry_t* c = entry_at((int)back);
        if (!is_open(c)) continue;
        if (call_id == 0 || c->call_id == call_id) hit = c;
    }
    if (hit == NULL && call_id != 0) {
        for (uint32_t back = 0; back < kept; back++) {
            calllog_entry_t* c = entry_at((int)back);
            if (c->call_id == call_id) {
                hit = c;
                break;
            }
        }
    }
    if (hit != NULL) copy_str(hit->name, sizeof hit->name, name);
}

int calllog_count(void) {
    return (int)kept;
}

bool calllog_get(int back, calllog_entry_t* out) {
    if (out == NULL) return false;
    const calllog_entry_t* c = entry_at(back);
    if (c == NULL) return false;
    *out = *c;
    return true;
}

static const char* sys_name(uint8_t sys) {
    switch (sys) {
        case CALLLOG_DMR:
            return "DMR";
        case CALLLOG_TETRA:
            return "TETRA";
        default:
            return "?";
    }
}

static void clock_str(int64_t us, char* out, size_t cap) {
    time_t    t = (time_t)(us > 0 ? us / 1000000 : 0);
    struct tm tm;
    if (localtime_r(&t, &tm) == NULL) memset(&tm, 0, sizeof tm);
    snprintf(out, cap, "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
}

static void duration_str(const calllog_entry_t* e, char* out, size_t cap) {
    if (e->end_us == 0) {
        copy_str(out, cap, "open");
        return;
    }
    int64_t dur = e->end_us - e->start_us;
    if (dur < 0) dur = 0;
    snprintf(out, cap, "%lu.%lus", (unsigned long)(dur / 1000000), (unsigned long)(dur / 100000 % 10));
}

size_t calllog_format(const calllog_entry_t* e, char* out, size_t cap) {
    if (out == NULL || cap == 0) return 0;
    out[0] = '\0';
    if (e == NULL) return 0;

    char stamp[9];
    char kind[CALLLOG_KIND_LEN];
    char name[CALLLOG_NAME_LEN];
    char slot[8];
    char dur[24];
    char alias[CALLLOG_NAME_LEN + 4];

    clock_str(e->start_us, stamp, sizeof stamp);
    copy_str(kind, sizeof kind, e->kind);
    if (kind[0] == '\0') copy_str(kind, sizeof kind, "-");
    if (e->slot != 0)
        snprintf(slot, sizeof slot, "TS%u", (unsigned)e->slot);
    else
        copy_str(slot, sizeof slot, "TS-");
    duration_str(e, dur, sizeof dur);
    copy_str(name, sizeof name, e->name);
    alias[0] = '\0';
    if (name[0] != '\0') snprintf(alias, sizeof alias, " \"%s\"", name);

    char line[192];
    int  n = snprintf(line, sizeof line, "%s %-5s %-5s %s %lu>%lu id %lu %s%s%s%s", stamp, sys_name(e->sys), kind, slot,
                      (unsigned long)e->src, (unsigned long)e->dst, (unsigned long)e->call_id, dur,
                      e->encrypted ? " ENC" : "", e->emergency ? " EMER" : "", alias);
    if (n < 0) return 0;
    size_t len = (size_t)n;
    if (len > cap - 1) len = cap - 1;  // truncated cleanly: never a partial line without its NUL
    memcpy(out, line, len);
    out[len] = '\0';
    return len;
}

void calllog_panel(char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]) {
    if (lines == NULL) return;
    snprintf(lines[0], MODE_PANEL_LEN, "Calls %d/%d", calllog_count(), CALLLOG_KEEP);
    for (int i = 1; i < MODE_PANEL_LINES; i++) {
        calllog_entry_t e;
        if (calllog_get(i - 1, &e))
            calllog_format(&e, lines[i], MODE_PANEL_LEN);
        else
            lines[i][0] = '\0';
    }
}
