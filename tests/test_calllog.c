// SPDX-License-Identifier: AGPL-3.0-only
// Host check of the call-history ring. The module has no ESP dependencies on purpose, so it builds
// and runs on the host:
//
//   gcc -std=c11 -O2 -Wall -Wextra -Werror -Wdouble-promotion -Imain tests/test_calllog.c main/calllog.c
//       -o /tmp/test_calllog && /tmp/test_calllog
//
// TZ is pinned to UTC so the HH:MM:SS in the lines can be checked against known epoch values.

#define _POSIX_C_SOURCE 200809L  // setenv, tzset

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "mode_ext.h"

static int failures;

#define CHECK(cond)                                                \
    do {                                                           \
        if (!(cond)) {                                             \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            failures++;                                            \
        }                                                          \
    } while (0)

#define CHECK_STR(got, want)                                                                              \
    do {                                                                                                  \
        const char* g_ = (got);                                                                           \
        const char* w_ = (want);                                                                          \
        if (g_ == NULL || strcmp(g_, w_) != 0) {                                                          \
            printf("FAIL %s:%d  \"%s\" != \"%s\"\n", __FILE__, __LINE__, g_ != NULL ? g_ : "(null)", w_); \
            failures++;                                                                                   \
        }                                                                                                 \
    } while (0)

#define T0 (1700000000LL * 1000000LL)  // 2023-11-14 22:13:20 UTC

static calllog_entry_t mk(uint8_t sys, uint32_t id, uint32_t src, uint32_t dst, int64_t start_us, const char* kind) {
    calllog_entry_t e;
    memset(&e, 0, sizeof e);
    e.sys      = sys;
    e.call_id  = id;
    e.src      = src;
    e.dst      = dst;
    e.start_us = start_us;
    snprintf(e.kind, sizeof e.kind, "%s", kind);
    return e;
}

static void test_empty(void) {
    calllog_init();
    calllog_entry_t e;
    CHECK(calllog_count() == 0);
    CHECK(!calllog_get(0, &e));
    CHECK(!calllog_get(-1, &e));
    CHECK(!calllog_get(1, &e));
    CHECK(!calllog_get(0, NULL));
}

// 70 calls into a 64-entry ring: the first six go, the sequence and the newest-first order hold.
static void test_wrap_and_order(void) {
    calllog_init();
    for (int i = 0; i < 70; i++) {
        calllog_entry_t e = mk(CALLLOG_DMR, (uint32_t)(1000 + i), 100u + (uint32_t)i, 9, T0 + i * 60000000LL, "voice");
        e.slot            = 1;
        e.freq_hz         = 391000000u + (uint32_t)i;
        calllog_open(&e);
    }
    CHECK(calllog_count() == CALLLOG_KEEP);

    calllog_entry_t e = {0};
    CHECK(calllog_get(0, &e) && e.call_id == 1069);
    CHECK(calllog_get(1, &e) && e.call_id == 1068);
    CHECK(calllog_get(63, &e) && e.call_id == 1006);
    CHECK(!calllog_get(64, &e));

    // 1000..1005 are gone, nothing older creeps back in, and the order is strictly newest first.
    int64_t prev = INT64_MAX;
    for (int back = 0; back < CALLLOG_KEEP; back++) {
        CHECK(calllog_get(back, &e));
        CHECK(e.call_id >= 1006);
        CHECK(e.slot == 1);
        CHECK(e.start_us < prev);
        prev = e.start_us;
    }

    // Closing a call that was already overwritten must not close anything else.
    calllog_close(1000, T0 + 5000000LL);
    calllog_close(999, T0 + 5000000LL);
    for (int back = 0; back < CALLLOG_KEEP; back++) {
        CHECK(calllog_get(back, &e));
        CHECK(e.end_us == 0);
    }

    // Closing one that is in the ring stores its end: id 1010 is back 59, id 1006 is the oldest.
    CHECK(calllog_get(59, &e) && e.call_id == 1010);
    calllog_close(1010, T0 + 10 * 60000000LL + 12500000LL);
    CHECK(calllog_get(59, &e) && e.end_us == T0 + 10 * 60000000LL + 12500000LL);
    calllog_close(1006, T0 + 6 * 60000000LL + 1000000LL);
    CHECK(calllog_get(63, &e) && e.call_id == 1006 && e.end_us == T0 + 6 * 60000000LL + 1000000LL);

    // 200 more calls: the count stays bounded, the newest is the last opened.
    for (int i = 0; i < 200; i++) {
        calllog_entry_t n = mk(CALLLOG_TETRA, (uint32_t)(5000 + i), 1, 2, T0 + 100000000LL + i * 1000000LL, "voice");
        calllog_open(&n);
    }
    CHECK(calllog_count() == CALLLOG_KEEP);
    CHECK(calllog_get(0, &e) && e.call_id == 5199 && e.sys == CALLLOG_TETRA);
    CHECK(calllog_get(63, &e) && e.call_id == 5136);

    char lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    calllog_panel(lines);
    CHECK_STR(lines[0], "Calls 64/64");
}

// An entry already in the log is not moved by the calls that come after it (until it is overwritten).
static void test_stable_positions(void) {
    calllog_init();
    for (int i = 0; i < 10; i++) {
        calllog_entry_t e = mk(CALLLOG_DMR, (uint32_t)(200 + i), (uint32_t)i, 9, T0 + i * 1000000LL, "voice");
        e.slot            = 1;
        calllog_open(&e);
    }
    calllog_entry_t a = {0}, b = {0};
    CHECK(calllog_get(3, &a) && a.call_id == 206);

    calllog_entry_t n = mk(CALLLOG_DMR, 300, 42, 9, T0 + 20000000LL, "voice");
    calllog_open(&n);
    CHECK(calllog_count() == 11);
    CHECK(calllog_get(4, &b) && b.call_id == 206);  // same entry, one place further back
    CHECK(calllog_get(3, &b) && b.call_id == 207);
    CHECK(calllog_get(0, &b) && b.call_id == 300);

    // Updating an open call in place keeps its position and its start time.
    calllog_entry_t u = mk(CALLLOG_DMR, 300, 43, 10, T0 + 90000000LL, "");
    u.encrypted       = 1;
    calllog_open(&u);
    CHECK(calllog_count() == 11);
    CHECK(calllog_get(0, &b) && b.call_id == 300 && b.src == 43 && b.dst == 10 && b.encrypted);
    CHECK(b.start_us == T0 + 20000000LL);
    CHECK_STR(b.kind, "voice");
}

static void test_open_update_close(void) {
    calllog_init();
    calllog_entry_t e = mk(CALLLOG_TETRA, 42, 111, 222, T0, "voice");
    e.group           = 1;
    e.slot            = 1;
    e.freq_hz         = 391000000;
    calllog_open(&e);
    CHECK(calllog_count() == 1);

    // The network repeats the set-up: later timestamp, new destination and flags, no kind, no alias.
    calllog_entry_t u = mk(CALLLOG_TETRA, 42, 111, 333, T0 + 3000000LL, "");
    u.slot            = 2;
    u.encrypted       = 1;
    u.emergency       = 1;
    u.freq_hz         = 392000000;
    calllog_open(&u);
    CHECK(calllog_count() == 1);
    calllog_entry_t got = {0};
    CHECK(calllog_get(0, &got));
    CHECK(got.start_us == T0);
    CHECK(got.dst == 333);
    CHECK(got.slot == 2);
    CHECK(got.freq_hz == 392000000);
    CHECK(got.encrypted == 1 && got.emergency == 1);
    CHECK(got.group == 0);  // a repeat refreshes the flags; only kind and alias are sticky
    CHECK_STR(got.kind, "voice");
    CHECK(got.end_us == 0);

    // The talker alias arrives while the call is up.
    calllog_update_name(42, "ALEX");
    CHECK(calllog_get(0, &got) && strcmp(got.name, "ALEX") == 0);

    // The call ends: end stored, duration in the line.
    calllog_close(42, T0 + 12500000LL);
    CHECK(calllog_get(0, &got) && got.end_us == T0 + 12500000LL);
    char line[160];
    calllog_format(&got, line, sizeof line);
    CHECK(strstr(line, "12.5s") != NULL);
    CHECK(strstr(line, " open") == NULL);

    // A second close does nothing to it.
    calllog_close(42, T0 + 99000000LL);
    CHECK(calllog_get(0, &got) && got.end_us == T0 + 12500000LL);

    // An alias can still arrive for a call that is already over.
    calllog_update_name(42, "BOB");
    CHECK(calllog_get(0, &got) && strcmp(got.name, "BOB") == 0);

    // The same id afterwards is a new call, not a resurrection of the closed one.
    calllog_open(&e);
    CHECK(calllog_count() == 2);
    CHECK(calllog_get(0, &got) && got.call_id == 42 && got.end_us == 0 && got.dst == 222);
    CHECK(calllog_get(1, &got) && got.call_id == 42 && got.end_us == T0 + 12500000LL);

    // An alias with no id goes to the call in progress.
    calllog_update_name(0, "CARL");
    CHECK(calllog_get(0, &got) && strcmp(got.name, "CARL") == 0);
    CHECK(calllog_get(1, &got) && strcmp(got.name, "BOB") == 0);
}

// No call id: the set-up is matched on system, source and destination while the call is open.
static void test_anonymous_calls(void) {
    calllog_init();
    calllog_entry_t a = mk(CALLLOG_DMR, 0, 7001, 9, T0, "voice");
    a.slot            = 1;
    calllog_open(&a);

    calllog_entry_t b = mk(CALLLOG_DMR, 0, 7001, 9, T0 + 1000000LL, "voice");
    b.slot            = 2;
    calllog_open(&b);
    CHECK(calllog_count() == 1);
    calllog_entry_t got = {0};
    CHECK(calllog_get(0, &got) && got.slot == 2);
    CHECK(got.start_us == T0);

    calllog_entry_t c = mk(CALLLOG_DMR, 0, 7002, 9, T0 + 2000000LL, "voice");
    calllog_open(&c);
    CHECK(calllog_count() == 2);

    calllog_entry_t d = mk(CALLLOG_TETRA, 0, 7001, 9, T0 + 3000000LL, "sds");
    calllog_open(&d);
    CHECK(calllog_count() == 3);
    CHECK(calllog_get(0, &got) && got.sys == CALLLOG_TETRA && got.dst == 9);

    // No id to close: the call in progress goes, the anonymous DMR one stays open.
    calllog_close(0, T0 + 5000000LL);
    CHECK(calllog_get(0, &got) && got.sys == CALLLOG_TETRA && got.end_us == T0 + 5000000LL);
    CHECK(calllog_get(1, &got) && got.sys == CALLLOG_DMR && got.end_us == 0);

    // A closed anonymous call no longer matches, so the same key opens a new entry.
    calllog_entry_t d2 = mk(CALLLOG_TETRA, 0, 7001, 9, T0 + 6000000LL, "sds");
    calllog_open(&d2);
    CHECK(calllog_count() == 4);
    CHECK(calllog_get(0, &got) && got.sys == CALLLOG_TETRA && got.end_us == 0);
}

// The DMR timeslot flow the decoder follows: id 1 and 2 for the two timeslots, updates in between,
// and a new call on a slot after the previous one ended.
static void test_dmr_timeslots(void) {
    calllog_init();
    calllog_entry_t ts1 = mk(CALLLOG_DMR, 1, 1001, 9, T0, "voice");
    ts1.slot            = 1;
    calllog_open(&ts1);
    calllog_entry_t ts2 = mk(CALLLOG_DMR, 2, 2002, 9, T0 + 1000000LL, "voice");
    ts2.slot            = 2;
    calllog_open(&ts2);
    CHECK(calllog_count() == 2);

    // A grant update on TS1: same id, new destination, position and start unchanged.
    calllog_entry_t ts1u = mk(CALLLOG_DMR, 1, 1001, 10, T0 + 2000000LL, "voice");
    ts1u.slot            = 1;
    calllog_open(&ts1u);
    CHECK(calllog_count() == 2);
    calllog_entry_t got = {0};
    CHECK(calllog_get(1, &got) && got.slot == 1 && got.dst == 10 && got.start_us == T0);

    // TS1 ends, TS2 keeps going.
    calllog_close(1, T0 + 4000000LL);
    CHECK(calllog_get(1, &got) && got.end_us == T0 + 4000000LL);
    CHECK(calllog_get(0, &got) && got.slot == 2 && got.end_us == 0);

    // TS1 comes back: a new entry, the old one stays as it was.
    calllog_entry_t again = mk(CALLLOG_DMR, 1, 1001, 9, T0 + 5000000LL, "voice");
    again.slot            = 1;
    calllog_open(&again);
    CHECK(calllog_count() == 3);
    CHECK(calllog_get(0, &got) && got.slot == 1 && got.end_us == 0);
    CHECK(calllog_get(2, &got) && got.slot == 1 && got.end_us == T0 + 4000000LL);
}

// The DMR decoder keys its calls by timeslot (1 and 2), so the same number in the other system is a
// different call and must not be merged into the DMR entry.
static void test_call_id_per_system(void) {
    calllog_init();
    calllog_entry_t t = mk(CALLLOG_TETRA, 1, 10, 20, T0, "voice");
    calllog_open(&t);
    calllog_entry_t d = mk(CALLLOG_DMR, 1, 30, 40, T0 + 1000000LL, "voice");
    d.slot            = 1;
    calllog_open(&d);
    CHECK(calllog_count() == 2);
    calllog_entry_t got = {0};
    CHECK(calllog_get(0, &got) && got.sys == CALLLOG_DMR && got.src == 30 && got.slot == 1);
    CHECK(calllog_get(1, &got) && got.sys == CALLLOG_TETRA && got.src == 10);

    calllog_close(1, T0 + 7000000LL);  // newest open with id 1: the DMR one
    CHECK(calllog_get(0, &got) && got.sys == CALLLOG_DMR && got.end_us == T0 + 7000000LL);
    CHECK(calllog_get(1, &got) && got.sys == CALLLOG_TETRA && got.end_us == 0);
}

static void check_duration(int64_t start_us, int64_t end_us, const char* want) {
    calllog_entry_t e = mk(CALLLOG_DMR, 7, 1, 2, start_us, "voice");
    e.end_us          = end_us;
    char line[160];
    calllog_format(&e, line, sizeof line);
    if (strstr(line, want) == NULL) {
        printf("FAIL duration \"%s\" not in \"%s\"\n", want, line);
        failures++;
    }
}

static void test_durations(void) {
    check_duration(T0, 0, "open");
    check_duration(T0, T0, "0.0s");
    check_duration(T0, T0 + 1, "0.0s");
    check_duration(T0, T0 + 50000, "0.0s");
    check_duration(T0, T0 + 999999, "0.9s");
    check_duration(T0, T0 + 1000000, "1.0s");
    check_duration(T0, T0 + 12500000, "12.5s");
    check_duration(T0, T0 + 59900000, "59.9s");
    check_duration(T0, T0 + 600000000, "600.0s");
    check_duration(T0, T0 - 5000000, "0.0s");  // an end before the start does not go negative
    check_duration(0, 0, "open");
}

static void test_format(void) {
    calllog_entry_t e = mk(CALLLOG_TETRA, 42, 123, 456, T0, "voice");
    e.slot            = 1;
    e.encrypted       = 1;
    e.emergency       = 1;
    snprintf(e.name, sizeof e.name, "ALEX");
    e.end_us = e.start_us + 12500000LL;

    char   line[160];
    size_t n = calllog_format(&e, line, sizeof line);
    CHECK(n == strlen(line));
    CHECK_STR(line, "22:13:20 TETRA voice TS1 123>456 id 42 12.5s ENC EMER \"ALEX\"");

    // DMR, no id, no kind, no slot, still open: the fields keep their columns.
    calllog_entry_t d = mk(CALLLOG_DMR, 0, 2260123, 91, T0, "");
    d.slot            = 2;
    calllog_format(&d, line, sizeof line);
    CHECK_STR(line, "22:13:20 DMR   -     TS2 2260123>91 id 0 open");

    d.slot = 0;
    calllog_format(&d, line, sizeof line);
    CHECK(strstr(line, " TS- ") != NULL);

    // Another time of day, and the epoch itself.
    calllog_entry_t t = mk(CALLLOG_DMR, 1, 1, 2, (1700000000LL + 3661) * 1000000LL, "data");
    calllog_format(&t, line, sizeof line);
    CHECK(strncmp(line, "23:14:21 ", 9) == 0);
    CHECK(strstr(line, "data  TS- ") != NULL);

    t.start_us = 0;
    calllog_format(&t, line, sizeof line);
    CHECK(strncmp(line, "00:00:00 ", 9) == 0);

    t.start_us = -5000000;
    calllog_format(&t, line, sizeof line);
    CHECK(strncmp(line, "00:00:00 ", 9) == 0);

    // A group call and a 32-bit id still print in full.
    calllog_entry_t g = mk(CALLLOG_TETRA, 4294967295u, 4294967295u, 0, (8 * 3600LL) * 1000000LL, "sds");
    g.group           = 1;
    calllog_format(&g, line, sizeof line);
    CHECK_STR(line, "08:00:00 TETRA sds   TS- 4294967295>0 id 4294967295 open");

    // Truncation: always NUL-terminated, never longer than cap - 1.
    char small[16];
    memset(small, 'x', sizeof small);
    n = calllog_format(&e, small, sizeof small);
    CHECK(n == 15);
    CHECK(strlen(small) == 15);
    CHECK(small[15] == '\0');
    CHECK(strncmp(small, "22:13:20", 8) == 0);

    char one[1] = {'x'};
    CHECK(calllog_format(&e, one, 1) == 0);
    CHECK(one[0] == '\0');

    char untouched[4] = {'x', 'x', 'x', '\0'};
    CHECK(calllog_format(&e, untouched, 0) == 0);
    CHECK_STR(untouched, "xxx");

    CHECK(calllog_format(&e, NULL, 10) == 0);

    line[0] = 'x';
    CHECK(calllog_format(NULL, line, sizeof line) == 0);
    CHECK(line[0] == '\0');
}

static void test_panel(void) {
    char lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    memset(lines, 'x', sizeof lines);
    calllog_init();
    calllog_panel(lines);
    CHECK_STR(lines[0], "Calls 0/64");
    for (int i = 1; i < MODE_PANEL_LINES; i++) CHECK(lines[i][0] == '\0');

    for (int i = 0; i < 6; i++) {
        calllog_entry_t e = mk(CALLLOG_DMR, (uint32_t)(i + 1), (uint32_t)(100 + i), 9, T0 + i * 1000000LL, "voice");
        e.slot            = (uint8_t)(1 + i % 2);
        calllog_open(&e);
        if (i % 2 == 0) calllog_close(e.call_id, e.start_us + 2000000LL);
    }
    calllog_panel(lines);
    CHECK_STR(lines[0], "Calls 6/64");

    // Newest first, one call per line, and every line is exactly what calllog_format() gives.
    static const char* const ids[MODE_PANEL_LINES - 1] = {"id 6 ", "id 5 ", "id 4 ", "id 3 "};
    calllog_entry_t          e;
    char                     want[160];
    for (int back = 0; back < MODE_PANEL_LINES - 1; back++) {
        CHECK(calllog_get(back, &e));
        calllog_format(&e, want, sizeof want);
        CHECK(strlen(want) < (size_t)MODE_PANEL_LEN);
        CHECK_STR(lines[back + 1], want);
        CHECK(strstr(lines[back + 1], ids[back]) != NULL);
    }
    CHECK(strstr(lines[1], " open") != NULL);  // call 6 is still up
    CHECK(strstr(lines[2], "2.0s") != NULL);   // call 5 ended
    for (int i = 0; i < MODE_PANEL_LINES; i++) CHECK(strlen(lines[i]) < (size_t)MODE_PANEL_LEN);
}

// A call line longer than the panel line is cut at 95 characters, cleanly.
static void test_panel_truncation(void) {
    calllog_init();
    calllog_entry_t e = mk(CALLLOG_TETRA, 4294967295u, 4294967295u, 4294967295u, (8 * 3600LL) * 1000000LL, "voice");
    e.encrypted       = 1;
    e.emergency       = 1;
    snprintf(e.name, sizeof e.name, "ABCDEFGHIJKLMNOPQRSTUVW");
    calllog_open(&e);
    calllog_close(e.call_id, e.start_us + 999999900000LL);  // open() opens: the end comes from close()

    char full[160];
    CHECK(calllog_get(0, &e));
    size_t n = calllog_format(&e, full, sizeof full);
    CHECK(strlen(full) == n);
    CHECK(n > (size_t)MODE_PANEL_LEN - 1);
    static const char prefix[] = "08:00:00 TETRA voice TS- 4294967295>4294967295 id 4294967295 999999.9s";
    CHECK(strlen(prefix) == 70);
    CHECK(strncmp(full, prefix, sizeof prefix - 1) == 0);

    char lines[MODE_PANEL_LINES][MODE_PANEL_LEN];
    calllog_panel(lines);
    CHECK_STR(lines[0], "Calls 1/64");
    CHECK(strlen(lines[1]) == (size_t)MODE_PANEL_LEN - 1);
    CHECK(lines[1][MODE_PANEL_LEN - 1] == '\0');
    CHECK(strncmp(lines[1], full, (size_t)MODE_PANEL_LEN - 1) == 0);
    CHECK(lines[2][0] == '\0');
    CHECK(lines[3][0] == '\0');
    CHECK(lines[4][0] == '\0');
}

int main(void) {
    setenv("TZ", "UTC", 1);
    tzset();

    test_empty();
    test_wrap_and_order();
    test_stable_positions();
    test_open_update_close();
    test_anonymous_calls();
    test_dmr_timeslots();
    test_call_id_per_system();
    test_durations();
    test_format();
    test_panel();
    test_panel_truncation();

    if (failures) {
        printf("test_calllog: %d failed\n", failures);
        return 1;
    }
    printf("test_calllog: all passed\n");
    return 0;
}
