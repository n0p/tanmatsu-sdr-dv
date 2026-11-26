// SPDX-License-Identifier: AGPL-3.0-only
// Host check of the TETRA call-follow logic: gcc -O2 -Imain tests/test_follow.c main/follow.c -o /tmp/test_follow
// (the module has no ESP dependencies on purpose).
#include <stdio.h>
#include <string.h>
#include "follow.h"

static int failures;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);            \
            failures++;                                                      \
        }                                                                    \
    } while (0)

static follow_in_t base_in(uint32_t cur, uint32_t main_hz, uint32_t target, uint16_t call, int64_t now) {
    follow_in_t in;
    memset(&in, 0, sizeof(in));
    in.enabled   = true;
    in.tetra     = true;
    in.cur_hz    = cur;
    in.main_hz   = main_hz;
    in.target_hz = target;
    in.call_id   = call;
    in.speech    = true;
    in.now_us    = now;
    return in;
}

static void test_disabled_or_analog(void) {
    follow_state_t s;
    follow_init(&s);
    uint32_t out = 0;

    follow_in_t in = base_in(391262500, 391262500, 391887500, 7, 1000000);
    in.enabled     = false;
    in.ann_seq     = 1;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
    in.ann_seq = 2;
    in.now_us += 1000000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);

    in          = base_in(391262500, 391262500, 391887500, 7, 5000000);
    in.tetra    = false;
    in.ann_seq  = 3;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
}

static void test_confirmation_and_return(void) {
    follow_state_t s;
    follow_init(&s);
    uint32_t out = 0;

    follow_in_t in = base_in(391262500, 391262500, 391887500, 42, 1000000);
    in.ann_seq     = 1;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
    CHECK(!s.active);

    in.ann_seq = 2;
    in.now_us += 900000;  // the main carrier repeats the set-up about once a second
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_TUNE);
    CHECK(out == 391887500);
    CHECK(s.active && s.home_hz == 391262500 && s.target_hz == 391887500 && s.call_id == 42);

    // On the traffic carrier: frames are flowing, stay.
    in.cur_hz      = 391887500;
    in.target_hz   = 0;  // the traffic carrier does not repeat the set-up
    in.activity_us = in.now_us - 100000;
    in.now_us += 1000000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
    CHECK(s.active);

    // The call ends: no frame for 6 s (and the hold has passed).
    in.now_us += 7000000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_RETURN);
    CHECK(out == 391262500);
    CHECK(!s.active);
}

static void test_user_tuning_cancels(void) {
    follow_state_t s;
    follow_init(&s);
    uint32_t out = 0;

    follow_in_t in = base_in(391262500, 391262500, 391887500, 1, 1000000);
    in.ann_seq     = 1;
    follow_poll(&s, &in, &out);
    in.ann_seq = 2;
    in.now_us += 500000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_TUNE);

    // The user turns the knob: the follow must not drag the receiver back.
    in.cur_hz = 391900000;
    in.now_us += 1000000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
    CHECK(!s.active);
}

static void test_unstable_and_same_carrier(void) {
    follow_state_t s;
    follow_init(&s);
    uint32_t out = 0;

    // Two different targets do not confirm each other.
    follow_in_t in = base_in(391262500, 391262500, 391887500, 1, 1000000);
    in.ann_seq     = 1;
    follow_poll(&s, &in, &out);
    in.target_hz = 391900000;
    in.ann_seq   = 2;
    in.now_us += 500000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
    in.target_hz = 391887500;
    in.ann_seq   = 3;
    in.now_us += 500000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);

    // A call on the tuned carrier itself is not a move.
    in = base_in(391262500, 391262500, 391262500, 9, 2000000);
    in.ann_seq = 4;
    follow_poll(&s, &in, &out);
    in.ann_seq = 5;
    in.now_us += 500000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);

    // Announcements too far apart do not confirm either.
    in = base_in(391262500, 391262500, 391887500, 9, 3000000);
    in.ann_seq = 6;
    follow_poll(&s, &in, &out);
    in.ann_seq = 7;
    in.now_us += FOLLOW_CONFIRM_US + 1;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
}

static void test_follow_second_call(void) {
    follow_state_t s;
    follow_init(&s);
    uint32_t out = 0;

    follow_in_t in = base_in(391262500, 391262500, 391887500, 1, 1000000);
    in.ann_seq     = 1;
    follow_poll(&s, &in, &out);
    in.ann_seq = 2;
    in.now_us += 500000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_TUNE);

    // While the first call runs, the cell announces another one elsewhere.
    in.cur_hz      = 391887500;
    in.target_hz   = 391925000;
    in.call_id     = 2;
    in.activity_us = in.now_us;
    in.ann_seq     = 3;
    in.now_us += 1000000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_NONE);
    in.ann_seq = 4;
    in.now_us += 500000;
    CHECK(follow_poll(&s, &in, &out) == FOLLOW_TUNE);
    CHECK(out == 391925000 && s.target_hz == 391925000 && s.home_hz == 391262500);
}

int main(void) {
    test_disabled_or_analog();
    test_confirmation_and_return();
    test_user_tuning_cancels();
    test_unstable_and_same_carrier();
    test_follow_second_call();
    if (failures) {
        printf("test_follow: %d failed\n", failures);
        return 1;
    }
    printf("test_follow: all passed\n");
    return 0;
}
