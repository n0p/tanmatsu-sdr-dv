// SPDX-License-Identifier: AGPL-3.0-only
// TETRA call following: the cell announces, in the channel allocation of a call set-up,
// the traffic carrier the call will use. This module decides when the receiver leaves the
// main carrier for that one and when it goes back. It is plain C with no ESP dependencies,
// so tests/test_follow.c runs it on the host.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define FOLLOW_CONFIRM_US   3000000  // two announcements this close count as the same call
#define FOLLOW_HOLD_US      4000000  // a new call gets this long before it must show traffic
#define FOLLOW_TRAFFIC_US   2000000  // no traffic frame for this long: the call is over
#define FOLLOW_MIN_SHIFT_HZ 1000     // allocations this close to the frequency are not a move

// What the application and the decoder know at one poll (once per UI frame).
typedef struct {
    bool     enabled;      // setting: follow calls
    bool     tetra;        // the receiver is in TETRA mode
    uint32_t cur_hz;       // frequency the receiver is tuned to
    uint32_t ann_seq;      // the decoder bumps this for every speech call announcement
    uint32_t target_hz;    // traffic carrier of the announced call
    uint32_t main_hz;      // main carrier of the cell
    uint16_t call_id;      // call identifier of the announcement
    bool     speech;       // the announcement is a clear speech call
    int64_t  activity_us;  // when the decoder last saw traffic on the tuned carrier
    int64_t  now_us;       // esp_timer_get_time()
} follow_in_t;

typedef enum {
    FOLLOW_NONE = 0,
    FOLLOW_TUNE,    // move to *out_hz
    FOLLOW_RETURN,  // the call is over: back to *out_hz (the main carrier)
} follow_action_t;

typedef struct {
    bool     active;
    uint32_t home_hz;    // main carrier the follow started from
    uint32_t target_hz;  // traffic carrier being heard
    uint16_t call_id;
    uint32_t last_seq;
    uint32_t cand_hz;  // allocation waiting for its second announcement
    uint16_t cand_call;
    int      cand_count;
    int64_t  cand_at;
    int64_t  start_at;
    int64_t  last_voice_at;
} follow_state_t;

void            follow_init(follow_state_t* s);
void            follow_cancel(follow_state_t* s);
// Returns what the caller has to do this frame; when the action is not FOLLOW_NONE,
// *out_hz holds the new frequency.
follow_action_t follow_poll(follow_state_t* s, const follow_in_t* in, uint32_t* out_hz);
