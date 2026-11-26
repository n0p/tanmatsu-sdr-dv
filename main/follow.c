// SPDX-License-Identifier: AGPL-3.0-only
// TETRA call following, see follow.h.
#include "follow.h"
#include <string.h>

void follow_init(follow_state_t* s) {
    memset(s, 0, sizeof(*s));
}

void follow_cancel(follow_state_t* s) {
    s->active     = false;
    s->cand_count = 0;
}

static uint32_t distance(uint32_t a, uint32_t b) {
    return a > b ? a - b : b - a;
}

follow_action_t follow_poll(follow_state_t* s, const follow_in_t* in, uint32_t* out_hz) {
    if (!in->enabled || !in->tetra) {
        s->active     = false;
        s->cand_count = 0;
        s->last_seq   = in->ann_seq;
        return FOLLOW_NONE;
    }

    // A new announcement from the main carrier. Speech calls on another carrier are
    // candidates; the same call has to be announced twice before the receiver moves,
    // so a single corrupted PDU does not drag it away.
    if (in->ann_seq != s->last_seq) {
        s->last_seq                  = in->ann_seq;
        const bool different_carrier = in->target_hz != 0 && distance(in->target_hz, in->cur_hz) >= FOLLOW_MIN_SHIFT_HZ;
        if (in->speech && different_carrier) {
            if (s->cand_count > 0 && s->cand_hz == in->target_hz && s->cand_call == in->call_id &&
                in->now_us - s->cand_at <= FOLLOW_CONFIRM_US) {
                s->cand_count++;
            } else {
                s->cand_hz    = in->target_hz;
                s->cand_call  = in->call_id;
                s->cand_count = 1;
            }
            s->cand_at = in->now_us;
        } else {
            s->cand_count = 0;
        }
    }

    if (s->active) {
        // Traffic on the carrier is what says the call is still there: speech, signalling
        // or an encrypted frame all count.
        if (in->activity_us != 0 && in->now_us - in->activity_us < FOLLOW_TRAFFIC_US) s->last_voice_at = in->now_us;

        // Anybody moving the receiver by hand takes over: stay where they put it.
        if (in->cur_hz != s->target_hz) {
            s->active     = false;
            s->cand_count = 0;
            return FOLLOW_NONE;
        }

        // A second call announced on another carrier while this one runs: follow it too.
        if (s->cand_count >= 2 && s->cand_hz != s->target_hz) {
            s->target_hz     = s->cand_hz;
            s->call_id       = s->cand_call;
            s->start_at      = in->now_us;
            s->last_voice_at = in->now_us;
            s->cand_count    = 0;
            *out_hz          = s->target_hz;
            return FOLLOW_TUNE;
        }

        // Nothing on the traffic carrier for a while: the call is over, go back home.
        if (in->now_us - s->last_voice_at >= FOLLOW_TRAFFIC_US && in->now_us - s->start_at >= FOLLOW_HOLD_US) {
            s->active     = false;
            s->cand_count = 0;
            if (s->home_hz == 0) return FOLLOW_NONE;
            *out_hz = s->home_hz;
            return FOLLOW_RETURN;
        }
        return FOLLOW_NONE;
    }

    if (s->cand_count >= 2) {
        const uint32_t home = in->main_hz != 0 ? in->main_hz : in->cur_hz;
        s->cand_count       = 0;
        if (s->cand_hz == home) return FOLLOW_NONE;  // the call is on the main carrier already
        s->active        = true;
        s->home_hz       = home;
        s->target_hz     = s->cand_hz;
        s->call_id       = s->cand_call;
        s->start_at      = in->now_us;
        s->last_voice_at = in->now_us;
        *out_hz          = s->target_hz;
        return FOLLOW_TUNE;
    }
    return FOLLOW_NONE;
}
