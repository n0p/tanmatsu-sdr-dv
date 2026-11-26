/* aprs_hdlc.c - NRZI decoding, HDLC deframing and the FCS check.
 *
 * Bits arrive as NRZI levels: a data bit 0 flips the level, a 1 keeps it.
 * The resulting bit stream is HDLC framed: 0x7e flags delimit frames, a zero
 * is stuffed after five consecutive ones, seven or more ones abort a frame.
 * Byte order is least significant bit first, the FCS is the low byte first
 * and a good frame leaves the CRC-CCITT residue 0xF0B8.
 *
 * The run-of-ones state machine holds ones back until the next zero says what
 * they were: six ones plus a zero are a flag, five ones plus a zero are five
 * data bits and the stuffed zero, seven or more are an abort. That costs one
 * bit of latency and makes the flag test exact. OpenRTX
 * (openrtx/src/protocols/APRS/hdlc.c) uses the same approach; the code below
 * was written from the AX.25 v2.2 framing rules.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <string.h>

#include "aprs_internal.h"

#define APRS_HDLC_FLAG 0x7eu
#define APRS_HDLC_MIN_FRAME 18u /* dst + src + control + pid + FCS */

void aprs_hdlc_init(aprs_hdlc_t *h)
{
    memset(h, 0, sizeof(*h));
    h->dcd = 0;
}

static void start_frame(aprs_hdlc_t *h)
{
    h->in_frame = 1;
    h->len = 0;
    h->bit_buf = 0;
    h->bit_count = 0;
    h->overflow = 0;
    h->bits_since_flag = 0;
    h->dcd = 1;
}

static void push_bit(aprs_hdlc_t *h, uint8_t bit)
{
    if (!h->in_frame)
        return;

    if (bit)
        h->bit_buf |= (uint8_t)(1u << h->bit_count);

    if (++h->bit_count == 8u) {
        if (h->len < APRS_RX_MAX_FRAME)
            h->frame[h->len++] = h->bit_buf;
        else
            h->overflow = 1;
        h->bit_buf = 0;
        h->bit_count = 0;
    }
}

/* Closing flag: check the FCS and hand the frame up. The one or two bits of
 * the closing flag's leading zero sit in bit_buf and never complete a byte,
 * so the frame length is exactly the transmitted one. */
static void end_frame(struct aprs_rx *rx)
{
    aprs_hdlc_t *h = &rx->hdlc;

    if (!h->in_frame)
        return;

    h->in_frame = 0;

    if (h->overflow) {
        rx->st.overflows++;
        return;
    }
    if (h->len < APRS_HDLC_MIN_FRAME) {
        if (h->len > 0u)
            rx->st.short_frames++;
        return;
    }
    if (!aprs_fcs_ok(h->frame, h->len)) {
        rx->st.bad_fcs++;
        return;
    }

    aprs_rx_frame(rx, h->frame, h->len);
}

void aprs_hdlc_level(struct aprs_rx *rx, uint8_t level)
{
    aprs_hdlc_t *h = &rx->hdlc;
    uint8_t bit;

    rx->st.bits++;

    if (h->bits_since_flag < 0xffffu)
        h->bits_since_flag++;

    /* The first level carries no information: there is nothing to compare it
     * with, and priming the decoder with a one would turn the leading zero of
     * the opening flag into a seventh one. */
    if (!h->level_valid) {
        h->level_valid = 1;
        h->last_level = level;
        return;
    }

    bit = (level == h->last_level) ? 1u : 0u;
    h->last_level = level;

    if (bit) {
        if (h->ones < 8u)
            h->ones++;
        return;
    }

    switch (h->ones) {
    case 6: /* flag: close the frame in progress, open the next one */
        end_frame(rx);
        start_frame(h);
        rx->st.flags++;
        break;
    case 5: /* five data ones and the stuffed zero */
        for (uint8_t i = 0; i < 5u; i++)
            push_bit(h, 1);
        break;
    default:
        if (h->ones > 6u) {
            /* seven or more ones: abort, the frame is lost */
            rx->st.aborts++;
            h->in_frame = 0;
        } else {
            for (uint8_t i = 0; i < h->ones; i++)
                push_bit(h, 1);
            push_bit(h, 0);
        }
        break;
    }
    h->ones = 0;

    /* DCD drops when no flag has been seen for a whole maximum-size frame. */
    if (h->bits_since_flag > 8u * (APRS_RX_MAX_FRAME + 8u))
        h->dcd = 0;
}
