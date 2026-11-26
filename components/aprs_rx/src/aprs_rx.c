/* aprs_rx.c - public API glue: allocation, reset, dispatch and status.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "aprs_internal.h"

static void *sys_alloc(size_t size)
{
    return malloc(size);
}

static void sys_free(void *ptr)
{
    free(ptr);
}

aprs_rx_t *aprs_rx_create(const aprs_rx_config_t *cfg)
{
    aprs_rx_config_t c;
    aprs_rx_t *rx;

    memset(&c, 0, sizeof(c));
    if (cfg != NULL)
        c = *cfg;

    if (c.sample_rate_hz == 0u)
        c.sample_rate_hz = APRS_RX_SAMPLE_RATE_HZ;

    /* An allocator without its matching free (or the other way round) would
     * pair foreign memory with free(); use the system pair instead. */
    if (c.alloc == NULL || c.free == NULL) {
        c.alloc = sys_alloc;
        c.free = sys_free;
    }

    rx = c.alloc(sizeof(*rx));
    if (rx == NULL)
        return NULL;
    memset(rx, 0, sizeof(*rx));
    rx->cfg = c;

    if (!aprs_demod_init(&rx->demod, c.sample_rate_hz)) {
        c.free(rx);
        return NULL;
    }
    aprs_hdlc_init(&rx->hdlc);
    return rx;
}

void aprs_rx_destroy(aprs_rx_t *rx)
{
    if (rx != NULL)
        rx->cfg.free(rx);
}

void aprs_rx_reset(aprs_rx_t *rx)
{
    if (rx == NULL)
        return;
    aprs_demod_reset(&rx->demod);
    aprs_hdlc_init(&rx->hdlc);
    memset(&rx->pkt, 0, sizeof(rx->pkt));
    memset(&rx->st, 0, sizeof(rx->st));
}

void aprs_rx_process_s16(aprs_rx_t *rx, const int16_t *audio, int n)
{
    if (rx == NULL || audio == NULL || n <= 0)
        return;
    aprs_demod_s16(rx, audio, n);
    rx->st.samples += (uint64_t)n;
}

void aprs_rx_process_f32(aprs_rx_t *rx, const float *audio, int n)
{
    if (rx == NULL || audio == NULL || n <= 0)
        return;
    aprs_demod_f32(rx, audio, n);
    rx->st.samples += (uint64_t)n;
}

void aprs_rx_process_levels(aprs_rx_t *rx, const uint8_t *levels, size_t n)
{
    if (rx == NULL || levels == NULL)
        return;
    for (size_t i = 0; i < n; i++)
        aprs_hdlc_level(rx, levels[i] ? 1u : 0u);
}

void aprs_rx_get_status(const aprs_rx_t *rx, aprs_rx_status_t *st)
{
    if (rx == NULL || st == NULL)
        return;

    *st = rx->st;
    st->dcd = rx->hdlc.dcd;
    st->locked = rx->demod.locked;
    st->timing_trim = rx->demod.trim;
    st->level_dbfs = (rx->demod.ms > 1e-20f)
        ? 10.0f * log10f(rx->demod.ms) : -200.0f;
}

/* A deframed frame: FCS already checked, still carrying its two FCS bytes. */
void aprs_rx_frame(struct aprs_rx *rx, const uint8_t *frame, size_t len)
{
    aprs_packet_t *pkt = &rx->pkt;

    if (len < 2u)
        return;

    memset(pkt, 0, sizeof(*pkt));
    if (!aprs_ax25_parse(frame, len - 2u, pkt)) {
        rx->st.parse_errors++;
        return;
    }
    if ((rx->cfg.flags & APRS_RX_FLAG_STRICT_PID) && pkt->pid != 0xf0u) {
        rx->st.dropped_pid++;
        return;
    }

    rx->st.frames++;
    if ((unsigned)pkt->type < (unsigned)APRS_INFO_TYPE_COUNT)
        rx->st.type_count[pkt->type]++;

    if (rx->cfg.packet_cb != NULL)
        rx->cfg.packet_cb(rx->cfg.user, pkt);
}
