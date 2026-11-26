/*
 * ysf_rx.c - public API of the System Fusion receiver.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Glue between the two ported layers (ysf_phy.c, ysf_frame.c) and the C API in
 * include/ysf_rx.h: float discriminator audio in, ysf_frame_t callbacks out.
 * Nothing here is protocol logic; it converts the input scale, packs the raw
 * dibits into the 120 air bytes and copies the per-frame results into the
 * public struct so the callback can keep it.
 */

#include "ysf_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ysf_frame.h"
#include "ysf_phy.h"

#define YSF_RX_VERSION "0.1.0"

/** Float samples converted per call.  Bounded stack use, no allocation. */
#define YSF_RX_CHUNK 256

/**
 * Receive matched filter: the air signal is RRC(0.2) shaped, so the receiver
 * needs the same filter to end up with a Nyquist (zero ISI) response.  Eight
 * symbols each side at ten samples per symbol, 81 taps.  OpenRTX can leave
 * this out because its discriminator output has already gone through the
 * radio's IF filter; an SDR has no such filter after the channeliser, and the
 * residual ISI of an unmatched RRC alone is what limits the slicer at high
 * SNR.  Taps are normalised to unity DC gain, so the levels and the deviation
 * calibration do not change.
 */
#define YSF_RX_RRC_TAPS 81
#define YSF_RX_RRC_ALPHA 0.2f
#define YSF_RX_RRC_DELAY ((YSF_RX_RRC_TAPS - 1) / 2)

struct ysf_rx {
    ysf_rx_config_t cfg;
    struct ysf_phy phy;
    struct ysf_frame_layer layer;
    ysf_frame_t frame; /**< snapshot handed to the callback                 */
    ysf_rx_status_t status;
    float rrc[YSF_RX_RRC_TAPS];  /**< matched filter taps                    */
    float hist[YSF_RX_RRC_TAPS]; /**< input history, newest at hist_pos      */
    unsigned hist_pos;
};

/* ------------------------------------------------------------------ */
/* Allocation                                                         */
/* ------------------------------------------------------------------ */

static void *default_alloc(size_t size)
{
    return malloc(size);
}

static void default_free(void *ptr)
{
    free(ptr);
}

/** Root raised cosine, unit peak, t in symbols. */
static float rrc_tap(float t, float alpha)
{
    const float pi = 3.14159265358979f;

    if (fabsf(t) < 1.0e-4f)
        return 1.0f;

    float x = 4.0f * alpha * t;
    float den = 1.0f - x * x;

    if (fabsf(den) < 1.0e-3f)
    {
        float y = pi / (4.0f * alpha);

        return (alpha / sqrtf(2.0f)) *
               ((1.0f + 2.0f / pi) * sinf(y) +
                (1.0f - 2.0f / pi) * cosf(y));
    }

    return (sinf(pi * t * (1.0f - alpha)) + x * cosf(pi * t * (1.0f + alpha))) /
           (pi * t * den);
}

/** Build the matched filter, normalised to unity DC gain. */
static void rrc_init(struct ysf_rx *rx)
{
    const float centre = (float)YSF_RX_RRC_DELAY;
    float sum = 0.0f;

    for (int i = 0; i < YSF_RX_RRC_TAPS; i++)
    {
        rx->rrc[i] = rrc_tap(((float)i - centre) / (float)YSF_PHY_SPS,
                             YSF_RX_RRC_ALPHA);
        sum += rx->rrc[i];
    }

    for (int i = 0; i < YSF_RX_RRC_TAPS; i++)
        rx->rrc[i] /= sum;
}

/** One output sample of the matched filter. */
static float rrc_filter(struct ysf_rx *rx, float x)
{
    rx->hist[rx->hist_pos] = x;

    unsigned k = rx->hist_pos;
    float acc = 0.0f;

    for (int i = 0; i < YSF_RX_RRC_TAPS; i++)
    {
        acc += rx->rrc[i] * rx->hist[k];
        k = (k == 0) ? (YSF_RX_RRC_TAPS - 1) : (k - 1);
    }

    if (++rx->hist_pos == YSF_RX_RRC_TAPS)
        rx->hist_pos = 0;

    return acc;
}

ysf_rx_t *ysf_rx_create(const ysf_rx_config_t *cfg)
{
    void *(*alloc)(size_t) = default_alloc;
    void (*release)(void *) = default_free;

    /* Both hooks or neither: mixing a caller's allocator with libc's free
     * would corrupt the heap. */
    if ((cfg != NULL) && (cfg->alloc != NULL) && (cfg->free != NULL))
    {
        alloc = cfg->alloc;
        release = cfg->free;
    }

    ysf_rx_t *rx = alloc(sizeof(*rx));

    if (rx == NULL)
        return NULL;

    memset(rx, 0, sizeof(*rx));

    if (cfg != NULL)
        rx->cfg = *cfg;
    rx->cfg.alloc = alloc;
    rx->cfg.free = release;

    rrc_init(rx);
    ysf_phy_init(&rx->phy);
    ysf_frame_reset(&rx->layer);

    return rx;
}

void ysf_rx_destroy(ysf_rx_t *rx)
{
    if (rx == NULL)
        return;

    void (*release)(void *) = (rx->cfg.free != NULL) ? rx->cfg.free : default_free;

    release(rx);
}

void ysf_rx_reset(ysf_rx_t *rx)
{
    if (rx == NULL)
        return;

    ysf_phy_reset(&rx->phy);
    ysf_frame_reset(&rx->layer);
    memset(rx->hist, 0, sizeof(rx->hist));
    rx->hist_pos = 0;
    memset(&rx->frame, 0, sizeof(rx->frame));
    memset(&rx->status, 0, sizeof(rx->status));
}

/* ------------------------------------------------------------------ */
/* Frame delivery                                                     */
/* ------------------------------------------------------------------ */

/** Pack 480 dibits, MSB first, into the 120 bytes that go on the air. */
static void pack_bytes(const uint8_t *dibits, uint8_t *bytes)
{
    for (int i = 0; i < YSF_RX_FRAME_BYTES; i++)
    {
        unsigned o = (unsigned)i * 4u;

        bytes[i] = (uint8_t)((dibits[o] << 6) | (dibits[o + 1] << 4) |
                             (dibits[o + 2] << 2) | dibits[o + 3]);
    }
}

/** Copy the internal call state to the public struct. */
static void export_call(const struct ysfCallInfo *src, ysf_call_info_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    dst->fi = src->fi;
    dst->cm = src->cm;
    dst->bn = src->bn;
    dst->bt = src->bt;
    dst->fn = src->fn;
    dst->ft = src->ft;
    dst->dt = src->dt;
    dst->dgid_valid = src->dgidValid;
    dst->dgid = src->dgid;
    memcpy(dst->dest, src->dest, sizeof(dst->dest));
    memcpy(dst->source, src->source, sizeof(dst->source));
    memcpy(dst->uplink, src->uplink, sizeof(dst->uplink));
    memcpy(dst->downlink, src->downlink, sizeof(dst->downlink));
    dst->frames = src->frames;
    dst->bad_fich = src->badFich;
    dst->voices = src->voices;
    dst->unsupported = src->unsupported;
    dst->data_blocks = src->dataBlocks;
}

/** The PHY calls this once per 100 ms frame, inside ysf_phy_push(). */
static void on_frame(const struct ysf_phy_frame *pf, void *user)
{
    ysf_rx_t *rx = (ysf_rx_t *)user;

    const struct ysfDecoded *d =
        ysf_frame_decode(&rx->layer, pf, &rx->frame.fich);

    rx->frame.index++;

    /* The matched filter delays the stream by half its length; report the
     * position in the caller's sample stream, not in the filtered one. */
    rx->frame.sample_index =
        (pf->sampleIndex > (uint64_t)YSF_RX_RRC_DELAY)
            ? (pf->sampleIndex - (uint64_t)YSF_RX_RRC_DELAY)
            : 0;
    rx->frame.sync_errors = pf->syncErrors;
    rx->frame.evm = pf->evm;

    memcpy(rx->frame.dibits, pf->dibits, sizeof(rx->frame.dibits));
    pack_bytes(pf->dibits, rx->frame.bytes);

    rx->frame.voice_count = d->voiceCount;
    for (int i = 0; i < YSF_RX_VOICE_SLOTS; i++)
    {
        rx->frame.voice[i].nbits = d->voice[i].nbits;
        memcpy(rx->frame.voice[i].bits, d->voice[i].bits,
               sizeof(rx->frame.voice[i].bits));
    }

    rx->frame.text_changed = d->textChanged ? 1 : 0;
    export_call(&d->call, &rx->frame.call);

    rx->status.frames++;
    if (d->fichOk)
        rx->status.fich_ok++;
    else
        rx->status.fich_bad++;
    rx->status.voice_slots += d->voiceCount;
    rx->status.unsupported += d->unsupported;
    rx->status.data_blocks += d->dataBlocks;
    rx->status.text_messages += d->textMessages;

    if (rx->cfg.frame_cb != NULL)
        rx->cfg.frame_cb(rx->cfg.user, &rx->frame);
}

/* ------------------------------------------------------------------ */
/* Processing                                                         */
/* ------------------------------------------------------------------ */

void ysf_rx_process_f32(ysf_rx_t *rx, const float *samples, size_t count)
{
    int16_t buf[YSF_RX_CHUNK];

    if ((rx == NULL) || (samples == NULL))
        return;

    while (count > 0)
    {
        size_t n = (count > YSF_RX_CHUNK) ? YSF_RX_CHUNK : count;

        for (size_t i = 0; i < n; i++)
        {
            float x = rrc_filter(rx, samples[i]) * YSF_RX_INPUT_SCALE;

            /* Also turns NaN and infinities into silence: a NaN that reaches
             * the level estimator poisons it for a whole frame. */
            if (!((x >= -32768.0f) && (x <= 32767.0f)))
                x = 0.0f;

            buf[i] = (int16_t)x;
        }

        ysf_phy_push(&rx->phy, buf, n, on_frame, rx);

        samples += n;
        count -= n;
    }
}

void ysf_rx_get_status(const ysf_rx_t *rx, ysf_rx_status_t *status)
{
    if (status == NULL)
        return;

    if (rx == NULL)
    {
        memset(status, 0, sizeof(*status));
        return;
    }

    *status = rx->status;
    status->synced = ysf_phy_synced(&rx->phy) ? 1 : 0;
    status->sync_errors = rx->phy.frame.syncErrors;
    status->evm = rx->phy.frame.evm;
}

const char *ysf_rx_text(const ysf_rx_t *rx, uint8_t *complete)
{
    if (rx == NULL)
        return NULL;

    if (complete != NULL)
        *complete = rx->layer.text.complete ? 1 : 0;

    return rx->layer.text.text;
}

const char *ysf_rx_version(void)
{
    return YSF_RX_VERSION;
}
