/*
 * nxdn_rx - NXDN48 receiver facade over the ported OpenRTX NXDN PHY.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "nxdn_rx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "protocols/NXDN/NxdnDefs.h"
#include "protocols/NXDN/NxdnFec.h"
#include "protocols/NXDN/NxdnPhy.h"

/** Samples converted per nxdnPhy_push() call, 10 ms at 48 kHz. */
#define NXDN_RX_BLOCK 480

/** Frames with a failed LICH parity before AUTO negates the input. */
#define NXDN_RX_AUTO_FRAMES 3

/**
 * Only frames this clean count as evidence for AUTO.  A false sync on noise
 * comes out at an EVM of 0.22-0.26 and passes the 4-bit LICH parity about
 * half the time; a real frame, in either polarity, is at 0.06-0.12 on a clean
 * channel.  Without this gate the noise before a transmission settles the
 * polarity at random (measured through the app's channel filter).
 */
#define NXDN_RX_AUTO_MAX_EVM 0.18f

struct nxdn_rx {
    struct nxdnPhy *phy;
    nxdn_rx_config_t cfg;
    nxdn_rx_status_t status;
    nxdn_frame_t frame;
    uint8_t auto_flip;   /* AUTO: negate the input samples              */
    uint8_t auto_bad;    /* AUTO: consecutive frames with a bad LICH    */
    uint8_t auto_locked; /* AUTO: the last clean frame passed the LICH  */
    int16_t block[NXDN_RX_BLOCK];
};

/* ------------------------------------------------------------------ */
/* Frame mapping                                                      */
/* ------------------------------------------------------------------ */

static nxdn_frame_type_t classify(const struct nxdnFrame *f)
{
    if (!f->lichOk)
        return NXDN_FRAME_UNKNOWN;

    switch (f->lich.rfType) {
    case NXDN_RF_RCCH:
        return NXDN_FRAME_CONTROL;
    case NXDN_RF_RTCH:
    case NXDN_RF_RDCH:
    case NXDN_RF_RTCH_C:
        if (f->lich.usc == NXDN_USC_UDCH)
            return NXDN_FRAME_DATA;
        if (f->lich.usc == NXDN_USC_SACCH_IDLE)
            return NXDN_FRAME_IDLE;
        if ((f->lich.usc == NXDN_USC_SACCH_NS)
            || (f->lich.usc == NXDN_USC_SACCH_SF)) {
            if (f->lich.steal == NXDN_STEAL_NONE)
                return NXDN_FRAME_VOICE;
            return NXDN_FRAME_VOICE_FACCH;
        }
        return NXDN_FRAME_UNKNOWN;
    default:
        return NXDN_FRAME_UNKNOWN;
    }
}

/** 348 raw bits after the LICH: dibit i gives bit 2i (sign) and 2i+1. */
static void payload_bits(const struct nxdnFrame *f, uint8_t *out)
{
    memset(out, 0, NXDN_RX_PAYLOAD_BYTES);

    for (int i = 0; i < (NXDN_RX_PAYLOAD_DIBITS - NXDN_LICH_DIBITS); i++) {
        const uint8_t d = f->dibits[NXDN_LICH_DIBITS + i];

        if (((d >> 1) & 1u) != 0u)
            out[(2 * i) >> 3] |= (uint8_t)(0x80u >> ((2 * i) & 7));
        if ((d & 1u) != 0u)
            out[(2 * i + 1) >> 3] |= (uint8_t)(0x80u >> ((2 * i + 1) & 7));
    }
}

static void on_phy_frame(const struct nxdnFrame *f, void *user)
{
    nxdn_rx_t *rx = (nxdn_rx_t *)user;
    nxdn_frame_t *o = &rx->frame;

    memset(o, 0, sizeof(*o));

    o->type           = classify(f);
    o->rfch           = (uint8_t)f->lich.rfType;
    o->usc            = (uint8_t)f->lich.usc;
    o->steal          = (uint8_t)f->lich.steal;
    o->direction      = f->lich.outbound ? 1u : 0u;
    o->lich           = f->lich.raw;
    o->lich_parity_ok = f->lich.parityOk ? 1u : 0u;
    o->sacch_ok       = f->sacchOk ? 1u : 0u;
    o->sacch_sr       = f->sacchSr;
    memcpy(o->sacch_bits, f->sacchBits, sizeof(o->sacch_bits));

    o->voice_first = f->voiceFirst;
    o->voice_count = f->voiceCount;
    o->ambe_count  = (uint8_t)f->frameCount;
    if (o->ambe_count > NXDN_RX_VCH_PER_FRAME)
        o->ambe_count = NXDN_RX_VCH_PER_FRAME;

    for (int i = 0; i < o->ambe_count; i++)
        memcpy(o->ambe[i], f->frame[i], NXDN_RX_AMBE_BYTES);

    memcpy(o->dibits, f->dibits, sizeof(o->dibits));
    payload_bits(f, o->payload);

    o->inverted    = f->inverted ? 1u : 0u;
    o->sync_errors = f->syncErrors;
    o->score       = f->score;
    o->evm         = f->evm;
    o->symbol      = f->symbol;

    rx->status.decoded++;
    if (!o->lich_parity_ok)
        rx->status.lich_errors++;

    /*
     * AUTO never settles for good: a run of clean frames that all fail the
     * LICH parity means the sign is wrong, whatever was decided before.
     * Noise frames are ignored either way (see NXDN_RX_AUTO_MAX_EVM).  The
     * wrong sign still passes the 4-bit parity now and then and loses most
     * frame syncs, so AUTO can take a transmission or two to settle; a front
     * end whose sign is known should set it instead.
     */
    if ((rx->cfg.polarity == NXDN_POLARITY_AUTO)
        && (o->evm <= NXDN_RX_AUTO_MAX_EVM)) {
        if (o->lich_parity_ok) {
            rx->auto_locked = 1;
            rx->auto_bad = 0;
        } else if (++rx->auto_bad >= NXDN_RX_AUTO_FRAMES) {
            rx->auto_bad = 0;
            rx->auto_locked = 0;
            rx->auto_flip ^= 1u;
        }
    }

    /*
     * A false sync (noise shaping itself into the frame sync word) produces a
     * frame whose LICH parity almost never checks out, and an LICH that does
     * not check out says nothing about the frame type, the voice position or
     * the SACCH.  Upstream drops those before the vocoder and so do we, unless
     * the caller asks for everything the correlator emits.
     */
    if (rx->cfg.drop_bad_lich && !o->lich_parity_ok) {
        rx->status.dropped++;
        return;
    }

    rx->status.frames++;
    if (o->ambe_count != 0u) {
        rx->status.voice_frames++;
        rx->status.ambe_frames += o->ambe_count;
    }
    if (o->sacch_ok)
        rx->status.sacch_ok++;

    rx->status.last_sync_errors = o->sync_errors;
    rx->status.last_score       = o->score;
    rx->status.last_evm         = o->evm;
    rx->status.last_symbol      = o->symbol;

    if (!rx->status.synced) {
        rx->status.synced = 1;
        rx->status.sync_acquired++;
    }

    if (rx->cfg.on_frame != NULL)
        rx->cfg.on_frame(rx->cfg.user, o);
}

static void update_sync(nxdn_rx_t *rx)
{
    if (rx->status.synced && !nxdnPhy_synced(rx->phy)) {
        rx->status.synced = 0;
        rx->status.sync_lost++;
    }
}

/** Negate the input: the explicit setting, or what AUTO settled on. */
static bool polarity_inverts(const nxdn_rx_t *rx)
{
    if (rx->cfg.polarity == NXDN_POLARITY_INVERTED)
        return true;
    if (rx->cfg.polarity == NXDN_POLARITY_NORMAL)
        return false;

    return rx->auto_flip != 0u;
}

/* ------------------------------------------------------------------ */
/* Public API                                                         */
/* ------------------------------------------------------------------ */

void nxdn_rx_config_default(nxdn_rx_config_t *cfg)
{
    if (cfg == NULL)
        return;

    memset(cfg, 0, sizeof(*cfg));
    cfg->polarity = NXDN_POLARITY_AUTO;
    cfg->drop_bad_lich = 1;
}

nxdn_rx_t *nxdn_rx_create(const nxdn_rx_config_t *cfg)
{
    void *(*alloc)(size_t) = ((cfg != NULL) && (cfg->alloc != NULL)) ? cfg->alloc : malloc;
    void (*release)(void *) = ((cfg != NULL) && (cfg->free != NULL)) ? cfg->free : free;
    nxdn_rx_t *rx = (nxdn_rx_t *)alloc(sizeof(*rx));

    if (rx == NULL)
        return NULL;
    memset(rx, 0, sizeof(*rx));

    rx->phy = (struct nxdnPhy *)alloc(nxdnPhy_state_size());
    if (rx->phy == NULL) {
        release(rx);
        return NULL;
    }
    memset(rx->phy, 0, nxdnPhy_state_size());
    nxdnPhy_reset(rx->phy);

    if (cfg != NULL)
        rx->cfg = *cfg;
    rx->cfg.alloc = alloc;
    rx->cfg.free = release;

    return rx;
}

void nxdn_rx_destroy(nxdn_rx_t *rx)
{
    if (rx == NULL)
        return;

    void (*release)(void *) = rx->cfg.free;
    release(rx->phy);
    release(rx);
}

void nxdn_rx_reset(nxdn_rx_t *rx)
{
    if (rx == NULL)
        return;

    nxdnPhy_reset(rx->phy);

    const uint32_t acquired = rx->status.sync_acquired;
    const uint32_t lost     = rx->status.sync_lost;

    memset(&rx->status, 0, sizeof(rx->status));
    memset(&rx->frame, 0, sizeof(rx->frame));

    rx->status.sync_acquired = acquired;
    rx->status.sync_lost     = lost;

    /* The polarity found so far is a property of the front end, not of the
     * stream: keep it, but let AUTO search again from the native sign. */
    rx->auto_bad = 0;
    rx->auto_locked = 0;
}

size_t nxdn_rx_process_s16(nxdn_rx_t *rx, const int16_t *samples, size_t count)
{
    if ((rx == NULL) || (samples == NULL) || (count == 0u))
        return 0;

    const uint32_t before = rx->status.frames;

    while (count != 0u) {
        const size_t n = (count < NXDN_RX_BLOCK) ? count : NXDN_RX_BLOCK;
        const bool invert = polarity_inverts(rx);

        if (invert) {
            for (size_t i = 0; i < n; i++) {
                int v = -(int)samples[i];

                rx->block[i] = (int16_t)((v > 32767) ? 32767 : v);
            }
            nxdnPhy_push(rx->phy, rx->block, n, on_phy_frame, rx);
        } else {
            nxdnPhy_push(rx->phy, samples, n, on_phy_frame, rx);
        }

        samples += n;
        count -= n;
    }

    update_sync(rx);

    return (size_t)(rx->status.frames - before);
}

size_t nxdn_rx_process_f32(nxdn_rx_t *rx, const float *samples, size_t count)
{
    if ((rx == NULL) || (samples == NULL) || (count == 0u))
        return 0;

    const uint32_t before = rx->status.frames;

    while (count != 0u) {
        const size_t n = (count < NXDN_RX_BLOCK) ? count : NXDN_RX_BLOCK;
        const bool invert = polarity_inverts(rx);

        for (size_t i = 0; i < n; i++) {
            float x = samples[i];

            if (!isfinite(x))
                x = 0.0f;
            if (invert)
                x = -x;

            x *= NXDN_RX_F32_SCALE;

            if (x > 32767.0f)
                x = 32767.0f;
            else if (x < -32767.0f)
                x = -32767.0f;

            rx->block[i] = (int16_t)lrintf(x);
        }

        nxdnPhy_push(rx->phy, rx->block, n, on_phy_frame, rx);

        samples += n;
        count -= n;
    }

    update_sync(rx);

    return (size_t)(rx->status.frames - before);
}

void nxdn_rx_get_status(const nxdn_rx_t *rx, nxdn_rx_status_t *out)
{
    if ((rx == NULL) || (out == NULL))
        return;

    *out = rx->status;
    out->synced = nxdnPhy_synced(rx->phy) ? 1u : 0u;
}

size_t nxdn_rx_state_size(void)
{
    return sizeof(nxdn_rx_t) + nxdnPhy_state_size();
}
