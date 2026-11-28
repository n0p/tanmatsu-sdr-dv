// SPDX-License-Identifier: AGPL-3.0-only
// Glue for the OpenRTX-derived digital receivers. See digi_app.h.

#include "digi_app.h"

#include "decoder.h"
#include "dstar_rx.h"
#include "dstar_vocoder.h"
#include "dmr_vocoder.h"
#include "imbe_vocoder.h"
#include "m17_rx.h"
#include "nxdn_rx.h"
#include "p25_rx.h"
#include "ysf_rx.h"

#include "codec2.h"

#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include <stdio.h>
#include <string.h>

static const char* TAG = "digi";

typedef struct {
    bool available;
    bool synced;
    char line[MODE_PANEL_LINES][MODE_PANEL_LEN];
} digi_snap_t;

static SemaphoreHandle_t lock;
static demod_mode_t      active = MODE_COUNT;
static void*             rx;

static digi_snap_t snap;

// Carrier offset. A transmitter a few hundred Hz off (or the dongle's residual error) puts a DC term
// on the discriminator; 1 kHz of it is as large as the NXDN deviation, and the NXDN and YSF slicers
// assume none. A slow mean (50 ms) removes it without touching the scrambled data. The D-STAR PHY
// tracks the offset itself (it needs it within the 13 ms bit sync), and P25 and M17 take their
// levels from the frame sync, so those three get the samples as they are.
#define DIGI_DC_TAU_S 0.05f
static float digi_dc;

// The last frame of each receiver, copied in its callback. Only the DSP task writes these; the
// panel gets the formatted snapshot instead.
static nxdn_frame_t      nxdn_last;
static ysf_frame_t       ysf_last;
static dstar_rx_header_t dstar_hdr;
static dstar_rx_frame_t  dstar_last;
static p25_rx_frame_t    p25_last;
static bool              have_nxdn;
static bool              have_ysf;
static bool              have_dstar_hdr;    // a header to show (kept after the transmission)
static bool              dstar_hdr_this_tx;  // ... and it belongs to the current transmission
static bool              have_dstar_frame;
static bool              have_p25;
static uint16_t          p25_tg;   // from the last LDU1 whose link control decoded:
static uint32_t          p25_src;  // LDU2 and the others do not carry it
static char              ysf_text[YSF_RX_TEXT_MAX + 1];
static char              dstar_text[DSTAR_RX_TEXT_LEN + 1];

// M17: the LSF of the current (or last) transmission, the last stream frame, the last packet.
static m17_lsf_t          m17_lsf;
static bool               have_m17_lsf;      // an LSF to show (kept after the transmission)
static bool               m17_lsf_this_tx;   // ... and it belongs to the current transmission
static m17_stream_frame_t m17_last;
static bool               have_m17_frame;
static char               m17_text[M17_RX_TEXT_MAX + 1];
static char               m17_pkt[64];       // last packet, one line
// Codec 2 decoders, created with the M17 receiver: 3200 for "voice", 1600 for "voice + data".
static struct CODEC2*     c2_3200;
static struct CODEC2*     c2_1600;
static bool               c2_1600_tried;     // made once per M17 session, on demand
static bool               have_m17_frame_since_bert;  // a stream/packet after the last BERT run

// ---- speech -------------------------------------------------------------------------------------

#define DIGI_SPURT_US  400000  // a pause this long starts a new talk spurt
#define DIGI_PREFILL_MS 80     // lead with silence so the audio ring does not run dry

static demod_mode_t digi_voice_mode = MODE_COUNT;
static int64_t      digi_voice_last_us;

static void digi_voice_reset(demod_mode_t mode) {
    switch (mode) {
        case MODE_NXDN:
        case MODE_YSF:
            ambe_vocoder_reset();
            break;
        case MODE_P25:
            imbe_vocoder_reset();
            break;
        case MODE_DSTAR:
            dstar_vocoder_reset();
            break;
        default:
            break;
    }
}

// Called once per received voice frame, before decoding it.
static void digi_voice_begin(demod_mode_t mode) {
    const int64_t now = esp_timer_get_time();
    if (mode != digi_voice_mode || now - digi_voice_last_us > DIGI_SPURT_US) {
        static const int16_t silence[480];
        digi_voice_reset(mode);
        dec_speech_reset();
        for (int i = 0; i < DIGI_PREFILL_MS / 10; i++) audio_push(silence, 480);
    }
    digi_voice_mode    = mode;
    digi_voice_last_us = now;
}

static void digi_voice_out(const int16_t* pcm, int n) {
    digi_voice_last_us = esp_timer_get_time();
    dec_speech_out(pcm, n);
}

// One 20 ms voice frame. The speech arrives in bursts (four frames per NXDN frame, five per YSF
// frame, nine per P25 LDU) and the audio ring is fed from them alone: a frame the vocoder refuses
// still takes its 20 ms, or the speech after it plays early and the ring runs dry.
static void digi_voice_frame(int rc, const int16_t* pcm) {
    static const int16_t silence[160];
    digi_voice_out(rc >= 0 ? pcm : silence, 160);
}

static const char* nxdn_type_name(nxdn_frame_type_t t) {
    switch (t) {
        case NXDN_FRAME_VOICE:
            return "voice";
        case NXDN_FRAME_VOICE_FACCH:
            return "voice+FACCH";
        case NXDN_FRAME_IDLE:
            return "idle";
        case NXDN_FRAME_DATA:
            return "data";
        case NXDN_FRAME_CONTROL:
            return "control";
        default:
            return "unknown";
    }
}

static const char* nxdn_rfch_name(uint8_t v) {
    switch (v) {
        case NXDN_RX_RF_RCCH:
            return "RCCH";
        case NXDN_RX_RF_RTCH:
            return "RTCH";
        case NXDN_RX_RF_RDCH:
            return "RDCH";
        default:
            return "RTCH-C";
    }
}

static const char* ysf_fi_name(uint8_t v) {
    switch (v) {
        case YSF_FI_HEADER:
            return "header";
        case YSF_FI_COMMUNICATION:
            return "communication";
        case YSF_FI_TERMINATOR:
            return "terminator";
        default:
            return "test";
    }
}

static const char* ysf_cm_name(uint8_t v) {
    switch (v) {
        case YSF_CM_GROUP:
            return "group";
        case YSF_CM_RADIO_ID:
            return "radio ID";
        case YSF_CM_INDIVIDUAL:
            return "individual";
        default:
            return "reserved";
    }
}

static const char* ysf_dt_name(uint8_t v) {
    switch (v) {
        case YSF_DT_VD_MODE1:
            return "V/D 1";
        case YSF_DT_DATA_FR:
            return "data";
        case YSF_DT_VD_MODE2:
            return "V/D 2";
        default:
            return "voice";
    }
}

static const char* dstar_state_name(dstar_rx_state_t v) {
    switch (v) {
        case DSTAR_RX_STATE_SEARCH:
            return "search";
        case DSTAR_RX_STATE_HEADER:
            return "header";
        default:
            return "data";
    }
}

// ---- callbacks ---------------------------------------------------------------------------------

static uint32_t nxdn_good;  // frames that passed the check below, for the panel

static void on_nxdn(void* user, const nxdn_frame_t* f) {
    (void)user;
    // A false sync on the noise between transmissions passes the 4-bit LICH parity half the time.
    // Those come out at an EVM of 0.22-0.26, real frames at 0.06-0.12; a good SACCH CRC also
    // vouches for the frame. Anything else is neither shown nor played (it would be about one
    // second of garbage a minute on an open channel).
    if (!(f->evm <= 0.2f || f->sacch_ok)) return;
    nxdn_good++;
    memcpy(&nxdn_last, f, sizeof(nxdn_last));
    have_nxdn = true;

    if (f->ambe_count > 0) {
        static int16_t pcm[AMBE_VOCODER_PCM_SAMPLES];
        digi_voice_begin(MODE_NXDN);
        for (unsigned i = 0; i < f->ambe_count && i < NXDN_RX_VCH_PER_FRAME; i++) {
            digi_voice_frame(ambe_vocoder_decode(f->ambe[i], pcm), pcm);
        }
    }
}

static void on_ysf(void* user, const ysf_frame_t* f) {
    (void)user;
    // After the end of a transmission the receiver keeps its frame clock for a few frames, whose
    // FICH does not decode: keep showing the last real one.
    if (f->fich.valid) {
        memcpy(&ysf_last, f, sizeof(ysf_last));
        have_ysf = true;
    }
    if (f->text_changed && rx != NULL) {
        uint8_t     complete = 0;
        const char* text     = ysf_rx_text((const ysf_rx_t*)rx, &complete);
        if (text != NULL) snprintf(ysf_text, sizeof(ysf_text), "%s", text);
    }

    if (f->voice_count > 0 && f->fich.dt != YSF_DT_VOICE_FR) {
        static int16_t pcm[AMBE_VOCODER_PCM_SAMPLES];
        digi_voice_begin(MODE_YSF);
        for (unsigned i = 0; i < f->voice_count && i < YSF_RX_VOICE_SLOTS; i++) {
            const ysf_voice_slot_t* slot = &f->voice[i];
            int                     rc   = -1;
            if (slot->nbits == 72) {
                uint8_t frame[AMBE_VOCODER_FRAME_BYTES] = {0};
                for (int b = 0; b < 72; b++) {
                    frame[b >> 3] = (uint8_t)((frame[b >> 3] << 1) | (slot->bits[b] & 1u));
                }
                rc = ambe_vocoder_decode(frame, pcm);
            } else if (slot->nbits == 49) {
                rc = ambe_vocoder_decode_ambe(slot->bits, pcm);
            }
            digi_voice_frame(rc, pcm);
        }
    }
}

static void on_dstar_header(void* user, const dstar_rx_header_t* h) {
    (void)user;
    memcpy(&dstar_hdr, h, sizeof(dstar_hdr));
    have_dstar_hdr    = true;
    dstar_hdr_this_tx = true;
}

static void on_dstar_frame(void* user, const dstar_rx_frame_t* f) {
    (void)user;
    memcpy(&dstar_last, f, sizeof(dstar_last));
    have_dstar_frame = true;

    if (dstar_hdr_this_tx && (dstar_hdr.flags[0] & DSTAR_RX_FLAG_DATA)) return;
    static int16_t pcm[DSTAR_VOCODER_PCM_SAMPLES];
    digi_voice_begin(MODE_DSTAR);
    digi_voice_frame(dstar_vocoder_decode(f->voice, pcm), pcm);
}

static void on_dstar_slow(void* user, const dstar_rx_slow_t* s) {
    (void)user;
    if (s->text != NULL) snprintf(dstar_text, sizeof(dstar_text), "%s", s->text);
    // After a late entry (no header heard) the copy the slow data repeats is the only header.
    if (s->header_copy_crc_ok && !dstar_hdr_this_tx) {
        memcpy(&dstar_hdr, &s->header, sizeof(dstar_hdr));
        have_dstar_hdr    = true;
        dstar_hdr_this_tx = true;
    }
}

static void on_dstar_eot(void* user) {
    (void)user;
    dstar_hdr_this_tx = false;  // the next transmission brings its own header (or a copy of it)
}

static void on_p25(void* user, const p25_rx_frame_t* f) {
    (void)user;
    memcpy(&p25_last, f, sizeof(p25_last));
    have_p25 = true;
    if (f->lcValid) {
        p25_tg  = f->talkgroup;
        p25_src = f->source;
    }

    if (f->voiceCount > 0) {
        static int16_t pcm[IMBE_VOCODER_PCM_SAMPLES];
        digi_voice_begin(MODE_P25);
        for (unsigned i = 0; i < f->voiceCount && i < P25_RX_IMBE_PER_LDU; i++) {
            // An uncorrectable codeword still takes its 20 ms: more than 5 errors makes the decoder
            // repeat the last frame (and mute after a few, TIA-102.BABA 7.7-7.8).
            const int nerr = f->voiceValid[i] ? 0 : 7;
            digi_voice_frame(imbe_vocoder_decode_errs(f->voice[i], nerr, pcm), pcm);
        }
    }
}

// M17 ------------------------------------------------------------------------------------------

static void on_m17_lsf(void* user, const m17_lsf_t* l) {
    (void)user;
    if (!m17_lsf_this_tx) m17_pkt[0] = 0;  // a new transmission: the last packet line goes
    have_m17_frame_since_bert = true;
    memcpy(&m17_lsf, l, sizeof(m17_lsf));
    have_m17_lsf    = true;
    m17_lsf_this_tx = true;
    if (rx != NULL) {
        bool complete = false;
        snprintf(m17_text, sizeof(m17_text), "%s", m17_rx_text((const m17_rx_t*)rx, &complete));
    }
}

static void on_m17_stream(void* user, const m17_stream_frame_t* f) {
    (void)user;
    memcpy(&m17_last, f, sizeof(m17_last));
    have_m17_frame            = true;
    have_m17_frame_since_bert = true;

    // The TYPE comes from the LSF, or after a late entry from LICH chunk 2 (within six frames).
    // Until it is known nothing is played: the stream could be encrypted or data, and Codec 2 would
    // make noise of it.
    if (f->type < 0) return;
    const uint16_t type  = (uint16_t)f->type;
    const uint8_t  dtype = (type >> 1) & 3u;
    if (!(type & 1u) || ((type >> 3) & 3u) != 0) return;  // packet, or encrypted: not played
    if (dtype != M17_DATA_VOICE && dtype != M17_DATA_VOICE_DATA) return;
    // A signed stream ends with an authentication frame (FN 7FFB) and four signature frames
    // (7FFC..7FFE, FFFF): not speech.
    if ((type & (1u << 11)) && f->fn >= 0x7FFB) return;

    // Each stream frame is 40 ms of speech: two 20 ms Codec 2 3200 frames (8 bytes each), or one
    // 40 ms Codec 2 1600 frame (the first 8 bytes; the other 8 are data). A frame the Viterbi
    // decoder does not vouch for still takes its 40 ms, as silence.
    static int16_t pcm[320];
    digi_voice_begin(MODE_M17);
    if (dtype == M17_DATA_VOICE && c2_3200 != NULL) {
        for (int i = 0; i < 2; i++) {
            if (f->good) codec2_decode(c2_3200, pcm, &f->payload[8 * i]);
            digi_voice_frame(f->good ? 0 : -1, pcm);
        }
    } else if (dtype == M17_DATA_VOICE_DATA) {
        // Made on the first such frame, once (31 kB in 11 small blocks, a few hundred us); if it
        // fails the stream stays silent rather than retrying every 40 ms.
        if (c2_1600 == NULL && !c2_1600_tried) {
            c2_1600_tried = true;
            c2_1600 = codec2_create(CODEC2_MODE_1600);
            if (c2_1600 == NULL) ESP_LOGE(TAG, "M17: no memory for Codec 2 1600");
        }
        if (c2_1600 == NULL) return;
        if (f->good) codec2_decode(c2_1600, pcm, f->payload);
        digi_voice_frame(f->good ? 0 : -1, pcm);
        digi_voice_frame(f->good ? 0 : -1, pcm + 160);
    }
}

static void on_m17_packet(void* user, const m17_packet_t* p) {
    (void)user;
    const char* src = m17_lsf_this_tx ? m17_lsf.src : "?";
    const char* dst = m17_lsf_this_tx ? m17_lsf.dst : "?";
    if (!p->crc_ok) {
        snprintf(m17_pkt, sizeof(m17_pkt), "packet %u bytes, CRC bad", p->len);
        return;
    }
    // Protocol 0x05: SMS, a NUL-terminated UTF-8 string. 0x02: APRS, text as well.
    if ((p->protocol == 0x05 || p->protocol == 0x02) && p->len > 1) {
        static char text[M17_RX_PACKET_MAX];  // not on the DSP task's stack
        size_t      n = p->len - 1;
        memcpy(text, &p->data[1], n);
        text[n] = 0;
        msglog_put("M17", false, 0, 0, src, dst, p->protocol == 0x05 ? "text" : "aprs", text);
        snprintf(m17_pkt, sizeof(m17_pkt), "%s \"%.48s\"",
                 p->protocol == 0x05 ? "SMS" : "APRS", text);
    } else {
        char hex[3 * 16 + 1] = {0};
        for (unsigned i = 0; i < p->len && i < 16; i++) snprintf(&hex[3 * i], 4, "%02X ", p->data[i]);
        msglog_put("M17", false, 0, 0, src, dst, "data", hex);
        // The data type is UTF-8-like: a first byte from 0x80 up starts a longer number.
        if (p->protocol < 0x80) {
            snprintf(m17_pkt, sizeof(m17_pkt), "packet type %02X, %u bytes", p->protocol, p->len);
        } else {
            snprintf(m17_pkt, sizeof(m17_pkt), "packet, extended type, %u bytes", p->len);
        }
    }
}

static void on_m17_bert(void* user, const m17_bert_frame_t* b) {
    (void)user;
    (void)b;  // the totals come from the status; this only marks the panel as BERT's
    have_m17_frame_since_bert = false;
    m17_pkt[0]                = 0;
}

static void on_m17_eot(void* user) {
    (void)user;
    m17_lsf_this_tx = false;  // the next transmission brings its own LSF (or rebuilds it)
}

// ---- allocation and receiver lifecycle ----------------------------------------------------------

static void* psram_alloc(size_t n) {
    void* p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p == NULL) p = heap_caps_malloc(n, MALLOC_CAP_8BIT);
    return p;
}

static void psram_free(void* p) {
    heap_caps_free(p);
}

// Main internal RAM for state that is touched on every sample. A plain internal request can be
// served from the LP SRAM (0x50108000..0x5010FFFF) once the main RAM is fragmented: that memory is
// uncached and slow, and the NXDN matched filter took 84 % of the DSP core there instead of a few
// per cent, dropping samples. Refuse it and take PSRAM instead.
static void* fast_alloc(size_t n) {
    void* p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (p != NULL && esp_ptr_in_rtc_dram_fast(p)) {
        heap_caps_free(p);
        p = NULL;
    }
    if (p == NULL) p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p;
}

static void* dstar_alloc(size_t n, void* user) {
    (void)user;
    return psram_alloc(n);
}

static void dstar_free(void* p, void* user) {
    (void)user;
    psram_free(p);
}

static void destroy_current(void) {
    switch (active) {
        case MODE_NXDN:
            nxdn_rx_destroy((nxdn_rx_t*)rx);
            break;
        case MODE_YSF:
            ysf_rx_destroy((ysf_rx_t*)rx);
            break;
        case MODE_DSTAR:
            dstar_rx_destroy((dstar_rx_t*)rx);
            break;
        case MODE_P25:
            p25_rx_destroy((p25_rx_t*)rx);
            break;
        case MODE_M17:
            m17_rx_destroy((m17_rx_t*)rx);
            if (c2_3200 != NULL) codec2_destroy(c2_3200);
            if (c2_1600 != NULL) codec2_destroy(c2_1600);
            c2_3200 = c2_1600 = NULL;
            c2_1600_tried     = false;
            break;
        default:
            break;
    }
    rx     = NULL;
    active = MODE_COUNT;
    memset(&snap, 0, sizeof(snap));
}

static void reset_current(void) {
    switch (active) {
        case MODE_NXDN:
            nxdn_rx_reset((nxdn_rx_t*)rx);
            break;
        case MODE_YSF:
            ysf_rx_reset((ysf_rx_t*)rx);
            break;
        case MODE_DSTAR:
            dstar_rx_reset((dstar_rx_t*)rx);
            break;
        case MODE_P25:
            p25_rx_reset((p25_rx_t*)rx);
            break;
        case MODE_M17:
            m17_rx_reset((m17_rx_t*)rx);
            break;
        default:
            break;
    }
    have_nxdn = have_ysf = have_dstar_hdr = have_dstar_frame = have_p25 = false;
    have_m17_lsf = m17_lsf_this_tx = have_m17_frame = have_m17_frame_since_bert = false;
    m17_text[0] = 0;
    m17_pkt[0]  = 0;
    nxdn_good = 0;
    p25_tg  = 0;
    p25_src = 0;
    dstar_hdr_this_tx = false;
    ysf_text[0]   = 0;
    dstar_text[0] = 0;
}

static void create_current(demod_mode_t mode) {
    switch (mode) {
        case MODE_NXDN: {
            nxdn_rx_config_t cfg;
            nxdn_rx_config_default(&cfg);
            cfg.on_frame = on_nxdn;
            cfg.alloc    = fast_alloc;
            cfg.free     = psram_free;
            // The ported PHY's "native" sign is the negation of TS 1-A; this receiver's discriminator
            // has the TS 1-A sign (positive deviation = positive output, checked on the DMR capture,
            // which decodes with polarity "normal"). AUTO used to settle on the wrong sign from the
            // noise before the first transmission and never decoded anything.
            cfg.polarity = NXDN_POLARITY_INVERTED;
            rx           = nxdn_rx_create(&cfg);
            break;
        }
        case MODE_YSF: {
            ysf_rx_config_t cfg = {0};
            cfg.frame_cb        = on_ysf;
            cfg.alloc           = psram_alloc;
            cfg.free            = psram_free;
            rx                  = ysf_rx_create(&cfg);
            break;
        }
        case MODE_DSTAR: {
            dstar_rx_config_t cfg = {0};
            cfg.on_header         = on_dstar_header;
            cfg.on_frame          = on_dstar_frame;
            cfg.on_slow           = on_dstar_slow;
            cfg.on_eot            = on_dstar_eot;
            cfg.alloc             = dstar_alloc;
            cfg.free              = dstar_free;
            rx                    = dstar_rx_create(&cfg);
            break;
        }
        case MODE_P25: {
            p25_rx_config_t cfg = {0};
            cfg.frame_cb        = on_p25;
            cfg.alloc           = fast_alloc;   // ~6 kB read on every sample
            cfg.free            = psram_free;   // heap_caps_free(): either heap
            cfg.ring_alloc      = psram_alloc;  // the 32 kB sample ring
            cfg.ring_free       = psram_free;
            rx                  = p25_rx_create(&cfg);
            break;
        }
        case MODE_M17: {
            m17_rx_config_t cfg;
            m17_rx_config_default(&cfg);
            // M17 spec: +3 = +2.4 kHz; this discriminator gives positive output for positive
            // deviation (see NXDN above), as rtl_fm does, which m17-tools' demodulator expects
            // (checked in components/m17_rx/host/xcheck_demod.cpp).
            cfg.polarity  = M17_POLARITY_NORMAL;
            cfg.on_lsf    = on_m17_lsf;
            cfg.on_stream = on_m17_stream;
            cfg.on_packet = on_m17_packet;
            cfg.on_eot    = on_m17_eot;
            cfg.on_bert   = on_m17_bert;
            cfg.alloc     = fast_alloc;  // ~20 kB: filter history and ring, read on every sample
            cfg.free      = psram_free;
            rx            = m17_rx_create(&cfg);
            // 31 kB in 11 small blocks (internal RAM). The 1600 decoder, for the rare "voice +
            // data" streams, is made when the first such frame arrives.
            c2_3200 = codec2_create(CODEC2_MODE_3200);
            if (c2_3200 == NULL) ESP_LOGE(TAG, "M17: Codec 2 out of memory");
            break;
        }
        default:
            break;
    }
}

void digi_app_init(void) {
    if (lock == NULL) lock = xSemaphoreCreateMutex();
}

void digi_app_select(demod_mode_t mode) {
    digi_voice_mode    = MODE_COUNT;
    digi_voice_last_us = 0;
    digi_dc            = 0.0f;
    if (!mode_is_digi_port(mode)) {
        if (active != MODE_COUNT) destroy_current();
        return;
    }
    if (mode == active) {
        if (rx != NULL) reset_current();
        return;
    }
    destroy_current();
    active = mode;
    create_current(mode);
    if (rx == NULL) ESP_LOGE(TAG, "mode %s: out of memory", mode_names[mode]);
}

// ---- panel formatting --------------------------------------------------------------------------

static void publish(const digi_snap_t* s) {
    if (lock != NULL) {
        xSemaphoreTake(lock, portMAX_DELAY);
        snap = *s;
        xSemaphoreGive(lock);
    } else {
        snap = *s;
    }
}

static void format_nxdn(digi_snap_t* s) {
    nxdn_rx_status_t st;
    nxdn_rx_get_status((const nxdn_rx_t*)rx, &st);
    s->available = true;
    s->synced    = st.synced;
    snprintf(s->line[0], MODE_PANEL_LEN, "NXDN48  2400 sym/s  %s  frames %lu",
             have_nxdn && st.synced ? "sync" : "searching", (unsigned long)nxdn_good);
    if (!have_nxdn) {
        snprintf(s->line[1], MODE_PANEL_LEN, "No frame yet");
        snprintf(s->line[2], MODE_PANEL_LEN, "score %.2f  EVM %.1f%%  sync errors %d",
                 (double)st.last_score, (double)(st.last_evm * 100.0f), (int)st.last_sync_errors);
        snprintf(s->line[3], MODE_PANEL_LEN, "voice %lu  AMBE %lu  SACCH %lu  dropped %lu",
                 (unsigned long)st.voice_frames, (unsigned long)st.ambe_frames,
                 (unsigned long)st.sacch_ok, (unsigned long)st.dropped);
        snprintf(s->line[4], MODE_PANEL_LEN, "AMBE+2 decoder: voice plays when frames arrive");
        return;
    }
    snprintf(s->line[1], MODE_PANEL_LEN, "%s  LICH %02X  %s  parity %s  %s",
             nxdn_type_name(nxdn_last.type), nxdn_last.lich, nxdn_rfch_name(nxdn_last.rfch),
             nxdn_last.lich_parity_ok ? "ok" : "bad", nxdn_last.direction ? "out" : "in");
    snprintf(s->line[2], MODE_PANEL_LEN, "SACCH %s  SR %02X  AMBE %u/4  steal %u",
             nxdn_last.sacch_ok ? "ok" : "bad", nxdn_last.sacch_sr, nxdn_last.ambe_count,
             nxdn_last.steal);
    snprintf(s->line[3], MODE_PANEL_LEN, "score %.2f  EVM %.1f%%  sync errors %d",
             (double)nxdn_last.score, (double)(nxdn_last.evm * 100.0f), (int)nxdn_last.sync_errors);
    snprintf(s->line[4], MODE_PANEL_LEN, "voice %lu  AMBE %lu  SACCH %lu  dropped %lu",
             (unsigned long)st.voice_frames, (unsigned long)st.ambe_frames,
             (unsigned long)st.sacch_ok, (unsigned long)st.dropped);
}

static void format_ysf(digi_snap_t* s) {
    ysf_rx_status_t st;
    ysf_rx_get_status((const ysf_rx_t*)rx, &st);
    s->available = true;
    s->synced    = st.synced;
    snprintf(s->line[0], MODE_PANEL_LEN, "YSF  C4FM 4800 sym/s  %s  frames %lu",
             st.synced ? "sync" : "searching", (unsigned long)st.frames);
    if (!have_ysf) {
        snprintf(s->line[1], MODE_PANEL_LEN, "No frame yet  FICH ok %lu bad %lu",
                 (unsigned long)st.fich_ok, (unsigned long)st.fich_bad);
        snprintf(s->line[2], MODE_PANEL_LEN, "EVM %u%%  sync errors %u", st.evm, st.sync_errors);
        snprintf(s->line[3], MODE_PANEL_LEN, "voice %lu  data %lu  text %lu",
                 (unsigned long)st.voice_slots, (unsigned long)st.data_blocks,
                 (unsigned long)st.text_messages);
        snprintf(s->line[4], MODE_PANEL_LEN, "AMBE+2 decoder: voice plays when frames arrive");
        return;
    }
    snprintf(s->line[1], MODE_PANEL_LEN, "FI %s  CM %s  DT %s  DGID %u",
             ysf_fi_name(ysf_last.fich.fi), ysf_cm_name(ysf_last.fich.cm),
             ysf_dt_name(ysf_last.fich.dt), ysf_last.fich.dgid);
    snprintf(s->line[2], MODE_PANEL_LEN, "DEST \"%s\"  SRC \"%s\"", ysf_last.call.dest,
             ysf_last.call.source);
    snprintf(s->line[3], MODE_PANEL_LEN, "voice %u slots  FICH %s  EVM %u%%  sync err %u",
             ysf_last.voice_count, ysf_last.fich.valid ? "ok" : "bad", ysf_last.evm,
             ysf_last.sync_errors);
    snprintf(s->line[4], MODE_PANEL_LEN, "text \"%s\"", ysf_text[0] ? ysf_text : "none");
}

static void format_dstar(digi_snap_t* s) {
    dstar_rx_status_t st;
    dstar_rx_get_status((const dstar_rx_t*)rx, &st);
    s->available = true;
    s->synced    = st.synced;
    snprintf(s->line[0], MODE_PANEL_LEN, "D-STAR DV 4800 bps  %s  level %d",
             dstar_state_name(st.state), (int)st.last_level);
    if (!have_dstar_hdr) {
        snprintf(s->line[1], MODE_PANEL_LEN, "No header yet  headers %lu  crc fail %lu",
                 (unsigned long)st.headers, (unsigned long)st.header_crc_fail);
        snprintf(s->line[2], MODE_PANEL_LEN, "frames %lu  resyncs %lu", (unsigned long)st.frames,
                 (unsigned long)st.resyncs);
        snprintf(s->line[3], MODE_PANEL_LEN, "voice 72 bits  slow 24 bits  text %lu",
                 (unsigned long)st.texts);
        snprintf(s->line[4], MODE_PANEL_LEN, "AMBE 3600x2400 decoder: voice plays with frames");
        return;
    }
    snprintf(s->line[1], MODE_PANEL_LEN, "RPT2 %s  RPT1 %s  UR %s", dstar_hdr.rpt2, dstar_hdr.rpt1,
             dstar_hdr.ur);
    snprintf(s->line[2], MODE_PANEL_LEN, "MY %s %s  flags %s%s%s%s", dstar_hdr.my, dstar_hdr.sfx,
             (dstar_hdr.flags[0] & DSTAR_RX_FLAG_DATA) ? "data " : "",
             (dstar_hdr.flags[0] & DSTAR_RX_FLAG_REPEATER) ? "rpt " : "",
             (dstar_hdr.flags[0] & DSTAR_RX_FLAG_EMERGENCY) ? "emerg " : "",
             (dstar_hdr.flags[0] & DSTAR_RX_FLAG_CONTROL) ? "ctrl" : "");
    snprintf(s->line[3], MODE_PANEL_LEN, "frame %lu  voice 72b  slow 24b  text \"%s\"",
             have_dstar_frame ? (unsigned long)dstar_last.index : 0UL,
             dstar_text[0] ? dstar_text : "none");
    snprintf(s->line[4], MODE_PANEL_LEN, "headers %lu  resyncs %lu  eot %lu  slow blocks %lu",
             (unsigned long)st.headers, (unsigned long)st.resyncs, (unsigned long)st.eot,
             (unsigned long)st.slow_blocks);
}

static void format_p25(digi_snap_t* s) {
    p25_rx_status_t st;
    p25_rx_get_status((const p25_rx_t*)rx, &st);
    s->available = true;
    s->synced    = st.synced;
    snprintf(s->line[0], MODE_PANEL_LEN, "P25 P1  C4FM 4800 sym/s  %s  NAC %03X",
             st.synced ? "sync" : "searching", st.nac);
    if (!have_p25) {
        snprintf(s->line[1], MODE_PANEL_LEN, "No frame yet  frames %lu  rejects %lu",
                 (unsigned long)st.frames, (unsigned long)st.nidRejects);
        snprintf(s->line[2], MODE_PANEL_LEN, "LDU1 %lu  LDU2 %lu  TSBK %lu",
                 (unsigned long)st.ldu1, (unsigned long)st.ldu2, (unsigned long)st.tsbk);
        snprintf(s->line[3], MODE_PANEL_LEN, "IMBE %lu  bad %lu  bits corrected %lu",
                 (unsigned long)st.imbeFrames, (unsigned long)st.imbeBad,
                 (unsigned long)st.imbeBits);
        snprintf(s->line[4], MODE_PANEL_LEN, "IMBE decoder: voice plays when frames arrive");
        return;
    }
    snprintf(s->line[1], MODE_PANEL_LEN, "%s  BCH %d  %s", p25_duid_name(p25_last.duid),
             p25_last.bchErrors, p25_last.inverted ? "inverted" : "normal");
    snprintf(s->line[2], MODE_PANEL_LEN, "TG %u  SRC %lu  voice %u/9  IMBE err %d",
             p25_tg, (unsigned long)p25_src, p25_last.voiceCount,
             p25_last.imbeErrors);
    snprintf(s->line[3], MODE_PANEL_LEN, "TSBK %s  op %02X  frames %lu  LDU1 %lu",
             p25_last.tsbkValid ? "ok" : "none", p25_last.tsbkOpcode, (unsigned long)st.frames,
             (unsigned long)st.ldu1);
    snprintf(s->line[4], MODE_PANEL_LEN, "IMBE decoder: voice plays when frames arrive");
}

static const char* m17_state_name(m17_state_t v) {
    switch (v) {
        case M17_STATE_LSF:
            return "link setup";
        case M17_STATE_STREAM:
            return "stream";
        case M17_STATE_PACKET:
            return "packet";
        case M17_STATE_BERT:
            return "BERT";
        default:
            return "searching";
    }
}

static const char* m17_type_name(const m17_lsf_t* l) {
    if (!l->stream) return "packet";
    switch (l->data_type) {
        case M17_DATA_VOICE:
            return "voice 3200";
        case M17_DATA_VOICE_DATA:
            return "voice+data 1600";
        case M17_DATA_DATA:
            return "data";
        default:
            return "reserved";
    }
}

static const char* m17_enc_name(uint8_t e) {
    switch (e) {
        case 0:
            return "clear";
        case 1:
            return "SCRAMBLED";
        case 2:
            return "AES";
        default:
            return "encrypted";
    }
}

// BERT (spec "BERT Mode"): a test transmitter sends the PRBS9; the panel shows the bit error rate
// before the Viterbi decoder (channel) and after it, for tuning and comparing receivers.
static void format_m17_bert(digi_snap_t* s, const m17_rx_status_t* st) {
    const m17_bert_totals_t* b = &st->bert;
    snprintf(s->line[0], MODE_PANEL_LEN, "M17 BERT  %s  frames %lu  PRBS %s",
             st->state == M17_STATE_BERT ? "receiving" : "ended", (unsigned long)b->frames,
             b->synced ? "locked" : "searching");
    snprintf(s->line[1], MODE_PANEL_LEN, "BER after FEC  %.2e  (%lu errors in %lu bits)",
             b->bits ? (double)b->errors / (double)b->bits : 0.0, (unsigned long)b->errors,
             (unsigned long)b->bits);
    snprintf(s->line[2], MODE_PANEL_LEN, "channel BER    %.2e  (%lu of %lu coded bits)",
             b->channel_bits ? (double)b->channel_errors / (double)b->channel_bits : 0.0,
             (unsigned long)b->channel_errors, (unsigned long)b->channel_bits);
    snprintf(s->line[3], MODE_PANEL_LEN, "PRBS locks %lu  lost syncs %lu", (unsigned long)b->locks,
             (unsigned long)st->lost);
    snprintf(s->line[4], MODE_PANEL_LEN, "EVM %.1f%%  offset %+.0f Hz  Viterbi %u",
             (double)(st->evm * 100.0f), (double)st->offset_hz, st->last_viterbi);
}

static void format_m17(digi_snap_t* s) {
    m17_rx_status_t st;
    m17_rx_get_status((const m17_rx_t*)rx, &st);
    s->available = true;
    s->synced    = st.state != M17_STATE_HUNT;
    // The BERT figures stay up after the run until another transmission takes the panel.
    if (st.state == M17_STATE_BERT || (st.bert.frames > 0 && !have_m17_frame_since_bert)) {
        format_m17_bert(s, &st);
        return;
    }
    snprintf(s->line[0], MODE_PANEL_LEN, "M17  4FSK 4800 sym/s  %s  frames %lu/%lu",
             m17_state_name(st.state), (unsigned long)st.stream_good, (unsigned long)st.stream);
    const char* quality_fmt = "EVM %.1f%%  offset %+.0f Hz  Viterbi %u  LSF %lu  LICH %lu";
    if (!have_m17_lsf) {
        snprintf(s->line[1], MODE_PANEL_LEN, "No link setup yet  syncs %lu  packets %lu",
                 (unsigned long)st.syncs, (unsigned long)st.packets);
        snprintf(s->line[2], MODE_PANEL_LEN, quality_fmt, (double)(st.evm * 100.0f),
                 (double)st.offset_hz, st.last_viterbi, (unsigned long)st.lsf_ok,
                 (unsigned long)st.lsf_lich);
        snprintf(s->line[3], MODE_PANEL_LEN, "%s", m17_pkt[0] ? m17_pkt : "");
        snprintf(s->line[4], MODE_PANEL_LEN, "Codec 2 decoder: voice plays when frames arrive");
        return;
    }
    snprintf(s->line[1], MODE_PANEL_LEN, "SRC %s  DST %s  CAN %u%s", m17_lsf.src,
             m17_lsf.dst[0] ? m17_lsf.dst : "-", m17_lsf.can, m17_lsf.from_lich ? "  (LICH)" : "");
    snprintf(s->line[2], MODE_PANEL_LEN, "%s  %s%s  FN %u%s", m17_type_name(&m17_lsf),
             m17_enc_name(m17_lsf.encryption), m17_lsf.is_signed ? "  signed" : "",
             have_m17_frame ? m17_last.fn : 0, (have_m17_frame && m17_last.last) ? " last" : "");
    if (m17_pkt[0]) {
        snprintf(s->line[3], MODE_PANEL_LEN, "%s", m17_pkt);
    } else if (m17_lsf.encryption == 0 && m17_lsf.subtype == 2 && m17_lsf.ecd1[0]) {
        snprintf(s->line[3], MODE_PANEL_LEN, "via %s%s%s", m17_lsf.ecd1, m17_lsf.ecd2[0] ? "  reflector " : "",
                 m17_lsf.ecd2);
    } else if (m17_lsf.encryption == 0 && m17_lsf.subtype == 1 && m17_lsf.gnss_valid) {
        snprintf(s->line[3], MODE_PANEL_LEN, "position %.5f %.5f", (double)m17_lsf.lat, (double)m17_lsf.lon);
    } else {
        snprintf(s->line[3], MODE_PANEL_LEN, "text \"%s\"", m17_text[0] ? m17_text : "none");
    }
    snprintf(s->line[4], MODE_PANEL_LEN, quality_fmt, (double)(st.evm * 100.0f), (double)st.offset_hz,
             st.last_viterbi, (unsigned long)st.lsf_ok, (unsigned long)st.lsf_lich);
}

static void refresh(demod_mode_t mode) {
    // The panel is drawn at most 30 times a second; formatting it for every 7 ms block cost 4 % of
    // the DSP core.
    static int64_t last_us;
    const int64_t  now = esp_timer_get_time();
    if (now - last_us < 50000) return;
    last_us = now;
    digi_snap_t s;
    memset(&s, 0, sizeof(s));
    switch (mode) {
        case MODE_NXDN:
            format_nxdn(&s);
            break;
        case MODE_YSF:
            format_ysf(&s);
            break;
        case MODE_DSTAR:
            format_dstar(&s);
            break;
        case MODE_P25:
            format_p25(&s);
            break;
        case MODE_M17:
            format_m17(&s);
            break;
        default:
            s.available = false;
            break;
    }
    publish(&s);
}

void digi_app_feed(demod_mode_t mode, const float* disc, int n) {
    if (mode != active || rx == NULL || disc == NULL || n <= 0) return;
    if (mode == MODE_NXDN || mode == MODE_YSF) {
        static float buf[512];
        const float  a = 1.0f / (DIGI_DC_TAU_S * (float)CH_RATE_48K);
        while (n > 0) {
            const int k = n < (int)(sizeof(buf) / sizeof(buf[0])) ? n : (int)(sizeof(buf) / sizeof(buf[0]));
            for (int i = 0; i < k; i++) {
                digi_dc += (disc[i] - digi_dc) * a;
                buf[i]   = disc[i] - digi_dc;
            }
            if (mode == MODE_NXDN) nxdn_rx_process_f32((nxdn_rx_t*)rx, buf, (size_t)k);
            else ysf_rx_process_f32((ysf_rx_t*)rx, buf, (size_t)k);
            disc += k;
            n    -= k;
        }
        refresh(mode);
        return;
    }
    switch (mode) {  // NXDN and YSF took the DC-removal path above
        case MODE_DSTAR:
            dstar_rx_process_f32((dstar_rx_t*)rx, disc, (size_t)n);
            break;
        case MODE_P25:
            p25_rx_process_f32((p25_rx_t*)rx, disc, (size_t)n);
            break;
        case MODE_M17:  // tracks the carrier offset itself, from every sync burst
            m17_rx_process_f32((m17_rx_t*)rx, disc, (size_t)n);
            break;
        default:
            return;
    }
    refresh(mode);
}

void digi_app_panel(demod_mode_t mode, char lines[MODE_PANEL_LINES][MODE_PANEL_LEN]) {
    digi_snap_t s;
    memset(&s, 0, sizeof(s));
    if (lock != NULL) {
        xSemaphoreTake(lock, portMAX_DELAY);
        s = snap;
        xSemaphoreGive(lock);
    } else {
        s = snap;
    }
    if (mode != active || !s.available) {
        memset(lines, 0, MODE_PANEL_LINES * MODE_PANEL_LEN);
        snprintf(lines[0], MODE_PANEL_LEN, "%s: receiver not started", mode_names[mode]);
        snprintf(lines[1], MODE_PANEL_LEN, "Select the mode again to open the decoder.");
        return;
    }
    memcpy(lines, s.line, sizeof(s.line));
}
