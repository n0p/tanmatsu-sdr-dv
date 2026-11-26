/* aprs_rx - internal state shared by the demodulator, the deframer and the
 * public API glue. Not part of the installed interface.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#ifndef APRS_INTERNAL_H
#define APRS_INTERNAL_H

#include "aprs_rx.h"

/* Largest number of internal-rate samples per bit we accept (48 kHz input
 * without decimation would be 40; the receiver decimates to 9600 Hz when it
 * can, which gives 8). */
#define APRS_DEMOD_MAX_SPS 48

/* One-bit correlator window at the internal rate. */
typedef struct {
    /* fixed configuration, set once by aprs_demod_init() */
    uint32_t fs_in;      /* input sample rate */
    uint32_t fs_int;     /* rate the correlator runs at */
    uint32_t decim;      /* input samples decimated into one internal sample */
    int sps;             /* internal samples per bit */
    uint32_t inc_mark;   /* phase increment, 2^32 units per internal sample */
    uint32_t inc_space;
    float sine[256];     /* quarter-turn addressable sine table, +-1 */
    /* stream state */
    uint32_t dec_count;
    int32_t dec_acc;
    uint32_t ph_mark;
    uint32_t ph_space;
    float hist[4][APRS_DEMOD_MAX_SPS];
    int hist_idx;
    float sum[4];
    float dc_x1;
    float dc_y1;
    float metric_prev;
    uint8_t armed;
    uint8_t locked;
    float ph;            /* bit phase in samples, 0 at the bit decision */
    float trim;          /* clock correction added to one sample of phase */
    float bit_acc;
    uint32_t acc_n;
    float ms;            /* mean square of the input, for the level meter */
} aprs_demod_t;

typedef struct {
    uint8_t in_frame;
    uint8_t level_valid;
    uint8_t last_level;
    uint8_t ones;
    uint8_t bit_buf;
    uint8_t bit_count;
    uint8_t overflow;
    uint8_t dcd;
    uint16_t len;
    uint16_t bits_since_flag;
    uint8_t frame[APRS_RX_MAX_FRAME];
} aprs_hdlc_t;

struct aprs_rx {
    aprs_rx_config_t cfg;
    aprs_demod_t demod;
    aprs_hdlc_t hdlc;
    aprs_packet_t pkt;
    aprs_rx_status_t st;
};

/* ---- aprs_demod.c ------------------------------------------------------ */
bool aprs_demod_init(aprs_demod_t *d, uint32_t fs);
void aprs_demod_reset(aprs_demod_t *d);
void aprs_demod_s16(struct aprs_rx *rx, const int16_t *audio, int n);
void aprs_demod_f32(struct aprs_rx *rx, const float *audio, int n);

/* ---- aprs_hdlc.c ------------------------------------------------------- */
void aprs_hdlc_init(aprs_hdlc_t *h);
void aprs_hdlc_level(struct aprs_rx *rx, uint8_t level);

/* ---- aprs_ax25.c ------------------------------------------------------- */
/* CRC without the final inversion; the residue of a good frame is 0xF0B8. */
uint16_t aprs_fcs_raw(const void *data, size_t len);
/* Parse a frame without its FCS bytes, including the APRS information field. */
bool aprs_ax25_parse(const uint8_t *frame, size_t len, aprs_packet_t *pkt);

/* ---- aprs_info.c ------------------------------------------------------- */
void aprs_info_decode(aprs_packet_t *pkt);

/* ---- aprs_rx.c --------------------------------------------------------- */
/* A deframed frame (FCS checked, still with its two FCS bytes). */
void aprs_rx_frame(struct aprs_rx *rx, const uint8_t *frame, size_t len);

#endif /* APRS_INTERNAL_H */
