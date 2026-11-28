/*
 * m17_rx.h - M17 receiver: 4FSK demodulation, frame sync and the data link
 * layer of the M17 specification (stream and packet mode).
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 *
 * Input is the FM discriminator at 48 kHz in radians per sample (positive
 * frequency deviation = positive value), the same stream the other digital
 * receivers of this application take.  Output is a set of callbacks: the Link
 * Setup Frame (heard, or rebuilt from the LICH of the stream frames), every
 * stream frame with its 128-bit payload (two Codec 2 3200 frames in voice
 * mode), complete packets, and the end of a transmission.
 *
 * The physical layer (matched filter, sync search, timing and level tracking)
 * is written for this receiver from the specification.  The channel coding
 * (slicer, derandomizer, deinterleaver, Viterbi, Golay, CRC, callsigns) is
 * libm17, the M17 Project's reference library, vendored unmodified in
 * libm17/.  Nothing here allocates after m17_rx_create() and nothing depends
 * on ESP-IDF, so the same sources build on the host (host/Makefile).
 */
#ifndef M17_RX_H
#define M17_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Input sample rate, Hz. */
#define M17_RX_SAMPLE_RATE 48000

/** Bytes of a stream frame's payload (two Codec 2 3200 frames). */
#define M17_RX_STREAM_BYTES 16

/** Longest packet: 33 frames of 25 bytes, CRC included. */
#define M17_RX_PACKET_MAX 825

/** Longest META text: four 13-byte blocks. */
#define M17_RX_TEXT_MAX 52

/** Callsign as text: up to 9 characters, "@ALL" or "#..." forms included. */
#define M17_RX_CALL_LEN 10

/** Polarity of the discriminator. */
typedef enum {
    M17_POLARITY_NORMAL = 0,   /**< +3 symbol = positive output (spec 2.2)  */
    M17_POLARITY_INVERTED = 1, /**< a discriminator with the other sign     */
} m17_polarity_t;

/** Stream data type, LSF TYPE bits 1-2. */
typedef enum {
    M17_DATA_RESERVED = 0,
    M17_DATA_DATA = 1,
    M17_DATA_VOICE = 2,      /**< Codec 2 3200, 2 x 8 bytes per frame       */
    M17_DATA_VOICE_DATA = 3, /**< Codec 2 1600, 8 bytes + 8 bytes of data   */
} m17_data_type_t;

/** A decoded Link Setup Frame. */
typedef struct {
    uint8_t raw[30];             /**< DST, SRC, TYPE, META, CRC as on air  */
    char dst[M17_RX_CALL_LEN];   /**< destination, "@ALL" for broadcast    */
    char src[M17_RX_CALL_LEN];   /**< source                               */
    uint16_t type;               /**< TYPE field, big endian on air        */
    bool stream;                 /**< TYPE bit 0: stream (else packet)     */
    uint8_t data_type;           /**< m17_data_type_t, stream mode only    */
    uint8_t encryption;          /**< 0 none, 1 scrambler, 2 AES, 3 other  */
    uint8_t subtype;             /**< META type when encryption is none    */
    uint8_t can;                 /**< channel access number, 0..15         */
    bool is_signed;              /**< signed stream                        */
    bool from_lich;              /**< rebuilt from six LICH chunks         */
    /* Extended callsign data (META type 2), empty strings otherwise. */
    char ecd1[M17_RX_CALL_LEN];  /**< originator                           */
    char ecd2[M17_RX_CALL_LEN];  /**< reflector, when present              */
    /* GNSS (META type 1). */
    bool gnss_valid;             /**< latitude/longitude valid             */
    float lat, lon;              /**< degrees, north and east positive     */
} m17_lsf_t;

/** One stream frame. */
typedef struct {
    uint16_t fn;                 /**< frame number, 15 bits                */
    bool last;                   /**< FN bit 15: last frame of the stream  */
    uint8_t payload[M17_RX_STREAM_BYTES];
    int8_t lich_cnt;             /**< 0..5, -1 if the LICH did not decode  */
    uint16_t viterbi_errors;     /**< Viterbi path metric, in bit errors   */
    bool good;                   /**< payload trusted (low Viterbi metric) */
    float evm;                   /**< symbol error, fraction of a level    */
    /** TYPE of the transmission as far as known: from its LSF (heard or
     *  rebuilt), else from LICH chunk 2 (which carries the TYPE bytes; known
     *  within six frames of a late entry), else -1. */
    int32_t type;
} m17_stream_frame_t;

/** One complete packet (packet mode). */
typedef struct {
    uint8_t data[M17_RX_PACKET_MAX]; /**< application data, CRC excluded */
    uint16_t len;                    /**< bytes in data                  */
    bool crc_ok;
    uint8_t protocol;                /**< first byte: 0x05 SMS, 0x02 APRS */
} m17_packet_t;

/**
 * One BERT frame (spec "BERT Mode"): 197 bits of the PRBS9 after the
 * Viterbi decoder, checked against the self-synchronising PRBS receiver of
 * the spec appendix "PRBS Receiver".
 */
typedef struct {
    bool synced;            /**< PRBS locked (18 good bits) after this frame  */
    uint8_t bits;           /**< bits of this frame counted (0..197)          */
    uint8_t errors;         /**< ... of which wrong, after FEC                */
    uint16_t channel_errors;/**< coded bits (of 368) wrong before the Viterbi
                                 decoder: the decoded frame re-encoded and
                                 compared with the hard decisions             */
    uint16_t viterbi_errors;/**< Viterbi path metric, in bit errors           */
    float evm;
} m17_bert_frame_t;

/** BERT totals of the current (or last) BERT transmission. */
typedef struct {
    uint32_t frames;        /**< BERT frames decoded                          */
    uint32_t bits;          /**< PRBS bits counted (locked) after FEC         */
    uint32_t errors;        /**< ... wrong                                    */
    uint32_t channel_bits;  /**< coded bits before FEC (368 per frame)        */
    uint32_t channel_errors;/**< ... wrong                                    */
    uint32_t locks;         /**< times the PRBS (re)locked                    */
    bool synced;            /**< PRBS locked now                              */
} m17_bert_totals_t;

typedef void (*m17_lsf_cb_t)(void *user, const m17_lsf_t *lsf);
typedef void (*m17_stream_cb_t)(void *user, const m17_stream_frame_t *f);
typedef void (*m17_packet_cb_t)(void *user, const m17_packet_t *p);
typedef void (*m17_eot_cb_t)(void *user);
typedef void (*m17_bert_cb_t)(void *user, const m17_bert_frame_t *b);

typedef struct {
    m17_polarity_t polarity;
    m17_lsf_cb_t on_lsf;         /**< LSF heard or rebuilt; may be NULL    */
    m17_stream_cb_t on_stream;   /**< every stream frame; may be NULL      */
    m17_packet_cb_t on_packet;   /**< complete packets; may be NULL        */
    m17_eot_cb_t on_eot;         /**< end of a transmission; may be NULL   */
    m17_bert_cb_t on_bert;       /**< every BERT frame; may be NULL        */
    void *user;
    /** Optional allocator for the receiver (one block, about 20 kB, touched
     *  on every sample).  NULL selects malloc/free. */
    void *(*alloc)(size_t size);
    void (*free)(void *ptr);
} m17_rx_config_t;

typedef enum {
    M17_STATE_HUNT = 0,   /**< looking for a sync burst                     */
    M17_STATE_LSF,        /**< LSF heard, waiting for stream/packet frames  */
    M17_STATE_STREAM,     /**< following a stream                           */
    M17_STATE_PACKET,     /**< collecting packet frames                     */
    M17_STATE_BERT,       /**< following a BERT transmission                */
} m17_state_t;

typedef struct {
    m17_state_t state;
    uint32_t syncs;        /**< sync bursts accepted in the hunt            */
    uint32_t lsf_ok;       /**< LSFs with a good CRC (heard)                */
    uint32_t lsf_bad;      /**< LSFs with a bad CRC                         */
    uint32_t lsf_lich;     /**< LSFs rebuilt from the LICH                  */
    uint32_t stream;       /**< stream frames decoded                       */
    uint32_t stream_good;  /**< ... of which with a low Viterbi metric      */
    uint32_t lich_ok;      /**< LICH chunks that decoded                    */
    uint32_t packets;      /**< complete packets (any CRC)                  */
    uint32_t packets_ok;   /**< ... with a good CRC                         */
    uint32_t eot;          /**< transmissions ended by an EOT or last FN    */
    uint32_t lost;         /**< transmissions ended by a lost sync          */
    float evm;             /**< last frame's symbol error                   */
    float level;           /**< last frame's outer level, input units      */
    float offset_hz;       /**< last frame's carrier offset                 */
    uint16_t last_viterbi; /**< last frame's Viterbi metric, bit errors     */
    m17_bert_totals_t bert;/**< BERT counters of the current/last BERT run  */
} m17_rx_status_t;

typedef struct m17_rx m17_rx_t;

void m17_rx_config_default(m17_rx_config_t *cfg);
m17_rx_t *m17_rx_create(const m17_rx_config_t *cfg);
void m17_rx_destroy(m17_rx_t *rx);
void m17_rx_reset(m17_rx_t *rx);

/** Feed discriminator samples, radians per sample at 48 kHz. */
void m17_rx_process_f32(m17_rx_t *rx, const float *samples, size_t count);

void m17_rx_get_status(const m17_rx_t *rx, m17_rx_status_t *st);

/**
 * META text of the current transmission, NUL terminated, trailing spaces
 * removed.  `complete` is set once every block the control bytes announce
 * has arrived.  Empty string if none.
 */
const char *m17_rx_text(const m17_rx_t *rx, bool *complete);

/** Bytes of one receiver, for the caller's memory budget. */
size_t m17_rx_instance_size(void);

#ifdef __cplusplus
}
#endif

#endif /* M17_RX_H */
