/* aprs_rx - APRS receiver for 1200 Bd AFSK (Bell 202) packet radio.
 *
 * Input:  real (FM discriminator) audio, 48 kHz nominal, int16 or float.
 * Output: one callback per valid AX.25 UI frame, with the APRS 1.0.1
 *         information field decoded (position, Mic-E, weather, messages,
 *         status, telemetry) and the raw information field kept.
 *
 * Chain: AFSK demodulator (non-coherent mark/space correlator over a one-bit
 * window, zero-crossing bit clock DPLL) -> NRZI + HDLC deframer (flag, bit
 * unstuffing, FCS-16) -> AX.25 UI parser -> APRS information parser.
 *
 * The receiver keeps all state in one allocation made by aprs_rx_create();
 * aprs_rx_process_*() never allocates and does not call into the heap.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#ifndef APRS_RX_H
#define APRS_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- limits and defaults ----------------------------------------------- */
#define APRS_RX_SAMPLE_RATE_HZ 48000
#define APRS_RX_BAUD_HZ        1200
#define APRS_RX_MARK_HZ        1200  /* NRZI level 1 */
#define APRS_RX_SPACE_HZ       2200  /* NRZI level 0 */

/* Longest information field kept (APRS: 256 bytes). */
#define APRS_RX_MAX_INFO  256
/* Longest AX.25 frame kept, FCS included (a legal one is at most ~332). */
#define APRS_RX_MAX_FRAME 400
/* "CALL-SSID" plus the terminating NUL. */
#define APRS_CALL_LEN 10
#define APRS_MAX_DIGIS 8
/* Message text, status text, position comment. */
#define APRS_TEXT_MAX 72

/* ---- packet model ------------------------------------------------------ */

typedef enum {
    APRS_INFO_OTHER = 0,   /* anything not decoded below; see pkt->info */
    APRS_INFO_POSITION,    /* '!' or '=' : position, no timestamp */
    APRS_INFO_POSITION_TS, /* '/' or '@' : position with timestamp */
    APRS_INFO_MESSAGE,     /* ':' : message */
    APRS_INFO_ACK,         /* message whose text is "ack" + number */
    APRS_INFO_REJ,         /* message whose text is "rej" + number */
    APRS_INFO_STATUS,      /* '>' : status report */
    APRS_INFO_MIC_E,       /* '`', '\'' or 0x1c : Mic-E */
    APRS_INFO_WEATHER,     /* '_' or a position with the '_' symbol */
    APRS_INFO_TELEMETRY,   /* "T#..." */
    APRS_INFO_TYPE_COUNT
} aprs_info_type_t;

typedef struct {
    uint8_t valid;
    uint8_t compressed;     /* came in the base-91 compressed form */
    double lat;             /* degrees, north positive */
    double lon;             /* degrees, east positive */
    char table;             /* symbol table id ('/', '\\', overlay) */
    char symbol;            /* symbol code */
    char comment[APRS_TEXT_MAX];
} aprs_position_t;

/* Course, speed and altitude; filled by Mic-E and compressed positions. */
typedef struct {
    uint8_t valid;
    int16_t course_deg;     /* 0..360, 0 when unknown */
    int16_t speed_kt;       /* knots, -1 when unknown */
    uint8_t altitude_valid;
    int32_t altitude_ft;
} aprs_motion_t;

/* Weather fields present in a report; bit i of aprs_weather_t.valid. */
#define APRS_WX_WIND_DIR    (1u << 0)
#define APRS_WX_WIND_SPEED  (1u << 1)
#define APRS_WX_GUST        (1u << 2)
#define APRS_WX_TEMP        (1u << 3)
#define APRS_WX_RAIN_1H     (1u << 4)
#define APRS_WX_RAIN_24H    (1u << 5)
#define APRS_WX_RAIN_MID    (1u << 6)
#define APRS_WX_HUMIDITY    (1u << 7)
#define APRS_WX_PRESSURE    (1u << 8)
#define APRS_WX_LUMINOSITY  (1u << 9)

typedef struct {
    uint32_t valid;         /* APRS_WX_* */
    int16_t wind_dir_deg;   /* 1..360 */
    int16_t wind_speed_kt;
    int16_t gust_kt;
    int16_t temp_f;
    int16_t rain_1h_100in;  /* hundredths of an inch */
    int16_t rain_24h_100in;
    int16_t rain_mid_100in;
    uint8_t humidity_pct;   /* 0..100, "h00" reads as 100 */
    int32_t pressure_hpa10; /* tenths of hPa (b09900 -> 9900) */
    int16_t luminosity;     /* W/m^2 */
} aprs_weather_t;

typedef struct {
    uint8_t valid;
    uint8_t msg_bits;   /* raw A/B/C bits, A = 4, B = 2, C = 1 */
    uint8_t msg_code;   /* 0..7 status code */
    uint8_t msg_custom; /* 0 standard text, 1 custom text, 2 mixed */
} aprs_mic_e_t;

typedef struct {
    char addressee[10];  /* padded to nine characters on the air */
    char text[APRS_TEXT_MAX];
    char msg_no[6];      /* 1..5 alphanumeric characters, "" if none */
    uint8_t is_ack;
    uint8_t is_rej;
} aprs_message_t;

typedef struct {
    uint8_t valid;
    uint16_t seq;        /* T# sequence number, 0..999 */
    uint8_t n_analog;    /* 0..5 */
    uint16_t analog[5];  /* raw values as sent (0..255 in practice) */
    uint8_t digital_valid;
    uint8_t digital;     /* 8 digital channels, bit 0 = first */
} aprs_telemetry_t;

typedef struct {
    /* --- AX.25 --- */
    char src[APRS_CALL_LEN];  /* "CALL-SSID" */
    char dst[APRS_CALL_LEN];
    char digi[APRS_MAX_DIGIS][APRS_CALL_LEN];
    uint8_t n_digis;
    uint8_t digi_used;        /* bit i: digipeater i already repeated the frame */
    uint8_t control;
    uint8_t pid;
    /* --- APRS --- */
    aprs_info_type_t type;
    aprs_position_t pos;
    aprs_motion_t motion;
    aprs_weather_t wx;
    aprs_mic_e_t mic_e;
    aprs_message_t msg;
    aprs_telemetry_t tlm;
    char timestamp[9];        /* raw timestamp, "" when there is none */
    char status[APRS_TEXT_MAX];
    char info[APRS_RX_MAX_INFO + 1]; /* raw information field, NUL terminated */
    uint16_t info_len;
} aprs_packet_t;

/* ---- status ------------------------------------------------------------ */

typedef struct {
    uint64_t samples;      /* audio samples fed to the demodulator */
    uint32_t bits;         /* NRZI bits recovered (decoded data bits) */
    uint32_t frames;       /* frames with a good FCS that were parsed */
    uint32_t bad_fcs;      /* frames with a bad FCS, dropped */
    uint32_t aborts;       /* seven or more ones: frame aborted */
    uint32_t overflows;    /* frame longer than APRS_RX_MAX_FRAME */
    uint32_t short_frames; /* frame shorter than an AX.25 UI header */
    uint32_t parse_errors; /* good FCS but not an AX.25 UI frame */
    uint32_t dropped_pid;  /* APRS_RX_FLAG_STRICT_PID and pid != 0xF0 */
    uint32_t flags;        /* HDLC flags seen */
    uint32_t type_count[APRS_INFO_TYPE_COUNT];
    uint8_t dcd;           /* a flag was seen within the last maximum frame */
    uint8_t locked;        /* bit clock locked to the signal */
    float level_dbfs;      /* input level, dB relative to full scale */
    float timing_trim;     /* bit clock correction, -1 = 1 bit/s slow */
} aprs_rx_status_t;

/* ---- configuration ----------------------------------------------------- */

/* Only deliver frames whose PID is 0xF0 (no layer 3). Without this flag any
 * UI frame is delivered and pkt->pid says what it was. */
#define APRS_RX_FLAG_STRICT_PID (1u << 0)

typedef struct {
    /* Called synchronously from aprs_rx_process_*(). pkt and everything it
     * points to are only valid during the call: copy what you need. */
    void (*packet_cb)(void *user, const aprs_packet_t *pkt);
    void *user;
    /* 0 selects APRS_RX_SAMPLE_RATE_HZ. The rate must be a multiple of
     * 1200 Hz; a multiple of 9600 Hz is decimated to 9600 Hz first. */
    uint32_t sample_rate_hz;
    uint32_t flags; /* APRS_RX_FLAG_* */
    /* Optional allocator, used once in aprs_rx_create() and once in
     * aprs_rx_destroy(); NULL selects malloc/free. */
    void *(*alloc)(size_t size);
    void (*free)(void *ptr);
} aprs_rx_config_t;

typedef struct aprs_rx aprs_rx_t;

/* ---- receiver ---------------------------------------------------------- */

/* Allocate and configure a receiver. One allocation, about 3 kB. Returns
 * NULL on a bad sample rate or out of memory. */
aprs_rx_t *aprs_rx_create(const aprs_rx_config_t *cfg);
void aprs_rx_destroy(aprs_rx_t *rx);

/* Drop the bit clock and all frame/parser state. Counters start again. */
void aprs_rx_reset(aprs_rx_t *rx);

/* Feed n samples of real audio. Int16 is full scale 32768; float is full
 * scale 1.0. Any level works (the detector normalises), but the tones should
 * be well above the quantisation noise: a 2.5 kHz deviation NFM signal is
 * around -20 dBFS here. Feed the discriminator output *before* de-emphasis:
 * 1200 Bd packet radio is transmitted without pre-emphasis. */
void aprs_rx_process_s16(aprs_rx_t *rx, const int16_t *audio, int n);
void aprs_rx_process_f32(aprs_rx_t *rx, const float *audio, int n);

/* Feed already demodulated NRZI levels (0 = space, 1 = mark), one per byte,
 * at 1200 Bd. Bypasses the AFSK demodulator; useful for tests and for
 * feeding an external demodulator. */
void aprs_rx_process_levels(aprs_rx_t *rx, const uint8_t *levels, size_t n);

/* Copy the current status. May be called from the packet callback or between
 * process calls. The library does no locking: one receiver belongs to one
 * task at a time. */
void aprs_rx_get_status(const aprs_rx_t *rx, aprs_rx_status_t *st);

/* ---- standalone parsing and formatting (no receiver needed) ------------ */

/* FCS-16 (CRC-CCITT, X.25): the value to append low byte first, and the check
 * over a frame that already carries its two FCS bytes (residue 0xF0B8). */
uint16_t aprs_fcs16(const void *data, size_t len);
bool aprs_fcs_ok(const uint8_t *frame, size_t len_with_fcs);

/* Parse one AX.25 frame without its FCS bytes into pkt. Returns false if the
 * frame is not a well formed AX.25 UI frame. pkt is cleared first. */
bool aprs_parse_frame(const uint8_t *frame, size_t len, aprs_packet_t *pkt);

/* One line of text, e.g.
 *   "EA4ABC-9>APRS,WIDE1-1: POS 40.50000N 3.50000W /> \"Test\""
 * Returns the number of characters written (0 if cap is 0). */
size_t aprs_format_packet(const aprs_packet_t *pkt, char *out, size_t cap);
/* Just "40.50000N 3.50000W />" (position + table/symbol). */
size_t aprs_format_position(char *out, size_t cap, const aprs_position_t *pos);

const char *aprs_info_type_name(aprs_info_type_t type);
const char *aprs_mic_e_msg_name(uint8_t code, uint8_t custom);
const char *aprs_rx_version(void);

#ifdef __cplusplus
}
#endif
#endif /* APRS_RX_H */
