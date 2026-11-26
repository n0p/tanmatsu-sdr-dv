/* aprs_info.c - APRS 1.0.1 information field parser.
 *
 * Decodes the data types the receiver cares about:
 *   '!' '='     position without timestamp, uncompressed or compressed
 *   '/' '@'     position with timestamp (7 byte DHM/HMS timestamp)
 *   '`' '\''    Mic-E, current and old (0x1c: Mic-E without GPS data)
 *   ':'         message, acknowledgement, rejection
 *   '>'         status
 *   '_'         weather report without position
 *   "T#..."     telemetry
 * Anything else is reported as APRS_INFO_OTHER with the raw field kept.
 *
 * References, read for orientation only: APRS Protocol Reference 1.0.1
 * chapters 8, 9, 10, 12, 13, 14 and 16; OpenRTX
 * openrtx/src/protocols/APRS/aprs.c for the uncompressed/message/status
 * layouts; Dire Wolf src/decode_aprs.c for the Mic-E digit encoding, the
 * compressed base-91 course/speed trailer and the weather tags. The code is
 * original and differs in structure from all three.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <math.h>
#include <string.h>

#include "aprs_internal.h"

/* ---- small helpers ----------------------------------------------------- */

/* Copy a field into a bounded string: control characters become '.', trailing
 * padding spaces and CR/LF are dropped. */
static void text_copy(char *dst, size_t cap, const char *src, size_t len)
{
    size_t n = 0;

    if (cap == 0u)
        return;

    while (n + 1u < cap && n < len) {
        unsigned char c = (unsigned char)src[n];
        if (c < 0x20u || c == 0x7fu)
            c = '.';
        dst[n] = (char)c;
        n++;
    }
    dst[n] = '\0';
    while (n > 0u) {
        char c = dst[n - 1u];
        if (c != ' ' && c != '\r' && c != '\n')
            break;
        dst[--n] = '\0';
    }
}

/* Decimal digit, with a space accepted as an ambiguous zero (APRS position
 * ambiguity replaces trailing digits with spaces). */
static int dig(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c == ' ')
        return 0;
    return -1;
}

static bool read_uint(const char *s, size_t avail, int n, int *out)
{
    int v = 0;

    if ((size_t)n > avail)
        return false;
    for (int i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9')
            return false;
        v = v * 10 + (s[i] - '0');
    }
    *out = v;
    return true;
}

static bool read_int(const char *s, size_t avail, int n, int *out)
{
    int sign = 1;
    int v = 0;
    size_t i = 0;

    if ((size_t)n > avail || n < 2)
        return false;
    if (s[0] == '-') {
        sign = -1;
        i = 1;
    }
    for (; i < (size_t)n; i++) {
        if (s[i] < '0' || s[i] > '9')
            return false;
        v = v * 10 + (s[i] - '0');
    }
    *out = sign * v;
    return true;
}

/* ---- position ---------------------------------------------------------- */

/* "DDMM.mmN", 8 characters. Returns false if the field is not one. */
static bool lat8(const char *f, double *out)
{
    int d1 = dig(f[0]), d2 = dig(f[1]);
    int m1 = dig(f[2]), m2 = dig(f[3]);
    int h1 = dig(f[5]), h2 = dig(f[6]);
    char hemi = (char)(f[7] | 0x20);

    if (d1 < 0 || d2 < 0 || m1 < 0 || m2 < 0 || h1 < 0 || h2 < 0)
        return false;
    if (f[4] != '.' || (hemi != 'n' && hemi != 's'))
        return false;

    int deg = d1 * 10 + d2;
    int min = m1 * 10 + m2;
    if (deg > 90 || min > 59)
        return false;

    *out = (double)deg + ((double)min + (double)(h1 * 10 + h2) / 100.0) / 60.0;
    if (hemi == 's')
        *out = -*out;
    return true;
}

/* "DDDMM.mmW", 9 characters. */
static bool lon9(const char *f, double *out)
{
    int d1 = dig(f[0]), d2 = dig(f[1]), d3 = dig(f[2]);
    int m1 = dig(f[3]), m2 = dig(f[4]);
    int h1 = dig(f[6]), h2 = dig(f[7]);
    char hemi = (char)(f[8] | 0x20);

    if (d1 < 0 || d2 < 0 || d3 < 0 || m1 < 0 || m2 < 0 || h1 < 0 || h2 < 0)
        return false;
    if (f[5] != '.' || (hemi != 'e' && hemi != 'w'))
        return false;

    int deg = d1 * 100 + d2 * 10 + d3;
    int min = m1 * 10 + m2;
    if (deg > 180 || min > 59)
        return false;

    *out = (double)deg + ((double)min + (double)(h1 * 10 + h2) / 100.0) / 60.0;
    if (hemi == 'w')
        *out = -*out;
    return true;
}

static bool b91_4(const char *f, uint32_t *out)
{
    uint32_t acc = 0;

    for (int i = 0; i < 4; i++) {
        unsigned char c = (unsigned char)f[i];
        if (c < 33u || c > 123u)
            return false;
        acc = acc * 91u + (uint32_t)(c - 33u);
    }
    *out = acc;
    return true;
}

/* Position payload, i.e. everything after the data type byte. */
static bool pos_payload(const char *q, size_t len, aprs_position_t *p,
                        aprs_motion_t *m)
{
    if (len == 0u)
        return false;

    if (q[0] >= '0' && q[0] <= '9') {
        /* Uncompressed: lat 8, table 1, lon 9, symbol 1, comment */
        double lat, lon;

        if (len < 19u)
            return false;
        if (!lat8(q, &lat) || !lon9(q + 9, &lon))
            return false;

        p->valid = 1;
        p->compressed = 0;
        p->lat = lat;
        p->lon = lon;
        p->table = q[8];
        p->symbol = q[18];
        p->comment[0] = '\0';
        if (len > 19u)
            text_copy(p->comment, sizeof(p->comment), q + 19, len - 19u);
        return true;
    }

    /* Compressed: table 1, lat 4, lon 4, symbol 1, cs 2, type 1, comment */
    {
        uint32_t y, x;
        double lat, lon;

        if (len < 11u || !b91_4(q + 1, &y) || !b91_4(q + 5, &x))
            return false;
        lat = 90.0 - (double)y / 380926.0;
        lon = (double)x / 190463.0 - 180.0;
        if (lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0)
            return false;

        p->valid = 1;
        p->compressed = 1;
        p->lat = lat;
        p->lon = lon;
        p->table = q[0];
        /* Lower case a..j stand for overlay digits 0..9 in this form. */
        if (p->table >= 'a' && p->table <= 'j')
            p->table = (char)('0' + (p->table - 'a'));
        p->symbol = q[9];

        size_t skip = 10u;
        if (len >= 13u) {
            unsigned char course = (unsigned char)q[10];
            unsigned char spd = (unsigned char)q[11];
            unsigned char type = (unsigned char)q[12];
            skip = 13u;

            if (course == ' ') {
                /* course/speed and altitude both absent */
            } else if (type >= 33u && (((unsigned)type - 33u) & 0x18u) == 0x10u
                       && spd >= 33u) {
                /* altitude: 1.002 ^ ((c-33)*91 + (s-33)) feet */
                int32_t e = (int32_t)(course - 33u) * 91 + (int32_t)(spd - 33u);
                m->altitude_ft = (int32_t)(powf(1.002f, (float)e) + 0.5f);
                m->altitude_valid = 1;
            } else if (course == '{') {
                /* radio range, not reported */
            } else if (course >= '!' && course <= 'z' && spd >= 33u) {
                /* course/speed: 1.08 ^ (s-33) - 1 knots */
                m->course_deg = (int16_t)((course - 33u) * 4u);
                m->speed_kt = (int16_t)(powf(1.08f, (float)(spd - 33u)) - 1.0f
                                        + 0.5f);
                m->valid = 1;
            }
        }

        p->comment[0] = '\0';
        if (len > skip)
            text_copy(p->comment, sizeof(p->comment), q + skip, len - skip);
        return true;
    }
}

/* Position with a timestamp: the timestamp is seven bytes and the position
 * payload follows without its own data type byte, so pos_payload() is called
 * directly on it. */

/* ---- weather ----------------------------------------------------------- */

static void wx_tag(aprs_weather_t *wx, char tag, int v)
{
    switch (tag) {
    case 'c':
        if (!(wx->valid & APRS_WX_WIND_DIR)) {
            wx->wind_dir_deg = (int16_t)v;
            wx->valid |= APRS_WX_WIND_DIR;
        }
        break;
    case 's':
        if (!(wx->valid & APRS_WX_WIND_SPEED)) {
            wx->wind_speed_kt = (int16_t)v;
            wx->valid |= APRS_WX_WIND_SPEED;
        }
        break;
    case 'g':
        wx->gust_kt = (int16_t)v;
        wx->valid |= APRS_WX_GUST;
        break;
    case 't':
        wx->temp_f = (int16_t)v;
        wx->valid |= APRS_WX_TEMP;
        break;
    case 'r':
        wx->rain_1h_100in = (int16_t)v;
        wx->valid |= APRS_WX_RAIN_1H;
        break;
    case 'p':
        wx->rain_24h_100in = (int16_t)v;
        wx->valid |= APRS_WX_RAIN_24H;
        break;
    case 'P':
        wx->rain_mid_100in = (int16_t)v;
        wx->valid |= APRS_WX_RAIN_MID;
        break;
    case 'h':
        wx->humidity_pct = (uint8_t)((v == 0) ? 100 : v);
        wx->valid |= APRS_WX_HUMIDITY;
        break;
    case 'b':
        wx->pressure_hpa10 = v;
        wx->valid |= APRS_WX_PRESSURE;
        break;
    case 'l':
    case 'L':
        wx->luminosity = (int16_t)v;
        wx->valid |= APRS_WX_LUMINOSITY;
        break;
    default:
        break;
    }
}

/* Weather tags after the position (or after the timestamp of a positionless
 * report). wind_prefix: expect the leading "ddd/sss" wind field. */
static void parse_weather(const char *c, size_t len, aprs_weather_t *wx,
                          int wind_prefix)
{
    size_t i = 0;

    memset(wx, 0, sizeof(*wx));

    if (wind_prefix && len >= 7u && c[3] == '/') {
        int dir, spd;
        if (read_uint(c, 3, 3, &dir) && read_uint(c + 4, 3, 3, &spd)) {
            wx->wind_dir_deg = (int16_t)dir;
            wx->wind_speed_kt = (int16_t)spd;
            wx->valid |= APRS_WX_WIND_DIR | APRS_WX_WIND_SPEED;
            i = 7;
        }
    }

    while (i < len) {
        char tag = c[i];
        size_t avail = len - i - 1u;
        int v;

        switch (tag) {
        case 'c':
        case 'g':
        case 'r':
        case 'p':
        case 'P':
        case 'l':
        case 'L':
            if (read_uint(c + i + 1, avail, 3, &v)) {
                wx_tag(wx, tag, v);
                i += 4;
                continue;
            }
            break;
        case 's':
        case 't':
            /* temperature may be negative, e.g. "t-07" */
            if (tag == 't' && read_int(c + i + 1, avail, 3, &v)) {
                wx_tag(wx, tag, v);
                i += 4;
                continue;
            }
            if (tag == 's' && read_uint(c + i + 1, avail, 3, &v)) {
                wx_tag(wx, tag, v);
                i += 4;
                continue;
            }
            break;
        case 'h':
            if (read_uint(c + i + 1, avail, 2, &v)) {
                wx_tag(wx, tag, v);
                i += 3;
                continue;
            }
            break;
        case 'b':
            if (read_uint(c + i + 1, avail, 5, &v)) {
                wx_tag(wx, tag, v);
                i += 6;
                continue;
            }
            break;
        default:
            break;
        }
        i++;
    }
}

/* ---- Mic-E ------------------------------------------------------------- */

static int mice_digit(char c, unsigned mask, unsigned *std_bits,
                      unsigned *cust_bits)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'J') {
        *cust_bits |= mask;
        return c - 'A';
    }
    if (c >= 'P' && c <= 'Y') {
        *std_bits |= mask;
        return c - 'P';
    }
    if (c == 'K') {
        *cust_bits |= mask;
        return 0;
    }
    if (c == 'L')
        return 0;
    if (c == 'Z') {
        *std_bits |= mask;
        return 0;
    }
    return -1;
}

/* Mic-E: latitude and the message bits are carried in the six characters of
 * the destination address, the rest in the first nine bytes of the
 * information field (longitude, speed/course, symbol, table). */
static bool parse_mice(aprs_packet_t *pkt)
{
    const char *s = pkt->info;
    size_t len = pkt->info_len;
    const char *d = pkt->dst;
    unsigned std_bits = 0;
    unsigned cust_bits = 0;
    static const unsigned masks[3] = { 4u, 2u, 1u };
    int dg[6];
    double lat;
    double lon = 0.0;
    int offset;
    int south;
    int west;

    if (len < 9u || strlen(d) < 6u)
        return false;

    for (int i = 0; i < 6; i++) {
        dg[i] = mice_digit(d[i], (i < 3) ? masks[i] : 0u, &std_bits,
                           &cust_bits);
        if (dg[i] < 0)
            return false;
    }

    /* Fourth destination character: latitude minutes units and N/S. */
    if ((d[3] >= '0' && d[3] <= '9') || d[3] == 'L')
        south = 1;
    else if (d[3] >= 'P' && d[3] <= 'Z')
        south = 0;
    else
        return false;

    /* Fifth: +100 degree longitude offset. */
    if ((d[4] >= '0' && d[4] <= '9') || d[4] == 'L')
        offset = 0;
    else if (d[4] >= 'P' && d[4] <= 'Z')
        offset = 1;
    else
        return false;

    /* Sixth: east/west. */
    if ((d[5] >= '0' && d[5] <= '9') || d[5] == 'L')
        west = 0;
    else if (d[5] >= 'P' && d[5] <= 'Z')
        west = 1;
    else
        return false;

    lat = (double)(dg[0] * 10 + dg[1])
        + (double)(dg[2] * 1000 + dg[3] * 100 + dg[4] * 10 + dg[5]) / 6000.0;
    if (south)
        lat = -lat;

    {
        unsigned char c0 = (unsigned char)s[1];
        unsigned char c1 = (unsigned char)s[2];
        unsigned char c2 = (unsigned char)s[3];

        if (offset && c0 >= 118u && c0 <= 127u)
            lon = (double)(c0 - 118u);           /* 0..9 degrees */
        else if (!offset && c0 >= 38u && c0 <= 127u)
            lon = (double)(c0 - 38u) + 10.0;     /* 10..99 degrees */
        else if (offset && c0 >= 108u && c0 <= 117u)
            lon = (double)(c0 - 108u) + 100.0;   /* 100..109 degrees */
        else if (offset && c0 >= 38u && c0 <= 107u)
            lon = (double)(c0 - 38u) + 110.0;    /* 110..179 degrees */
        else
            return false;

        if (c1 >= 88u && c1 <= 97u)
            lon += (double)(c1 - 88u) / 60.0;
        else if (c1 >= 38u && c1 <= 87u)
            lon += (double)(c1 - 38u + 10u) / 60.0;
        else
            return false;

        if (c2 < 28u)
            return false;
        lon += (double)(c2 - 28u) / 6000.0;
    }

    if (west)
        lon = -lon;

    pkt->pos.valid = 1;
    pkt->pos.compressed = 0;
    pkt->pos.lat = lat;
    pkt->pos.lon = lon;
    pkt->pos.symbol = s[7];
    pkt->pos.table = s[8];

    /* What follows the table can carry an equipment type prefix, the
     * compressed altitude (three base-91 digits and '}') and the comment.
     * The vendor suffix at the very end is left in the comment: telling it
     * apart from the text needs a table of every radio ever made. */
    {
        size_t cpos = 9u;

        if (cpos < len && (s[cpos] == ' ' || s[cpos] == '>' || s[cpos] == ']'
                           || s[cpos] == '`' || s[cpos] == '\''))
            cpos++;

        if (len >= cpos + 4u && s[cpos + 3u] == '}') {
            unsigned char a0 = (unsigned char)s[cpos];
            unsigned char a1 = (unsigned char)s[cpos + 1u];
            unsigned char a2 = (unsigned char)s[cpos + 2u];

            if (a0 >= 33u && a0 <= 123u && a1 >= 33u && a1 <= 123u
                && a2 >= 33u && a2 <= 123u) {
                /* base 91 number of metres, biased by 10000 */
                int b91 = (int)(a0 - 33u) * 91 * 91
                        + (int)(a1 - 33u) * 91 + (int)(a2 - 33u);
                double ft = (double)(b91 - 10000) * 3.280839895;

                pkt->motion.altitude_ft =
                    (int32_t)((ft >= 0.0) ? ft + 0.5 : ft - 0.5);
                pkt->motion.altitude_valid = 1;
                cpos += 4u;
            }
        }

        pkt->pos.comment[0] = '\0';
        if (len > cpos)
            text_copy(pkt->pos.comment, sizeof(pkt->pos.comment), s + cpos,
                      len - cpos);
    }

    /* Speed and course, in the three bytes after the longitude. */
    pkt->motion.speed_kt = -1;
    {
        unsigned char sc0 = (unsigned char)s[4];
        unsigned char sc1 = (unsigned char)s[5];
        unsigned char sc2 = (unsigned char)s[6];

        if (sc0 >= 28u && sc1 >= 28u && sc2 >= 28u) {
            int n = (sc0 - 28u) * 10 + (sc1 - 28u) / 10;
            if (n >= 800)
                n -= 800;
            pkt->motion.speed_kt = (int16_t)n;

            n = ((sc1 - 28u) % 10) * 100 + (sc2 - 28u);
            if (n >= 400)
                n -= 400;
            pkt->motion.course_deg = (int16_t)((n == 360) ? 0 : n);
            pkt->motion.valid = 1;
        }
    }

    pkt->mic_e.valid = 1;
    pkt->mic_e.msg_bits = (uint8_t)(std_bits | cust_bits);
    pkt->mic_e.msg_code = (uint8_t)(std_bits ? std_bits : cust_bits);
    pkt->mic_e.msg_custom = (uint8_t)((std_bits && cust_bits) ? 2u
                                      : (std_bits ? 0u : (cust_bits ? 1u : 0u)));
    return true;
}

/* ---- messages, telemetry ----------------------------------------------- */

static void parse_message(aprs_packet_t *pkt)
{
    const char *s = pkt->info;
    size_t len = pkt->info_len;
    const char *t;
    size_t tlen;
    size_t body;
    size_t brace = 0;

    if (len < 11u || s[10] != ':') {
        pkt->type = APRS_INFO_OTHER;
        return;
    }

    text_copy(pkt->msg.addressee, sizeof(pkt->msg.addressee), s + 1, 9u);

    t = s + 11;
    tlen = len - 11u;

    brace = tlen;
    for (size_t i = 0; i < tlen; i++) {
        if (t[i] == '{') {
            brace = i;
            break;
        }
    }
    body = brace;

    if (body >= 4u && body <= 8u && memcmp(t, "ack", 3) == 0) {
        pkt->type = APRS_INFO_ACK;
        pkt->msg.is_ack = 1;
        text_copy(pkt->msg.msg_no, sizeof(pkt->msg.msg_no), t + 3, body - 3u);
        text_copy(pkt->msg.text, sizeof(pkt->msg.text), t, body);
        return;
    }
    if (body >= 4u && body <= 8u && memcmp(t, "rej", 3) == 0) {
        pkt->type = APRS_INFO_REJ;
        pkt->msg.is_rej = 1;
        text_copy(pkt->msg.msg_no, sizeof(pkt->msg.msg_no), t + 3, body - 3u);
        text_copy(pkt->msg.text, sizeof(pkt->msg.text), t, body);
        return;
    }

    if (brace < tlen) {
        size_t n = 0;
        for (size_t i = brace + 1u; i < tlen && n + 1u < sizeof(pkt->msg.msg_no); i++) {
            char c = t[i];
            if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z')
                  || (c >= 'a' && c <= 'z')))
                break;
            pkt->msg.msg_no[n++] = c;
        }
        pkt->msg.msg_no[n] = '\0';
    }

    text_copy(pkt->msg.text, sizeof(pkt->msg.text), t, body);
    pkt->type = APRS_INFO_MESSAGE;
}

static void parse_telemetry(aprs_packet_t *pkt)
{
    const char *s = pkt->info;
    size_t len = pkt->info_len;
    size_t i = 2;
    int seq = -1;

    if (read_uint(s + i, len - i, 3, &seq)) {
        i += 3;
    } else if (read_uint(s + i, len - i, 2, &seq)) {
        i += 2;
    } else if (read_uint(s + i, len - i, 1, &seq)) {
        i += 1;
    } else {
        return;
    }
    pkt->tlm.valid = 1;
    pkt->tlm.seq = (uint16_t)seq;
    pkt->type = APRS_INFO_TELEMETRY;

    while (i < len && s[i] == ',') {
        size_t start;
        size_t flen;

        i++;
        start = i;
        while (i < len && s[i] != ',')
            i++;
        flen = i - start;

        if (flen == 8u && pkt->tlm.digital_valid == 0u) {
            unsigned v = 0;
            size_t k = 0;
            for (; k < 8u; k++) {
                if (s[start + k] != '0' && s[start + k] != '1')
                    break;
                if (s[start + k] == '1')
                    v |= 1u << k;
            }
            if (k == 8u) {
                pkt->tlm.digital = (uint8_t)v;
                pkt->tlm.digital_valid = 1;
                continue;
            }
        }
        if (pkt->tlm.n_analog < 5u) {
            int v;
            if (read_uint(s + start, flen, (int)flen, &v) && flen >= 1u
                && flen <= 5u) {
                pkt->tlm.analog[pkt->tlm.n_analog++] = (uint16_t)v;
            }
        }
    }
}

/* ---- dispatch ---------------------------------------------------------- */

void aprs_info_decode(aprs_packet_t *pkt)
{
    const char *s = pkt->info;
    size_t len = pkt->info_len;

    pkt->type = APRS_INFO_OTHER;
    if (len == 0u)
        return;

    switch (s[0]) {
    case '!':
    case '=':
        if (pos_payload(s + 1, len - 1u, &pkt->pos, &pkt->motion)) {
            pkt->type = APRS_INFO_POSITION;
            if (pkt->pos.symbol == '_') {
                pkt->type = APRS_INFO_WEATHER;
                parse_weather(pkt->pos.comment, strlen(pkt->pos.comment),
                              &pkt->wx, !pkt->pos.compressed);
            }
        }
        break;

    case '/':
    case '@':
        if (len >= 8u) {
            text_copy(pkt->timestamp, sizeof(pkt->timestamp), s + 1, 7u);
            if (pos_payload(s + 8, len - 8u, &pkt->pos, &pkt->motion)) {
                pkt->type = APRS_INFO_POSITION_TS;
                if (pkt->pos.symbol == '_') {
                    pkt->type = APRS_INFO_WEATHER;
                    parse_weather(pkt->pos.comment, strlen(pkt->pos.comment),
                                  &pkt->wx, !pkt->pos.compressed);
                }
            } else {
                pkt->timestamp[0] = '\0';
            }
        }
        break;

    case '`':
    case '\'':
    case 0x1c:
        if (parse_mice(pkt))
            pkt->type = APRS_INFO_MIC_E;
        break;

    case ':':
        parse_message(pkt);
        break;

    case '>':
        text_copy(pkt->status, sizeof(pkt->status), s + 1, len - 1u);
        pkt->type = APRS_INFO_STATUS;
        break;

    case '_': {
        /* Positionless weather, optionally with an 8 digit timestamp. */
        size_t off = 1;

        if (len >= 10u) {
            bool digits = true;
            for (size_t i = 1; i <= 8u; i++) {
                if (s[i] < '0' || s[i] > '9') {
                    digits = false;
                    break;
                }
            }
            if (digits) {
                text_copy(pkt->timestamp, sizeof(pkt->timestamp), s + 1, 8u);
                off = 9;
            }
        }
        parse_weather(s + off, len - off, &pkt->wx, 1);
        pkt->type = APRS_INFO_WEATHER;
        break;
    }

    case 'T':
        if (len > 1u && s[1] == '#')
            parse_telemetry(pkt);
        break;

    default:
        break;
    }
}
