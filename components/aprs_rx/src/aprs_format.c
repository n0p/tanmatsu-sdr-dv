/* aprs_format.c - one-line text rendering of a parsed packet.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "aprs_internal.h"

static const char *const type_names[APRS_INFO_TYPE_COUNT] = {
    "OTHER", "POS", "POS-TS", "MSG", "ACK", "REJ", "STATUS", "MIC-E", "WX", "TLM"
};

const char *aprs_info_type_name(aprs_info_type_t type)
{
    if ((unsigned)type >= (unsigned)APRS_INFO_TYPE_COUNT)
        return "?";
    return type_names[type];
}

const char *aprs_mic_e_msg_name(uint8_t code, uint8_t custom)
{
    static const char *const std_names[8] = {
        "Emergency", "Priority", "Special", "Committed",
        "Returning", "In Service", "En Route", "Off Duty"
    };
    static const char *const cust_names[8] = {
        "Emergency", "Custom-6", "Custom-5", "Custom-4",
        "Custom-3", "Custom-2", "Custom-1", "Custom-0"
    };

    if (code > 7u)
        return "?";
    return (custom == 1u) ? cust_names[code] : std_names[code];
}

const char *aprs_rx_version(void)
{
    return "1.0.0";
}

/* snprintf into out at *pos, always leaving a NUL; *pos is clamped. */
static void app(char *out, size_t cap, size_t *pos, const char *fmt, ...)
{
    va_list ap;
    int n;
    size_t add;

    if (cap == 0u || *pos + 1u >= cap)
        return;

    va_start(ap, fmt);
    n = vsnprintf(out + *pos, cap - *pos, fmt, ap);
    va_end(ap);

    if (n < 0)
        return;
    add = (size_t)n;
    if (add > cap - *pos - 1u)
        add = cap - *pos - 1u;
    *pos += add;
    out[*pos] = '\0';
}

static void app_text(char *out, size_t cap, size_t *pos, const char *text)
{
    app(out, cap, pos, "\"%s\"", text);
}

static void app_position(char *out, size_t cap, size_t *pos,
                         const aprs_position_t *p)
{
    app(out, cap, pos, "%.5f%c %.5f%c %c%c",
        (p->lat < 0.0) ? -p->lat : p->lat, (p->lat < 0.0) ? 'S' : 'N',
        (p->lon < 0.0) ? -p->lon : p->lon, (p->lon < 0.0) ? 'W' : 'E',
        p->table ? p->table : '/', p->symbol ? p->symbol : '?');
}

static void app_motion(char *out, size_t cap, size_t *pos,
                       const aprs_motion_t *m)
{
    if (m->valid) {
        app(out, cap, pos, " crs=%d", (int)m->course_deg);
        if (m->speed_kt >= 0)
            app(out, cap, pos, " spd=%dkt", (int)m->speed_kt);
    }
    if (m->altitude_valid)
        app(out, cap, pos, " alt=%ldft", (long)m->altitude_ft);
}

size_t aprs_format_position(char *out, size_t cap, const aprs_position_t *pos)
{
    size_t p = 0;

    if (cap == 0u)
        return 0;
    out[0] = '\0';
    if (pos != NULL) {
        app(out, cap, &p, "%.5f%c %.5f%c %c%c",
            (pos->lat < 0.0) ? -pos->lat : pos->lat,
            (pos->lat < 0.0) ? 'S' : 'N',
            (pos->lon < 0.0) ? -pos->lon : pos->lon,
            (pos->lon < 0.0) ? 'W' : 'E',
            pos->table ? pos->table : '/',
            pos->symbol ? pos->symbol : '?');
    }
    return p;
}

static void app_weather(char *out, size_t cap, size_t *pos,
                        const aprs_weather_t *wx)
{
    const uint32_t v = wx->valid;

    if (v & APRS_WX_WIND_DIR)
        app(out, cap, pos, " wind=%d", (int)wx->wind_dir_deg);
    if (v & APRS_WX_WIND_SPEED) {
        if (v & APRS_WX_WIND_DIR)
            app(out, cap, pos, "/%dkt", (int)wx->wind_speed_kt);
        else
            app(out, cap, pos, " wind=%dkt", (int)wx->wind_speed_kt);
    }
    if (v & APRS_WX_GUST)
        app(out, cap, pos, " gust=%dkt", (int)wx->gust_kt);
    if (v & APRS_WX_TEMP)
        app(out, cap, pos, " temp=%dF", (int)wx->temp_f);
    if (v & APRS_WX_RAIN_1H)
        app(out, cap, pos, " rain1h=%.2fin", (double)wx->rain_1h_100in / 100.0);
    if (v & APRS_WX_RAIN_24H)
        app(out, cap, pos, " rain24h=%.2fin", (double)wx->rain_24h_100in / 100.0);
    if (v & APRS_WX_RAIN_MID)
        app(out, cap, pos, " rainmid=%.2fin", (double)wx->rain_mid_100in / 100.0);
    if (v & APRS_WX_HUMIDITY)
        app(out, cap, pos, " hum=%u%%", (unsigned)wx->humidity_pct);
    if (v & APRS_WX_PRESSURE)
        app(out, cap, pos, " pres=%.1fhPa", (double)wx->pressure_hpa10 / 10.0);
    if (v & APRS_WX_LUMINOSITY)
        app(out, cap, pos, " lum=%dW", (int)wx->luminosity);
}

static void app_body(char *out, size_t cap, size_t *pos, const aprs_packet_t *pkt)
{
    switch (pkt->type) {
    case APRS_INFO_POSITION:
    case APRS_INFO_POSITION_TS:
        app(out, cap, pos, "POS ");
        if (pkt->timestamp[0] != '\0')
            app(out, cap, pos, "%s ", pkt->timestamp);
        app_position(out, cap, pos, &pkt->pos);
        app_motion(out, cap, pos, &pkt->motion);
        if (pkt->pos.comment[0] != '\0') {
            app(out, cap, pos, " ");
            app_text(out, cap, pos, pkt->pos.comment);
        }
        break;

    case APRS_INFO_MIC_E:
        app(out, cap, pos, "MIC-E ");
        if (pkt->pos.valid)
            app_position(out, cap, pos, &pkt->pos);
        app(out, cap, pos, " %s",
            aprs_mic_e_msg_name(pkt->mic_e.msg_code, pkt->mic_e.msg_custom));
        app_motion(out, cap, pos, &pkt->motion);
        if (pkt->pos.comment[0] != '\0') {
            app(out, cap, pos, " ");
            app_text(out, cap, pos, pkt->pos.comment);
        }
        break;

    case APRS_INFO_WEATHER:
        app(out, cap, pos, "WX");
        if (pkt->timestamp[0] != '\0')
            app(out, cap, pos, " %s", pkt->timestamp);
        if (pkt->pos.valid) {
            app(out, cap, pos, " ");
            app_position(out, cap, pos, &pkt->pos);
        }
        app_weather(out, cap, pos, &pkt->wx);
        break;

    case APRS_INFO_MESSAGE:
        app(out, cap, pos, "MSG %s ", pkt->msg.addressee);
        app_text(out, cap, pos, pkt->msg.text);
        if (pkt->msg.msg_no[0] != '\0')
            app(out, cap, pos, " {%s", pkt->msg.msg_no);
        break;

    case APRS_INFO_ACK:
        app(out, cap, pos, "ACK %s %s", pkt->msg.addressee, pkt->msg.msg_no);
        break;

    case APRS_INFO_REJ:
        app(out, cap, pos, "REJ %s %s", pkt->msg.addressee, pkt->msg.msg_no);
        break;

    case APRS_INFO_STATUS:
        app(out, cap, pos, "STATUS ");
        app_text(out, cap, pos, pkt->status);
        break;

    case APRS_INFO_TELEMETRY:
        app(out, cap, pos, "TLM #%u", (unsigned)pkt->tlm.seq);
        for (uint8_t i = 0; i < pkt->tlm.n_analog; i++)
            app(out, cap, pos, "%s%u", (i == 0u) ? " " : ",",
                (unsigned)pkt->tlm.analog[i]);
        if (pkt->tlm.digital_valid) {
            app(out, cap, pos, " bits=");
            for (unsigned i = 0; i < 8u; i++)
                app(out, cap, pos, "%c",
                    (pkt->tlm.digital & (1u << i)) ? '1' : '0');
        }
        break;

    case APRS_INFO_OTHER:
    default:
        app(out, cap, pos, "RAW ");
        app_text(out, cap, pos, pkt->info);
        break;
    }
}

size_t aprs_format_packet(const aprs_packet_t *pkt, char *out, size_t cap)
{
    size_t p = 0;

    if (cap == 0u)
        return 0;
    out[0] = '\0';
    if (pkt == NULL)
        return 0;

    app(out, cap, &p, "%s>%s", pkt->src, pkt->dst);
    for (uint8_t i = 0; i < pkt->n_digis; i++) {
        app(out, cap, &p, ",%s%s", pkt->digi[i],
            (pkt->digi_used & (1u << i)) ? "*" : "");
    }
    app(out, cap, &p, ": ");
    app_body(out, cap, &p, pkt);
    return p;
}
