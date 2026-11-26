/* aprs_ax25.c - AX.25 UI frame parsing and the FCS-16.
 *
 * Address field: seven bytes per address, the callsign is six characters
 * shifted left by one, the seventh byte carries the SSID in bits 4..1, the
 * command/response bit in bit 7 (APRS uses it as the "has been repeated"
 * marker on digipeaters) and the extension bit in bit 0, which is one on the
 * last address of the field. Then control, PID and the information field.
 * FCS-16 is CRC-CCITT (X.25) reflected with polynomial 0x8408, initial value
 * 0xffff and final inversion.
 *
 * References: AX.25 v2.2 section 2.3 / 3.5, APRS 1.0.1 chapter 3. OpenRTX
 * (openrtx/src/protocols/APRS/ax25.c) was read as a cross check.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <string.h>

#include "aprs_internal.h"

#define AX25_ADDR_SIZE 7u
#define AX25_CALL_CHARS 6u
#define AX25_SSID_SHIFT 1
#define AX25_SSID_MASK 0x1eu
#define AX25_REPEATED 0x80u
#define AX25_LAST 0x01u
#define AX25_CTRL_UI 0x03u
#define AX25_PID_NO_L3 0xf0u

uint16_t aprs_fcs_raw(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = 0xffffu;

    for (size_t i = 0; i < len; i++) {
        crc ^= p[i];
        for (unsigned bit = 0; bit < 8u; bit++)
            crc = (crc & 1u) ? (uint16_t)((crc >> 1) ^ 0x8408u) : (uint16_t)(crc >> 1);
    }
    return crc;
}

uint16_t aprs_fcs16(const void *data, size_t len)
{
    return (uint16_t)(aprs_fcs_raw(data, len) ^ 0xffffu);
}

bool aprs_fcs_ok(const uint8_t *frame, size_t len)
{
    return aprs_fcs_raw(frame, len) == 0xf0b8u;
}

/* "CALL-SSID" from one encoded address. The callsign keeps its case: Mic-E
 * puts information in it. */
static void addr_text(const uint8_t *a, char *out, size_t cap, uint8_t *ssid_out)
{
    char call[AX25_CALL_CHARS + 1];
    size_t n = 0;
    size_t pos = 0;
    unsigned ssid = (unsigned)(a[6] & AX25_SSID_MASK) >> AX25_SSID_SHIFT;

    for (size_t i = 0; i < AX25_CALL_CHARS; i++) {
        char c = (char)(a[i] >> 1);
        if ((unsigned char)c < 0x20u || (unsigned char)c > 0x7eu)
            c = '?';
        call[n++] = c;
    }
    while (n > 0u && call[n - 1u] == ' ')
        n--;

    if (cap == 0u)
        return;
    for (size_t i = 0; i < n && pos + 1u < cap; i++)
        out[pos++] = call[i];
    if (ssid != 0u && pos + 1u < cap) {
        out[pos++] = '-';
        if (ssid >= 10u && pos + 1u < cap)
            out[pos++] = (char)('0' + (ssid / 10u));
        if (pos + 1u < cap)
            out[pos++] = (char)('0' + (ssid % 10u));
    }
    out[pos] = '\0';
    if (ssid_out != NULL)
        *ssid_out = (uint8_t)ssid;
}

bool aprs_ax25_parse(const uint8_t *frame, size_t len, aprs_packet_t *pkt)
{
    size_t pos = 0;
    unsigned index = 0;
    unsigned n_digis = 0;

    /* Two addresses, control, PID and the FCS at the very least. */
    if (len < 2u * AX25_ADDR_SIZE + 2u)
        return false;

    while (true) {
        const uint8_t *a;
        uint8_t ssid = 0;

        if (pos + AX25_ADDR_SIZE > len)
            return false;

        a = &frame[pos];

        if (index == 0u) {
            addr_text(a, pkt->dst, sizeof(pkt->dst), &ssid);
        } else if (index == 1u) {
            addr_text(a, pkt->src, sizeof(pkt->src), &ssid);
        } else {
            if (n_digis >= APRS_MAX_DIGIS)
                return false;
            addr_text(a, pkt->digi[n_digis], sizeof(pkt->digi[0]), &ssid);
            if ((a[6] & AX25_REPEATED) != 0u)
                pkt->digi_used |= (uint8_t)(1u << n_digis);
            n_digis++;
        }

        index++;
        pos += AX25_ADDR_SIZE;

        if ((a[6] & AX25_LAST) != 0u)
            break;
        if (index > 2u + APRS_MAX_DIGIS)
            return false;
    }
    pkt->n_digis = (uint8_t)n_digis;

    if (pos + 2u > len)
        return false;

    pkt->control = frame[pos++];
    pkt->pid = frame[pos++];

    /* UI only; the poll/final bit (0x10) does not change the frame type. */
    if ((pkt->control & 0xefu) != AX25_CTRL_UI)
        return false;

    size_t info_len = len - pos;
    if (info_len > APRS_RX_MAX_INFO)
        info_len = APRS_RX_MAX_INFO;

    if (info_len > 0u)
        memcpy(pkt->info, &frame[pos], info_len);
    pkt->info[info_len] = '\0';
    pkt->info_len = (uint16_t)info_len;

    aprs_info_decode(pkt);
    return true;
}

bool aprs_parse_frame(const uint8_t *frame, size_t len, aprs_packet_t *pkt)
{
    if (frame == NULL || pkt == NULL)
        return false;
    memset(pkt, 0, sizeof(*pkt));
    return aprs_ax25_parse(frame, len, pkt);
}
