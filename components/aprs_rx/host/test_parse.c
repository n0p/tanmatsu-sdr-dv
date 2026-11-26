/* test_parse - unit tests for the frame/deframer and the APRS parser.
 *
 * Runs without audio: frames are built with ax25_gen, turned into NRZI levels
 * and fed to the public aprs_rx_process_levels() entry point, so the HDLC
 * layer and the parser are exercised deterministically.
 *
 * SPDX-License-Identifier: AGPL-3.0-only
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "afsk_gen.h"
#include "aprs_rx.h"
#include "ax25_gen.h"

static int g_checks;
static int g_fails;

#define CHECK(cond) \
    do { \
        g_checks++; \
        if (!(cond)) { \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            g_fails++; \
        } \
    } while (0)

#define CHECK_STR(got, want) \
    do { \
        g_checks++; \
        if (strcmp((got), (want)) != 0) { \
            printf("FAIL %s:%d: got \"%s\" want \"%s\"\n", __FILE__, __LINE__, \
                   (got), (want)); \
            g_fails++; \
        } \
    } while (0)

#define CHECK_NEAR(got, want, eps) \
    do { \
        g_checks++; \
        double a_ = (got); \
        double b_ = (want); \
        if (fabs(a_ - b_) > (eps)) { \
            printf("FAIL %s:%d: got %.7f want %.7f\n", __FILE__, __LINE__, a_, b_); \
            g_fails++; \
        } \
    } while (0)

#define MAX_PK 8
/* String literal plus its length, for the frame builder. */
#define INFO(s) (s), (sizeof(s) - 1u)

static aprs_packet_t g_pk[MAX_PK];
static unsigned g_npk;

static void on_packet(void *user, const aprs_packet_t *pkt)
{
    (void)user;
    if (g_npk < MAX_PK)
        g_pk[g_npk++] = *pkt;
}

static aprs_rx_t *make_rx(uint32_t flags)
{
    aprs_rx_config_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.packet_cb = on_packet;
    cfg.flags = flags;
    return aprs_rx_create(&cfg);
}

/* Frame -> bits -> NRZI levels -> deframer. Returns the number of packets. */
static unsigned deframe(aprs_rx_t *rx, const uint8_t *bits, size_t nbits)
{
    static uint8_t levels[20000];

    if (nbits > sizeof(levels))
        return 0;
    size_t n = afsk_gen_nrzi(levels, sizeof(levels), bits, nbits, 1);
    g_npk = 0;
    aprs_rx_process_levels(rx, levels, n);
    return g_npk;
}

static bool parse_info(const char *dst, const char *src, const char *info,
                       aprs_packet_t *pkt)
{
    uint8_t frame[800];
    size_t n = ax25_gen_ui(frame, sizeof(frame), dst, src, NULL, 0, info,
                           strlen(info));

    if (n == 0)
        return false;
    return aprs_parse_frame(frame, n - 2u, pkt);
}

/* ---- FCS --------------------------------------------------------------- */

static void test_fcs(void)
{
    /* CRC-CCITT (X.25) check value from the standard test vector. */
    CHECK(aprs_fcs16("123456789", 9) == 0x906eu);

    static const char *const digis[] = { "WIDE1-1", "WIDE2-2" };
    uint8_t frame[256];
    size_t n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", digis, 2,
                           INFO("!4026.00N/00342.00W>Test beacon"));

    CHECK(n == 7u * 4u + 2u + 31u + 2u);
    CHECK(aprs_fcs_ok(frame, n));
    CHECK(aprs_fcs16(frame, n - 2u)
          == (uint16_t)(frame[n - 2u] | (frame[n - 1u] << 8)));

    frame[20] ^= 0x10u;
    CHECK(!aprs_fcs_ok(frame, n));
    frame[20] ^= 0x10u;
}

/* ---- deframer ---------------------------------------------------------- */

static void test_deframer(void)
{
    static const char *const digis[] = { "WIDE1-1", "WIDE2-2" };
    static uint8_t frame1[256];
    static uint8_t frame2[256];
    static uint8_t frame3[256];
    static uint8_t bits[20000];
    aprs_rx_t *rx = make_rx(0);
    aprs_rx_status_t st;
    size_t n1, n2, n3, pos;

    CHECK(rx != NULL);
    if (rx == NULL)
        return;

    n1 = ax25_gen_ui(frame1, sizeof(frame1), "APRS", "EA4ABC-9", digis, 2,
                     INFO("!4026.00N/00342.00W>Test beacon"));
    n2 = ax25_gen_ui(frame2, sizeof(frame2), "APRS", "EA4DEF-1", NULL, 0,
                     INFO(":EA4ABC-9 :hello world{42"));
    n3 = ax25_gen_ui(frame3, sizeof(frame3), "APRS", "EA4GHI-7", NULL, 0,
                     INFO(">on the air"));
    CHECK(n1 > 18u && n2 > 18u && n3 > 18u);

    /* one frame with preamble and tail flags */
    pos = ax25_gen_bits(bits, sizeof(bits), 0, frame1, n1, 4, 2);
    CHECK(pos > 0u);
    CHECK(deframe(rx, bits, pos) == 1u);
    CHECK_STR(g_pk[0].src, "EA4ABC-9");
    CHECK_STR(g_pk[0].dst, "APRS");
    CHECK(g_pk[0].n_digis == 2u);
    CHECK_STR(g_pk[0].digi[0], "WIDE1-1");
    CHECK_STR(g_pk[0].digi[1], "WIDE2-2");
    CHECK(g_pk[0].digi_used == 0u);
    CHECK(g_pk[0].pid == 0xf0u);
    CHECK(g_pk[0].type == APRS_INFO_POSITION);
    CHECK_STR(g_pk[0].info, "!4026.00N/00342.00W>Test beacon");

    /* back to back, sharing the closing/opening flag */
    pos = ax25_gen_bits(bits, sizeof(bits), 0, frame1, n1, 2, 1);
    pos = ax25_gen_bits(bits, sizeof(bits), pos, frame2, n2, 0, 2);
    CHECK(pos > 0u);
    CHECK(deframe(rx, bits, pos) == 2u);
    CHECK_STR(g_pk[0].src, "EA4ABC-9");
    CHECK_STR(g_pk[1].src, "EA4DEF-1");
    CHECK(g_pk[1].type == APRS_INFO_MESSAGE);
    CHECK_STR(g_pk[1].msg.text, "hello world");

    /* a corrupted frame is rejected by the FCS */
    frame3[10] ^= 0x04u;
    pos = ax25_gen_bits(bits, sizeof(bits), 0, frame3, n3, 2, 2);
    CHECK(pos > 0u);
    g_npk = 0;
    aprs_rx_get_status(rx, &st);
    uint32_t bad_before = st.bad_fcs;
    CHECK(deframe(rx, bits, pos) == 0u);
    aprs_rx_get_status(rx, &st);
    CHECK(st.bad_fcs == bad_before + 1u);
    frame3[10] ^= 0x04u;

    /* an abort (seven or more ones) must not take the receiver down */
    memset(bits, 1, 12);
    pos = ax25_gen_bits(bits, sizeof(bits), 12, frame3, n3, 2, 2);
    CHECK(pos > 0u);
    aprs_rx_get_status(rx, &st);
    uint32_t abort_before = st.aborts;
    CHECK(deframe(rx, bits, pos) == 1u);
    aprs_rx_get_status(rx, &st);
    CHECK(st.aborts > abort_before);

    /* a frame that does not fit in the deframer buffer is dropped, not split */
    {
        static char big[400];
        memset(big, 'A', sizeof(big));
        uint8_t frame4[512];
        size_t n4 = ax25_gen_ui(frame4, sizeof(frame4), "APRS", "EA4XYZ-1",
                                NULL, 0, big, sizeof(big));
        CHECK(n4 > APRS_RX_MAX_FRAME);
        pos = ax25_gen_bits(bits, sizeof(bits), 0, frame4, n4, 2, 2);
        CHECK(pos > 0u);
        aprs_rx_get_status(rx, &st);
        uint32_t ovf_before = st.overflows;
        CHECK(deframe(rx, bits, pos) == 0u);
        aprs_rx_get_status(rx, &st);
        CHECK(st.overflows == ovf_before + 1u);
    }

    aprs_rx_destroy(rx);
}

/* ---- parser ------------------------------------------------------------ */

static void test_position(void)
{
    aprs_packet_t pkt;

    CHECK(parse_info("APRS", "EA4ABC-9", "!4026.00N/00342.00W>Test beacon",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_POSITION);
    CHECK(pkt.pos.valid);
    CHECK(!pkt.pos.compressed);
    CHECK_NEAR(pkt.pos.lat, 40.0 + 26.0 / 60.0, 1e-9);
    CHECK_NEAR(pkt.pos.lon, -(3.0 + 42.0 / 60.0), 1e-9);
    CHECK(pkt.pos.table == '/');
    CHECK(pkt.pos.symbol == '>');
    CHECK_STR(pkt.pos.comment, "Test beacon");
    CHECK(pkt.timestamp[0] == '\0');

    /* position with timestamp */
    CHECK(parse_info("APRS", "EA4ABC-9", "@092345z4903.50N/07201.75W>Test",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_POSITION_TS);
    CHECK_STR(pkt.timestamp, "092345z");
    CHECK_NEAR(pkt.pos.lat, 49.0 + 3.5 / 60.0, 1e-9);
    CHECK_NEAR(pkt.pos.lon, -(72.0 + 1.75 / 60.0), 1e-9);

    /* compressed position, APRS101 chapter 9 example: 49 30.00 N 72 45.00 W */
    CHECK(parse_info("APRS", "EA4ABC-9", "!/5L!!<*e7>7P[", &pkt));
    CHECK(pkt.type == APRS_INFO_POSITION);
    CHECK(pkt.pos.valid);
    CHECK(pkt.pos.compressed);
    CHECK_NEAR(pkt.pos.lat, 49.5, 1e-4);
    CHECK_NEAR(pkt.pos.lon, -72.75, 1e-4);
    CHECK(pkt.pos.table == '/');
    CHECK(pkt.pos.symbol == '>');
    CHECK(pkt.motion.valid);
    CHECK(pkt.motion.course_deg == 88);
    CHECK(pkt.motion.speed_kt == 36);
    CHECK_STR(pkt.pos.comment, "");

    /* position ambiguity: spaces are zeros, not a parse failure */
    CHECK(parse_info("APRS", "EA4ABC-9", "!4026.  N/00342.  W>amb", &pkt));
    CHECK(pkt.type == APRS_INFO_POSITION);
    CHECK_NEAR(pkt.pos.lat, 40.0 + 26.0 / 60.0, 1e-9);

    /* latitude out of range: not a position */
    CHECK(parse_info("APRS", "EA4ABC-9", "!9126.00N/00342.00W>x", &pkt));
    CHECK(pkt.type == APRS_INFO_OTHER);
}

static void test_mice(void)
{
    aprs_packet_t pkt;

    /* On-air example from the Mic-E test set: destination "T2SP0W" carries
     * 42 30.07 N, the information field 71 07.58 W, 12 knots, course 276 and
     * message bits A=1 B=0 C=1, i.e. "In Service". The comment starts with a
     * Yaesu prefix ('`') and the base-91 altitude 34 m, which is 112 ft. */
    CHECK(parse_info("T2SP0W", "N1ZZN-9", "`c_Vm6hk/`\"49}Jeff Mobile_%",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_MIC_E);
    CHECK(pkt.pos.valid);
    CHECK_NEAR(pkt.pos.lat, 42.5011667, 1e-6);
    CHECK_NEAR(pkt.pos.lon, -71.1263333, 1e-6);
    CHECK(pkt.pos.symbol == 'k');
    CHECK(pkt.pos.table == '/');
    CHECK(pkt.motion.valid);
    CHECK(pkt.motion.course_deg == 276);
    CHECK(pkt.motion.speed_kt == 12);
    CHECK(pkt.motion.altitude_valid);
    CHECK(pkt.motion.altitude_ft == 112);
    CHECK(pkt.mic_e.valid);
    CHECK(pkt.mic_e.msg_bits == 5u);
    CHECK(pkt.mic_e.msg_code == 5u);
    CHECK(pkt.mic_e.msg_custom == 0u);
    CHECK_STR(aprs_mic_e_msg_name(pkt.mic_e.msg_code, pkt.mic_e.msg_custom),
              "In Service");
    CHECK_STR(pkt.pos.comment, "Jeff Mobile_%");

    /* old Mic-E data type, same layout */
    CHECK(parse_info("T2SP0W", "N1ZZN-9", "'c_Vm6hk/`\"49}Jeff Mobile_%",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_MIC_E);
    CHECK_NEAR(pkt.pos.lat, 42.5011667, 1e-6);

    /* 0x1c: Mic-E without GPS data, same field layout */
    CHECK(parse_info("T2SP0W", "N1ZZN-9", "\x1c" "c_Vm6hk/", &pkt));
    CHECK(pkt.type == APRS_INFO_MIC_E);

    /* a destination that is not Mic-E encoded must not be decoded as such */
    CHECK(parse_info("APRS", "N1ZZN-9", "`c_Vm6hk/`\"49}Jeff Mobile_%",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_OTHER);
}

static void test_weather(void)
{
    aprs_packet_t pkt;

    CHECK(parse_info("APRS", "EA4WX-13",
                     "_10090556c220s004g005t077r000p000P000h50b09900wRSW",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_WEATHER);
    CHECK_STR(pkt.timestamp, "10090556");
    CHECK((pkt.wx.valid & APRS_WX_WIND_DIR) != 0u);
    CHECK((pkt.wx.valid & APRS_WX_WIND_SPEED) != 0u);
    CHECK(pkt.wx.wind_dir_deg == 220);
    CHECK(pkt.wx.wind_speed_kt == 4);
    CHECK(pkt.wx.gust_kt == 5);
    CHECK(pkt.wx.temp_f == 77);
    CHECK(pkt.wx.rain_1h_100in == 0);
    CHECK(pkt.wx.humidity_pct == 50);
    CHECK(pkt.wx.pressure_hpa10 == 9900);
    CHECK(!pkt.pos.valid);

    /* position + weather: wind in the leading "ddd/sss" field */
    CHECK(parse_info("APRS", "EA4WX-13",
                     "!4903.50N/07201.75W_220/004g005t077r000p000P000h50b09900",
                     &pkt));
    CHECK(pkt.type == APRS_INFO_WEATHER);
    CHECK(pkt.pos.valid);
    CHECK(pkt.pos.symbol == '_');
    CHECK_NEAR(pkt.pos.lat, 49.0 + 3.5 / 60.0, 1e-9);
    CHECK(pkt.wx.wind_dir_deg == 220);
    CHECK(pkt.wx.wind_speed_kt == 4);

    /* negative temperature */
    CHECK(parse_info("APRS", "EA4WX-13", "_t-07", &pkt));
    CHECK(pkt.wx.temp_f == -7);

    /* positionless weather without a timestamp */
    CHECK(parse_info("APRS", "EA4WX-13", "_c090s010", &pkt));
    CHECK(pkt.wx.wind_dir_deg == 90);
    CHECK(pkt.wx.wind_speed_kt == 10);
}

static void test_messages(void)
{
    aprs_packet_t pkt;

    CHECK(parse_info("APRS", "EA4ABC-9", ":EA4DEF-1 :hello world{42", &pkt));
    CHECK(pkt.type == APRS_INFO_MESSAGE);
    CHECK_STR(pkt.msg.addressee, "EA4DEF-1");
    CHECK_STR(pkt.msg.text, "hello world");
    CHECK_STR(pkt.msg.msg_no, "42");

    /* message without a number */
    CHECK(parse_info("APRS", "EA4ABC-9", ":EA4DEF-1 :no number", &pkt));
    CHECK(pkt.type == APRS_INFO_MESSAGE);
    CHECK_STR(pkt.msg.text, "no number");
    CHECK_STR(pkt.msg.msg_no, "");

    CHECK(parse_info("APRS", "EA4ABC-9", ":EA4DEF-1 :ack12", &pkt));
    CHECK(pkt.type == APRS_INFO_ACK);
    CHECK(pkt.msg.is_ack);
    CHECK_STR(pkt.msg.msg_no, "12");
    CHECK_STR(pkt.msg.addressee, "EA4DEF-1");

    CHECK(parse_info("APRS", "EA4ABC-9", ":EA4DEF-1 :rej7", &pkt));
    CHECK(pkt.type == APRS_INFO_REJ);
    CHECK(pkt.msg.is_rej);
    CHECK_STR(pkt.msg.msg_no, "7");

    /* "acknowledged" is a message, not an acknowledgement */
    CHECK(parse_info("APRS", "EA4ABC-9", ":EA4DEF-1 :acknowledged", &pkt));
    CHECK(pkt.type == APRS_INFO_MESSAGE);
    CHECK_STR(pkt.msg.text, "acknowledged");
}

static void test_status_telemetry_other(void)
{
    aprs_packet_t pkt;

    CHECK(parse_info("APRS", "EA4ABC-9", ">Running 10 W, WX3in1", &pkt));
    CHECK(pkt.type == APRS_INFO_STATUS);
    CHECK_STR(pkt.status, "Running 10 W, WX3in1");

    CHECK(parse_info("APRS", "EA4TLM-1",
                     "T#012,100,200,050,255,001,10101010", &pkt));
    CHECK(pkt.type == APRS_INFO_TELEMETRY);
    CHECK(pkt.tlm.valid);
    CHECK(pkt.tlm.seq == 12);
    CHECK(pkt.tlm.n_analog == 5u);
    CHECK(pkt.tlm.analog[0] == 100);
    CHECK(pkt.tlm.analog[1] == 200);
    CHECK(pkt.tlm.analog[2] == 50);
    CHECK(pkt.tlm.analog[3] == 255);
    CHECK(pkt.tlm.analog[4] == 1);
    CHECK(pkt.tlm.digital_valid);
    CHECK(pkt.tlm.digital == 0x55u);

    CHECK(parse_info("APRS", "EA4ABC-9", "hello there", &pkt));
    CHECK(pkt.type == APRS_INFO_OTHER);
    CHECK_STR(pkt.info, "hello there");

    /* empty information field */
    CHECK(parse_info("APRS", "EA4ABC-9", "", &pkt));
    CHECK(pkt.type == APRS_INFO_OTHER);
    CHECK(pkt.info_len == 0u);
}

static void test_bad_frames(void)
{
    aprs_packet_t pkt;
    uint8_t frame[128];
    size_t n;

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", NULL, 0,
                    INFO(">status"));
    CHECK(n > 18u);
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));

    /* not a UI frame */
    frame[14] = 0x00;
    CHECK(!aprs_parse_frame(frame, n - 2u, &pkt));
    frame[14] = 0x03;

    /* truncated */
    CHECK(!aprs_parse_frame(frame, 10u, &pkt));

    /* nine digipeaters is not AX.25 */
    {
        static const char *const many[9] = {
            "WIDE1-1", "WIDE1-1", "WIDE1-1", "WIDE1-1", "WIDE1-1",
            "WIDE1-1", "WIDE1-1", "WIDE1-1", "WIDE1-1"
        };
        uint8_t f2[160];
        size_t n2 = ax25_gen_ui(f2, sizeof(f2), "APRS", "EA4ABC-9", many, 9,
                                INFO(">x"));
        CHECK(n2 > 0u);
        CHECK(!aprs_parse_frame(f2, n2 - 2u, &pkt));
    }
}

/* ---- robustness -------------------------------------------------------- */

/* Deterministic pseudo random information fields: every branch of the parser
 * must survive whatever arrives on the air, and the formatter must not
 * overrun its buffer. */
static void test_robustness(void)
{
    static const char alphabet[] =
        "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/\\:!@`'{}_#.,- *";
    uint32_t seed = 0x5eed1234u;
    uint8_t frame[400];
    aprs_packet_t pkt;
    char line[256];
    char info[128];
    int parsed = 0;

    for (int i = 0; i < 4000; i++) {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;

        size_t ilen = 1u + (size_t)(seed % 120u);
        for (size_t k = 0; k < ilen; k++) {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            info[k] = alphabet[seed % (sizeof(alphabet) - 1u)];
        }

        size_t n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9",
                               NULL, 0, info, ilen);
        if (n == 0u)
            continue;
        if (aprs_parse_frame(frame, n - 2u, &pkt)) {
            parsed++;
            aprs_format_packet(&pkt, line, sizeof(line));
            CHECK(strlen(line) < sizeof(line));
        }
    }
    CHECK(parsed > 3500);
}

/* ---- formatter --------------------------------------------------------- */

static void test_format(void)
{
    static const char *const digis[] = { "WIDE1-1", "WIDE2-2" };
    uint8_t frame[256];
    aprs_packet_t pkt;
    char line[512];
    size_t n;

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", digis, 2,
                    INFO("!4026.00N/00342.00W>Test beacon"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    aprs_format_packet(&pkt, line, sizeof(line));
    CHECK_STR(line,
              "EA4ABC-9>APRS,WIDE1-1,WIDE2-2: POS 40.43333N 3.70000W /> "
              "\"Test beacon\"");

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", NULL, 0,
                    INFO(":EA4DEF-1 :hello world{42"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    aprs_format_packet(&pkt, line, sizeof(line));
    CHECK_STR(line, "EA4ABC-9>APRS: MSG EA4DEF-1 \"hello world\" {42");

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", NULL, 0,
                    INFO(":EA4DEF-1 :ack12"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    aprs_format_packet(&pkt, line, sizeof(line));
    CHECK_STR(line, "EA4ABC-9>APRS: ACK EA4DEF-1 12");

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4WX-13", NULL, 0,
                    INFO("_10090556c220s004g005t077r000p000P000h50b09900wRSW"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    aprs_format_packet(&pkt, line, sizeof(line));
    CHECK_STR(line,
              "EA4WX-13>APRS: WX 10090556 wind=220/4kt gust=5kt temp=77F "
              "rain1h=0.00in rain24h=0.00in rainmid=0.00in hum=50% "
              "pres=990.0hPa");

    n = ax25_gen_ui(frame, sizeof(frame), "T2SP0W", "N1ZZN-9", NULL, 0,
                    INFO("`c_Vm6hk/`\"49}Jeff Mobile_%"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    aprs_format_packet(&pkt, line, sizeof(line));
    CHECK_STR(line,
              "N1ZZN-9>T2SP0W: MIC-E 42.50117N 71.12633W /k In Service "
              "crs=276 spd=12kt alt=112ft \"Jeff Mobile_%\"");

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4TLM-1", NULL, 0,
                    INFO("T#012,100,200,050,255,001,10101010"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    aprs_format_packet(&pkt, line, sizeof(line));
    CHECK_STR(line, "EA4TLM-1>APRS: TLM #12 100,200,50,255,1 bits=10101010");

    n = ax25_gen_ui(frame, sizeof(frame), "APRS", "EA4ABC-9", NULL, 0,
                    INFO("!4026.00N/00342.00W>"));
    CHECK(aprs_parse_frame(frame, n - 2u, &pkt));
    CHECK(aprs_format_position(line, sizeof(line), &pkt.pos) > 0u);
    CHECK_STR(line, "40.43333N 3.70000W />");

    /* tiny buffer: must truncate, never overrun */
    char tiny[16];
    aprs_format_packet(&pkt, tiny, sizeof(tiny));
    CHECK(strlen(tiny) == sizeof(tiny) - 1u);
    CHECK(aprs_format_packet(&pkt, tiny, 0) == 0u);
}

int main(void)
{
    printf("test_parse: aprs_rx %s\n", aprs_rx_version());

    test_fcs();
    test_deframer();
    test_position();
    test_mice();
    test_weather();
    test_messages();
    test_status_telemetry_other();
    test_bad_frames();
    test_robustness();
    test_format();

    printf("test_parse: %d checks, %d failures\n", g_checks, g_fails);
    return (g_fails == 0) ? 0 : 1;
}
