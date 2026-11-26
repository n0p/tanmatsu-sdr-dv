// SPDX-License-Identifier: AGPL-3.0-only
// RDS (Radio Data System, EN 50067:1998 / IEC 62106) receiver.
//
// Chain: 57 kHz DSB-SC subcarrier -> complex mixer driven by 3x the recovered pilot ->
// 2.4 kHz low pass and 12:1 decimation to 24 kHz -> carrier recovery on the squared
// baseband (BPSK, so squaring removes the data and leaves 2*phi) -> biphase matched
// filter with a symbol timing loop -> differential decode -> block synchronisation on
// the 26-bit blocks with their offset words -> group assembly.
//
// References:
//   EN 50067:1998 (published in the US as NRSC-4), sections 1.5 (data rate), 1.6
//   (differential coding), 1.7 (biphase spectrum shaping), 2.3 and annex A (offset
//   words), annex B (error protection), annex G (MJD conversion), 3.1.5 (group
//   formats), 3.2.1.6 (alternative frequencies).

#include <math.h>
#include <string.h>

#include "wr_internal.h"


// Offset words, EN 50067 annex A table A.1.  A block is intact when the CRC-10
// syndrome of the 26 bits equals the offset word that belongs at that position.
#define RDS_OFF_A  0x0FCu
#define RDS_OFF_B  0x198u
#define RDS_OFF_C  0x168u
#define RDS_OFF_CP 0x350u
#define RDS_OFF_D  0x1B4u

#define RDS_POLY 0x5B9u  // x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1

#define RDS_BIT_HZ 1187.5f
// The biphase impulse rate: two impulses per data bit, EN 50067 1.7.
#define RDS_IMP_HZ 2375.0f
// Samples between two impulse instants at WR_RDS_RATE (half a data bit).
#define RDS_HALF_STEP ((float)WR_RDS_RATE / RDS_IMP_HZ)
// Samples per data bit.
#define RDS_BIT_STEP ((float)WR_RDS_RATE / RDS_BIT_HZ)

// Bits discarded before the timing acquisition starts.  The carrier loop needs a few
// thousand samples to pull in; probing the eye before that just picks a random phase.
#define ACQ_SKIP 2400
// Number of bits spent probing the eight candidate timing phases at start up.
#define ACQ_BITS 24

// Bit timing loop gains, per data bit (1187.5 per second).
#define TIMING_KP 0.020f
#define TIMING_KI 0.0002f
// Carrier recovery on the squared signal, per 24 kHz sample.
#define CARRIER_KP 0.0030f
#define CARRIER_KI 0.000010f

// Blocks without a valid CRC before the block clock is considered lost.
#define MAX_BAD_BLOCKS 6

static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

uint16_t wr_rds_syndrome(uint32_t block26) {
    uint32_t v = block26 & 0x3FFFFFFu;
    for (int i = 25; i >= 10; i--) {
        if (v & (1u << i)) v ^= (uint32_t)RDS_POLY << (i - 10);
    }
    return (uint16_t)(v & 0x3FFu);
}

// Print a character that came off the air as something displayable: control codes and
// the upper half of the Latin-1 range become spaces (the app renders ASCII only).
static char rds_char(unsigned c) {
    return (c >= 0x20u && c < 0x7Fu) ? (char)c : ' ';
}

// ---- alternative frequencies ---------------------------------------------------------------------

// EN 50067 3.2.1.6.1: 1..204 are 87.6 + 0.1*(code-1) MHz, 205 filler, 224..249 "n AFs
// follow", 250 "an LF/MF frequency follows" (one more code).
static void rds_af_publish(wr_rds_t *r) {
    if (!r->af_open) return;
    r->af_open            = false;
    r->info.af_count      = r->af_count;
    r->info.af_valid      = true;
    for (int i = 0; i < r->af_count; i++) r->info.af_mhz10[i] = r->af_list[i];
}

static void rds_af_code(wr_rds_t *r, unsigned code) {
    if (code >= 224 && code <= 249) {  // start of a method A list
        rds_af_publish(r);
        r->af_open    = true;
        r->af_want    = (uint8_t)(code - 224u);
        r->af_count   = 0;
        r->lfmf_skip  = false;
        if (r->af_want == 0) rds_af_publish(r);
        return;
    }
    if (code >= 1 && code <= 204) {
        if (!r->af_open) return;
        if (r->lfmf_skip) {  // the LF/MF frequency itself: not a VHF code
            r->lfmf_skip = false;
            return;
        }
        uint16_t f = (uint16_t)(876 + (int)(code - 1));
        for (int i = 0; i < r->af_count; i++) {
            if (r->af_list[i] == f) return;
        }
        if (r->af_count < r->af_want && r->af_count < WFM_RDS_AF_MAX) r->af_list[r->af_count++] = f;
        if (r->af_count >= r->af_want) rds_af_publish(r);
        return;
    }
    if (code == 250) {
        r->lfmf_skip = true;
        return;
    }
    // 0, 205 filler, 206..223 and 251..255: nothing to do
}

// ---- text assembly -------------------------------------------------------------------------------

static void rds_ps_chars(wr_rds_t *r, int seg, uint16_t d) {
    r->ps[seg * 2 + 0] = rds_char(d >> 8);
    r->ps[seg * 2 + 1] = rds_char(d & 0xFFu);
    r->ps_mask |= (uint8_t)(3u << (seg * 2));
    if (r->ps_mask != 0xFFu) return;
    r->ps[WFM_RDS_PS_LEN] = '\0';
    if (!r->info.ps_valid || memcmp(r->info.ps, r->ps, WFM_RDS_PS_LEN) != 0) {
        memcpy(r->info.ps, r->ps, sizeof r->info.ps);
        r->info.ps_valid = true;
    }
    r->ps_mask = 0;  // reassemble so that a changed name is picked up
}

static void rds_rt_clear(wr_rds_t *r) {
    memset(r->rt, ' ', sizeof r->rt);
    r->rt_mask = 0;
    r->rt_term = -1;
}

// One or two characters of radio text at a character position.  A 0x0D marks the end of
// the message (EN 50067 3.1.5.3).
static void rds_rt_put(wr_rds_t *r, int idx, unsigned c0, unsigned c1, bool two) {
    for (int k = 0; k < (two ? 2 : 1); k++) {
        unsigned c = k == 0 ? c0 : c1;
        if (idx + k >= WFM_RDS_RT_LEN) return;
        if (c == 0x0Du) {
            r->rt[idx + k] = ' ';
            if (r->rt_term < 0) r->rt_term = idx + k;
        } else {
            r->rt[idx + k] = rds_char(c);
        }
        r->rt_mask |= (uint64_t)1 << (idx + k);
    }
}

static void rds_rt_publish(wr_rds_t *r) {
    int len = WFM_RDS_RT_LEN;
    if (r->rt_term >= 0) len = r->rt_term;
    if (len > 0) {
        uint64_t need = (len >= 64) ? ~(uint64_t)0 : (((uint64_t)1 << len) - 1u);
        if ((r->rt_mask & need) != need) return;
    }
    bool same = r->info.rt_valid && (int)strlen(r->info.rt) == len &&
                memcmp(r->info.rt, r->rt, (size_t)len) == 0;
    if (same) return;
    memcpy(r->info.rt, r->rt, (size_t)len);
    r->info.rt[len]  = '\0';
    r->info.rt_valid = true;
}

// ---- clock time ----------------------------------------------------------------------------------

// EN 50067 annex G: MJD to calendar date.
static void rds_mjd_to_ymd(int mjd, int *year, int *month, int *day) {
    int y1 = (int)(((float)mjd - 15078.2f) / 365.25f);
    int y2 = (int)((float)y1 * 365.25f);
    int m1 = (int)(((float)mjd - 14956.1f - (float)y2) / 30.6001f);
    int d  = mjd - 14956 - y2 - (int)((float)m1 * 30.6001f);
    int k  = (m1 == 14 || m1 == 15) ? 1 : 0;
    *year  = 1900 + y1 + k;
    *month = m1 - 1 - 12 * k;
    *day   = d;
}

static void rds_ct(wr_rds_t *r, uint16_t b, uint16_t c, uint16_t d) {
    int mjd    = (int)(((unsigned)b & 0x1Fu) << 12) | (int)(c >> 4);
    int hour   = (int)(((unsigned)c & 0x0Fu) << 1) | (int)(d >> 15);
    int minute = (int)((d >> 9) & 0x3Fu);
    int sign   = (int)((d >> 8) & 1u);
    int off    = (int)(d & 0x1Fu);
    if (mjd < 15079 || hour > 23 || minute > 59) {  // all-zero CT means "no clock"
        r->info.ct_valid = false;
        return;
    }
    int y, mo, da;
    rds_mjd_to_ymd(mjd, &y, &mo, &da);
    if (mo < 1 || mo > 12 || da < 1 || da > 31) {
        r->info.ct_valid = false;
        return;
    }
    r->info.ct_year   = (uint16_t)y;
    r->info.ct_month  = (uint8_t)mo;
    r->info.ct_day    = (uint8_t)da;
    r->info.ct_hour   = (uint8_t)hour;
    r->info.ct_minute = (uint8_t)minute;
    r->info.ct_offset = (int16_t)((sign ? -1 : 1) * off * 30);
    r->info.ct_valid  = true;
}

// ---- group assembly ------------------------------------------------------------------------------

static void rds_new_pi(wr_rds_t *r, uint16_t pi) {
    if (r->info.pi_valid && r->info.pi == pi) return;
    r->info.pi         = pi;
    r->info.pi_valid   = true;
    r->info.ps_valid   = false;
    r->info.rt_valid   = false;
    r->ps_mask         = 0;
    memset(r->ps, ' ', WFM_RDS_PS_LEN);
    r->ps[WFM_RDS_PS_LEN] = '\0';
    rds_rt_clear(r);
    r->rt_ab_seen = false;
    r->af_open    = false;
    r->af_count   = 0;
    r->info.af_valid = false;
}

static void rds_group(wr_rds_t *r, const uint16_t *g) {
    const int type = (g[1] >> 12) & 0xF;
    const int ver  = (g[1] >> 11) & 0x1;
    const int pty  = (g[1] >> 5) & 0x1F;

    rds_new_pi(r, g[0]);
    r->info.pty = (uint8_t)pty;
    r->info.tp  = (g[1] >> 10) & 0x1;
    r->info.ta  = false;

    switch (type) {
        case 0: {  // basic tuning and switching information
            const int seg = g[1] & 0x3;
            r->info.ta    = (g[1] >> 4) & 0x1;
            r->info.music = (g[1] >> 3) & 0x1;
            if (ver == 0) {
                rds_af_code(r, (unsigned)(g[2] >> 8));
                rds_af_code(r, (unsigned)(g[2] & 0xFFu));
            } else if (g[2] != g[0]) {
                return;  // block C of a 0B group repeats the PI; a mismatch means a bad block
            }
            rds_ps_chars(r, seg, g[3]);
            break;
        }
        case 2: {  // radio text
            const int seg  = g[1] & 0xF;
            const int ab   = (g[1] >> 4) & 0x1;
            if (!r->rt_ab_seen || ab != (int)r->rt_ab) {
                r->rt_ab      = ab != 0;
                r->rt_ab_seen = true;
                rds_rt_clear(r);
            }
            if (ver == 0) {
                rds_rt_put(r, seg * 4 + 0, (unsigned)(g[2] >> 8), (unsigned)(g[2] & 0xFFu), 2);
                rds_rt_put(r, seg * 4 + 2, (unsigned)(g[3] >> 8), (unsigned)(g[3] & 0xFFu), 2);
            } else {
                rds_rt_put(r, seg * 2 + 0, (unsigned)(g[3] >> 8), (unsigned)(g[3] & 0xFFu), 2);
            }
            rds_rt_publish(r);
            break;
        }
        case 4:
            if (ver == 0) rds_ct(r, g[1], g[2], g[3]);  // clock time and date
            break;
        case 14: {  // enhanced other networks: AFs (and PS) of a different programme
            if (ver != 0) break;
            const int variant = g[1] & 0x0F;  // bit 4 is TP(ON), bits 3..0 the variant
            unsigned c0 = (unsigned)(g[2] >> 8);
            unsigned c1 = (unsigned)(g[2] & 0xFFu);
            r->info.af_other_pi    = g[3];
            r->info.af_other_valid = true;
            r->info.af_other_mhz10[0] = 0;
            r->info.af_other_mhz10[1] = 0;
            if (variant == 4) {  // AF method A: two AF codes of the other network
                r->info.af_other_mhz10[0] =
                    (c0 >= 1 && c0 <= 204) ? (uint16_t)(876 + (int)(c0 - 1)) : 0;
                r->info.af_other_mhz10[1] =
                    (c1 >= 1 && c1 <= 204) ? (uint16_t)(876 + (int)(c1 - 1)) : 0;
            } else if (variant >= 5 && variant <= 8) {  // mapped frequency pairs
                r->info.af_other_mhz10[0] =
                    (c1 >= 1 && c1 <= 204) ? (uint16_t)(876 + (int)(c1 - 1)) : 0;
            } else {
                r->info.af_other_valid = false;
            }
            break;
        }
        default:
            break;
    }
}

// ---- block synchronisation -----------------------------------------------------------------------

static void rds_block_bad(wr_rds_t *r) {
    r->mask &= (uint8_t)~(1u << r->pos);
    r->win_bad++;
    r->win_total++;
    r->info.blocks_bad++;
    if (++r->bad >= MAX_BAD_BLOCKS) {
        r->state = 0;  // block clock lost, hunt for offset word A again
        r->bad   = 0;
        r->mask  = 0;
        r->info.rds_sync = false;
    }
}

static void rds_block_ok(wr_rds_t *r) {
    r->grp[r->pos] = (uint16_t)((r->shreg >> 10) & 0xFFFFu);
    r->mask |= (uint8_t)(1u << r->pos);
    r->bad = 0;
    r->win_total++;
    r->info.blocks_ok++;
}

static void rds_bit(wr_rds_t *r, int bit) {
    r->shreg = ((r->shreg << 1) | (uint32_t)(bit & 1)) & 0x3FFFFFFu;

    switch (r->state) {
        case 0:  // search: A anywhere
            if (wr_rds_syndrome(r->shreg) == RDS_OFF_A) {
                r->grp[0] = (uint16_t)((r->shreg >> 10) & 0xFFFFu);
                r->state  = 1;
                r->cnt    = 0;
            }
            break;
        case 1:  // confirm with B exactly 26 bits later
            if (++r->cnt < 26) break;
            r->cnt = 0;
            if (wr_rds_syndrome(r->shreg) == RDS_OFF_B) {
                r->state = 2;
                r->pos   = 2;
                r->bad   = 0;
                r->mask  = 0x3;  // A and B are in hand
                r->grp[1] = (uint16_t)((r->shreg >> 10) & 0xFFFFu);
                r->win_total += 2;
                r->info.blocks_ok += 2;
                r->info.rds_sync = true;
            } else {
                r->state = 0;
            }
            break;
        default:  // locked: every 26 bits one block, in A B C D order
            if (++r->cnt < 26) break;
            r->cnt = 0;
            {
                uint16_t want;
                switch (r->pos) {
                    case 0:  want = RDS_OFF_A; break;
                    case 1:  want = RDS_OFF_B; break;
                    case 2:  want = r->ver_b ? RDS_OFF_CP : RDS_OFF_C; break;
                    default: want = RDS_OFF_D; break;
                }
                if (wr_rds_syndrome(r->shreg) == want) {
                    rds_block_ok(r);
                    if (r->pos == 1) r->ver_b = ((r->grp[1] >> 11) & 0x1) != 0;
                } else {
                    rds_block_bad(r);
                    if (r->state != 2) break;  // resynchronising, drop the rest of the group
                }
                if (r->pos == 3) {
                    if (r->mask == 0xFu) rds_group(r, r->grp);
                    r->mask = 0;
                    r->pos  = 0;
                } else {
                    r->pos++;
                }
            }
            break;
    }

    if (r->win_total >= 100) {
        int pct = (r->win_bad * 100) / r->win_total;
        r->info.bler = (uint8_t)pct;
        r->win_bad   = 0;
        r->win_total = 0;
    }
}

// ---- bit recovery --------------------------------------------------------------------------------

// Interpolated matched filter output at an arbitrary sample position.  The signal is band
// limited to 2375 Hz at a 24 kHz rate, so linear interpolation between the two neighbours
// is exact to better than 0.2 %.
static float rds_at(const wr_rds_t *r, float t) {
    int   i  = (int)floorf(t);
    float fr = t - (float)i;
    float a  = r->ring[(unsigned)i & 31u];
    float b  = r->ring[(unsigned)(i + 1) & 31u];
    return a + fr * (b - a);
}

// Biphase correlator at bit position t.  EN 50067 1.7 shapes the *biphase* symbol, so a
// data bit is two impulses of opposite sign one half bit apart: y(t) - y(t + Td/2) is the
// matched filter for it and its sign is the transmitted symbol.
static float rds_corr(const wr_rds_t *r, float t) {
    return rds_at(r, t) - rds_at(r, t + RDS_HALF_STEP);
}

// One bit instant, with Mueller and Mueller timing recovery.
//
// The biphase stream has an essentially constant envelope, so an early-late gate on |y|
// has no timing information at all; the data lives in the phase of the 2375 Hz line.  The
// correlator output m, on the other hand, has a proper eye (it peaks at ~2A and falls to
// a quarter of that a third of a bit away), so M&M applies: for a[k] = sign(m[k]) the
// error a[k-1]*m[k] - a[k]*m[k-1] is zero at the peak and monotone through it.
static void rds_bit_instant(wr_rds_t *r, float t) {
    float m = rds_corr(r, t);
    int   a = m >= 0.0f;
    float e = (float)r->mm_a * m - (float)a * r->mm_m;
    float nrm = 2.0f * r->mag * r->mag;
    e = clampf(nrm > 1e-12f ? e / nrm : 0.0f, -1.0f, 1.0f);

    // e > 0 means the instant was late, so shorten the next interval.
    r->tint = clampf(r->tint + TIMING_KI * e, -0.02f, 0.02f);
    r->step = clampf(RDS_BIT_STEP * (1.0f - TIMING_KP * e + r->tint), 0.9f * RDS_BIT_STEP,
                     1.1f * RDS_BIT_STEP);
    r->mag += 0.05f * (fabsf(m) - r->mag);
    r->mm_m = m;
    r->mm_a = a;

    int data = a ^ r->prev_bit;  // differential decode, EN 50067 1.6
    r->prev_bit = a;
    rds_bit(r, data);
}

// One complex baseband sample at 24 kHz, already mixed and decimated.
static void rds_baseband(wr_rds_t *r, float re, float im) {
    // Carrier recovery.  For BPSK z^2 = A^2 e^(j2phi) whatever the data, so the squared
    // signal carries a clean line at twice the phase; a second order loop on it tolerates
    // the +-90 degrees that EN 50067 1.2 allows between the RDS and the pilot harmonics,
    // and a station whose RDS is not locked to a (missing) pilot.
    //
    // The error has to be measured on the *corrected* sample: squaring the incoming one
    // and taking half its angle gives the absolute phase, and integrating an absolute
    // phase makes the loop rotate for ever instead of locking.
    float zr = re * r->cp + im * r->sp;
    float zi = im * r->cp - re * r->sp;
    float sre = zr * zr - zi * zi;
    float sim = 2.0f * zr * zi;
    sre = wr_biquad_run(&r->sq_i[0], sre);
    sre = wr_biquad_run(&r->sq_i[1], sre);
    sim = wr_biquad_run(&r->sq_q[0], sim);
    sim = wr_biquad_run(&r->sq_q[1], sim);
    float err = 0.5f * wr_atan2f(sim, sre);
    r->cint   = clampf(r->cint + CARRIER_KI * err, -0.0004f, 0.0004f);
    r->cw     = CARRIER_KP * err + r->cint;
    // rotate the correction phasor by cw (small angle: exact to second order)
    float nc = r->cp - r->sp * r->cw;
    float ns = r->sp + r->cp * r->cw;
    float corr = 1.5f - 0.5f * (nc * nc + ns * ns);
    r->cp = nc * corr;
    r->sp = ns * corr;

    float y = zr;

    // Push into the interpolation ring and run the bit clock.  The clock cannot start
    // until there is a half bit of history on both sides of the instant.
    r->ring[r->nsmp & 31u] = y;
    if (!r->locked) {
        // Acquisition: probe |correlator| at eight phases spread over one bit period,
        // once per bit, and keep the sum for each.  After ACQ_BITS bits the largest sum
        // marks the phase nearest the eye centre.  The eye is broad (+-6 samples of a
        // 20.2 sample bit still decode), so eight phases are plenty.
        if (r->nsmp >= ACQ_SKIP && r->next_t < (float)ACQ_SKIP) {
            r->next_t = (float)ACQ_SKIP;  // start probing once the carrier is settled
        }
        // The probe spans 17.7 samples plus the half bit correlator, so the clock has to
        // trail the write pointer by nearly the whole ring.
        if (r->nsmp >= 32u && r->next_t + 30.0f <= (float)r->nsmp) {
            int j;
            for (j = 0; j < 8; j++) {
                float t = r->next_t + (float)j * (RDS_BIT_STEP * 0.125f);
                r->acq[j] += fabsf(rds_corr(r, t));
            }
            if (++r->acq_n >= ACQ_BITS) {
                int best = 0;
                for (j = 1; j < 8; j++) {
                    if (r->acq[j] > r->acq[best]) best = j;
                }
                r->mag    = r->acq[best] / (float)ACQ_BITS;
                r->next_t = r->next_t + (float)best * (RDS_BIT_STEP * 0.125f) + RDS_BIT_STEP;
                while (r->next_t <= (float)r->nsmp) r->next_t += RDS_BIT_STEP;
                r->step   = RDS_BIT_STEP;
                r->mm_m   = 0.0f;
                r->mm_a   = 0;
                r->locked = true;
            } else {
                r->next_t += RDS_BIT_STEP;
            }
        }
    } else {
        // The correlator reads half a bit ahead of the instant, so the clock must stay
        // far enough behind the write pointer that those samples have been written.
        while (r->next_t + 16.0f <= (float)r->nsmp) {
            rds_bit_instant(r, r->next_t);
            r->next_t += r->step;
        }
    }
    r->nsmp++;
}

void wr_rds_feed(wr_rds_t *r, float x, float c3, float s3) {
    float i = x * c3;
    float q = -x * s3;
    float oi, oq;
    if (wr_fir2_push(&r->fir1, i, q, &oi, &oq)) {
        if (wr_fir2_push(&r->fir2, oi, oq, &oi, &oq)) rds_baseband(r, oi, oq);
    }
}

// ---- setup ---------------------------------------------------------------------------------------

void wr_rds_reset(wr_rds_t *r) {
    wr_fir2_reset(&r->fir1);
    wr_fir2_reset(&r->fir2);
    r->shreg = 0;
    r->state = 0;
    r->cnt   = 0;
    r->pos   = 0;
    r->mask  = 0;
    r->bad   = 0;
    r->ver_b = false;
    memset(r->grp, 0, sizeof r->grp);

    memset(r->ring, 0, sizeof r->ring);
    r->nsmp     = 0;
    r->next_t   = 1.0f;  // first probe as soon as the ring holds 32 samples
    r->step     = RDS_BIT_STEP;
    r->locked   = false;
    memset(r->acq, 0, sizeof r->acq);
    r->acq_n    = 0;
    r->mm_m     = 0.0f;
    r->mm_a     = 0;
    r->prev_bit = 0;
    r->mag      = 0.0f;
    r->tint     = 0.0f;

    r->cp = 1.0f;
    r->sp = 0.0f;
    r->cw = 0.0f;
    r->cint = 0.0f;
    for (int i = 0; i < 2; i++) {
        wr_biquad_reset(&r->sq_i[i]);
        wr_biquad_reset(&r->sq_q[i]);
    }

    memset(r->ps, ' ', WFM_RDS_PS_LEN);
    r->ps[WFM_RDS_PS_LEN] = '\0';
    r->ps_mask = 0;
    rds_rt_clear(r);
    r->rt_ab      = false;
    r->rt_ab_seen = false;
    r->af_count   = 0;
    r->af_want    = 0;
    r->af_open    = false;
    r->lfmf_skip  = false;

    r->win_total = 0;
    r->win_bad   = 0;

    memset(&r->info, 0, sizeof r->info);
    memset(r->info.ps, ' ', WFM_RDS_PS_LEN);
    r->info.ps[WFM_RDS_PS_LEN] = '\0';
}

void wr_rds_init(wr_rds_t *r, int input_rate) {
    memset(r, 0, sizeof *r);
    int decim = input_rate / WR_RDS_MF_RATE;  // 288 kHz -> 48 kHz
    // First stage: enough of a low pass that what folds into the RDS band at 48 kHz is
    // already gone.  With 32 taps at 288 kHz the transition is about +-16 kHz, so a
    // 20 kHz corner passes the 2.4 kHz band flat and stops everything from 36 kHz up.
    wr_fir2_init(&r->fir1, 32, decim, 20000.0f / (float)input_rate, 60.0f);
    // Second stage: the EN 50067 1.7 matched filter, which also does the last 2:1
    // decimation to WR_RDS_RATE.  +-4 bit periods is 161 taps at 48 kHz.
    wr_fir2_init_mf(&r->fir2, 161, WR_RDS_MF_RATE / WR_RDS_RATE, (float)WR_RDS_MF_RATE,
                    RDS_BIT_HZ, 60.0f);
    // The squared baseband carries a pulse train at the impulse rate; 500 Hz keeps the
    // carrier and removes the modulation.
    wr_biquad_lowpass(&r->sq_i[0], 500.0f, (float)WR_RDS_RATE, 0.5412f);
    wr_biquad_lowpass(&r->sq_i[1], 500.0f, (float)WR_RDS_RATE, 1.3066f);
    wr_biquad_lowpass(&r->sq_q[0], 500.0f, (float)WR_RDS_RATE, 0.5412f);
    wr_biquad_lowpass(&r->sq_q[1], 500.0f, (float)WR_RDS_RATE, 1.3066f);
    wr_rds_reset(r);
}
