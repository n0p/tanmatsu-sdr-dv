// SPDX-License-Identifier: AGPL-3.0-only
// WFM stereo decoder front end: 19 kHz pilot recovery, 38 kHz subcarrier generation,
// L+R / L-R dematrix and 6:1 decimation to 48 kHz.
//
// The pilot is tracked with a quadrature PLL (type 2, so it settles with no static
// phase error).  That matters for channel separation: every degree of phase error in the
// recovered 38 kHz carrier leaks (1-cos phi) of the opposite channel, so a PLL that
// tracks the pilot's *current* phase - rather than a band-passed, delayed copy of it -
// keeps L and R aligned in time.  The L+R and L-R paths then go through the same FIR,
// which keeps their group delay identical.

#include <math.h>
#include <string.h>

#include "wr_internal.h"

#define PILOT_HZ 19000.0f
#define RDS_SUB_HZ 57000.0f  // 3x the pilot, EN 50067 1.1
#define AUDIO_LP_HZ 15000.0f
#define AUDIO_TAPS 96
#define AUDIO_ATTEN 60.0f

// Type 2 loop, critically damped, 25 Hz natural frequency.  Fast enough to lock in a
// few tens of milliseconds, narrow enough not to follow the audio that leaks through
// the quadrature filter.
#define PLL_FN_HZ 25.0f
#define PLL_ZETA 0.70710678f
#define PLL_MAX_HZ 400.0f

#define S16_SCALE 30000.0f

typedef struct {
    float c, s;       // NCO: cos/sin of the pilot phase
    float w0;         // nominal rad/sample
    float c0, s0;     // cos/sin of w0
    float integ;      // loop integrator, rad/s
    float amp;        // pilot amplitude, 0..1
    float err;        // smoothed |phase error|, rad
    int   lock;       // samples the pilot has been good for
    int   renorm;     // NCO renormalisation countdown
    bool  stereo;
    wr_biquad_t li[2], lq[2];
} wr_pilot_t;

static struct {
    bool      ready;
    int       rate;
    int       decim;
    wr_pilot_t pilot;
    wr_fir2_t audio;
    wr_rds_t  rds;
    bool      deemph;
    float     deemph_a;
    float     dl, dr;
    bool      force_mono;
    float     pilot_on, pilot_off;
    // Free running 57 kHz NCO, used while the pilot is not locked: a mono station still
    // carries RDS, and then the subcarrier is just "exactly 57 kHz" (EN 50067 1.1).
    float     r3c, r3s;    // current cos/sin of the RDS subcarrier
    float     r3c0, r3s0;  // cos/sin of one 57 kHz step
    int       r3n;         // samples since the last renormalisation
} g;

// ---- pilot PLL -----------------------------------------------------------------------------------

static void pilot_reset(wr_pilot_t *p, int rate) {
    float dt = 1.0f / (float)rate;
    memset(p, 0, sizeof *p);
    p->w0 = 2.0f * WR_PI_F * PILOT_HZ * dt;
    p->c0 = cosf(p->w0);
    p->s0 = sinf(p->w0);
    p->c  = 1.0f;
    p->s  = 0.0f;
    // 4th order Butterworth at 1.2 kHz on each arm: the audio around 15 kHz lands at
    // 4 kHz after mixing and has to be 40 dB down before the phase detector sees it.
    wr_biquad_lowpass(&p->li[0], 1200.0f, (float)rate, 0.5412f);
    wr_biquad_lowpass(&p->li[1], 1200.0f, (float)rate, 1.3066f);
    wr_biquad_lowpass(&p->lq[0], 1200.0f, (float)rate, 0.5412f);
    wr_biquad_lowpass(&p->lq[1], 1200.0f, (float)rate, 1.3066f);
}

// Advances the pilot PLL by one sample and returns the current-phase 2x and 3x carriers.
// cp/sp are cos/sin of the pilot itself, for the pilot canceller in wfm_rds_process.
static void pilot_step(wr_pilot_t *p, float x, int rate, float *c2, float *s2, float *c3, float *s3,
                       float *cp, float *sp) {
    const float dt = 1.0f / (float)rate;
    const float kp = 2.0f * PLL_ZETA * 2.0f * WR_PI_F * PLL_FN_HZ;
    const float ki = (2.0f * WR_PI_F * PLL_FN_HZ) * (2.0f * WR_PI_F * PLL_FN_HZ);

    float ci = p->c, si = p->s;

    // Quadrature mix at the *current* phase, then the two low passes.  A real low pass
    // has zero phase at DC, so a locked loop leaves no phase error on the pilot.
    float vi = x * ci;
    float vq = -x * si;
    vi = wr_biquad_run(&p->li[0], vi);
    vi = wr_biquad_run(&p->li[1], vi);
    vq = wr_biquad_run(&p->lq[0], vq);
    vq = wr_biquad_run(&p->lq[1], vq);

    float err = wr_atan2f(vq, vi);
    p->integ  = p->integ + ki * err * dt;
    float imax = 2.0f * WR_PI_F * PLL_MAX_HZ;
    if (p->integ > imax) p->integ = imax;
    if (p->integ < -imax) p->integ = -imax;

    float mag = 2.0f * sqrtf(vi * vi + vq * vq);
    p->amp += 0.0005f * (mag - p->amp);
    p->err += 0.0005f * (fabsf(err) - p->err);

    if (p->amp > g.pilot_on && p->err < 0.15f) {
        if (p->lock < 100000) p->lock++;
    } else if (p->lock > 0) {
        p->lock = (p->lock > 4) ? p->lock - 4 : 0;
    }
    p->stereo = p->lock > 20000 && !g.force_mono;

    // Carriers for this sample, before the NCO moves on.
    float cc = ci * ci;
    float ss = si * si;
    *cp = ci;                     // cos t
    *sp = si;                     // sin t
    *c2 = cc - ss;                // cos 2t
    *s2 = 2.0f * si * ci;         // sin 2t
    *c3 = ci * (4.0f * cc - 3.0f);  // cos 3t
    *s3 = si * (3.0f - 4.0f * ss);  // sin 3t

    // Second order loop: the integrator carries a constant frequency offset (crystal
    // error of the SDR against the transmitter) with no steady state phase error.
    float dw = (kp * err + p->integ) * dt;
    float cw = p->c0 - p->s0 * dw;
    float sw = p->s0 + p->c0 * dw;
    float nc = ci * cw - si * sw;
    float ns = si * cw + ci * sw;
    if (++p->renorm >= 1024) {
        p->renorm = 0;
        float k = 1.5f - 0.5f * (nc * nc + ns * ns);
        nc *= k;
        ns *= k;
    }
    p->c = nc;
    p->s = ns;
}

// ---- public API ----------------------------------------------------------------------------------

bool wfm_rds_init(int rate) {
    memset(&g, 0, sizeof g);
    if (rate < 192000 || rate % 24000 != 0 || rate % 48000 != 0) return false;
    g.rate  = rate;
    g.decim = rate / 48000;

    pilot_reset(&g.pilot, rate);
    wr_fir2_init(&g.audio, AUDIO_TAPS, g.decim, AUDIO_LP_HZ / (float)rate, AUDIO_ATTEN);
    wr_rds_init(&g.rds, rate);

    g.pilot_on  = 0.02f;
    g.pilot_off = 0.01f;
    g.deemph    = true;
    wfm_rds_set_deemphasis(true, 50.0f);
    g.r3c = 1.0f;
    g.r3s = 0.0f;
    g.r3c0 = cosf(2.0f * WR_PI_F * RDS_SUB_HZ / (float)rate);
    g.r3s0 = sinf(2.0f * WR_PI_F * RDS_SUB_HZ / (float)rate);
    g.r3n  = 0;
    g.ready = true;
    return true;
}

void wfm_rds_reset(void) {
    if (!g.ready) return;
    pilot_reset(&g.pilot, g.rate);
    wr_fir2_reset(&g.audio);
    wr_rds_reset(&g.rds);
    g.dl = g.dr = 0.0f;
    g.r3c = 1.0f;
    g.r3s = 0.0f;
    g.r3n = 0;
}

void wfm_rds_set_deemphasis(bool enable, float tau_us) {
    g.deemph = enable && tau_us > 0.0f;
    if (g.deemph) {
        // One pole at 1/(2 pi tau), matched to the 48 kHz output rate.
        g.deemph_a = 1.0f - expf(-1.0f / (tau_us * 1e-6f * 48000.0f));
    } else {
        g.deemph_a = 0.0f;
    }
}

void wfm_rds_set_force_mono(bool force) {
    g.force_mono = force;
}

void wfm_rds_set_pilot_threshold(float on_level, float off_level) {
    g.pilot_on  = on_level;
    g.pilot_off = off_level;
}

int wfm_rds_process(const float *mpx, int n, int16_t *left, int16_t *right, int max_out,
                    wfm_rds_info_t *info) {
    if (!g.ready || !mpx || n <= 0) return 0;
    int frames = 0;

    for (int i = 0; i < n; i++) {
        float c2, s2, c3, s3, cp, sp;
        pilot_step(&g.pilot, mpx[i], g.rate, &c2, &s2, &c3, &s3, &cp, &sp);

        // Cancel the pilot itself before the dematrix.  The PLL already knows its phase
        // and amplitude, so subtracting that estimate costs one multiply and takes the
        // 19 kHz tone out of both audio paths: the 15 kHz interpolator alone leaves it at
        // only -24 dB, which is inaudible but pollutes the difference channel.
        float xa = mpx[i] - g.pilot.amp * cp;

        // 57 kHz RDS subcarrier.  While the pilot is locked it is 3x the recovered pilot
        // phase (EN 50067 1.1), which keeps it exactly on frequency even when the SDR's
        // crystal is off.  A mono station has no pilot but still carries RDS, so fall back
        // to a free running NCO at exactly 57 kHz.
        if (g.pilot.lock > 0) {
            g.r3c = c3;
            g.r3s = s3;
        } else {
            float nc = g.r3c * g.r3c0 - g.r3s * g.r3s0;
            float ns = g.r3s * g.r3c0 + g.r3c * g.r3s0;
            if (++g.r3n >= 256) {  // keep the unit circle from drifting
                float m = 1.5f - 0.5f * (nc * nc + ns * ns);
                nc *= m;
                ns *= m;
                g.r3n = 0;
            }
            g.r3c = nc;
            g.r3s = ns;
            c3    = nc;
            s3    = ns;
        }
        wr_rds_feed(&g.rds, xa, c3, s3);

        // 38 kHz subcarrier: 2x the pilot phase.  Mixing the composite with it puts the
        // L-R sidebands at baseband; the L+R path needs no mixer.
        float so, dd;
        if (!wr_fir2_push(&g.audio, xa, xa * c2, &so, &dd)) continue;

        float d = 2.0f * dd;  // the mixer halves the amplitude; undo that
        float l, r;
        if (g.pilot.stereo) {
            l = so + d;
            r = so - d;
        } else {
            l = so;  // mono: L+R, same level as either channel in stereo
            r = so;
        }
        if (g.deemph) {
            g.dl += g.deemph_a * (l - g.dl);
            g.dr += g.deemph_a * (r - g.dr);
            l = g.dl;
            r = g.dr;
        }
        if (frames >= max_out) break;
        l = (l > 1.0f) ? 1.0f : (l < -1.0f ? -1.0f : l);
        r = (r > 1.0f) ? 1.0f : (r < -1.0f ? -1.0f : r);
        if (left) left[frames] = (int16_t)lrintf(l * S16_SCALE);
        if (right) right[frames] = (int16_t)lrintf(r * S16_SCALE);
        frames++;
    }

    if (info) {
        *info = g.rds.info;
        info->stereo   = g.pilot.stereo;
        info->pilot    = g.pilot.amp;
        info->rds_sync = g.rds.info.rds_sync;
    }
    return frames;
}

// Programme type names, EN 50067:1998 annex F (European table; the North American
// RBDS table in NRSC-4 differs from index 2 upwards).
static const char *const pty_names[32] = {
    "None",         "News",          "Current Affairs", "Information",   "Sport",
    "Education",    "Drama",         "Culture",         "Science",       "Varied",
    "Pop Music",    "Rock Music",    "Easy Listening",  "Light Classics", "Serious Classics",
    "Other Music",  "Weather",       "Finance",         "Children",      "Social Affairs",
    "Religion",     "Phone In",      "Travel",          "Leisure",       "Jazz Music",
    "Country Music", "National Music", "Oldies Music",  "Folk Music",    "Documentary",
    "Alarm Test",   "Alarm",
};

const char *wfm_rds_pty_name(unsigned pty) {
    return pty_names[pty & 31u];
}
