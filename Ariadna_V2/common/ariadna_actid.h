// =====================================================================
//  Ariadna V2 — actuator identification ("ACTID")
//
//  Question answered: "how does the TVC gimbal / the thrust clamp REALLY
//  move?" - dead time, top speed, acceleration, overshoot, bandwidth,
//  backlash - measured by a camera, not assumed.
//
//  The owner sticks quadrant targets (the black/white calibration disc) on
//  the moving parts, films them at 100 fps and runs the Master's "ACTID"
//  mode. The Master then drives ONE axis (TVC X, TVC Y or the clamp) through
//  the fixed program below, and shows on its RGB LED what it is doing at
//  every moment. The LED is what ties the video to the Master's clock: every
//  command change is an LED colour change in the same 5 ms tick, and every
//  one of them is printed on USB with its micros() time (KS / KE lines), so
//  the video analyser can fit  t_video = a + b * t_master  over hundreds of
//  edges and knows the exact command behind every frame.
//
//  THE PROGRAM, in "u" units: u = -1 .. +1 is the axis' full travel.
//    TVC  : u * amax nozzle degrees (default amax = DG_SERVO_MAX_DEG /
//           DG_TVC_RATIO = 5 deg nozzle = 10 deg servo, the flight range)
//    clamp: k = 0.55 + 0.45 u  (k = 0.10 closed .. 1.00 open, DG_CLAMP_*)
//
//    sync     LED off 1 s, 5 white flashes 100/100 ms           (start + end)
//    header   n magenta flashes 150/150 ms before group n, then blue 0.7 s
//    1 steps  for A in 0.05 0.1 0.2 0.4 0.6 0.8 1.0:
//               +A, 0, -A, 0                each held hold_ms (default 1 s)
//             reversals, for A in 0.2 0.4 0.6 0.8 1.0:  -A, +A, -A, 0
//    2 ramps  for rate in 1 2 4 10 20 40 100 u/s:
//               0 -> -1, hold 0.5 s, -1 -> +1, hold 0.5 s, +1 -> 0, hold 0.5 s
//    3 sine   A = 0.2 (small, linear), f = 0.5 1 2 3 5 7 10 14 20 Hz,
//             max(3 cycles, 3 s) each, whole cycles, 0.7 s pause after each
//    4 sine   the same with A = 0.8 (large: slew and current limits)
//    5 PRBS   random telegraph +-0.5, holds 20/40/80/160/320 ms, 20 s,
//             fixed seed (the same every run)
//
//  THE LED (what the camera sees; the code is also printed in every KE line)
//    off      sync gaps, header gaps            white    sync flashes
//    blue     command at the centre (u = 0)     magenta  group header flashes
//    green    command on the + side (hold +A, sine positive half-wave, PRBS +)
//    red      command on the - side (hold -A, sine negative half-wave, PRBS -)
//    yellow   ramping toward +                  cyan     ramping toward -
//
//  A sine's colour flips exactly at the command's zero crossings, so its
//  phase is visible directly. The whole run takes about 3 minutes per axis;
//  "mask" picks groups (bit 0 steps, 1 ramps, 2 small sine, 3 large sine,
//  4 PRBS) for a shorter one.
//
//  No Arduino dependency: test/actid_test.cpp compiles this file unchanged.
//  Floats only (RP2350 has a single-precision FPU).
// =====================================================================
#ifndef ARIADNA_ACTID_H
#define ARIADNA_ACTID_H

#include <stdint.h>
#include <string.h>
#include <math.h>

#define AID_MAX_SEG     512

enum {
    AID_LED_OFF = 0,
    AID_LED_WHITE,
    AID_LED_BLUE,
    AID_LED_GREEN,
    AID_LED_RED,
    AID_LED_YELLOW,
    AID_LED_CYAN,
    AID_LED_MAGENTA,
    AID_LED_N
};

enum {
    AID_SEG_HOLD = 0,     // jump to u1 and hold it, one LED colour
    AID_SEG_RAMP,         // u0 -> u1 at constant speed, one LED colour
    AID_SEG_SINE          // u0 + u1 sin(2 pi f t); green / red by half-wave
};

// groups (bit = 1 << (group - 1) in the mask); group 0 = sync / pauses
enum {
    AID_G_SYNC = 0,
    AID_G_STEPS,
    AID_G_RAMPS,
    AID_G_SINE_S,
    AID_G_SINE_L,
    AID_G_PRBS,
    AID_G_N
};
#define AID_MASK_ALL  0x1Fu

typedef struct {
    uint8_t  type;        // AID_SEG_*
    uint8_t  led;         // AID_LED_* (SINE: the colour of the first half-wave)
    uint8_t  group;       // AID_G_*
    uint8_t  _pad;
    float    u0, u1;      // HOLD: u1; RAMP: u0 -> u1; SINE: offset u0, amplitude u1
    float    f_hz;        // SINE only
    uint32_t dur_ms;
} aid_seg_t;

typedef struct {
    aid_seg_t seg[AID_MAX_SEG];
    uint16_t  n;
    uint32_t  total_ms;
} aid_plan_t;

static inline const char *aid_led_name(uint8_t led)
{
    static const char *const N[AID_LED_N] = { "off", "white", "blue", "green", "red",
                                              "yellow", "cyan", "magenta" };
    return led < AID_LED_N ? N[led] : "?";
}

static inline const char *aid_type_name(uint8_t t)
{
    return t == AID_SEG_HOLD ? "hold" : t == AID_SEG_RAMP ? "ramp" : t == AID_SEG_SINE ? "sine" : "?";
}

// ---------------------------------------------------------------------
//  Building the plan
// ---------------------------------------------------------------------
static inline bool aid_add(aid_plan_t *p, uint8_t type, uint8_t led, uint8_t group,
                           float u0, float u1, float f_hz, uint32_t dur_ms)
{
    if (p->n >= AID_MAX_SEG || dur_ms == 0) return false;
    aid_seg_t *s = &p->seg[p->n++];
    s->type = type; s->led = led; s->group = group; s->_pad = 0;
    s->u0 = u0; s->u1 = u1; s->f_hz = f_hz; s->dur_ms = dur_ms;
    p->total_ms += dur_ms;
    return true;
}

static inline bool aid_hold(aid_plan_t *p, uint8_t group, float u, uint8_t led, uint32_t ms)
{
    return aid_add(p, AID_SEG_HOLD, led, group, u, u, 0.0f, ms);
}

static inline uint8_t aid_side_led(float u)
{
    return u > 1e-6f ? AID_LED_GREEN : (u < -1e-6f ? AID_LED_RED : AID_LED_BLUE);
}

static inline bool aid_sync(aid_plan_t *p)
{
    bool ok = aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_OFF, 1000);
    for (int i = 0; i < 5; i++) {
        ok = aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_WHITE, 100) && ok;
        ok = aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_OFF, 100) && ok;
    }
    return aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_OFF, 900) && ok;
}

static inline bool aid_header(aid_plan_t *p, uint8_t group)
{
    bool ok = aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_OFF, 300);
    for (uint8_t i = 0; i < group; i++) {
        ok = aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_MAGENTA, 150) && ok;
        ok = aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_OFF, 150) && ok;
    }
    return aid_hold(p, AID_G_SYNC, 0.0f, AID_LED_BLUE, 700) && ok;
}

static inline uint32_t aid_xorshift(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return *s = x;
}

static const float AID_STEP_A[7]  = { 0.05f, 0.1f, 0.2f, 0.4f, 0.6f, 0.8f, 1.0f };
static const float AID_REV_A[5]   = { 0.2f, 0.4f, 0.6f, 0.8f, 1.0f };
static const float AID_RATE[7]    = { 1.0f, 2.0f, 4.0f, 10.0f, 20.0f, 40.0f, 100.0f };   // u/s
static const float AID_SINE_F[9]  = { 0.5f, 1.0f, 2.0f, 3.0f, 5.0f, 7.0f, 10.0f, 14.0f, 20.0f };
static const float AID_SINE_A_S   = 0.2f;
static const float AID_SINE_A_L   = 0.8f;
static const float AID_PRBS_A     = 0.5f;
static const uint32_t AID_PRBS_MS = 20000;
static const uint32_t AID_PRBS_HOLD[5] = { 20, 40, 80, 160, 320 };
static const uint32_t AID_PRBS_SEED   = 0x2545F491u;

/**
 * Build the program. mask: AID_MASK_ALL or a subset (bit g-1 = group g);
 * hold_ms: the step dwell (200..5000). Returns false on a bad argument or
 * an overflow of AID_MAX_SEG (cannot happen with the tables above).
 */
static inline bool aid_plan_build(aid_plan_t *p, uint8_t mask, uint32_t hold_ms)
{
    memset(p, 0, sizeof(*p));
    mask &= AID_MASK_ALL;
    if (!mask || hold_ms < 200 || hold_ms > 5000) return false;
    bool ok = aid_sync(p);

    if (mask & (1u << (AID_G_STEPS - 1))) {
        ok = aid_header(p, AID_G_STEPS) && ok;
        for (unsigned i = 0; i < 7; i++) {
            const float a = AID_STEP_A[i];
            ok = aid_hold(p, AID_G_STEPS,  a, AID_LED_GREEN, hold_ms) && ok;
            ok = aid_hold(p, AID_G_STEPS, 0.0f, AID_LED_BLUE, hold_ms) && ok;
            ok = aid_hold(p, AID_G_STEPS, -a, AID_LED_RED,   hold_ms) && ok;
            ok = aid_hold(p, AID_G_STEPS, 0.0f, AID_LED_BLUE, hold_ms) && ok;
        }
        for (unsigned i = 0; i < 5; i++) {
            const float a = AID_REV_A[i];
            ok = aid_hold(p, AID_G_STEPS, -a, AID_LED_RED,   hold_ms) && ok;
            ok = aid_hold(p, AID_G_STEPS,  a, AID_LED_GREEN, hold_ms) && ok;
            ok = aid_hold(p, AID_G_STEPS, -a, AID_LED_RED,   hold_ms) && ok;
            ok = aid_hold(p, AID_G_STEPS, 0.0f, AID_LED_BLUE, hold_ms) && ok;
        }
    }
    if (mask & (1u << (AID_G_RAMPS - 1))) {
        ok = aid_header(p, AID_G_RAMPS) && ok;
        for (unsigned i = 0; i < 7; i++) {
            const uint32_t t1 = (uint32_t)(1000.0f / AID_RATE[i] + 0.5f);
            ok = aid_add(p, AID_SEG_RAMP, AID_LED_CYAN,   AID_G_RAMPS,  0.0f, -1.0f, 0.0f, t1) && ok;
            ok = aid_hold(p, AID_G_RAMPS, -1.0f, AID_LED_RED, 500) && ok;
            ok = aid_add(p, AID_SEG_RAMP, AID_LED_YELLOW, AID_G_RAMPS, -1.0f,  1.0f, 0.0f, 2 * t1) && ok;
            ok = aid_hold(p, AID_G_RAMPS,  1.0f, AID_LED_GREEN, 500) && ok;
            ok = aid_add(p, AID_SEG_RAMP, AID_LED_CYAN,   AID_G_RAMPS,  1.0f,  0.0f, 0.0f, t1) && ok;
            ok = aid_hold(p, AID_G_RAMPS,  0.0f, AID_LED_BLUE, 500) && ok;
        }
    }
    for (uint8_t g = AID_G_SINE_S; g <= AID_G_SINE_L; g++) {
        if (!(mask & (1u << (g - 1)))) continue;
        ok = aid_header(p, g) && ok;
        const float a = g == AID_G_SINE_S ? AID_SINE_A_S : AID_SINE_A_L;
        for (unsigned i = 0; i < 9; i++) {
            const float f = AID_SINE_F[i];
            uint32_t cyc = (uint32_t)ceilf(3.0f * f - 1e-3f);
            if (cyc < 3) cyc = 3;
            const uint32_t ms = (uint32_t)((float)cyc * 1000.0f / f + 0.5f);
            ok = aid_add(p, AID_SEG_SINE, AID_LED_GREEN, g, 0.0f, a, f, ms) && ok;
            ok = aid_hold(p, g, 0.0f, AID_LED_BLUE, 700) && ok;
        }
    }
    if (mask & (1u << (AID_G_PRBS - 1))) {
        ok = aid_header(p, AID_G_PRBS) && ok;
        uint32_t s = AID_PRBS_SEED, t = 0;
        float sign = 1.0f;
        while (t < AID_PRBS_MS) {
            const uint32_t ms = AID_PRBS_HOLD[aid_xorshift(&s) % 5u];
            ok = aid_hold(p, AID_G_PRBS, sign * AID_PRBS_A, sign > 0.0f ? AID_LED_GREEN : AID_LED_RED, ms) && ok;
            sign = -sign;
            t += ms;
        }
        ok = aid_hold(p, AID_G_PRBS, 0.0f, AID_LED_BLUE, 1000) && ok;
    }
    ok = aid_sync(p) && ok;
    return ok;
}

// ---------------------------------------------------------------------
//  Evaluating it
// ---------------------------------------------------------------------
/** The command of segment s, t_s seconds after its (nominal) start. */
static inline float aid_seg_u(const aid_seg_t *s, float t_s)
{
    const float d = (float)s->dur_ms * 1e-3f;
    if (t_s < 0.0f) t_s = 0.0f;
    if (t_s > d)    t_s = d;
    switch (s->type) {
    case AID_SEG_RAMP: return s->u0 + (s->u1 - s->u0) * (d > 0.0f ? t_s / d : 1.0f);
    case AID_SEG_SINE: return s->u0 + s->u1 * sinf(6.28318531f * s->f_hz * t_s);
    default:           return s->u1;
    }
}

/** The LED colour of segment s at t_s. A sine: green / red by half-wave. */
static inline uint8_t aid_seg_led(const aid_seg_t *s, float t_s)
{
    if (s->type != AID_SEG_SINE) return s->led;
    if (t_s < 0.0f) t_s = 0.0f;
    const uint32_t half = (uint32_t)(2.0f * s->f_hz * t_s);
    return (half & 1u) ? AID_LED_RED : AID_LED_GREEN;
}

// The runner. Segment boundaries follow the NOMINAL schedule (start + sum of
// durations), so a late tick never stretches the program; the command of a
// tick is the segment's value at that tick's time.
typedef struct {
    const aid_plan_t *p;
    uint16_t i;              // current segment
    uint8_t  led;            // colour shown now
    uint8_t  active;
    uint32_t t0_us;          // nominal start of the whole program
    uint32_t seg_t0_us;      // nominal start of segment i
    float    u;              // command now
} aid_run_t;

enum { AID_EV_SEG = 1, AID_EV_LED = 2, AID_EV_DONE = 4 };

static inline void aid_run_start(aid_run_t *r, const aid_plan_t *p, uint32_t now_us)
{
    r->p = p; r->i = 0; r->active = p->n ? 1 : 0;
    r->t0_us = r->seg_t0_us = now_us;
    r->led = 0xFF;            // forces an LED event on the first tick
    r->u = 0.0f;
}

/** One tick. Returns AID_EV_* bits: new segment, LED changed, program done. */
static inline uint8_t aid_run_tick(aid_run_t *r, uint32_t now_us)
{
    if (!r->active) return 0;
    uint8_t ev = (r->led == 0xFF) ? AID_EV_SEG : 0;
    while ((uint32_t)(now_us - r->seg_t0_us) >= r->p->seg[r->i].dur_ms * 1000u) {
        r->seg_t0_us += r->p->seg[r->i].dur_ms * 1000u;
        if (++r->i >= r->p->n) {
            r->active = 0;
            r->i = (uint16_t)(r->p->n - 1);
            r->u = 0.0f;
            return (uint8_t)(ev | AID_EV_DONE);
        }
        ev |= AID_EV_SEG;
    }
    const aid_seg_t *s = &r->p->seg[r->i];
    const float t = (float)(uint32_t)(now_us - r->seg_t0_us) * 1e-6f;
    r->u = aid_seg_u(s, t);
    const uint8_t led = aid_seg_led(s, t);
    if (led != r->led) { r->led = led; ev |= AID_EV_LED; }
    return ev;
}

#endif  // ARIADNA_ACTID_H
