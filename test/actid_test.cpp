// =====================================================================
//  Ariadna V2 — actuator identification program (ACTID)
//
//  ../Ariadna_V2/common/ariadna_actid.h compiles UNCHANGED into this test and
//  into Master_MCU.ino.
//
//  What this establishes: the program stays inside u = -1..+1 and never
//  jumps outside it in a ramp or a sine; every change of the command is an
//  LED colour change in the same tick (the video analyser times the camera
//  against the LED, so a command change without an edge would be invisible);
//  the sync flashes open and close the run; the full program takes ~3 min
//  and fits the segment table; the mask really picks groups; the runner
//  follows the nominal schedule however late the ticks come, wraps micros()
//  cleanly, and finishes at the centre.
//
//  Build:  make actid
// =====================================================================
#include "../Ariadna_V2/common/ariadna_actid.h"

#include <cstdio>
#include <cmath>
#include <cstdlib>
#include <cstring>

static int g_checks = 0;
static int g_fails  = 0;

static void check(bool cond, const char *what)
{
    g_checks++;
    if (!cond) {
        g_fails++;
        printf("  FAIL  %s\n", what);
    }
}

static aid_plan_t P;

static void test_plan_shape(void)
{
    check(aid_plan_build(&P, AID_MASK_ALL, 1000), "full plan builds");
    printf("  full plan: %u segments, %.1f s\n", P.n, (double)P.total_ms * 1e-3);
    check(P.n > 100 && P.n < AID_MAX_SEG, "segment count sane and below the table size");
    check(P.total_ms > 150000 && P.total_ms < 240000, "full run takes 2.5..4 minutes");

    uint32_t sum = 0;
    bool in_range = true, dur_ok = true;
    for (uint16_t i = 0; i < P.n; i++) {
        const aid_seg_t &s = P.seg[i];
        sum += s.dur_ms;
        if (s.dur_ms < 10) dur_ok = false;
        // every sample of every segment within -1..+1
        for (int k = 0; k <= 200; k++) {
            const float u = aid_seg_u(&s, (float)s.dur_ms * 1e-3f * (float)k / 200.0f);
            if (!(u >= -1.0001f && u <= 1.0001f)) in_range = false;
        }
    }
    check(sum == P.total_ms, "total_ms is the sum of the durations");
    check(in_range, "command stays within u = -1..+1");
    check(dur_ok, "no segment shorter than two control ticks");

    // starts and ends with the sync: off, 5 white flashes
    int whites = 0;
    for (uint16_t i = 0; i < 12; i++) whites += P.seg[i].led == AID_LED_WHITE;
    check(P.seg[0].led == AID_LED_OFF && whites == 5, "opening sync: off, then 5 white flashes");
    whites = 0;
    for (uint16_t i = (uint16_t)(P.n - 12); i < P.n; i++) whites += P.seg[i].led == AID_LED_WHITE;
    check(whites == 5 && P.seg[P.n - 1].led == AID_LED_OFF, "closing sync: 5 white flashes, then off");

    // every segment ends where the next one starts, or the LED changes there
    bool edge_ok = true;
    for (uint16_t i = 1; i < P.n; i++) {
        const aid_seg_t &a = P.seg[i - 1], &b = P.seg[i];
        const float ua = aid_seg_u(&a, (float)a.dur_ms * 1e-3f);
        const float ub = aid_seg_u(&b, 0.0f);
        const uint8_t la = aid_seg_led(&a, (float)a.dur_ms * 1e-3f - 1e-4f);
        const uint8_t lb = aid_seg_led(&b, 0.0f);
        if (fabsf(ua - ub) > 1e-4f && la == lb) {
            edge_ok = false;
            printf("    seg %u -> %u: u %.3f -> %.3f with no LED change (%s)\n", i - 1, i,
                   (double)ua, (double)ub, aid_led_name(lb));
        }
        // a ramp and a sine start where the previous segment ended
        if (b.type != AID_SEG_HOLD && fabsf(ua - ub) > 1e-4f) edge_ok = false;
    }
    check(edge_ok, "every command jump is an LED edge; ramps and sines start continuous");

    // sines: whole cycles, so they end back at the centre
    bool sine_ok = true;
    for (uint16_t i = 0; i < P.n; i++) {
        const aid_seg_t &s = P.seg[i];
        if (s.type != AID_SEG_SINE) continue;
        const float cyc = (float)s.dur_ms * 1e-3f * s.f_hz;
        if (fabsf(cyc - roundf(cyc)) > 1e-3f || cyc < 2.999f) sine_ok = false;
        if (fabsf(aid_seg_u(&s, (float)s.dur_ms * 1e-3f)) > 2e-3f) sine_ok = false;
        if (aid_seg_led(&s, 0.25f / s.f_hz) != AID_LED_GREEN ||
            aid_seg_led(&s, 0.75f / s.f_hz) != AID_LED_RED) sine_ok = false;
    }
    check(sine_ok, "sines: >= 3 whole cycles, green on the + half, red on the - half");

    // groups present, in order, with their header flash count
    int last = 0;
    bool order_ok = true;
    for (uint16_t i = 0; i < P.n; i++) {
        const int g = P.seg[i].group;
        if (g == 0) continue;
        if (g < last) order_ok = false;
        last = g;
    }
    check(order_ok && last == AID_G_PRBS, "groups 1..5 in order");

    // the step amplitudes the owner asked for are there (TVC: 5 deg x u)
    bool has_1deg = false, has_2deg = false, has_5deg = false;
    for (uint16_t i = 0; i < P.n; i++) {
        if (P.seg[i].group != AID_G_STEPS) continue;
        const float d = P.seg[i].u1 * 5.0f;
        has_1deg = has_1deg || fabsf(d - 1.0f) < 1e-4f;
        has_2deg = has_2deg || fabsf(d - 2.0f) < 1e-4f;
        has_5deg = has_5deg || fabsf(d - 5.0f) < 1e-4f;
    }
    check(has_1deg && has_2deg && has_5deg, "steps of 1, 2 and 5 deg nozzle (amax 5 deg)");

    // deterministic: the same plan twice
    static aid_plan_t Q;
    aid_plan_build(&Q, AID_MASK_ALL, 1000);
    check(Q.n == P.n && memcmp(Q.seg, P.seg, sizeof(aid_seg_t) * P.n) == 0, "plan is deterministic");
}

static void test_mask_and_args(void)
{
    static aid_plan_t Q;
    check(!aid_plan_build(&Q, 0, 1000), "empty mask refused");
    check(!aid_plan_build(&Q, AID_MASK_ALL, 100), "hold_ms < 200 refused");
    check(!aid_plan_build(&Q, AID_MASK_ALL, 6000), "hold_ms > 5000 refused");
    check(aid_plan_build(&Q, 1, 1000), "steps only");
    bool only = true;
    for (uint16_t i = 0; i < Q.n; i++) if (Q.seg[i].group > AID_G_STEPS) only = false;
    check(only, "mask 1 has nothing but steps");
    const uint32_t t1 = Q.total_ms;
    check(aid_plan_build(&Q, 1, 500), "steps, 0.5 s hold");
    check(Q.total_ms < t1, "a shorter hold makes a shorter run");
    check(aid_plan_build(&Q, 1u << (AID_G_PRBS - 1), 1000), "PRBS only");
    int sw = 0;
    for (uint16_t i = 0; i < Q.n; i++) sw += Q.seg[i].group == AID_G_PRBS;
    check(sw > 80, "PRBS switches often enough to identify the servo");
}

static void test_runner(void)
{
    aid_plan_build(&P, AID_MASK_ALL, 1000);
    // start just before the micros() wrap, irregular ticks around 5 ms
    const uint32_t t0 = 0xFFFFFFFFu - 3000000u;
    aid_run_t r;
    aid_run_start(&r, &P, t0);
    uint32_t now = t0, seed = 12345;
    int led_events = 0, seg_events = 0;
    bool done = false, in_range = true, bad_schedule = false;
    uint32_t ticks = 0;
    while (!done && ticks < 200000) {
        const uint8_t ev = aid_run_tick(&r, now);
        if (ev & AID_EV_LED) led_events++;
        if (ev & AID_EV_SEG) seg_events++;
        if (ev & AID_EV_DONE) done = true;
        if (r.u < -1.0001f || r.u > 1.0001f) in_range = false;
        // the segment the runner is in matches the nominal schedule
        if (!done) {
            uint32_t acc = 0;
            for (uint16_t i = 0; i < r.i; i++) acc += P.seg[i].dur_ms;
            if (r.seg_t0_us != t0 + acc * 1000u) bad_schedule = true;
        }
        // 4..9 ms, now and then a 40 ms stall
        uint32_t step = 4000u + (aid_xorshift(&seed) % 5000u);
        if (aid_xorshift(&seed) % 500u == 0) step = 40000u;
        now += step;
        ticks++;
    }
    check(done, "runner finishes");
    check(in_range, "runner command within -1..+1");
    check(!bad_schedule, "segment starts follow the nominal schedule (late ticks do not stretch it)");
    check(r.u == 0.0f && !r.active, "ends at the centre, inactive");
    const double run_s = (double)(uint32_t)(now - t0) * 1e-6;
    check(fabs(run_s - (double)P.total_ms * 1e-3) < 0.1, "run lasts total_ms (+ one tick)");
    check(seg_events > (int)P.n / 2, "segment events reported");
    check(led_events > (int)P.n / 2, "LED events reported");
    printf("  runner: %u ticks, %d segment events, %d LED events, %.2f s\n", ticks, seg_events,
           led_events, run_s);
    check(aid_run_tick(&r, now + 5000) == 0, "a finished runner reports nothing");
}

// `actid_test --dump [mask [hold_ms]]`: the plan as text, one segment per line,
// for check_actid.py (the Python mirror in Diagnostics/diag_actid.py).
static int dump(int argc, char **argv)
{
    const unsigned mask = argc > 2 ? (unsigned)strtoul(argv[2], nullptr, 0) : AID_MASK_ALL;
    const unsigned hold = argc > 3 ? (unsigned)strtoul(argv[3], nullptr, 10) : 1000u;
    if (!aid_plan_build(&P, (uint8_t)mask, hold)) { printf("bad\n"); return 0; }
    for (uint16_t i = 0; i < P.n; i++) {
        const aid_seg_t &s = P.seg[i];
        printf("%s %s %u %.6f %.6f %.6f %lu\n", aid_type_name(s.type), aid_led_name(s.led), s.group,
               (double)s.u0, (double)s.u1, (double)s.f_hz, (unsigned long)s.dur_ms);
    }
    return 0;
}

int main(int argc, char **argv)
{
    if (argc > 1 && !strcmp(argv[1], "--dump")) return dump(argc, argv);
    printf("actid: actuator identification program\n");
    test_plan_shape();
    test_mask_and_args();
    test_runner();
    printf("actid: %d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
