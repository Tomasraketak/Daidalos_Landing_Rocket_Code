#pragma once
// =====================================================================
//  Servo -> fin / nozzle linkages. THE place where their dimensions live.
//
//  Every surface is driven by a four-bar linkage: servo arm h, link L, output
//  arm a. In neutral both arms are square to the link and point to opposite
//  sides of it. With s the servo angle and q the output angle, both from
//  neutral and positive when the servo arm pushes the link to the output:
//
//      (L + a sin q - h sin s)^2 + (h (1 - cos s) + a (1 - cos q))^2 = L^2
//
//  solved for the servo angle that gives a wanted output angle:
//
//      X = L + a sin q,   Y = h + a (1 - cos q),   R^2 = X^2 + Y^2
//      s = atan2(X, Y) - acos((R^2 + h^2 - L^2) / (2 h R))
//
//  Dimensions and geometry confirmed by the owner from the CAD, 2026-12.
//  docs/KINEMATIKA_SERV.md has the drawing, tables and calibration.
//  Host tests: test/seq_test.cpp. No Arduino in here.
// =====================================================================
#include <math.h>
#include <stdbool.h>

typedef struct {
    float h, l, a;      // mm: servo arm, link, output arm
    float q_max;        // deg, largest output angle ever asked of it (far from its lock-up)
} ariadna_link4_t;

static const ariadna_link4_t ARIADNA_LINK_FIN       = { 12.1f, 31.8f,  23.0f, 25.0f };
static const ariadna_link4_t ARIADNA_LINK_TVC_OUTER = { 15.1f, 34.85f, 26.0f, 10.0f };  // body servo -> outer gimbal ring
static const ariadna_link4_t ARIADNA_LINK_TVC_INNER = { 51.0f, 14.0f,  95.0f, 10.0f };  // servo ON the ring -> motor

/** Servo angle for output angle q, exact, one side of the linkage. deg -> deg */
static inline float ariadna_link4_exact(const ariadna_link4_t *k, float q_deg)
{
    const float D = 0.01745329252f;
    const float x = k->l + k->a * sinf(q_deg * D);
    const float y = k->h + k->a * (1.0f - cosf(q_deg * D));
    const float r2 = x * x + y * y;
    float c = (r2 + k->h * k->h - k->l * k->l) / (2.0f * k->h * sqrtf(r2));
    if (c > 1.0f) c = 1.0f;
    if (c < -1.0f) c = -1.0f;
    return (atan2f(x, y) - acosf(c)) / D;
}

/**
 * Servo angle for output angle q, deg -> deg, odd in q.
 *
 * Pushing and pulling differ a little (fin at 15 deg: 30.0 and 29.0 deg of
 * servo). Which one a longer pulse does depends on how the servo is mounted
 * and is not known here, so the mean of the two is used: at most 0.25 deg of
 * fin at the end stop, 0.02 deg of nozzle.
 */
static inline float ariadna_link4_servo(const ariadna_link4_t *k, float q_deg)
{
    if (!(q_deg == q_deg)) return 0.0f;             // NaN: neutral
    if (q_deg >  k->q_max) q_deg =  k->q_max;
    if (q_deg < -k->q_max) q_deg = -k->q_max;
    return 0.5f * (ariadna_link4_exact(k, q_deg) - ariadna_link4_exact(k, -q_deg));
}

/** Servo degrees per output degree around neutral. */
static inline float ariadna_link4_ratio(const ariadna_link4_t *k) { return k->a / k->h; }

// ---- parameter tables saved before fw 3.41 ----------------------------
//  Until then srv.fin_us_per_deg meant us per degree of FIN and
//  srv.tvc_us_per_deg us per HALF degree of nozzle; now both are us per
//  degree of SERVO. A calibrated value is converted; the untouched default
//  (10.0) was never the linkage's, only the servo's, and stays.
static inline float ariadna_link_migrate_fin(float old)
{
    return fabsf(old - 10.0f) < 0.005f ? old : old / ariadna_link4_ratio(&ARIADNA_LINK_FIN);
}
static inline float ariadna_link_migrate_tvc(float old)
{
    return fabsf(old - 10.0f) < 0.005f ? old
         : old * 4.0f / (ariadna_link4_ratio(&ARIADNA_LINK_TVC_OUTER) + ariadna_link4_ratio(&ARIADNA_LINK_TVC_INNER));
}
