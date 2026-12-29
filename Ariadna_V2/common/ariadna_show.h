#ifndef ARIADNA_SHOW_H
#define ARIADNA_SHOW_H
// =====================================================================
//  Ariadna V2 — the movement show ("SHOW", for filming)
//
//  The pattern of Examples/Servo_RGB_Demo, inside the flight firmware: the
//  TVC, the fins and the clamp flaps move together between their two ends,
//  A and B:
//      fast to B, wait 5 s, fast back to A, wait 3 s,
//      slowly to B, wait 3 s, slowly back to A, wait 5 s, and again.
//  Unlike the demo, the ends are not servo angles but the travel each
//  mechanism really has (Master_MCU.ino section 3d maps u to it). Pure
//  arithmetic, no Arduino, tested on the host (test/show_test.cpp).
// =====================================================================
#include <math.h>
#include <stdint.h>

#define SHOW_TVC        1u
#define SHOW_FINS       2u
#define SHOW_CLAMP      4u
#define SHOW_MASK_ALL   7u

static const float    SHOW_TVC_DEG    = 4.0f;      // nozzle deg at u = +-1, both axes
static const float    SHOW_SLOW_MIN_S = 2.0f;      // duration of one slow leg
static const float    SHOW_SLOW_DEF_S = 6.0f;
static const float    SHOW_SLOW_MAX_S = 30.0f;
static const uint32_t SHOW_LEAD_MS    = 1000;      // at A before the first cycle
static const uint32_t SHOW_FAST_MS    = 300;       // time allowed for a jump
static const uint32_t SHOW_WAIT_FAST_MS = 5000;    // as in Servo_RGB_Demo
static const uint32_t SHOW_WAIT_SLOW_MS = 3000;

enum { SHOW_PH_FAST = 0, SHOW_PH_SLOW, SHOW_PH_WAIT };

typedef struct {
    float    u;          // command of every moving part: -1 = end A, +1 = end B
    uint8_t  phase;      // SHOW_PH_*
    uint32_t left_ms;    // time left in this phase
} show_frame_t;

/** One cycle after the lead-in, ms. */
static inline uint32_t show_cycle_ms(uint32_t slow_ms)
{
    return 2u * SHOW_FAST_MS + 2u * slow_ms
         + 2u * SHOW_WAIT_FAST_MS + 2u * SHOW_WAIT_SLOW_MS;
}

/** The command t_ms after the start. */
static inline show_frame_t show_eval(uint32_t t_ms, float slow_s)
{
    if (!(slow_s >= SHOW_SLOW_MIN_S)) slow_s = SHOW_SLOW_MIN_S;
    if (slow_s > SHOW_SLOW_MAX_S)     slow_s = SHOW_SLOW_MAX_S;
    const uint32_t slow_ms = (uint32_t)(slow_s * 1000.0f + 0.5f);

    show_frame_t f;
    if (t_ms < SHOW_LEAD_MS) {                     // go to A and hold it
        f.u = -1.0f; f.phase = SHOW_PH_WAIT; f.left_ms = SHOW_LEAD_MS - t_ms;
        return f;
    }
    uint32_t t = (t_ms - SHOW_LEAD_MS) % show_cycle_ms(slow_ms);

    struct leg { bool to_b; bool slow; uint32_t wait_ms; };
    static const leg LEG[4] = {
        { true,  false, SHOW_WAIT_FAST_MS }, { false, false, SHOW_WAIT_SLOW_MS },
        { true,  true,  SHOW_WAIT_SLOW_MS }, { false, true,  SHOW_WAIT_FAST_MS },
    };
    for (int i = 0; i < 4; i++) {
        const float to = LEG[i].to_b ? 1.0f : -1.0f;
        const uint32_t move = LEG[i].slow ? slow_ms : SHOW_FAST_MS;
        if (t < move) {
            // fast: the command jumps and the servos run flat out; slow: a ramp
            f.u = LEG[i].slow ? to * (2.0f * (float)t / (float)move - 1.0f) : to;
            f.phase = LEG[i].slow ? SHOW_PH_SLOW : SHOW_PH_FAST;
            f.left_ms = move - t;
            return f;
        }
        t -= move;
        if (t < LEG[i].wait_ms) {
            f.u = to; f.phase = SHOW_PH_WAIT; f.left_ms = LEG[i].wait_ms - t;
            return f;
        }
        t -= LEG[i].wait_ms;
    }
    f.u = -1.0f; f.phase = SHOW_PH_WAIT; f.left_ms = 0;   // not reached
    return f;
}

#endif  // ARIADNA_SHOW_H
