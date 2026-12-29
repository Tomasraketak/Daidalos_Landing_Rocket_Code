#ifndef ARIADNA_SHORT_H
#define ARIADNA_SHORT_H
// =====================================================================
//  Ariadna V2 — "suspected short circuit" watch on the battery ammeter.
//
//  While nothing on the vehicle is supposed to draw much (no servo moving,
//  no pyro firing), the current is averaged over 150 ms windows. A window
//  above 0.8 A is a hit; three hits within 10 s raise the alarm, which
//  clears after 15 s without a hit. It only warns (LED, buzzer, console):
//  it never touches arming or the flight.
//
//  Pure arithmetic, no Arduino, tested on the host (test/short_test.cpp).
// =====================================================================
#include <stdint.h>
#include <string.h>

#define SHORT_LIMIT_A      0.8f
#define SHORT_WINDOW_MS    150u
#define SHORT_MIN_SAMPLES  5u
#define SHORT_HITS         3
#define SHORT_HITS_MS      10000u
#define SHORT_CLEAR_MS     15000u
#define SHORT_SETTLE_MS    1500u    // after the last movement / pyro pulse

typedef struct {
    bool     was_quiet;
    uint32_t quiet_ms;              // since when it has been quiet
    uint32_t win_ms;                // start of the current window
    float    sum;
    uint16_t n;
    uint32_t hit_ms[SHORT_HITS];    // newest last
    uint8_t  hits;
    bool     alarm;
    float    amps;                  // mean of the last window that hit
} short_watch_t;

static inline void short_init(short_watch_t *w) { memset(w, 0, sizeof(*w)); }

/** One current sample. quiet: nothing is supposed to draw much right now.
 *  Returns true while a short is suspected. */
static inline bool short_step(short_watch_t *w, float amps, bool quiet, uint32_t now_ms)
{
    if (w->alarm && (uint32_t)(now_ms - w->hit_ms[SHORT_HITS - 1]) >= SHORT_CLEAR_MS) {
        w->alarm = false;
        w->hits = 0;
    }
    if (!quiet) {
        w->was_quiet = false;
        return w->alarm;
    }
    if (!w->was_quiet) {
        w->was_quiet = true;
        w->quiet_ms = now_ms;
        w->n = 0;
    }
    if ((uint32_t)(now_ms - w->quiet_ms) < SHORT_SETTLE_MS) return w->alarm;

    if (w->n == 0) { w->win_ms = now_ms; w->sum = 0.0f; }
    w->sum += amps;
    w->n++;
    if ((uint32_t)(now_ms - w->win_ms) < SHORT_WINDOW_MS || w->n < SHORT_MIN_SAMPLES)
        return w->alarm;

    const float mean = w->sum / (float)w->n;
    w->n = 0;
    if (!(mean > SHORT_LIMIT_A)) return w->alarm;

    for (int i = 0; i < SHORT_HITS - 1; i++) w->hit_ms[i] = w->hit_ms[i + 1];
    w->hit_ms[SHORT_HITS - 1] = now_ms;
    if (w->hits < SHORT_HITS) w->hits++;
    w->amps = mean;
    if (w->hits >= SHORT_HITS && (uint32_t)(now_ms - w->hit_ms[0]) <= SHORT_HITS_MS)
        w->alarm = true;
    return w->alarm;
}

#endif  // ARIADNA_SHORT_H
