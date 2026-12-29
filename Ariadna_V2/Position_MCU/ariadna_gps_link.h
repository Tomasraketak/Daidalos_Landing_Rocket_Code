#ifndef ARIADNA_GPS_LINK_H
#define ARIADNA_GPS_LINK_H
// =====================================================================
//  Keeping the GPS receiver talking (Position MCU, core 1).
//
//  The baud rate used to be chosen once, at boot. A receiver that was
//  plugged in later, or re-plugged (it restarts at 9600 while the port sits
//  at 115200), or that was not yet talking during the boot probe, stayed
//  "not connected" until the board was power cycled.
//
//  This is only the decision: no Arduino, no blocking, tested on the host
//  (test/gps_link_test.cpp). The sketch calls gps_link_step() every loop
//  and does what it says.
// =====================================================================
#include <stdint.h>

#define GPS_LINK_SILENT_MS   4000u   // no valid sentence for this long: act
#define GPS_LINK_SWITCH_MS    200u   // after asking for the fast baud
#define GPS_LINK_MAX_TRIES       2   // then accept that it stays slow

enum gps_link_action_t {
    GPS_DO_NOTHING = 0,
    GPS_DO_OPEN_SLOW,        // reopen the port at 9600
    GPS_DO_OPEN_FAST,        // reopen the port at 115200
    GPS_DO_ASK_FAST,         // tell the receiver to go to 115200
    GPS_DO_SET_RATE,         // (at 115200) 5 Hz, trimmed sentence set
    GPS_DO_SET_SLOW,         // (at 9600) 1 Hz
    GPS_DO_DEFAULT_SET,      // the trimmed set silenced it: restore
};

typedef struct {
    bool     fast;           // port is at 115200
    bool     configured;     // rate set since the receiver was last lost
    bool     trimmed;        // the trimmed set was just asked for
    bool     switching;      // waiting to reopen at 115200
    uint8_t  tries;          // baud change requests since it was last configured
    uint32_t heard_ms;       // last valid sentence, or last action
} gps_link_t;

static inline void gps_link_init(gps_link_t *g, bool fast, bool configured, uint32_t now_ms)
{
    g->fast = fast;
    g->configured = configured;
    g->trimmed = false;
    g->switching = false;
    g->tries = 0;
    g->heard_ms = now_ms;
}

/** heard: a valid sentence arrived since the last call. */
static inline gps_link_action_t gps_link_step(gps_link_t *g, bool heard, uint32_t now_ms)
{
    if (g->switching) {
        if ((uint32_t)(now_ms - g->heard_ms) < GPS_LINK_SWITCH_MS) return GPS_DO_NOTHING;
        g->switching = false;
        g->fast = true;
        g->heard_ms = now_ms;
        return GPS_DO_OPEN_FAST;
    }
    if (heard) {
        g->heard_ms = now_ms;
        g->trimmed = false;
        if (g->configured) return GPS_DO_NOTHING;
        if (g->fast) {
            g->configured = true;
            g->trimmed = true;
            g->tries = 0;
            return GPS_DO_SET_RATE;
        }
        if (g->tries < GPS_LINK_MAX_TRIES) {
            g->tries++;
            g->switching = true;
            return GPS_DO_ASK_FAST;
        }
        g->configured = true;
        return GPS_DO_SET_SLOW;
    }
    if ((uint32_t)(now_ms - g->heard_ms) < GPS_LINK_SILENT_MS) return GPS_DO_NOTHING;
    g->heard_ms = now_ms;
    if (g->trimmed) {
        g->trimmed = false;
        return GPS_DO_DEFAULT_SET;
    }
    g->configured = false;           // it may come back as a freshly booted module
    g->fast = !g->fast;
    return g->fast ? GPS_DO_OPEN_FAST : GPS_DO_OPEN_SLOW;
}

#endif  // ARIADNA_GPS_LINK_H
