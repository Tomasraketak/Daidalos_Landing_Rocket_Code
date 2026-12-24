#pragma once
// =====================================================================
//  Ariadna V2 — breakwire to the pad: when does it say "launched"?
//
//  Board (netlist 2026-12-24): R26 10 kOhm from GP10 to GND, the other pin of
//  TRH1 / TRH2 is 3V3. Wire connected = HIGH, parted or never fitted = LOW.
//
//  LOW alone therefore cannot tell "parted" from "not used", so the wire is
//  OPTIONAL and only counts when it was there at the moment of arming:
//    - fitted before arming -> watched; losing it in ARMED is the launch
//    - not fitted           -> ignored; launch is found by acceleration / height
//    - plugged in while ARMED -> ignored until the next arming. Connecting a
//      wire is never a launch.
//
//  No Arduino dependency: test/breakwire_test.cpp and Master_MCU.ino compile
//  this same file.
// =====================================================================
#include <stdint.h>

enum {                              // "bw" in the console's M line
    BREAKWIRE_INTACT = 0,
    BREAKWIRE_PARTED = 1,
    BREAKWIRE_ABSENT = 2,
};

struct breakwire_t {
    static constexpr uint32_t FIT_MS  = 500;   // HIGH this long = really connected
    static constexpr uint32_t PART_MS = 10;    // LOW this long = parted, not contact bounce

    /** Every loop, in every state. `high` is the pin level. */
    void update(bool high, uint32_t now_ms)
    {
        if (!m_init || high != m_level) {
            m_init = true;
            m_level = high;
            m_since = now_ms;
        }
        const uint32_t held = now_ms - m_since;
        if (m_level) {
            if (held >= FIT_MS) m_fitted = true;
        } else if (m_fitted && held >= PART_MS) {
            m_fitted = false;
            if (m_watched) m_parted = true;    // latched until disarm()
        }
    }

    void arm(void)    { m_parted = false; m_watched = m_fitted && m_level; }
    void disarm(void) { m_parted = false; m_watched = false; }

    bool watched(void) const { return m_watched; }
    bool parted(void)  const { return m_parted; }
    uint8_t status(void) const
    {
        return m_parted ? BREAKWIRE_PARTED : m_fitted ? BREAKWIRE_INTACT : BREAKWIRE_ABSENT;
    }

private:
    bool     m_init = false, m_level = false, m_fitted = false, m_watched = false, m_parted = false;
    uint32_t m_since = 0;
};
