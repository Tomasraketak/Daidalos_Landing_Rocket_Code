// =====================================================================
//  Ariadna V2 — breakwire: a parted wire is a launch, anything else is not
//
//  ../Ariadna_V2/common/ariadna_breakwire.h compiles UNCHANGED into this test
//  and into Master_MCU.ino.
//
//  Build:  make breakwire
// =====================================================================
#include "../Ariadna_V2/common/ariadna_breakwire.h"
#include <cstdio>

static int g_checks = 0, g_fails = 0;
static void check(bool cond, const char *what)
{
    g_checks++;
    if (!cond) { g_fails++; printf("  FAIL  %s\n", what); }
}
static uint32_t t;
static void run(breakwire_t &b, bool high, uint32_t ms) { for (uint32_t i = 0; i < ms; i++) b.update(high, t++); }

static void all(uint32_t t0)
{
    {   // fitted, armed, parted
        t = t0; breakwire_t b; run(b, true, 1000);
        check(b.status() == BREAKWIRE_INTACT, "a fitted wire reads intact");
        b.arm(); check(b.watched(), "a fitted wire is watched after arming");
        run(b, true, 60000); check(!b.parted(), "an intact wire is no launch");
        run(b, false, 8); check(!b.parted(), "8 ms of bounce is no launch");
        run(b, true, 5); run(b, false, 8); check(!b.parted(), "the bounce timer restarts");
        run(b, false, 10); check(b.parted() && b.status() == BREAKWIRE_PARTED, "a parted wire is a launch");
        run(b, true, 2000); check(b.parted(), "parted stays latched if the ends touch again");
        b.disarm(); check(!b.parted() && b.status() == BREAKWIRE_INTACT, "disarm clears it");
    }
    {   // never fitted, then plugged in and pulled out while ARMED
        t = t0; breakwire_t b; run(b, false, 1000);
        check(b.status() == BREAKWIRE_ABSENT, "no wire reads absent, not parted");
        b.arm(); run(b, false, 60000); check(!b.watched() && !b.parted(), "no wire: never a launch");
        run(b, true, 5000); check(!b.parted(), "plugging a wire in while ARMED is no launch");
        run(b, false, 5000); check(!b.parted(), "pulling that late wire out is no launch either");
    }
    {   // removed on the ground before arming
        t = t0; breakwire_t b; run(b, true, 1000); run(b, false, 1000);
        check(!b.parted() && b.status() == BREAKWIRE_ABSENT, "removing the wire before arming is no launch");
        b.arm(); run(b, false, 1000); check(!b.parted(), "... nor after arming");
    }
    {   // loose contact at the moment of arming, and too short a touch
        t = t0; breakwire_t b; run(b, true, 1000); run(b, false, 3); b.arm(); run(b, false, 1000);
        check(!b.parted(), "a contact open at arming is not watched");
        breakwire_t c; run(c, true, 100); c.arm(); run(c, false, 1000);
        check(!c.parted(), "a 100 ms touch is not a fitted wire");
    }
    {   // disarm, then arm again
        t = t0; breakwire_t b; run(b, true, 1000); b.arm(); b.disarm(); run(b, false, 1000);
        check(!b.parted(), "pulling the wire after disarm is no launch");
        run(b, true, 1000); b.arm(); run(b, false, 20); check(b.parted(), "the next arming watches again");
    }
}
int main()
{
    all(0);
    all(0xFFFFFFFFu - 700u);        // across the millis() rollover
    printf("breakwire: %d checks, %d failed\n", g_checks, g_fails);
    return g_fails ? 1 : 0;
}
