// Host test of the short-circuit watch (common/ariadna_short.h).
#include <stdio.h>
#include "../Ariadna_V2/common/ariadna_short.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static short_watch_t w;
static uint32_t t;
/** Feed amps for ms at 200 Hz; returns true if the alarm was ever on. */
static bool feed(float amps, bool quiet, uint32_t ms)
{
    bool any = false;
    for (uint32_t end = t + ms; t < end; t += 5) any |= short_step(&w, amps, quiet, t);
    return any;
}
static void reset(void) { short_init(&w); t = 1000; }

int main(void)
{
    reset();  CHECK(!feed(0.4f, true, 60000), "normal current");
    reset();  CHECK(!feed(3.0f, false, 60000), "servos moving");
    reset();  CHECK(!feed(3.0f, true, 1400), "settling");
    reset();  CHECK(feed(1.2f, true, 2100) && w.alarm, "steady short");
    feed(0.3f, true, 14000);  CHECK(w.alarm, "held");
    feed(0.3f, true, 2000);   CHECK(!w.alarm, "clears");
    // one blip, or two, is not enough; three spikes within 10 s are
    reset();  feed(0.3f, true, 2000);
    feed(5.0f, true, 100);  CHECK(!feed(0.3f, true, 20000), "one spike");
    CHECK(!feed(2.0f, true, 310), "two windows");
    reset();  feed(0.3f, true, 2000);
    for (int i = 0; i < 3; i++) { feed(2.0f, true, 150); feed(0.3f, true, 2850); }
    CHECK(w.alarm, "three spikes in 10 s");
    reset();  feed(0.3f, true, 2000);
    bool any = false;
    for (int i = 0; i < 6; i++) { any |= feed(2.0f, true, 150); any |= feed(0.3f, true, 11850); }
    CHECK(!any, "spikes far apart");
    // movement in between starts the settling time again
    reset();
    for (int i = 0; i < 20; i++) { CHECK(!feed(2.0f, true, 1000), "jerky"); feed(2.0f, false, 100); }
    if (!fails) printf("short: all OK\n");
    return fails ? 1 : 0;
}
