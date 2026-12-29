// Host test of the GPS link keeper (Position_MCU/ariadna_gps_link.h),
// against a simulated receiver.
#include <stdio.h>
#include "../Ariadna_V2/Position_MCU/ariadna_gps_link.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Rx { bool plugged, fast, takes_fast, mute_on_trim, muted; };

static void run(gps_link_t *g, Rx *r, uint32_t *t, uint32_t ms)
{
    for (uint32_t end = *t + ms; *t < end; *t += 10) {
        const bool heard = r->plugged && !r->muted && r->fast == g->fast && *t % 200 == 0;
        const gps_link_action_t a = gps_link_step(g, heard, *t);
        if (!r->plugged) continue;
        if (a == GPS_DO_ASK_FAST && !g->fast && !r->fast && r->takes_fast) r->fast = true;
        if (a == GPS_DO_SET_RATE && r->mute_on_trim) r->muted = true;
        if (a == GPS_DO_DEFAULT_SET) r->muted = false;
    }
}

static bool talking(const gps_link_t *g, const Rx *r) { return r->plugged && !r->muted && g->fast == r->fast; }

int main(void)
{
    gps_link_t g;
    uint32_t t = 0;
    // plugged in after boot: the port was left at 9600
    Rx r = { false, false, true, false, false };
    gps_link_init(&g, false, false, t);
    run(&g, &r, &t, 30000);
    r.plugged = true;
    run(&g, &r, &t, 15000);
    CHECK(talking(&g, &r) && g.fast && g.configured, "hot plug: fast %d/%d", g.fast, r.fast);
    // re-plugged: comes back at 9600 while the port is at 115200
    r.plugged = false;  run(&g, &r, &t, 10000);
    r.plugged = true; r.fast = false;  run(&g, &r, &t, 15000);
    CHECK(talking(&g, &r) && g.fast && g.configured, "re-plug");
    // board reset, receiver kept 115200
    gps_link_init(&g, false, false, t);
    run(&g, &r, &t, 15000);
    CHECK(talking(&g, &r) && g.fast, "kept baud");
    // a receiver that refuses 115200 ends up talking at 9600
    r = { true, false, false, false, false };
    gps_link_init(&g, false, false, t);
    run(&g, &r, &t, 30000);
    CHECK(talking(&g, &r) && !g.fast && g.configured, "slow only: fast %d conf %d", g.fast, g.configured);
    // one that the trimmed set silences gets the default set back
    r = { true, true, true, true, false };
    gps_link_init(&g, true, false, t);
    run(&g, &r, &t, 15000);
    CHECK(talking(&g, &r), "trim rejected");
    if (!fails) printf("gps link: all OK\n");
    return fails ? 1 : 0;
}
