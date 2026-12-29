// Host test of the movement show (common/ariadna_show.h).
#include <stdio.h>
#include "../Ariadna_V2/common/ariadna_show.h"

static int fails;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static void at(uint32_t t, float u, uint8_t ph)
{
    const show_frame_t f = show_eval(t, 6.0f);
    CHECK(fabsf(f.u - u) < 0.01f && f.phase == ph, "t %u: u %.3f phase %u, want %.3f %u",
          (unsigned)t, f.u, f.phase, u, ph);
}

int main(void)
{
    // lead-in at A; fast to B, 5 s; fast to A, 3 s; slow to B, 3 s; slow to A, 5 s
    at(0, -1, SHOW_PH_WAIT);
    at(1000, 1, SHOW_PH_FAST);      at(1300, 1, SHOW_PH_WAIT);      at(6299, 1, SHOW_PH_WAIT);
    at(6300, -1, SHOW_PH_FAST);     at(6600, -1, SHOW_PH_WAIT);     at(9599, -1, SHOW_PH_WAIT);
    at(9600, -1, SHOW_PH_SLOW);     at(12600, 0, SHOW_PH_SLOW);     at(15600, 1, SHOW_PH_WAIT);
    at(18600, 1, SHOW_PH_SLOW);     at(21600, 0, SHOW_PH_SLOW);     at(24600, -1, SHOW_PH_WAIT);
    CHECK(show_cycle_ms(6000) == 28600, "cycle %u", (unsigned)show_cycle_ms(6000));
    at(1000 + 28600, 1, SHOW_PH_FAST);                              // and again
    for (uint32_t t = 0; t < 200000; t += 5) {
        const show_frame_t f = show_eval(t, 100.0f);                // limited to 30 s
        CHECK(f.u >= -1.0f && f.u <= 1.0f, "range %f", f.u);
    }
    CHECK(show_eval(9600 + 15000, 100.0f).phase == SHOW_PH_SLOW, "slow limit");
    if (!fails) printf("show: all OK\n");
    return fails ? 1 : 0;
}
