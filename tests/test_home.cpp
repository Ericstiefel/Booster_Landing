// The ship's way home: entry, belly flop, flip and the arms of Pad 1's tower.
#include "sim/mission.h"
#include <cstdio>

static int failed = 0;
static void check(bool ok, const char* what) {
    std::printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
    failed += !ok;
}

int main() {
    LaunchConfig c;
    const int flights = 40;
    int caught = 0;
    bool hung = true, soft = true, ordered = true, smooth = true, glowed = true, slow = true, fuelled = true;
    for (int i = 0; i < flights; ++i) {
        const std::vector<HomeFrame> all = fly_home(c, 100 + i, 0);
        const HomeFrame& end = all.back();
        float glow = 0, low = 0;
        for (size_t k = 1; k < all.size(); ++k) {
            const HomeFrame &a = all[k - 1], &b = all[k];
            ordered &= b.phase >= a.phase && b.clock > a.clock;
            smooth &= length(b.e.pos - a.e.pos) <= 1.2f * maxf(length(a.e.vel), length(b.e.vel)) * (b.clock - a.clock) + 1.5f;
            glow = maxf(glow, b.glow);
            if (b.phase == HP_BELLY && b.e.pos.z < 1300 && low == 0) low = length(b.e.vel);
        }
        glowed &= glow > 0.5f && end.glow < 0.01f;
        slow &= low > 85 && low < 115;  // Flight 5: 98 m/s, 1 km up
        if (end.e.outcome != CAUGHT) continue;
        ++caught;
        const V3 pins = end.e.pos + rotate(end.e.q, v3(0, 0, c.home.pin_z)) - Descent(c).target();  // it may still swing below them
        hung &= pins.x * pins.x + pins.y * pins.y < 1.5f * 1.5f && fabsf(pins.z) < 0.3f;
        soft &= end.e.f.impact < 3;
        fuelled &= end.e.f.prop > 0;
    }
    std::printf("%d of %d caught\n", caught, flights);
    check(caught >= flights * 9 / 10, "nearly all are caught");
    check(hung, "and hang from the rails of Pad 1's tower");
    check(soft, "which they touch at less than 3 m/s");
    check(fuelled, "with propellant to spare");
    check(ordered, "the phases follow each other");
    check(smooth, "no jumps");
    check(glowed, "the air glows on the way in, not at the tower");
    check(slow, "falls at about 100 m/s a kilometre up");

    const std::vector<HomeFrame> a = fly_home(c, 100, 0), b = fly_home(c, 100, 0);
    check(a.size() == b.size() && length(a.back().e.pos - b.back().e.pos) == 0, "the same flight twice is the same");
    c.sabotage = 2;
    check(is_crash(fly_home(c, 100, 0).back().e.outcome), "without engines it crashes");

    // As part of a whole mission.
    const MissionRecording m = fly_mission(c, 0, 1, nullptr);
    check(m.ship_landing != CAUGHT && m.blasts.size() == (m.landing == CAUGHT ? 1u : 2u), "a wreck in the recording blows up");
    check(m.end() > m.home.back().clock + 10, "and is watched for a while");
    check(fabsf(m.home.front().clock - m.ship.back().clock) < 0.1f, "it carries on right after the satellites");
    float space = 0;
    for (const Cut& k : m.cuts) space += k.to - k.from;
    check(m.past_cut(m.cuts[0].from + 1) == m.cuts[0].to && m.past_cut(m.cuts[0].from + 1, true) == m.cuts[0].from, "cuts jump both ways");
    const float left = m.home.front().clock - m.watched() - space;
    std::printf("%.0f s of space left to watch\n", left);
    check(left > 200 && left < 340, "little drifting in space is left");
    return failed ? 1 : 0;
}
