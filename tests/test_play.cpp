// The game without its picture: the agents take over from a person at any moment, for good or
// for a while, whatever state the vehicle was left in; and what it is all worth.
#include "sim/play.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <thread>
#include <vector>

static int fails = 0;
static void check(bool ok, const char* what, float got) {
    if (!ok) ++fails;
    std::printf("  [%s] %s (%.3g)\n", ok ? "ok" : "FAIL", what, got);
}

// Any keys at all, changed every second.
static void fumble(Attempt& a, int id) {
    if (a.e.step % 100) return;
    a.stick.x = floorf(3 * uniform01(id, a.e.step, 1)) - 1;
    a.stick.y = floorf(3 * uniform01(id, a.e.step, 2)) - 1;
}
// Follows the advice on screen.
static void follow(Attempt& a) {
    if (a.e.step % 25) return;
    const V3 d = a.target() - a.stop();
    const float dead = a.pins().z - a.target().z > 150 ? 8.0f : 4.0f;
    a.stick.x = d.x > dead ? 1.0f : d.x < -dead ? -1.0f : 0.0f;
    a.stick.y = d.y > dead ? 1.0f : d.y < -dead ? -1.0f : 0.0f;
    a.stick.trim = a.lined() ? -1.0f : 0.0f;
}

static void takeovers(const Checkpoint& brain, bool ship, int level, bool back, float least) {
    const int n = 200;
    std::atomic<int> next{0}, caught{0}, ends[OUTCOME_COUNT] = {};
    std::vector<std::thread> crew(std::max(1u, std::thread::hardware_concurrency()));
    for (auto& t : crew) t = std::thread([&] {
        for (int i; (i = next++) < n;) {
            Attempt a;
            a.start(ship, level, i, 3, &brain);
            const int when = (int)((ship ? 2500 : 1500) * uniform01(i, 3, 1)), until = back ? when + 300 + (int)(1200 * uniform01(i, 3, 2)) : 1 << 30;
            while (a.e.outcome == RUNNING) {
                if (a.e.step == when) a.give(true);
                if (a.e.step == until) a.give(false);
                if (a.e.step < when) fumble(a, i);
                else if (!a.agent) follow(a);
                a.step();
            }
            caught += a.e.outcome == CAUGHT;
            ++ends[a.e.outcome];
        }
    });
    for (auto& t : crew) t.join();
    char s[120];
    std::snprintf(s, sizeof s, "%s, %s, %s", ship ? "ship" : "booster", level_name(level), back ? "the agent for a while, then a person again" : "the agent takes over");
    check(caught >= least * n, s, (float)caught / n);
    for (int o = 0; o < OUTCOME_COUNT; ++o)
        if (o != CAUGHT && ends[o]) std::printf("         %s %d\n", outcome_name(o), ends[o].load());
}

int main(int argc, char** argv) {
    if (argc < 3) { std::puts("test_play agent.policy ship.policy"); return 1; }
    Checkpoint brain[2];
    for (int k = 0; k < 2; ++k) {
        const std::string err = brain[k].load(argv[1 + k]);
        if (!err.empty()) { std::printf("Error: %s\n", err.c_str()); return 1; }
    }
    for (int ship = 0; ship < 2; ++ship)
        for (int level = 0; level < LEVEL_COUNT; ++level)
            for (int back = 0; back < 2; ++back) takeovers(brain[ship], ship != 0, level, back != 0, level == LEVEL_REALISTIC ? 0.80f : 0.88f);

    Attempt a;
    a.start(true, LEVEL_EASY, 1, 1, &brain[1]);
    a.give(true);
    while (a.e.outcome == RUNNING) a.step();
    Points p = points(a, 0);
    check(a.e.outcome == CAUGHT && p.stars > 0 && p.total == 0, "the agent's own catch earns a person nothing", (float)p.total);
    a.agent_steps = 0;
    p = points(a, 0);
    check(p.total > 1000 && points(a, 1).total == p.total - 250, "a person's does, less for every crash before it", (float)p.total);
    const V3 caught = a.e.pos;
    for (int i = 0; i < 500; ++i) a.step();
    check(length(a.e.pos - caught) < 3 && !a.lost(), "and it stays on the arms", length(a.e.pos - caught));
    std::printf(fails ? "%d FAILED\n" : "All passed\n", fails);
    return fails != 0;
}
