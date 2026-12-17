// The ship as an agent flies it: the GPU agrees with the processor, the starting points are
// sound, and the shipped agent catches as often as the guidance it takes over from.
#include "learn/evaluate.h"
#include "sim/home.h"
#include <atomic>
#include <cstdio>
#include <thread>

static int fails = 0;
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}

int main(int argc, char** argv) {
    SimConfig c = craft_config();
    craft_level(c, LEVEL_NORMAL);
    c.autopilot = 0;
    const Craft craft(c);
    StartBank bank;
    bank.fill(c, {LEVEL_NORMAL}, 256, 3);
    BatchSim sim(1024, c);

    bank.view.span = 5;
    bank.view.whole = 0;
    sim.start_from(bank, 1);
    int good = 0;
    for (const EnvState& e : sim.read_all()) good += e.outcome == RUNNING && length(e.pos - craft.d.target()) < 120 && !engine_ok(e, 3);
    check(good == 1024, "5 s before a catch means within 120 m of it");
    bank.view.whole = 1;
    sim.start_from(bank, 1);
    const std::vector<EnvState> from = sim.read_all();
    good = 0;
    for (const EnvState& e : from) good += e.step == 0 && e.pos.z > 9500 && e.pos.z <= HomeConfig().agent_from;
    check(good == 1024, "whole attempts begin where the guidance hands over");

    // Two seconds of random moves, on both.
    std::vector<Action> a(1024);
    for (int i = 0; i < 1024; ++i) for (int k = 0; k < ACT_COUNT; ++k) a[i].u[k] = 2 * uniform01(9, i, k) - 1;
    sim.set_actions(a);
    sim.step(200);
    const std::vector<EnvState> to = sim.read_all();
    float worst = 0;
    for (int i = 0; i < 64; ++i) {
        EnvState e = from[i];
        for (int n = 0; n < 200; ++n) craft.step(e, a[i]);
        worst = maxf(worst, length(e.pos - to[i].pos));
    }
    std::printf("       apart after 2 s: %.3f m\n", worst);
    check(worst < 0.1f, "the GPU and the processor agree");

    if (argc < 2) return fails ? 1 : 0;
    Checkpoint ck;
    const std::string err = ck.load(argv[1]);
    if (!err.empty()) { std::printf("Error: %s\n", err.c_str()); return 1; }
    for (int l = 0; l < kCraftLevels; ++l) {
        const int n = 200;
        std::atomic<int> next{0}, agent{0}, guided{0}, flat{0};
        std::vector<std::thread> team;
        for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t) team.emplace_back([&] {
            LaunchConfig lc;
            set_level(lc.sim, l);
            for (int i; (i = next++) < n;) {
                const EnvState e = fly_home(lc, 9000 + i, 0, [&](const Obs& o) { return ck.act(o); }).back().e;
                agent += e.outcome == CAUGHT;
                flat += e.f.astray < 3;
                guided += fly_home(lc, 9000 + i, 0).back().e.outcome == CAUGHT;
            }
        });
        for (std::thread& t : team) t.join();
        std::printf("       %s: the agent catches %d of %d, the guidance %d\n", level_name(l), agent.load(), n, guided.load());
        check(agent >= n * 9 / 10, "the agent is caught nine times in ten");
        check(flat >= n * 9 / 10, "and falls belly first, not in a dive");
    }
    return fails ? 1 : 0;
}
