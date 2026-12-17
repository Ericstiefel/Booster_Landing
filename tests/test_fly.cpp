// The viewer's flights on the processor: same outcomes as the GPU simulation, for the pilot
// and for the trained agent. Rounding differs, so paths may drift apart a little.
#include "learn/policy.h"
#include "sim/env.h"
#include "sim/fly.h"
#include "sim/sim.h"
#include <chrono>
#include <cstdio>

int main(int argc, char** argv) {
    Checkpoint agent;
    std::string err = agent.load(argc > 1 ? argv[1] : "policies/agent.policy");
    if (!err.empty()) { std::printf("%s\n", err.c_str()); return 1; }
    const int n = 64;
    int fails = 0;
    for (int who : {1, 3})
        for (int level = 0; level < LEVEL_COUNT; ++level) {
            SimConfig c;
            set_level(c, level);
            c.autopilot = who;
            auto t0 = std::chrono::steady_clock::now();
            std::vector<Recording> cpu = fly_attempts(c, n, 5, [&](const Obs& o) { return agent.act(o); });
            double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

            BatchSim sim(n, c);
            sim.reset(5);
            const int steps = (int)std::ceil(c.max_time / c.dt) + 1;
            for (int at = 0; at < steps; at += c.action_repeat) {
                if (who == 3) {
                    sim.observe();
                    std::vector<Action> a;
                    for (const Obs& o : sim.read_observations()) a.push_back(agent.act(o));
                    sim.set_actions(a);
                }
                sim.step(c.action_repeat);
            }
            std::vector<EnvState> gpu = sim.read_all();
            int same = 0, caught = 0, caught_gpu = 0;
            for (int i = 0; i < n; ++i) {
                const EnvState& a = cpu[i].frames.back();
                same += a.outcome == gpu[i].outcome;
                caught += a.outcome == CAUGHT;
                caught_gpu += gpu[i].outcome == CAUGHT;
            }
            bool ok = same >= n - 6 && caught >= n * 85 / 100;
            fails += !ok;
            std::printf("  [%s] %-5s level %d: caught %d of %d, GPU %d, same outcome %d, %.2f s\n", ok ? "ok" : "FAIL",
                        who == 3 ? "agent" : "pilot", level, caught, n, caught_gpu, same, sec);
        }
    std::printf(fails ? "%d FAILED\n" : "All passed\n", fails);
    return fails != 0;
}
