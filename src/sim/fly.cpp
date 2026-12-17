#include "sim/fly.h"
#include "sim/env.h"
#include <algorithm>
#include <atomic>
#include <thread>

static Recording fly(const SimConfig& cfg, int id, unsigned seed, const std::function<Action(const Obs&)>& act) {
    Recording r;
    r.cfg = cfg;
    EnvState e;
    reset_env(cfg, e, id, seed);
    r.frames.push_back(e);
    const int steps = (int)std::ceil(cfg.max_time / cfg.dt) + 1;
    const bool agent = cfg.autopilot == 3 && !cfg.scripted;
    Action a = no_action();
    for (int s = 0; s < steps && e.outcome == RUNNING; ++s) {
        if (cfg.scripted || cfg.autopilot == 1) step_env(cfg, e);
        else {
            if (agent && s % cfg.action_repeat == 0) a = act(observe(cfg, e));
            step_env(cfg, e, a);
        }
        if (s % 2 == 1 || e.outcome != RUNNING) r.frames.push_back(e);
    }
    return r;
}

std::vector<Recording> fly_attempts(const SimConfig& cfg, int n, unsigned seed, const std::function<Action(const Obs&)>& act) {
    std::vector<Recording> out(n);
    std::atomic<int> next{0};
    std::vector<std::thread> team;
    const int size = std::min(n, std::max(1, (int)std::thread::hardware_concurrency()));
    for (int t = 0; t < size; ++t)
        team.emplace_back([&] {
            for (int i; (i = next++) < n;) out[i] = fly(cfg, i, seed, act);
        });
    for (std::thread& t : team) t.join();
    return out;
}
