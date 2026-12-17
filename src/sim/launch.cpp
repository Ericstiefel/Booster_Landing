#include "sim/launch.h"
#include "sim/ascent.h"
#include <algorithm>
#include <atomic>
#include <thread>

StackState LaunchRecording::sample(float clock) const {
    const float step = (clock + cfg.stack.countdown) / cfg.sim.dt;
    auto hi = std::upper_bound(frames.begin(), frames.end(), step, [](float s, const StackState& e) { return s < (float)e.b.step; });
    if (hi == frames.begin()) return frames.front();
    if (hi == frames.end()) return frames.back();
    const StackState &a = *(hi - 1), &b = *hi;
    const float f = (step - a.b.step) / (float)(b.b.step - a.b.step);
    auto mix = [&](float x, float y) { return x + (y - x) * f; };
    StackState s = a;  // discrete fields come from the earlier frame
    s.b = blend(a.b, b.b, f);
    for (int i = 0; i < kOuterEngines; ++i) s.outer[i] = mix(a.outer[i], b.outer[i]);
    s.q = mix(a.q, b.q);
    s.mach = mix(a.mach, b.mach);
    s.alpha = mix(a.alpha, b.alpha);
    s.thrust = mix(a.thrust, b.thrust);
    return s;
}

LaunchRecording fly_launch(const LaunchConfig& cfg, int id, unsigned seed) {
    LaunchRecording r;
    r.cfg = cfg;
    StackState s;
    reset_stack(cfg, s, id, seed);
    r.frames.push_back(s);
    while (s.outcome == LAUNCHING) {  // StackConfig::max_time ends it at the latest
        const StackAction a = ascend(cfg, s);
        step_stack(cfg, s, a);
        if (s.b.step % 2 == 0 || s.outcome != LAUNCHING) r.frames.push_back(s);
    }
    return r;
}

std::vector<LaunchRecording> fly_launches(const LaunchConfig& cfg, int count, unsigned seed) {
    std::vector<LaunchRecording> all(count);
    std::atomic<int> next{0};
    auto work = [&] { for (int i; (i = next++) < count;) all[i] = fly_launch(cfg, i, seed); };
    std::vector<std::thread> crew(std::min(count, (int)std::max(1u, std::thread::hardware_concurrency())));
    for (auto& t : crew) t = std::thread(work);
    for (auto& t : crew) t.join();
    return all;
}
