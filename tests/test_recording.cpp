#include "sim/env.h"
#include "sim/sim.h"
#include <cstdio>
#include <cstring>

static int fails = 0;
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}
static bool same(const EnvState& a, const EnvState& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

int main() {
    SimConfig c;
    c.scripted = 1;
    const int n = 4096, steps = (int)(c.max_time / c.dt) + 1;
    const std::vector<int> envs = {0, 4, 8, 4095};

    std::printf("Recording from a batch of %d\n", n);
    BatchSim plain(n, c), sim(n, c);
    sim.record(envs);
    plain.step(steps);
    for (int left = steps; left > 0; left -= 7) sim.step(left < 7 ? left : 7);  // not a multiple of the frame spacing

    bool unchanged = true;
    for (int i = 0; i < 64; ++i) unchanged &= same(plain.read(i), sim.read(i));
    check(unchanged, "recording does not change the simulation");

    for (size_t k = 0; k < envs.size(); ++k) {
        Recording r = sim.recording((int)k);
        EnvState end = sim.read(envs[k]);
        bool spaced = r.frames[0].step == 0, ended = true;
        for (size_t i = 1; i < r.frames.size(); ++i) {
            int gap = r.frames[i].step - r.frames[i - 1].step;
            bool last = i + 1 == r.frames.size();
            spaced &= last ? (gap >= 1 && gap <= 2) : gap == 2;
            ended &= last || r.frames[i].outcome == RUNNING;
        }
        char msg[128];
        std::snprintf(msg, sizeof msg, "env %-4d %-13s %4zu frames, evenly spaced, ends on the result", envs[k],
                      outcome_name(end.outcome), r.frames.size());
        check(spaced && ended && same(r.frames.back(), end), msg);
    }

    Recording r = sim.recording(0);
    std::printf("Interpolation\n");
    EnvState a = r.frames[100], b = r.frames[101], m = r.sample((a.step + 1) * c.dt);
    check(fabsf(m.pos.z - 0.5f * (a.pos.z + b.pos.z)) < 1e-3f, "halfway between two frames");
    check(same(r.sample(-1), r.frames.front()) && same(r.sample(1e6f), r.frames.back()), "clamped at both ends");

    std::printf("Log file\n");
    const char* path = "test_recording.tmp.rlog";
    Recording l;
    check(r.save(path).empty() && l.load(path).empty() && l.frames.size() == r.frames.size() &&
              !std::memcmp(l.frames.data(), r.frames.data(), r.frames.size() * sizeof(EnvState)) &&
              !std::memcmp(&l.cfg, &r.cfg, sizeof l.cfg), "survives a save and load");
    FILE* f = std::fopen(path, "wb");
    std::fputs("not a log at all, just some text", f);
    std::fclose(f);
    check(!l.load(path).empty() && l.frames.size() == r.frames.size(), "rejects a bad file and keeps the old data");
    std::remove(path);
    check(!l.load(path).empty(), "reports a missing file");

    sim.reset();
    sim.step(10);
    check(sim.recording(0).frames.size() == 6, "reset starts a fresh recording");

    std::printf(fails ? "\n%d FAILED\n" : "\nAll passed\n", fails);
    return fails != 0;
}
