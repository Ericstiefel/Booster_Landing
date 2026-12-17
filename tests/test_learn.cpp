// Checks the learner: starting points, gradient, saving, and that it really learns.
#include "learn/evaluate.h"
#include <cstdio>

static int fails = 0;
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}

int main() {
    SimConfig c;
    c.autopilot = 0;

    std::printf("Starting points\n");
    StartBank bank;
    bank.fill(c, {LEVEL_EASY, LEVEL_HARD}, 512, 3);
    {
        bank.view.span = 5;
        bank.view.whole = 0;
        BatchSim sim(2048, c);
        sim.start_from(bank, 1);
        int running = 0, near_by = 0;
        for (const EnvState& e : sim.read_all()) {
            running += e.outcome == RUNNING && e.earned == 0;
            near_by += length(v3(e.pos.x - c.world.catch_x, e.pos.y, e.pos.z + c.world.pin_z - c.world.rail_z)) < 120;
        }
        check(running == 2048, "every attempt is still flying");
        check(near_by == 2048, "5 s before a catch means within 120 m of it");
        bank.view.whole = 1;
        sim.start_from(bank, 1);
        int top = 0;
        for (const EnvState& e : sim.read_all()) top += e.step == 0 && e.pos.z > 900;
        check(top == 2048, "whole attempts begin at the top");
    }

    std::printf("Network\n");
    bank.view.span = 3;
    bank.view.whole = 0;
    BatchSim sim(4096, c);
    sim.start_from(bank, 2);
    PpoConfig pc;
    pc.steps = 32;
    pc.minibatch = 16384;
    {
        Ppo ppo(sim, pc, 4);
        ppo.collect();
        float wrong = ppo.check_gradient();
        std::printf("       largest error of the gradient: %.2f%%\n", 100 * wrong);
        check(wrong < 0.03f, "the gradient matches the measured slope of the loss");

        Checkpoint a = ppo.checkpoint(), b;
        a.span = 7;
        check(a.save("test_learn.policy").empty() && b.load("test_learn.policy").empty(), "an agent can be saved and loaded");
        std::remove("test_learn.policy");
        check(a.weights == b.weights && a.mean == b.mean && a.var == b.var && b.span == 7, "and comes back the same");

        // The viewer flies on the CPU; it must do what training measured on the GPU.
        ppo.act(sim);
        auto obs = sim.read_observations();
        auto gpu = sim.read_actions();
        float apart = 0;
        for (int i = 0; i < 4096; i += 8) {
            Action u = b.act(obs[i]);
            for (int k = 0; k < ACT_COUNT; ++k) apart = maxf(apart, fabsf(u.u[k] - gpu[i].u[k]));
        }
        std::printf("       largest difference between CPU and GPU: %.5f\n", apart);
        check(apart < 1e-3f, "CPU and GPU choose the same actions");
    }

    std::printf("Learning\n");
    {
        Ppo ppo(sim, pc, 5);
        sim.start_from(bank, 3);
        auto rate = [&](int rounds) {
            sim.stats();
            for (int k = 0; k < rounds; ++k) { ppo.collect(); ppo.update(); }
            BatchStats s = sim.stats();
            return (float)s.ended[CAUGHT] / maxf((float)s.attempts(), 1.0f);
        };
        float before = rate(6);
        rate(90);
        float after = rate(6);
        std::printf("       catches from the last 3 s: %.1f%% at first, %.1f%% after 100 rounds\n", 100 * before, 100 * after);
        check(after > before + 0.15f, "practice makes it better");
    }
    std::printf(fails ? "\n%d FAILED\n" : "\nAll passed\n", fails);
    return fails != 0;
}
