#include "sim/env.h"
#include "sim/sim.h"
#include <chrono>
#include <cstdio>

static int fails = 0;
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}
static bool near_(float a, float b, float tol = 1e-3f) { return fabsf(a - b) <= tol; }

// An environment sitting perfectly on closed arms.
static EnvState seated(const SimConfig& c) {
    EnvState e;
    reset_env(c, e, SC_NOMINAL);
    e.pos = v3(c.world.catch_x, 0, c.world.rail_z - c.world.pin_z);
    e.vel = e.omega = v3(0, 0, 0);
    e.q = quat(1, 0, 0, 0);
    e.arm_angle = 0;
    return e;
}

int main() {
    SimConfig c;
    c.scripted = 1;

    std::printf("Geometry\n");
    Box b = upright_box(0, 0, 6, 146);
    check(near_(segment_box_dist(v3(16, 0, 50), v3(16, 0, 110), b), 10), "segment beside a box");
    check(near_(segment_box_dist(v3(0, 0, 156), v3(0, 0, 200), b), 10), "segment above a box");
    check(near_(segment_box_dist(v3(-50, 0, 50), v3(50, 0, 60), b), 0), "segment through a box");
    check(near_(segment_box_dist(v3(9, 10, 20), v3(9, 10, 90), b), 5), "segment near an edge (3-4-5)");

    std::printf("Catch conditions, one broken at a time\n");
    EnvState e = seated(c);
    check(check_collision(c, e) == RUNNING, "seated booster touches nothing");
    check_catch(c, e); check(e.cond == COND_ALL, "seated booster meets every condition");
    e = seated(c); e.pos.z += 1.1f; check_catch(c, e); check(e.cond == (COND_ALL & ~COND_HEIGHT), "1.1 m high fails height only");
    e = seated(c); e.vel.x = 1.1f; check_catch(c, e); check(e.cond == (COND_ALL & ~COND_SPEED), "1.1 m/s fails speed only");
    e = seated(c); e.omega.z = 2.1f * kDeg; check_catch(c, e); check(e.cond == (COND_ALL & ~COND_RATE), "2.1 deg/s fails rate only");
    e = seated(c); e.arm_angle = 5 * kDeg; check_catch(c, e); check(e.cond == (COND_ALL & ~COND_PINS), "open arms fail pins only");
    e = seated(c); e.q = axis_angle(v3(0, 1, 0), 3.2f * kDeg); e.pos = e.pos + v3(0, 0, c.world.pin_z) - rotate(e.q, v3(0, 0, c.world.pin_z));
    check_catch(c, e); check(e.cond == (COND_ALL & ~COND_TILT), "3.2 deg tilt fails tilt only");

    std::printf("Hold timer\n");
    e = seated(c);
    int r = RUNNING;
    for (int i = 0; i < 49; ++i) r = check_catch(c, e);
    check(r == RUNNING, "0.49 s is not a catch");
    EnvState glitch = e; glitch.vel.z = 2; check_catch(c, glitch);
    check(glitch.hold_steps == 0, "one bad step resets the timer");
    check(check_catch(c, e) == CAUGHT, "0.50 s is a catch");

    const int n = 65536, steps = (int)(c.max_time / c.dt) + 1;
    std::printf("Scenarios on the GPU (%d environments)\n", n);
    BatchSim sim(n, c);
    sim.sync();
    auto t0 = std::chrono::steady_clock::now();
    for (int s = 0; s < steps; s += 50) sim.step(50);
    sim.sync();
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    auto all = sim.read_all();

    long long total = 0;
    int wrong = 0;
    for (auto& s : all) { total += s.step; wrong += s.outcome != scenario_info(s.scenario).expected; }
    for (int i = 0; i < SC_COUNT; ++i) {
        EnvState h;
        reset_env(c, h, i);
        while (h.outcome == RUNNING) step_env(c, h);
        ScenarioInfo info = scenario_info(i);
        char msg[160];
        std::snprintf(msg, sizeof msg, "%-22s %-14s t=%5.2f s", info.name, outcome_name(all[i].outcome), all[i].step * c.dt);
        check(all[i].outcome == info.expected, msg);
        if (h.outcome != all[i].outcome || std::abs(h.step - all[i].step) > 1) check(false, "  CPU reference disagrees");
    }
    check(wrong == 0, "all environments in the batch agree");
    std::printf("  %.1f M env-steps/s (scripted motion)\n", total / sec / 1e6);
    std::printf(fails ? "\n%d FAILED\n" : "\nAll passed\n", fails);
    return fails != 0;
}
