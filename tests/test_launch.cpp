// Checks the full rocket: its size and mass, the countdown, and launches through random
// weather with and without engine failures, against the published flight timelines.
#include "sim/ascent.h"
#include "sim/launch.h"
#include <cstdio>
#include <cstring>

static int fails = 0;
static void check(bool ok, const char* what, float got, float lo, float hi) {
    if (!ok) ++fails;
    std::printf("  [%s] %-52s %.5g (%.5g to %.5g)\n", ok ? "ok" : "FAIL", what, got, lo, hi);
}
static void within(const char* what, float got, float lo, float hi) { check(got >= lo && got <= hi, what, got, lo, hi); }
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}

static int reached(const std::vector<LaunchRecording>& all) {
    int n = 0;
    for (auto& r : all) n += r.frames.back().outcome == AT_STAGING;
    return n;
}

int main() {
    LaunchConfig c;
    const VehicleConfig& v = c.sim.vehicle;

    std::printf("The rocket\n");
    const MassProps full = stack_mass(c, c.stack.prop), dry = stack_mass(c, 0);
    within("height, m", c.length(), 123.0f, 123.2f);
    within("mass at liftoff, t", full.mass / 1000, 5000, 5400);
    within("propellant is the difference, t", (full.mass - dry.mass) / 1000, 3399.5f, 3400.5f);
    within("thrust to weight at liftoff", 33 * v.thrust_sl / (full.mass * kG0), 1.35f, 1.55f);
    const Levels l = booster_levels(c, c.stack.prop);
    check(l.lox < c.stack.ch4_z && l.ch4 < c.sim.world.booster_length - 2, "full tanks fit inside the booster");
    const float area = kPi * c.stack.tank_radius * c.stack.tank_radius;
    check(c.ship.lox_z + c.ship.lox / (c.stack.lox_density * area) < c.ship.ch4_z &&
          c.ship.ch4_z + c.ship.ch4 / (c.stack.ch4_density * area) < c.ship.length - c.ship.nose_length, "and inside the ship");
    // A rod with the same mass spread evenly would have m L^2 / 12.
    within("inertia against a uniform rod", full.It / (full.mass * c.length() * c.length() / 12), 0.5f, 1.2f);

    std::printf("Laws of motion\n");
    {   // Nothing but gravity, high up and off the clamps: the centre of mass must fall freely.
        StackState s;
        LaunchConfig k = c;
        k.sim.wind.max_mph = k.sim.wind.max_aloft = 0;
        reset_stack(k, s, 0, 1);
        s.held = 0;
        s.b.pos = v3(0, 0, 150000);
        s.b.omega = v3(0.01f, 0.02f, 0);
        const V3 arm = v3(0, 0, full.cg), v0 = s.b.vel + cross(s.b.omega, arm);
        const float spin = length(s.b.omega);
        for (int i = 0; i < 1000; ++i) step_stack(k, s, no_stack_action());
        const V3 v1 = s.b.vel + cross(s.b.omega, rotate(s.b.q, arm));
        within("speed after falling for 10 s, m/s", v0.z - v1.z, 92.5f, 94.5f);  // g is 9.35 at 150 km
        within("spin is kept", length(s.b.omega) / spin, 0.999f, 1.001f);
    }
    {   // One outer engine dead: the thrust turns the rocket toward that side.
        StackState s;
        reset_stack(c, s, 0, 1);
        s.held = 0;
        s.b.pos = v3(0, 0, 100000);
        for (int i = 0; i < kOuterEngines; ++i) { s.outer[i] = i ? 1.0f : 0.0f; s.outer_lit |= 1 << i; }
        StackAction a = no_stack_action();
        for (float& u : a.outer) u = 1;
        for (int i = 0; i < 50; ++i) step_stack(c, s, a);
        check(rotate(s.b.q, v3(0, 0, 1)).x > 0, "leans toward a dead engine at +x");
        check(s.outer[0] == 0, "an outer engine that has stopped cannot light again");
    }

    std::printf("Countdown\n");
    {
        LaunchRecording r = fly_launch(c, 0, 1);
        check(stack_lit(r.sample(-3.2f)) == 0 && stack_lit(r.sample(-2.5f)) > 0, "engines light at T-3 s");
        check(stack_lit(r.sample(0)) == 33, "all 33 are burning at T-0");
        check(length(r.sample(1.9f).b.vel) == 0 && r.sample(2.5f).b.vel.z > 0, "the clamps hold until T+2 s");
        LaunchConfig k = c;  // every engine that fails does so early on
        k.sim.vehicle.fail_min = k.sim.vehicle.fail_max = 0.5f;
        k.stack.burn_time = 4;
        LaunchRecording bad = fly_launch(k, 0, 1);
        check(bad.frames.back().outcome == PAD_ABORT && length(bad.frames.back().b.vel) == 0, "too few engines: stays on the pad");
        LaunchRecording again = fly_launch(c, 0, 1);
        check(!std::memcmp(&again.frames.back().b.pos, &r.frames.back().b.pos, sizeof(V3)), "the same seed gives the same flight");
    }

    std::printf("200 launches, wind up to 30 mph\n");
    const int n = 200;
    std::vector<LaunchRecording> all = fly_launches(c, n, 5);
    float max_q = 0, cutoff = 0, height = 0, drift = 0, side = 0, load = 0;
    for (auto& r : all) {
        const StackState& end = r.frames.back();
        max_q += end.max_q_at / n;
        height += end.b.pos.z / n;
        for (auto& s : r.frames) {
            if (s.phase == LP_MECO) { cutoff += launch_clock(c, s) / n; break; }
        }
        for (auto& s : r.frames) {
            side = maxf(side, s.b.f.bend);
            load = maxf(load, s.b.f.load);
            const V3 d = s.b.pos - v3(c.sim.world.mount_x, c.sim.world.mount_y, 0);
            if (s.b.pos.z < c.sim.world.tower_height) drift = maxf(drift, sqrtf(d.x * d.x + d.y * d.y));
        }
    }
    check(reached(all) == n, "every one gets to staging");
    within("highest air pressure, s (real: 62)", max_q, 57, 67);
    within("main engine cutoff, s (real: 155 to 157)", cutoff, 152, 160);
    within("height at the end, km (Flight 5: 69)", height / 1000, 64, 72);
    within("farthest sideways beside the tower, m", drift, 0, 3);
    within("worst side load, share of the limit", side / c.stack.max_q_alpha, 0, 0.75f);
    within("hardest acceleration, g", load, 2, 2.5f);

    std::printf("200 launches, each engine with a 3 to 5 %% chance of failing\n");
    LaunchConfig k = c;
    set_level(k.sim, LEVEL_HARD);
    all = fly_launches(k, n, 6);
    int hurt = 0;
    for (auto& r : all) hurt += r.frames.back().outer_failed || r.frames.back().b.failed;
    within("flights that lost an engine", (float)hurt, 100, 180);
    within("of 200, get to staging", (float)reached(all), 196, 200);

    std::printf(fails ? "%d FAILED\n" : "All passed\n", fails);
    return fails != 0;
}
