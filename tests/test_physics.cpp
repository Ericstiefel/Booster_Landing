// Checks the flight physics against textbook values and conservation laws, then
// flies the reference pilot through random weather on the GPU.
#include "sim/env.h"
#include "sim/sim.h"
#include <chrono>
#include <cstdio>
#include <initializer_list>

static int fails = 0;
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}
static void check(bool ok, const char* what, float got, float want) {
    char s[200];
    std::snprintf(s, sizeof s, "%-46s %.5g (expected %.5g)", what, got, want);
    check(ok, s);
}
static bool close_(float a, float b, float rel) { return fabsf(a - b) <= rel * fabsf(b); }

// Hanging in still air well away from the tower.
static EnvState floating(const SimConfig& c) {
    EnvState e;
    reset_env(c, e, 0);
    e.pos = v3(5000, 0, 3000);
    e.vel = e.omega = v3(0, 0, 0);
    return e;
}
// One setting for the centre engines, another for the middle ring.
static void rings(float* x, float centre, float ring) {
    for (int i = 0; i < kEngines; ++i) x[i] = i < 3 ? centre : ring;
}
static V3 cg_vel(const SimConfig& c, const EnvState& e) {
    return e.vel + cross(e.omega, rotate(e.q, v3(0, 0, mass_props(c.vehicle, e.f.prop).cg)));
}
static EnvState fly(const SimConfig& c, int id, unsigned seed = 1) {
    EnvState e;
    reset_env(c, e, id, seed);
    while (e.outcome == RUNNING) step_env(c, e);
    return e;
}
static void summary(const char* what, const std::vector<EnvState>& all) {
    int n[OUTCOME_COUNT] = {};
    for (auto& e : all) n[e.outcome]++;
    std::printf("  %-34s", what);
    for (int i = 0; i < OUTCOME_COUNT; ++i)
        if (n[i]) std::printf(" %s %.1f%% ", outcome_name(i), 100.0 * n[i] / all.size());
    std::printf("\n");
}

int main() {
    SimConfig c;
    const VehicleConfig& v = c.vehicle;
    SimConfig calm = c;
    calm.wind.max_mph = calm.wind.max_aloft = 0;

    std::printf("Atmosphere (US Standard 1976)\n");
    Air a = atmosphere(0);
    check(close_(a.density, 1.2250f, 1e-3f), "density at sea level, kg/m^3", a.density, 1.2250f);
    a = atmosphere(10000);
    check(close_(a.density, 0.41351f, 2e-3f), "density at 10 km", a.density, 0.41351f);
    check(close_(a.sound, 299.53f, 2e-3f), "speed of sound at 10 km, m/s", a.sound, 299.53f);
    a = atmosphere(50000);
    check(close_(a.pressure, 79.78f, 5e-3f), "pressure at 50 km, Pa", a.pressure, 79.78f);

    std::printf("Engines\n");
    float sl = engine_thrust(v, 1, 101325), vac = engine_thrust(v, 1, 0), flow = engine_flow(v, 1);
    check(close_(sl, 2.256e6f, 1e-4f), "sea-level thrust, N", sl, 2.256e6f);
    check(close_(vac / flow / kG0, 347, 1e-4f), "vacuum specific impulse, s", vac / flow / kG0, 347);
    {
        // Burn in vacuum, then compare the speed gained with the rocket equation.
        SimConfig s = calm;
        EnvState e = floating(s);
        e.pos.z = 200000;
        Action act = no_action();
        for (int i = 0; i < 3; ++i) act.u[ACT_ENGINE0 + i] = 1;
        V3 start = cg_vel(s, e);
        float m0 = v.dry_mass + e.f.prop, fall = 0;
        for (int i = 0; i < 1000; ++i) {
            MassProps m = mass_props(v, e.f.prop);
            fall += gravity(e.pos + v3(0, 0, m.cg), e.vel).z * s.dt;
            step_dynamics(s, e, act);
        }
        float dv = cg_vel(s, e).z - start.z - fall, want = 347 * kG0 * logf(m0 / (v.dry_mass + e.f.prop));
        check(close_(dv, want, 2e-3f), "rocket equation over a 10 s burn, m/s", dv, want);
    }

    std::printf("Rigid body\n");
    {
        SimConfig s = calm;
        EnvState e = floating(s);
        e.pos.z = 400000;
        e.omega = v3(0.2f, 0.05f, 0.3f);
        auto spin = [&](const EnvState& x) {
            MassProps m = mass_props(v, x.f.prop);
            V3 w = rotate(conj(x.q), x.omega);
            return rotate(x.q, v3(m.It * w.x, m.It * w.y, m.Iz * w.z));
        };
        V3 L0 = spin(e);
        for (int i = 0; i < 3000; ++i) step_dynamics(s, e, no_action());
        check(length(spin(e) - L0) < 5e-3f * length(L0), "tumbling keeps its angular momentum for 30 s",
              length(spin(e) - L0) / length(L0), 0);
    }
    {
        SimConfig s = calm;
        EnvState e = floating(s);
        e.pos.z = 1000;
        e.vel.z = -200;
        for (int i = 0; i < 5000; ++i) { step_dynamics(s, e, no_action()); e.pos.z = 1000; }
        MassProps m = mass_props(v, e.f.prop);
        Loads L = no_loads();
        aero_loads(v, s.world, e.f, atmosphere(1000 + m.cg), rotate(conj(e.q), cg_vel(s, e)), v3(0, 0, 0), 0, m.cg, L);
        EnvState t = e;
        for (int i = 0; i < 4000; ++i) { step_dynamics(s, t, no_action()); t.pos.z = 1000; }
        L = no_loads();
        aero_loads(v, s.world, t.f, atmosphere(1000 + m.cg), rotate(conj(t.q), cg_vel(s, t)), v3(0, 0, 0), 0, m.cg, L);
        float drag = rotate(t.q, L.force).z, weight = m.mass * 9.79f;
        check(close_(drag, weight, 0.01f), "drag balances weight at terminal speed, N", drag, weight);
        std::printf("       terminal speed at 1 km: %.0f m/s\n", -cg_vel(s, t).z);
    }

    std::printf("Controls push the right way\n");
    {
        EnvState e = floating(calm);
        rings(e.f.level, 0.8f, 0);
        Action act = no_action();
        rings(act.u, 0.6f, 0);
        act.u[ACT_GIMBAL_X] = 0.3f;
        for (int i = 0; i < 50; ++i) step_dynamics(calm, e, act);
        check(e.omega.y < -0.005f, "gimbal +x pushes the tail +x, so the nose leans -x");
        e = floating(calm);
        rings(e.f.level, 0.8f, 0);
        act.u[ACT_GIMBAL_X] = 0;
        act.u[ACT_GIMBAL_ROLL] = 0.3f;
        for (int i = 0; i < 50; ++i) step_dynamics(calm, e, act);
        check(e.omega.z > 0.005f && fabsf(e.omega.x) < 1e-3f, "engine swirl rolls without pitching");
        e = floating(calm);
        e.vel.z = -200;
        act = no_action();
        for (int i = 0; i < 4; ++i) act.u[ACT_FIN0 + i] = 0.5f;
        for (int i = 0; i < 50; ++i) step_dynamics(calm, e, act);
        check(e.omega.z > 0.01f, "all fins + rolls counter-clockwise");
    }

    std::printf("Separate engines\n");
    {
        // Light each engine alone and compare its twist with thrust times offset.
        bool twist = true, alone = true;
        for (int k = 0; k < kEngines; ++k) {
            EnvState e = floating(calm);
            Action act = no_action();
            act.u[ACT_ENGINE0 + k] = 1;
            for (int i = 0; i < 200; ++i) step_actuators(calm, e, act);
            for (int i = 0; i < kEngines; ++i) alone &= (i == k) == (e.f.level[i] > 0);
            Loads L = no_loads();
            float T = engine_loads(v, e, 101325, 29, L);
            V3 p = engine_pos(v, k);
            twist &= close_(T, v.thrust_sl, 1e-3f) && fabsf(L.torque.x - p.y * T) < 1e3f && fabsf(L.torque.y + p.x * T) < 1e3f;
        }
        check(alone, "each throttle lights only its own engine");
        check(twist, "each engine twists the booster by thrust x offset");

        EnvState e = floating(calm);
        Action act = no_action();
        rings(act.u, 1, 1);
        for (int i = 0; i < 200; ++i) step_actuators(calm, e, act);
        Loads L = no_loads();
        float T = engine_loads(v, e, 101325, 29, L);
        check(close_(T, 13 * v.thrust_sl, 1e-3f), "all 13 at full thrust, N", T, 13 * v.thrust_sl);
        check(length(L.torque) < 1e-3f * T, "and evenly lit, they do not twist it");

        e = floating(calm);
        act = no_action();
        for (int i = 0; i < kEngines; ++i) act.u[i] = engine_pos(v, i).x > 0.1f ? 0.8f : 0.2f;
        for (int i = 0; i < 300; ++i) step_dynamics(calm, e, act);
        check(e.omega.y < -0.02f && fabsf(e.omega.x) < 0.02f * fabsf(e.omega.y), "more thrust on the +x side tips the nose to -x");

        e = floating(calm);
        rings(act.u, 1, 1);
        e.failed = 1 << 5 | 1 << 12;
        for (int i = 0; i < 200; ++i) step_actuators(calm, e, act);
        check(close_(burning(e), 11, 1e-3f) && e.f.level[5] == 0 && e.f.level[12] == 0, "dead engines stay off", burning(e), 11);
        check(e.starts == 11, "engine starts are counted once each", (float)e.starts, 11);

        // Flick each engine on for 2 s in near vacuum. The spin it leaves should be its
        // thrust times its offset, added up over the burn.
        float worst = 0;
        for (int k = 0; k < kEngines; ++k) {
            e = floating(calm);
            e.pos.z = 150000;
            V3 want = v3(0, 0, 0), p = engine_pos(v, k);
            for (int i = 0; i < 300; ++i) {
                act = no_action();
                act.u[ACT_ENGINE0 + k] = i < 200 ? 1.0f : -1.0f;
                step_dynamics(calm, e, act);
                want = want + v3(p.y, -p.x, 0) * (engine_thrust(v, e.f.level[k], 0) * calm.dt / mass_props(v, e.f.prop).It);
            }
            worst = maxf(worst, length(rotate(conj(e.q), e.omega) - want) / length(want));
        }
        check(worst < 0.03f, "flicking any one engine leaves the spin it should", worst, 0);

        // Flick an engine at different speeds: every start must wait for the last shutdown.
        bool waits = true, whole = true;
        for (int half : {5, 10, 20, 50, 100, 200}) {
            e = floating(calm);
            int last = -100000;
            for (int i = 0; i < 3000; ++i) {
                act = no_action();
                act.u[ACT_ENGINE0] = i / half % 2 ? -1.0f : 0.5f;
                float was = e.f.level[0];
                int starts = e.starts;
                bool cut = act.u[ACT_ENGINE0] < 0 && was > 0 && e.f.rest[0] <= 0;
                step_actuators(calm, e, act);
                if (e.starts > starts) waits &= i - last >= (int)(v.relight_time / calm.dt) - 1;
                if (cut) last = i;
                if (e.f.rest[0] > 0) whole &= e.f.level[0] <= was;
            }
        }
        check(waits, "an engine cannot relight until well after its shutdown");
        check(whole, "and a shutdown always runs to the end");

        // Hold random settings for a moment, over and over.
        bool sane = true;
        float off = 0;
        for (int id = 0; id < 50; ++id) {
            e = floating(calm);
            float used = 0;
            for (int i = 0; i < 1500; ++i) {
                for (int k = 0; k < ACT_COUNT; ++k) act.u[k] = 2 * uniform01(id + 1, i / 20, k) - 1;
                step_dynamics(calm, e, act);
                used += engine_flow(v, 1) * burning(e) * calm.dt;
            }
            float n = sqrtf(e.q.w * e.q.w + e.q.x * e.q.x + e.q.y * e.q.y + e.q.z * e.q.z);
            sane &= fabsf(n - 1) < 1e-4f && length(e.vel) < 500 && length(e.omega) < 3;
            off = maxf(off, fabsf(v.landing_prop - e.f.prop - used) / used);
        }
        check(sane, "15 s of random controls never breaks the motion");
        check(off < 2e-3f, "and burns the propellant it should", off, 0);
    }

    std::printf("Separate fins\n");
    {
        const V3 fall = v3(0, 0, -200);
        auto push = [&](const float (&deg)[4], V3 u) {
            EnvState e = floating(calm);
            for (int i = 0; i < 4; ++i) e.f.fin[i] = deg[i] * kDeg;
            Loads L = no_loads();
            aero_loads(v, calm.world, e.f, atmosphere(0), u, v3(0, 0, 0), 0, 29, L);
            return L;
        };
        bool spaced = true, way = true, same = true;
        for (int i = 0; i < 4; ++i) {
            spaced &= fabsf(fabsf(fin_dir(i).y) - cosf(30 * kDeg)) < 1e-4f;
            float one[4] = {};
            one[i] = 10;
            Loads L = push(one, fall);
            V3 t = cross(v3(0, 0, 1), fin_dir(i));
            float F = dot(L.force, t);
            way &= F > 1e4f && fabsf(dot(L.force, fin_dir(i))) < 0.01f * F && close_(L.torque.z, F * v.fin_r, 0.01f);
            // The twist also holds the extra drag out at the end of the fin.
            V3 level = cross(v3(0, 0, v.fin_z - 29), L.force);
            same &= dot(v3(L.torque.x, L.torque.y, 0), normalize(level)) > 0.95f * length(level);
        }
        check(spaced, "each fin sits 30 degrees from a catch pin");
        check(way, "each fin alone pushes sideways and rolls by force x arm");
        check(same, "and tips the booster from the top");
        Loads x = push({-10, -10, 10, 10}, fall), y = push({10, -10, -10, 10}, fall), r = push({10, 10, 10, 10}, fall);
        check(fabsf(x.torque.z) < 1e3f && fabsf(y.torque.z) < 1e3f, "opposite pairs lean the booster without rolling it");
        check(length(v3(r.force.x, r.force.y, 0)) < 1e2f, "all four together roll it without pushing");
        check(close_(x.force.x / y.force.y, 1.732f, 0.01f), "stronger toward the tower than across, ratio", x.force.x / y.force.y, 1.732f);
        Loads slow = push({-10, -10, 10, 10}, fall * 0.5f);
        check(close_(x.force.x / slow.force.x, 4, 0.02f), "twice the speed pushes four times as hard", x.force.x / slow.force.x, 4);
    }

    std::printf("Wind\n");
    {
        float top = 0, sum = 0, gust = 0;
        const int n = 2000;
        for (int i = 0; i < n; ++i) {
            EnvState e;
            reset_env(c, e, i);
            float w = length(mean_wind(c.wind, e.f, c.wind.ref_height)) / kMph;
            top = maxf(top, w);
            sum += w;
        }
        check(top <= 30.01f && top > 29, "strongest sustained wind, mph", top, 30);
        check(fabsf(sum / n - 15) < 0.6f, "average sustained wind, mph", sum / n, 15);
        EnvState e;
        reset_env(c, e, 0);
        e.f.wind[0] = 10; e.f.wind[1] = 0;
        const int steps = 2000000;
        double sq = 0;
        for (int i = 0; i < steps; ++i) { e.step = i; step_gust(c, e, 300, 100); sq += e.f.gust.z * e.f.gust.z; gust = maxf(gust, e.f.gust.x); }
        float want = 0.1f * 10 * powf(6.096f / 49, 0.14f);
        check(close_((float)sqrt(sq / steps), want, 0.05f), "vertical gust strength, m/s rms", (float)sqrt(sq / steps), want);
    }

    std::printf("Exhaust on the tower\n");
    {
        // Hold the booster still above something and time how long it survives.
        auto burn = [&](V3 pos, float centre, float ring) {
            EnvState e;
            reset_env(calm, e, 0);
            e.pos = pos;
            rings(e.f.level, centre, ring);
            for (int i = 1; i <= 6000; ++i) if (step_heat(calm, e)) return i * calm.dt;
            return 60.0f;
        };
        float H = c.world.tower_height;
        float over = burn(v3(0, 0, H + 20), 0.5f, 0), over13 = burn(v3(0, 0, H + 80), 0.6f, 0.6f);
        float beside = burn(v3(c.world.catch_x, 0, H + 5), 0.5f, 0), away = burn(v3(80, 0, H), 0.6f, 0.6f);
        std::printf("       3 engines 20 m over the tower: %.1f s   13 engines 80 m over: %.1f s\n", over, over13);
        std::printf("       3 engines over the open arms: %.1f s    13 engines 80 m to the side: %.1f s  (60 = survived)\n", beside, away);
        check(over < 10, "hovering over the tower destroys it");
        check(over13 < 10, "a 13-engine burn above the tower destroys it");
        check(beside >= 60 && away >= 60, "coming down beside the tower does not");
        V3 arm = v3(c.world.hinge_x, c.world.hinge_y, c.world.rail_z + 25) + arm_dir(1, c.world.arm_open_angle) * (0.45f * c.world.arm_length);
        float onto = burn(arm, 0.5f, 0);
        std::printf("       3 engines aimed at an arm 25 m below: %.1f s\n", onto);
        check(onto < 6, "aiming the engines at an arm destroys it");
    }

    std::printf("Smaller time steps give the same flight\n");
    {
        SimConfig fine = calm;
        fine.dt = 0.0025f;
        EnvState p = fly(calm, 0), q = fly(fine, 0);
        check(p.outcome == CAUGHT && q.outcome == CAUGHT, "caught at 10 ms and 2.5 ms steps");
        check(fabsf(p.step * calm.dt - q.step * fine.dt) < 0.3f, "catch time, s", p.step * calm.dt, q.step * fine.dt);
        check(fabsf(p.f.prop - q.f.prop) < 300, "propellant left, kg", p.f.prop, q.f.prop);
    }

    std::printf("The descent looks like a real one\n");
    {
        // Webcast telemetry: 13 engines light near 347 m/s, slow the booster at over
        // 50 m/s^2 to about 60 m/s, and the catch comes about 24 s after ignition.
        float burn = 0, pause = 0, lit = 0, peak = 0;
        const int flights = 200;
        for (int id = 0; id < flights; ++id) {
            EnvState e;
            reset_env(c, e, id);
            float start = -1, still = 0, before = e.vel.z;
            while (e.outcome == RUNNING) {
                step_env(c, e);
                if (start < 0 && e.phase != PH_COAST) { start = e.step * c.dt; lit += -e.vel.z / flights; }
                still = e.pos.z + c.world.pin_z > c.world.rail_z + 15 && e.vel.z > -5 ? still + c.dt : 0;
                pause = maxf(pause, still);
                if (e.phase == PH_BURN13) peak = maxf(peak, (e.vel.z - before) / c.dt);
                before = e.vel.z;
            }
            burn += (e.step * c.dt - start) / flights;
        }
        check(fabsf(lit - 347) < 20, "speed when the engines light, m/s", lit, 347);
        check(peak > 50 && peak < 75, "hardest braking, m/s^2", peak, 55);
        check(fabsf(burn - 24) < 4, "ignition to catch, s", burn, 24);
        check(pause < 1, "longest pause on the way down, s", pause, 0);
    }

    const int n = 16384;
    std::printf("Reference pilot on the GPU (%d random winds)\n", n);
    auto run = [&](const SimConfig& cfg, const char* name) {
        BatchSim sim(n, cfg);
        for (int s = 0; s < (int)(cfg.max_time / cfg.dt) + 1; s += 100) sim.step(100);
        auto all = sim.read_all();
        summary(name, all);
        return all;
    };
    auto all = run(c, "up to 30 mph (the limit)");
    int caught = 0, differ = 0;
    for (auto& e : all) caught += e.outcome == CAUGHT;
    // Rounding differs slightly, and a flight on the edge of a catch limit can settle
    // a little sooner on one side, so compare the flight itself and how it ends.
    float apart = 0;
    {
        BatchSim sim(200, c);
        sim.step(3000);
        auto mid = sim.read_all();
        for (int i = 0; i < 200; ++i) {
            EnvState h;
            reset_env(c, h, i);
            for (int k = 0; k < 3000; ++k) step_env(c, h);
            apart = maxf(apart, length(h.pos - mid[i].pos));
            while (h.outcome == RUNNING) step_env(c, h);
            differ += h.outcome != all[i].outcome;
        }
    }
    check(caught > 0.95 * n, "caught at least 95 %");
    check(differ == 0, "200 flights repeated on the CPU end the same", (float)differ, 0);
    check(apart < 0.2f, "and are in the same place after 30 s, m", apart, 0);

    SimConfig none = c;
    none.autopilot = 0;
    auto idle = run(none, "no control at all");
    int grounded = 0;
    V3 hit = idle[0].pos;
    for (auto& e : idle) grounded += e.outcome == CRASH_GROUND;
    std::printf("       comes down %.0f m from the tower at %.0f m/s\n", sqrtf(hit.x * hit.x + hit.y * hit.y), length(idle[0].vel));
    check(grounded == n, "an uncontrolled booster always misses the tower");

    {
        // Outside actions: a different one per environment, against the CPU.
        const int m = 64;
        BatchSim sim(m, none);
        std::vector<Action> act(m);
        for (int i = 0; i < m; ++i)
            for (int k = 0; k < ACT_COUNT; ++k) {
                act[i].u[k] = 2 * uniform01(9, i, k) - 1;
                if (i % 2 && k < kEngines) act[i].u[k] = -fabsf(act[i].u[k]);  // half never light
            }
        sim.set_actions(act);
        sim.step(300);
        auto got = sim.read_all();
        float worst = 0;
        int burned = 0;
        for (int i = 0; i < m; ++i) {
            EnvState h;
            reset_env(none, h, i);
            for (int k = 0; k < 300; ++k) step_env(none, h, act[i]);
            worst = maxf(worst, length(h.pos - got[i].pos));
            burned += (got[i].f.prop < none.vehicle.landing_prop) == (i % 2 == 0);
        }
        check(worst < 0.05f, "outside actions match the CPU after 3 s, m", worst, 0);
        check(burned == m, "only environments told to burn use propellant");
    }

    SimConfig s = c;
    s.wind.max_mph = 60;
    run(s, "up to 60 mph");
    s = c;
    s.vehicle.fail_min = s.vehicle.fail_max = 0.05f;
    run(s, "each engine 5% likely to shut off");
    s = c;
    s.spawn.pos.x = 0; s.spawn.vel.x = 0;
    run(s, "started right above the tower");

    std::printf("Levels\n");
    for (int l = 0; l < LEVEL_COUNT; ++l) {
        SimConfig g = c;
        set_level(g, l);
        BatchSim first(n, g);
        auto from = first.read_all();
        auto end = run(g, level_name(l));
        int won = 0, hurt = 0, hurt_won = 0, dead = 0, overhead = 0, sides[4] = {}, moved = 0;
        float far = 0, top = 0, gust = 0, path = 0;
        bool hidden = true;
        for (int i = 0; i < n; ++i) {
            const EnvState &a = from[i], &b = end[i];
            bool ok = b.outcome == CAUGHT;
            won += ok;
            if (b.failed) { ++hurt; hurt_won += ok; }
            for (int k = 0; k < kEngines; ++k) { dead += b.failed >> k & 1; hidden &= observe(g, a).v[OBS_READY + k] == 1; }
            float x = a.pos.x - g.world.catch_x, y = a.pos.y;
            float d = sqrtf(x * x + y * y);
            overhead += d < 100;
            ++sides[(x > 0) + 2 * (y > 0)];
            moved += length(a.pos - from[0].pos) > 0.01f;
            far = maxf(far, d);
            top = maxf(top, a.pos.z);
            gust = maxf(gust, sqrtf(a.f.wind[0] * a.f.wind[0] + a.f.wind[1] * a.f.wind[1]) / kMph);
            path = maxf(path, acosf(-a.vel.z / length(a.vel)) / kDeg);
        }
        std::printf("       starts up to %.0f m out and %.0f m up, path up to %.0f deg off vertical; wind up to %.0f mph\n", far, top, path, gust);
        check(won > (l >= LEVEL_HARD ? 0.90 : 0.99) * n, "caught, share", (float)won / n, l >= LEVEL_HARD ? 0.94f : 1.0f);
        if (l == LEVEL_REALISTIC) {
            int behind = 0, clean = 0;
            float nearest = 1e9f;
            for (int i = 0; i < n; ++i) {
                behind += from[i].pos.x < 0;
                clean += end[i].f.astray < 0.5f;
                nearest = minf(nearest, sqrtf(powf(from[i].pos.x - g.world.catch_x, 2) + powf(from[i].pos.y, 2)));
            }
            check(nearest > 1400 && top > 17000, "starts far out, nearest m", nearest, 1500);
            check(behind > 0.4 * n, "many of them behind the tower, share", (float)behind / n, 0.5f);
            check(clean > 0.85 * n, "and come in from the open side, share", (float)clean / n, 0.9f);
        }
        check(hidden, "the agent is not told which engines will fail");
        if (l < LEVEL_HARD) {
            check(moved == 0 && dead == 0, "always the same start, and no engine fails");
            g.autopilot = 0;
            auto drop = run(g, "  with no control");
            int ground = 0;
            for (auto& e : drop) ground += e.outcome == CRASH_GROUND;
            check(ground == n, "which misses the tower if nobody flies it");
        } else {
            std::printf("       %.1f%% start within 100 m of straight overhead\n", 100.0 * overhead / n);
            std::printf("       an engine shut off in %.0f%% of attempts, and %.0f%% of those were still caught\n", 100.0 * hurt / n, 100.0 * hurt_won / hurt);
            int least = n;
            for (int k : sides) least = k < least ? k : least;
            check(least > 0.23 * n, "starts on every side, share in the rarest quarter", (float)least / n, 0.25f);
            check(fabsf((float)dead / (n * kEngines) - 0.037f) < 0.007f, "share of engines that shut off", (float)dead / (n * kEngines), 0.04f);
        }
    }

    BatchSim sim(65536, c);
    sim.sync();
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) sim.step(100);
    sim.sync();
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  %.1f M env-steps/s with full physics and the pilot\n", 65536.0 * 2000 / sec / 1e6);

    std::printf(fails ? "\n%d FAILED\n" : "\nAll passed\n", fails);
    return fails != 0;
}
