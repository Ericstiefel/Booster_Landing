// One environment: reset and step. Everything here runs on both CPU and GPU.
#pragma once
#include "sim/pilot.h"
#include "sim/scenarios.h"

// Where this attempt starts: the fixed point, or a random one over the area.
HD void place_booster(const SimConfig& c, EnvState& e) {
    const SpawnConfig& s = c.spawn;
    e.pos = s.pos;
    e.vel = s.vel;
    e.q = quat(1, 0, 0, 0);
    e.omega = v3(0, 0, 0);
    if (s.area <= 0) return;
    auto disc = [&](float radius, int k) {  // evenly spread over a disc
        float r = radius * sqrtf(uniform01(e.seed, 0, k)), a = 2 * kPi * uniform01(e.seed, 0, k + 1);
        return v3(r * cosf(a), r * sinf(a), 0);
    };
    V3 from = disc(s.area, 300), to = disc(s.miss, 302);
    float extra = s.extra_height * uniform01(e.seed, 0, 304), t;
    e.pos.z = s.pos.z + extra;
    if (s.closest > 0) {  // far out: push the disc outward into a ring, and aim for the entry point
        float r = length(from);
        from = from * ((s.closest + (s.area - s.closest) * r / s.area) / maxf(r, 1.0f));
        to = to + v3(c.approach.entry.x - c.world.catch_x, c.approach.entry.y, 0);
        e.vel.z = s.vel.z - s.per_metre * extra;
        t = (e.pos.z - c.approach.entry.z) / -e.vel.z;  // drag slows it along its path, so the slope holds
    } else {
        e.vel.z = -sqrtf(s.vel.z * s.vel.z + 2 * 9.8f * extra);  // still slowing at about 1 g
        t = (e.pos.z - c.world.rail_z + c.world.pin_z) / -e.vel.z;
    }
    e.pos.x = c.world.catch_x + from.x;
    e.pos.y = from.y;
    e.vel.x = (to.x - from.x) / t;
    e.vel.y = (to.y - from.y) / t;
    // Falling tail first, straight along its path.
    V3 up = normalize(e.vel * -1.0f), axis = cross(v3(0, 0, 1), up);
    float tilt = length(axis);
    if (tilt > 1e-5f) e.q = axis_angle(axis * (1 / tilt), acosf(clampf(up.z, -1, 1)));
}

// Scripted: id picks the flight. Otherwise id and seed pick the weather.
HD void reset_env(const SimConfig& c, EnvState& e, int id, unsigned seed = 1) {
    e.scenario = id;
    e.arm_angle = c.world.arm_open_angle;
    e.carriage_z = c.world.rail_z;
    e.hold_steps = e.step = e.cond = e.pins_above = e.touched = e.starts = e.relights = e.lit = e.failed = 0;
    e.phase = PH_COAST;
    e.earned = 0;
    e.ceiling = c.approach.ceiling;
    e.time_limit = c.max_time;
    e.outcome = RUNNING;
    e.seed = hash_u(seed, (unsigned)id, 7);

    FlightState& f = e.f;
    f.prop = c.vehicle.landing_prop;
    UNROLL for (int i = 0; i < kEngines; ++i) { f.level[i] = f.rest[i] = 0; f.life[i] = 1e6f; }
    for (int i = 0; i < 3; ++i) f.gimbal[i] = 0;
    for (int i = 0; i < 4; ++i) f.fin[i] = 0;
    for (int i = 0; i < kHeatZones; ++i) f.temp[i] = c.heat.ambient;
    f.peak[0] = f.peak[1] = c.heat.ambient;
    f.load = f.impact = f.bend = f.strain = f.spun = f.wear = f.astray = 0;
    draw_wind(c.wind, e);

    if (c.scripted) {
        f.wind[0] = f.wind[1] = f.aloft[0] = f.aloft[1] = 0;
        if (id == SC_ARMS_PARKED_LOW) e.carriage_z -= 20.0f;
        apply_scenario(c, e, 0.0f);
        return;
    }
    const VehicleConfig& v = c.vehicle;
    float chance = v.fail_min + (v.fail_max - v.fail_min) * uniform01(e.seed, 0, 199);
    UNROLL for (int i = 0; i < kEngines; ++i)
        if (uniform01(e.seed, 0, 200 + i) < chance)
            f.life[i] = (i < 3 ? v.fail_centre : v.fail_ring) * uniform01(e.seed, 0, 220 + i);
    place_booster(c, e);
}

// The pins, seen from the catch point.
HD V3 pins_off(const WorldConfig& w, const EnvState& e) {
    return e.pos + rotate(e.q, v3(0, 0, w.pin_z)) - v3(w.catch_x, 0, w.rail_z);
}
// How far `p`, seen from the catch point, is outside the open side, m; negative inside it.
HD float off_side(const SimConfig& c, V3 p) { return 0.7071f * (fabsf(p.y) - p.x - c.approach.apex); }

// Adds up rough handling that the reward punishes.
HD void track_handling(const SimConfig& c, EnvState& e) {
    const RewardConfig& r = c.reward;
    auto over = [](float x, float limit) { return clampf(x / limit - 1, 0.0f, 1.0f); };
    e.f.strain += (over(e.f.load, r.max_load) + over(e.f.bend, r.max_bend)) * c.dt;
    e.f.spun += over(length(e.omega), r.max_spin) * c.dt;
    if (e.ceiling > 0) {
        V3 p = pins_off(c.world, e);
        if (p.z < e.ceiling) e.f.astray += clampf(off_side(c, p) / 20, 0.0f, 1.0f) * c.dt;
    }
}

// One simulation step. Finished environments stay frozen.
HD void step_env(const SimConfig& c, EnvState& e, const Action& a) {
    if (e.outcome != RUNNING) return;
    e.step++;
    bool soft = true, burned = false;
    if (c.scripted) {
        apply_scenario(c, e, e.step * c.dt);
    } else {
        soft = step_dynamics(c, e, a);
        burned = step_heat(c, e);
        track_handling(c, e);
    }
    step_arms(c, e);
    int hit = check_collision(c, e);
    int res = check_catch(c, e);
    if (hit != RUNNING) e.outcome = hit;
    else if (!soft) e.outcome = CRASH_ARMS;
    else if (burned) e.outcome = BURNED_TOWER;
    else if (res != RUNNING) e.outcome = res;
    else if (e.step * c.dt >= e.time_limit) e.outcome = TIMEOUT;
}

HD Action no_action() {
    Action a;
    for (int i = 0; i < ACT_COUNT; ++i) a.u[i] = 0;
    return a;
}

// Same, flown by the reference pilot.
HD void step_env(const SimConfig& c, EnvState& e) {
    if (e.outcome != RUNNING) return;
    step_env(c, e, c.scripted ? no_action() : pilot(c, e));
}
