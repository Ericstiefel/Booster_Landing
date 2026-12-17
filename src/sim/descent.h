// The ship on its way down, as physics only: air on the hull and the flaps, three engines,
// gas thrusters and the arms of Pad 1's tower. Something else holds the sticks: the guidance
// in home.cpp or a trained agent, which sees and is paid for what is at the end of this file.
// Shared by CPU and GPU, like the booster's env.h and agent.h.
//
// The ship is an EnvState too: engines 0-2 are its centre ones, the rest count as dead, and
// the flaps are where the booster has its fins (rad back from spread flat; 0 and 1 the aft
// pair at +y and -y, 2 and 3 the forward pair).
#pragma once
#include "sim/agent.h"
#include "sim/stack.h"

constexpr double kEarth = 6371000.0;  // m, radius

// Wide engines 3-5 sit between the centre ones.
HD V3 ship_engine_pos(int i) {
    const float a = 2 * kPi / 3 * (i % 3) + (i < 3 ? 0.0f : kPi / 3), r = i < 3 ? 0.95f : 2.85f;
    return v3(r * cosf(a), r * sinf(a), 2.3f);
}

HD MassProps home_mass(const LaunchConfig& c, float prop) {
    const ShipConfig& u = c.ship;
    const HomeConfig& h = c.home;
    const float share = u.lox / (u.lox + u.ch4);
    const float mass[4] = {u.dry_mass, prop * share, prop * (1 - share), h.dregs}, z[4] = {u.dry_cg_z, h.header_lox_z, h.header_ch4_z, u.lox_z + 1};
    MassProps m = {0, 0, 0, 0};
    for (int i = 0; i < 4; ++i) { m.mass += mass[i]; m.cg += mass[i] * z[i]; }
    m.cg /= m.mass;
    for (int i = 0; i < 4; ++i) {
        const float a = z[i] - m.cg;
        m.It += mass[i] * (a * a + (i ? 2.0f : u.gyration_t * u.gyration_t));
        m.Iz += mass[i] * (i ? 2.0f : u.gyration_z * u.gyration_z);
    }
    return m;
}

// Pad 1's tower in its own axes: the same as Pad 2's, with the ship's fittings for pins.
HD WorldConfig second_tower(const LaunchConfig& c) {
    WorldConfig w = c.sim.world;
    w.booster_length = c.ship.length;
    w.pin_z = c.home.pin_z;
    w.pin_r = c.home.pin_r;
    const V3 m = c.site.from_map(c.site.mount1);
    w.mount_x = m.x;
    w.mount_y = m.y;
    return w;
}

// Air on the ship falling broadside. u, w: velocity through the air and spin, body frame.
HD Loads ship_air(const LaunchConfig& c, const Air& air, V3 u, V3 w, float cg, const float flap[4]) {
    const HomeConfig& h = c.home;
    const ShipConfig& s = c.ship;
    const float R = c.sim.world.booster_radius, rho = 0.5f * air.density, sharp = clampf((length(u) / air.sound - 0.75f) / 0.6f, 0.0f, 1.0f);
    Loads L = no_loads();
    const float cd = h.body_cd + (h.body_cd_fast - h.body_cd) * sharp;
    const int n = 14;
    for (int i = 0; i < n; ++i) {
        const float dz = s.length / n, z = (i + 0.5f) * dz, t = clampf((z - s.length + s.nose_length) / s.nose_length, 0.0f, 1.0f);
        const float r = R * sqrtf(1 - t * t);
        const V3 v = u + cross(w, v3(0, 0, z - cg)), across = v3(v.x, v.y, 0);
        L.add(across * (-rho * cd * 2 * r * dz * length(across)), v3(0, 0, z), cg);
    }
    L.force.z -= rho * kPi * R * R * (u.z > 0 ? 0.25f + 0.5f * sharp : 0.9f) * fabsf(u.z) * u.z;
    for (int i = 0; i < 4; ++i) {
        const V3 span = flap_span(s, i, flap[i]), n2 = cross(v3(0, 0, 1), span);
        const V3 at = flap_span(s, i, 0) * R + span * 2.0f + v3(0, 0, i < 2 ? s.aft_flap_z : s.fwd_flap_z);
        const float vn = dot(u + cross(w, at - v3(0, 0, cg)), n2);
        L.add(n2 * (-rho * h.flap_cd * (i < 2 ? s.aft_flap_area : s.fwd_flap_area) * fabsf(vn) * vn), at, cg);
    }
    return L;
}

// Everything a descent needs to know, worked out once.
struct Descent {
    LaunchConfig c;
    // The same as if the ship were a booster at Pad 1's tower, for what they share: the arms,
    // collisions, what an agent sees and the score.
    SimConfig k;
    V3 shift;   // Pad 1's tower

    HD explicit Descent(const LaunchConfig& cfg) : c(cfg), k(cfg.sim), shift(cfg.site.tower1()) {
        const HomeConfig& h = c.home;
        const OrbitConfig& o = c.orbit;
        k.world = second_tower(c);
        VehicleConfig& v = k.vehicle;
        v.dry_mass = c.ship.dry_mass + h.dregs;
        v.landing_prop = h.prop;
        v.thrust_sl = o.thrust_sl - h.nozzle_area * 101325.0f;
        v.isp_vac = o.isp_sl;
        v.isp_sl = v.isp_vac * v.thrust_sl / o.thrust_sl;
        v.min_throttle = h.min_throttle;
        v.gimbal_max = o.gimbal_max;
        v.fin_max = h.flap_max;
        v.engine_z = 2.3f;
        k.approach.ceiling = 0;
        k.contact.max_touchdown = h.max_touchdown;
        RewardConfig& r = k.reward;
        r.brake = h.brake;
        r.fuel_budget = h.fuel_budget;
        r.max_spin = h.max_spin;
        k.max_time = h.agent_time;
    }
    HD V3 target() const { return shift + v3(c.sim.world.catch_x, 0, c.sim.world.rail_z); }
};

// What can be moved. Everything slews at its own pace toward this.
struct ShipSticks {
    float level[3];   // 0 = off, else throttle
    float gimbal[2];  // rad, push the tail toward body +x / +y
    float flap[4];    // rad
    float gas[3];     // -1..1 of the thrusters' torque about each body axis
};

// What is felt on the way, for display and guidance.
struct ShipFeel { float q, mach, thrust; };

// One step of k.dt. Sets the outcome but keeps going after it: a caught ship hangs on.
HD void step_ship_down(const Descent& d, EnvState& e, const ShipSticks& u, ShipFeel& feel) {
    const LaunchConfig& c = d.c;
    const HomeConfig& h = c.home;
    const OrbitConfig& o = c.orbit;
    const WorldConfig& w = d.k.world;
    const VehicleConfig& v = d.k.vehicle;
    const float dt = d.k.dt;
    e.step++;
    const MassProps m = home_mass(c, e.f.prop);
    const V3 arm = rotate(e.q, v3(0, 0, m.cg)), cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
    const Quat inv = conj(e.q);
    const V3 wb = rotate(inv, e.omega), up = rotate(e.q, v3(0, 0, 1));
    const Air air = atmosphere(cg.z);
    const V3 rel = vcg - mean_wind(c.sim.wind, e.f, cg.z) - e.f.gust;
    step_gust(d.k, e, cg.z, length(rel));
    const float speed = length(rel);
    const V3 flow_in = rotate(inv, rel);
    feel.q = 0.5f * air.density * speed * speed;
    feel.mach = speed / air.sound;
    e.f.bend = 0.5f * air.density * speed * sqrtf(flow_in.x * flow_in.x + flow_in.y * flow_in.y);
    const bool held = e.touched != 0;  // on the rails: the flight computer shuts everything off

    // ---- Engines.
    float T = 0, skew_x = 0, skew_y = 0, flow = 0;
    UNROLL for (int i = 0; i < 3; ++i) {
        float &L = e.f.level[i], &rest = e.f.rest[i];
        const float was = L;
        bool on = u.level[i] > 0 && !held;
        // An engine that shut down needs a while before it can light again.
        if (rest > 0) rest = maxf(0.0f, rest - dt);
        else if (!on && L > 0) rest = v.relight_time;
        on = on && rest <= 0 && e.f.prop > 0 && engine_ok(e, i);
        if (on && L <= 0) {
            e.starts++;
            e.relights += e.lit >> i & 1;
            e.lit |= 1 << i;
        }
        L = approach(L, on ? clampf(u.level[i], h.min_throttle, 1.0f) : 0.0f, on ? dt * 1.6f : dt / 0.25f);
        if (L > 0.01f && (e.f.life[i] -= dt) <= 0) e.failed |= 1 << i;
        if (e.f.prop <= 0) L = 0;
        if (on && was >= h.min_throttle) e.f.wear += fabsf(L - was) / ((1 - h.min_throttle) * 3);
        const float F = maxf(0.0f, L * o.thrust_sl - h.nozzle_area * air.pressure * minf(1.0f, L / h.min_throttle));
        const V3 at = ship_engine_pos(i);
        T += F;
        skew_x += at.y * F;
        skew_y -= at.x * F;
        flow += L * o.thrust_sl / (o.isp_sl * kG0);
    }
    feel.thrust = T;

    // ---- Gimbal and flaps.
    for (int i = 0; i < 2; ++i) {
        const float was = e.f.gimbal[i];
        e.f.gimbal[i] = approach(was, T > 1e5f ? clampf(u.gimbal[i], -o.gimbal_max, o.gimbal_max) : 0.0f, h.gimbal_rate * dt);
        e.f.wear += fabsf(e.f.gimbal[i] - was) / (2 * o.gimbal_max * 2);
    }
    for (int i = 0; i < 4; ++i) {
        const float was = e.f.fin[i];
        e.f.fin[i] = approach(was, held ? h.flap_max : clampf(u.flap[i], h.flap_min, h.flap_max), h.flap_rate * dt);
        e.f.wear += fabsf(e.f.fin[i] - was) / (h.flap_max * 4);
    }

    // ---- Forces.
    const float lever = m.cg - 2.3f, gx = e.f.gimbal[0], gy = e.f.gimbal[1], gas = held ? 0.0f : h.gas_torque;
    Loads L = ship_air(c, air, flow_in, wb, m.cg, e.f.fin);
    L.torque = L.torque + v3(lever * T * sinf(gy) + skew_x, -lever * T * sinf(gx) + skew_y, 0)
             + v3(clampf(u.gas[0], -1, 1), clampf(u.gas[1], -1, 1), 0.4f * clampf(u.gas[2], -1, 1)) * gas;
    L.force = L.force + v3(T * sinf(gx), T * sinf(gy), T * cosf(gx) * cosf(gy));

    // ---- The arms, and the pins on their rails.
    const V3 target = d.target(), pins = e.pos + up * w.pin_z;
    const float above = pins.z - target.z;
    // Leaning into the wind, the part of the hull that is between the arms has to be in the middle.
    const V3 waist = e.pos + up * clampf(w.pin_z - above, 0.0f, w.pin_z), off = v3(waist.x - target.x, waist.y - target.y, 0);
    const bool close = above < h.arm_trigger && (above > -kMissed || e.touched) && length(off) < 2.5f && up.z > 0.95f;
    e.arm_angle = approach(e.arm_angle, close ? 0.0f : w.arm_open_angle, (close ? minf(w.arm_rate, 0.4f * kDeg + 1.8f * e.arm_angle) : w.arm_rate) * dt);
    V3 hold = v3(0, 0, 0), twist = v3(0, 0, 0);
    int on = 0;
    float hard = 0;
    if (cg.z < 400) {
        const V3 was = e.pos;
        e.pos = was - d.shift;
        for (int i = 0; i < 2; ++i) {
            const V3 p = pin_pos(w, e, i);
            const float deep = e.carriage_z - p.z;
            if (deep <= 0 || deep > 1.2f || e.arm_angle > 2 * kDeg || !(over_rail(w, p, 1, e.arm_angle) || over_rail(w, p, -1, e.arm_angle))) continue;
            const V3 at = p + d.shift - cg, vp = vcg + cross(e.omega, at);
            if (!((e.touched >> i) & 1)) { hard = maxf(hard, -vp.z); e.touched |= 1 << i; }
            const float N = maxf(0.0f, 1.4e7f * deep - 1.5e6f * vp.z), slip = sqrtf(vp.x * vp.x + vp.y * vp.y);
            const V3 f = v3(0, 0, N) - v3(vp.x, vp.y, 0) * (slip > 1e-4f ? minf(0.5f * N, 8e5f * slip) / slip : 0.0f);
            hold = hold + f;
            twist = twist + cross(at, f) - e.omega * (0.35f * m.It * 0.5f);
            ++on;
        }
        e.pos = was;
    }
    e.f.impact = maxf(e.f.impact, hard);
    // Shut, the arms' bumpers keep the hull in the middle.
    if (e.touched && e.arm_angle < 0.5f * kDeg) hold.y += m.mass * clampf(-1.5f * (pins.y - target.y) - 1.2f * vcg.y, -2.5f, 2.5f);
    L.torque = L.torque + rotate(inv, twist);

    const V3 felt = rotate(e.q, L.force) * (1 / m.mass) + hold * (1 / m.mass);
    e.f.load = length(felt) / kG0;
    move_body(e, m, cg, vcg, felt + gravity(cg, vcg) + v3(0, 0, (vcg.x * vcg.x + vcg.y * vcg.y) / (float)(kEarth + cg.z)), wb, L.torque, dt);
    e.f.prop = maxf(0.0f, e.f.prop - flow * dt);
    const RewardConfig& r = d.k.reward;
    e.f.strain += (clampf(e.f.load / r.max_load - 1, 0.0f, 1.0f) + clampf(e.f.bend / r.max_bend - 1, 0.0f, 1.0f)) * dt;
    // Diving tail or nose first would be quicker, but it is the shield that has to meet the air.
    if (cg.z > h.belly_above) e.f.astray += clampf((0.8f - flow_in.x / maxf(speed, 1.0f)) / 0.2f, 0.0f, 1.0f) * dt;
    e.f.spun += clampf(length(e.omega) / r.max_spin - 1, 0.0f, 1.0f) * dt;
    // Lined up early and still, not twisting into place at the last moment. Charged by the metre:
    // by the second, the cheapest way would be to drop past the arms.
    const V3 to_pins = e.pos + rotate(e.q, v3(0, 0, w.pin_z)) - d.target();
    if (e.outcome == RUNNING && !e.touched && to_pins.z < h.steady_below && to_pins.z > 0) {
        const float near_by = clampf(2 - 2 * to_pins.z / h.steady_below, 0.0f, 1.0f);  // in full over the second half
        const float rolled = minf(2 * fabsf(rotate(e.q, v3(0, 1, 0)).x), 1.0f);        // 30 degrees
        const float turning = minf(fabsf(e.omega.z) / (12 * kDeg), 1.0f);
        const float leaning = clampf((acosf(clampf(rotate(e.q, v3(0, 0, 1)).z, -1, 1)) - 2 * kDeg) / (10 * kDeg), 0.0f, 1.0f);
        e.f.spun += h.unsteady / r.spin * near_by * (rolled + 0.5f * turning + 0.5f * leaning) * maxf(-e.vel.z, 0.0f) * dt / (0.75f * h.steady_below);
    }

    // ---- How it ended.
    if (e.outcome != RUNNING) return;
    e.hold_steps = on == 2 ? e.hold_steps + 1 : 0;
    int hit = RUNNING;
    if (cg.z < 400) {
        const V3 now = e.pos;
        e.pos = now - d.shift;
        hit = check_collision(d.k, e);
        e.pos = now;
        if (hit == RUNNING && hard > h.max_touchdown) hit = CRASH_ARMS;
        if (hit == RUNNING && now.x * now.x + now.y * now.y < 100 * 100) {  // Pad 2's tower, and what stands by it
            const float open = e.arm_angle;
            e.arm_angle = 0;
            SimConfig there = c.sim;
            there.world.booster_length = w.booster_length;
            hit = check_collision(there, e);
            e.arm_angle = open;
        }
    }
    if (hit != RUNNING) e.outcome = hit;
    else if (e.hold_steps * dt > 0.5f && length(e.vel) < 1) e.outcome = CAUGHT;
    else if (e.step * dt >= e.time_limit) e.outcome = TIMEOUT;
}

// ---- A learning agent. It has the booster agent's inputs and outputs, so that the same
// network, trainer and policy files serve both. Engines it does not have are dead ones.

// The spare inputs say what a booster has no use for.
enum ShipObsId : int {
    SHIP_OBS_SPEED = OBS_ARM_HEAT,    // through the air, / 100 m/s
    SHIP_OBS_PRESSURE = OBS_TOWER_HEAT,  // of that air, / 5 kPa
    SHIP_OBS_FLOW_X = OBS_RULE,       // which way the air comes, seen from the ship: heat shield,
    SHIP_OBS_FLOW_Y = OBS_CEILING,    // left side,
    SHIP_OBS_FLOW_Z = OBS_OFF_SIDE,   // and nose
    SHIP_OBS_FLIP = OBS_ENTRY,        // height left before it is time to flip upright, / 300 m
    SHIP_OBS_MACH = OBS_ENTRY + 1
};

// Starts an agent's attempt from wherever the ship is.
HD void hand_over(const Descent& d, EnvState& e) {
    e.step = e.hold_steps = e.starts = e.relights = e.lit = e.touched = 0;
    e.f.strain = e.f.spun = e.f.wear = e.f.astray = e.f.impact = 0;
    e.ceiling = 0;
    e.time_limit = d.k.max_time;
    e.earned = 0;
    UNROLL for (int i = 3; i < kEngines; ++i) { e.failed |= 1 << i; e.f.level[i] = e.f.rest[i] = 0; }
}

HD Obs observe_ship(const Descent& d, EnvState e) {
    const V3 cg = e.pos + rotate(e.q, v3(0, 0, d.c.ship.dry_cg_z));
    const V3 rel = e.vel + cross(e.omega, cg - e.pos) - mean_wind(d.c.sim.wind, e.f, cg.z);
    const Air air = atmosphere(cg.z);
    const float speed = length(rel), fall = maxf(-e.vel.z, 0.0f);
    const V3 flow = rotate(conj(e.q), rel) * (1 / maxf(speed, 1.0f));
    e.pos = e.pos - d.shift;
    Obs o = observe(d.k, e);
    o.v[SHIP_OBS_SPEED] = 0.01f * speed;
    o.v[SHIP_OBS_PRESSURE] = air.density * speed * speed * 1e-4f;
    o.v[SHIP_OBS_FLOW_X] = flow.x;
    o.v[SHIP_OBS_FLOW_Y] = flow.y;
    o.v[SHIP_OBS_FLOW_Z] = flow.z;
    const HomeConfig& h = d.c.home;
    const float top = d.k.world.rail_z - d.k.world.pin_z + d.c.ship.dry_cg_z + h.gather;
    o.v[SHIP_OBS_FLIP] = clampf((cg.z - top - 2.2f * fall - fall * fall / (2 * h.brake)) / 300, -2.0f, 5.0f);
    o.v[SHIP_OBS_MACH] = speed / air.sound;
    return o;
}

HD ShipSticks ship_sticks(const Descent& d, const Action& a) {
    const HomeConfig& h = d.c.home;
    ShipSticks u;
    for (int i = 0; i < 3; ++i) {
        const float x = clampf(a.u[ACT_ENGINE0 + i], -1, 1);
        u.level[i] = x > 0 ? h.min_throttle + (1 - h.min_throttle) * x : 0.0f;
    }
    // One stick for pitch and one for yaw: engines and gas thrusters turn the ship the same way.
    const float x = clampf(a.u[ACT_GIMBAL_X], -1, 1), y = clampf(a.u[ACT_GIMBAL_Y], -1, 1);
    u.gimbal[0] = x * d.c.orbit.gimbal_max;
    u.gimbal[1] = y * d.c.orbit.gimbal_max;
    u.gas[0] = y;
    u.gas[1] = -x;
    u.gas[2] = clampf(a.u[ACT_GIMBAL_ROLL], -1, 1);
    for (int i = 0; i < 4; ++i) u.flap[i] = h.flap_min + (h.flap_max - h.flap_min) * 0.5f * (1 + clampf(a.u[ACT_FIN0 + i], -1, 1));
    return u;
}

HD float score_ship(const Descent& d, EnvState e) {
    e.pos = e.pos - d.shift;
    return score(d.k, e);
}

HD StepResult advance_ship(const Descent& d, EnvState& e, const Action& a) {
    const float before = score_ship(d, e);
    const ShipSticks u = ship_sticks(d, a);
    ShipFeel feel;
    for (int i = 0; i < d.k.action_repeat && e.outcome == RUNNING; ++i) step_ship_down(d, e, u, feel);
    StepResult r;
    r.reward = score_ship(d, e) - before;
    r.done = e.outcome;
    e.earned += r.reward;
    return r;
}
