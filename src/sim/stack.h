// The full rocket, booster and ship as one rigid body, from the countdown until the
// booster has done its part. Built on the booster's own state and parts, so that at
// separation the booster can carry on from here as in a landing.
#pragma once
#include "sim/heat.h"

enum LaunchPhase : int { LP_COUNTDOWN, LP_IGNITION, LP_LIFTOFF, LP_PITCH, LP_MECO };
inline const char* launch_phase_name(int p) {
    static const char* n[] = {"Countdown", "Engines starting", "Clearing the tower", "Ascent", "Main engine cutoff"};
    return p >= 0 && p <= LP_MECO ? n[p] : "?";
}

enum LaunchOutcome : int {
    LAUNCHING = 0,
    AT_STAGING,    // main engines off, still in one piece and ready for the ship to light its own
    PAD_ABORT,     // too few engines: shut down on the clamps
    LOST_PAD,      // fell back on the mount or the ground
    LOST_TOWER,    // hit the tower or its arms
    LOST_MELTED,   // exhaust melted them
    LOST_BROKE,    // broken up by the air
    LOST_TIME,     // never got there
    LAUNCH_OUTCOME_COUNT
};
inline const char* launch_outcome_name(int o) {
    static const char* n[] = {"IN PROGRESS", "READY TO STAGE", "PAD ABORT", "FELL BACK", "HIT THE TOWER",
                              "BURNED TOWER", "BROKE UP", "OUT OF TIME"};
    return o >= 0 && o < LAUNCH_OUTCOME_COUNT ? n[o] : "?";
}

// The booster's controls plus a throttle for each engine of the outer ring, which cannot
// swivel and lights only once. The ship adds none: its engines are off and its flaps folded.
struct StackAction {
    Action booster;
    float outer[kOuterEngines];
};
HD StackAction no_stack_action() {
    StackAction a;
    for (float& u : a.booster.u) u = 0;
    for (float& u : a.outer) u = 0;
    return a;
}

struct StackState {
    EnvState b;                  // the booster; pos is the base of the whole stack
    float outer[kOuterEngines];  // burn level, 0..1
    float outer_life[kOuterEngines];  // s of burning left before it fails
    float q;                     // air pressure from the speed, Pa
    float mach;
    float alpha;                 // angle between the nose and the oncoming air, rad
    float max_q, max_q_at;       // highest so far, Pa, and when, s from T-0
    float thrust;                // N
    int outer_lit, outer_failed; // bit i: engine i has been lit / is dead
    int held;                    // still clamped down
    int phase;                   // LaunchPhase
    int outcome;                 // LaunchOutcome
};

// Seconds from T-0; negative during the countdown.
HD float launch_clock(const LaunchConfig& c, const StackState& s) { return s.b.step * c.sim.dt - c.stack.countdown; }

HD V3 outer_pos(const VehicleConfig& v, int i) {
    float a = 2 * kPi * i / kOuterEngines;
    return v3(v.outer_radius * cosf(a), v.outer_radius * sinf(a), v.engine_z);
}
HD bool outer_ok(const StackState& s, int i) { return !((s.outer_failed >> i) & 1); }

// Surface of the liquids in the booster, above its base.
struct Levels { float lox, ch4; };
HD Levels booster_levels(const LaunchConfig& c, float prop) {
    const StackConfig& k = c.stack;
    const float area = kPi * k.tank_radius * k.tank_radius;
    Levels l;
    l.lox = k.lox_z + prop * k.lox_share / (k.lox_density * area);
    l.ch4 = k.ch4_z + prop * (1 - k.lox_share) / (k.ch4_density * area);
    return l;
}

// Every part is a point or a column on the axis: structure, ring, payload, four liquids.
HD MassProps stack_mass(const LaunchConfig& c, float prop) {
    const VehicleConfig& v = c.sim.vehicle;
    const ShipConfig& u = c.ship;
    const StackConfig& k = c.stack;
    const float R = c.sim.world.booster_radius, base = c.ship_z(), r2 = k.tank_radius * k.tank_radius, area = kPi * r2;
    const int n = 8;
    float mass[n], z[n], gt[n], gz[n];  // mass, height, squared radii of gyration across and along
    auto part = [&](int i, float m, float at, float t, float l) { mass[i] = m; z[i] = at; gt[i] = t; gz[i] = l; };
    auto liquid = [&](int i, float m, float bottom, float density) {
        float h = m / (density * area);
        part(i, m, bottom + 0.5f * h, h * h / 12 + r2 / 4, r2 / 2);
    };
    part(0, v.dry_mass, v.dry_cg_z, v.gyration_t * v.gyration_t, v.gyration_z * v.gyration_z);
    part(1, k.ring_mass, c.sim.world.booster_length + 0.5f * k.ring_length, R * R / 2, R * R);
    part(2, u.dry_mass, base + u.dry_cg_z, u.gyration_t * u.gyration_t, u.gyration_z * u.gyration_z);
    part(3, u.payload, base + u.payload_z, 4.0f, R * R / 2);
    liquid(4, prop * k.lox_share, k.lox_z, k.lox_density);
    liquid(5, prop * (1 - k.lox_share), k.ch4_z, k.ch4_density);
    liquid(6, u.lox, base + u.lox_z, k.lox_density);
    liquid(7, u.ch4, base + u.ch4_z, k.ch4_density);

    MassProps m;
    m.mass = m.cg = m.It = m.Iz = 0;
    for (int i = 0; i < n; ++i) { m.mass += mass[i]; m.cg += mass[i] * z[i]; }
    m.cg /= m.mass;
    for (int i = 0; i < n; ++i) {
        float d = z[i] - m.cg;
        m.It += mass[i] * (gt[i] + d * d);
        m.Iz += mass[i] * gz[i];
    }
    return m;
}

// Drag coefficient of the whole stack flying nose first [A: typical of large launchers].
HD float stack_cd(float mach) {
    const float m[7] = {0.6f, 0.9f, 1.15f, 1.5f, 2.0f, 3.0f, 5.0f}, c[7] = {0.22f, 0.30f, 0.50f, 0.46f, 0.38f, 0.28f, 0.20f};
    if (mach <= m[0]) return c[0];
    for (int i = 1; i < 7; ++i)
        if (mach < m[i]) return c[i - 1] + (c[i] - c[i - 1]) * (mach - m[i - 1]) / (m[i] - m[i - 1]);
    return c[6];
}

// u, w: velocity through the air and spin, both in the body frame.
HD void stack_aero(const LaunchConfig& c, const FlightState& f, const Air& air, V3 u, V3 w, float cg, Loads& L) {
    const float half_rho = 0.5f * air.density, R = c.sim.world.booster_radius, A = kPi * R * R, len = c.length();
    const float speed = length(u);
    if (speed < 1e-3f) return;
    const float mach = speed / air.sound;

    // Drag, and the side force where the nose (or, falling back, the tail) turns the flow.
    const bool nose = u.z >= 0;
    L.add(v3(0, 0, -half_rho * A * (nose ? stack_cd(mach) : axial_cd(mach)) * u.z * fabsf(u.z)), v3(0, 0, 0), cg);
    float k = -half_rho * 2 * A * fabsf(u.z);
    L.add(v3(k * u.x, k * u.y, 0), v3(0, 0, nose ? len - 0.53f * c.ship.nose_length : R), cg);  // an ogive's centre of pressure

    // Flow across the body, in strips so that rotation is damped too.
    const int strips = 8;
    const float dz = len / strips;
    for (int i = 0; i < strips; ++i) {
        float z = (i + 0.5f) * dz;
        float ux = u.x + w.y * (z - cg), uy = u.y - w.x * (z - cg);
        float s = -half_rho * c.sim.vehicle.crossflow_cd * 2 * R * dz * sqrtf(ux * ux + uy * uy);
        L.add(v3(s * ux, s * uy, 0), v3(0, 0, z), cg);
    }

    fin_loads(c.sim.vehicle, f, half_rho, mach, u, w, cg, L);

    // The ship's flaps are plates edge-on to the flow; only air across them pushes.
    const ShipConfig& s = c.ship;
    for (int i = 0; i < 4; ++i) {
        const bool aft = i < 2;
        V3 span = flap_span(s, i, s.flap_fold), normal = v3(span.y, -span.x, 0);
        V3 at = span * (0.5f * (R + s.flap_reach)) + v3(0, 0, c.ship_z() + (aft ? s.aft_flap_z : s.fwd_flap_z));
        V3 uf = u + cross(w, v3(at.x, at.y, at.z - cg));
        L.add(normal * (-half_rho * speed * s.flap_cn * (aft ? s.aft_flap_area : s.fwd_flap_area) * dot(uf, normal)), at, cg);
    }
}

// All 33 engines: how much they burn, as engines at full flow.
HD float stack_burning(const StackState& s) {
    float n = burning(s.b);
    for (float l : s.outer) n += l;
    return n;
}
HD int stack_lit(const StackState& s) {
    int n = 0;
    for (float l : s.b.f.level) n += l > 0.01f;
    for (float l : s.outer) n += l > 0.01f;
    return n;
}

// The exhaust of all 33 together.
HD Plume stack_plume(const LaunchConfig& c, const StackState& s) {
    Plume p = plume_of(c.sim, s.b);
    const float inner = burning(s.b), ro = c.sim.vehicle.outer_radius;
    float flow = inner, r2 = inner * p.spread * p.spread;
    V3 off = (p.from - s.b.pos) * inner;
    for (int i = 0; i < kOuterEngines; ++i) {
        V3 at = outer_pos(c.sim.vehicle, i);
        flow += s.outer[i];
        r2 += s.outer[i] * ro * ro;
        off = off + rotate(s.b.q, v3(at.x, at.y, 0)) * s.outer[i];
    }
    if (flow <= 0) return p;
    const V3 down = rotate(s.b.q, v3(0, 0, -1));
    p.diam = c.sim.heat.nozzle_diam * sqrtf(flow);
    p.spread = sqrtf(r2 / flow);
    p.from = s.b.pos + off * (1 / flow);
    p.dir = normalize(down + (p.dir - down) * (inner / flow));  // the outer ring points straight back
    return p;
}

HD void reset_stack(const LaunchConfig& c, StackState& s, int id, unsigned seed) {
    const SimConfig& k = c.sim;
    const VehicleConfig& v = k.vehicle;
    EnvState& e = s.b;
    e.pos = v3(k.world.mount_x, k.world.mount_y, k.world.mount_height);
    e.vel = e.omega = v3(0, 0, 0);
    e.q = quat(1, 0, 0, 0);
    e.arm_angle = 0;  // shut, which keeps the arms clear of the mount
    e.carriage_z = k.world.rail_z;
    e.hold_steps = e.step = e.outcome = e.cond = e.pins_above = e.phase = e.failed = 0;
    e.starts = e.relights = e.lit = e.touched = 0;
    e.earned = e.ceiling = 0;
    e.time_limit = c.stack.max_time;
    e.scenario = id;
    e.seed = hash_u(seed, (unsigned)id, 11);
    FlightState& f = e.f;
    f.prop = c.stack.prop;
    for (int i = 0; i < kEngines; ++i) { f.level[i] = f.rest[i] = 0; f.life[i] = 1e6f; }
    for (float& x : f.gimbal) x = 0;
    for (float& x : f.fin) x = 0;
    for (float& x : f.temp) x = k.heat.ambient;
    f.peak[0] = f.peak[1] = k.heat.ambient;
    f.load = 1;
    f.impact = f.bend = f.strain = f.spun = f.wear = f.astray = 0;
    draw_wind(k.wind, e);

    for (int i = 0; i < kOuterEngines; ++i) { s.outer[i] = 0; s.outer_life[i] = 1e6f; }
    s.q = s.mach = s.alpha = s.max_q = s.thrust = 0;
    s.max_q_at = -c.stack.countdown;
    s.outer_lit = s.outer_failed = 0;
    s.held = 1;
    s.phase = LP_COUNTDOWN;
    s.outcome = LAUNCHING;

    // Engines that will fail, each at a random moment of a full burn.
    const float chance = v.fail_min + (v.fail_max - v.fail_min) * uniform01(e.seed, 0, 199);
    for (int i = 0; i < kEngines + kOuterEngines; ++i) {
        if (uniform01(e.seed, 0, 200 + i) >= chance) continue;
        float life = c.stack.burn_time * uniform01(e.seed, 0, 240 + i);
        if (i < kEngines) f.life[i] = life;
        else s.outer_life[i - kEngines] = life;
    }
}

HD void step_outer(const LaunchConfig& c, StackState& s, const StackAction& a) {
    const VehicleConfig& v = c.sim.vehicle;
    const float dt = c.sim.dt;
    for (int i = 0; i < kOuterEngines; ++i) {
        const float u = clampf(a.outer[i], -1, 1), L = s.outer[i];
        const bool spent = (s.outer_lit >> i & 1) && L <= 0;  // no second start
        bool on = u > 0 && !spent && s.b.f.prop > 0 && outer_ok(s, i);
        if (on && (s.outer_life[i] -= dt) <= 0) { s.outer_failed |= 1 << i; on = false; }
        if (on) s.outer_lit |= 1 << i;
        float target = on ? v.min_throttle + (1 - v.min_throttle) * u : 0.0f;
        float rate = !on ? 1 / v.stop_time : L < v.min_throttle ? v.min_throttle / v.start_time : v.throttle_rate;
        s.outer[i] = s.b.f.prop > 0 ? approach(L, target, rate * dt) : 0.0f;
    }
}

// What the stack has run into, if anything.
HD int stack_collision(const LaunchConfig& c, const StackState& s) {
    const WorldConfig& w = c.sim.world;
    const EnvState& e = s.b;
    const V3 up = rotate(e.q, v3(0, 0, 1)), top = e.pos + up * c.length();
    const float R = w.booster_radius, rim = R * sqrtf(maxf(0.0f, 1.0f - up.z * up.z));
    const float low = minf(e.pos.z, top.z) - rim;
    if (low <= 0) return LOST_PAD;
    if (low > w.tower_height) return LAUNCHING;
    const float dx = e.pos.x - w.mount_x, dy = e.pos.y - w.mount_y;
    if (e.pos.z < w.mount_height - 0.3f && dx * dx + dy * dy < w.mount_half_width * w.mount_half_width) return LOST_PAD;

    // The body, and a wider one around the ship for its flaps.
    const float wide = c.ship.flap_reach;
    const V3 a = e.pos + up * R, b = top - up * R, m = e.pos + up * (c.ship_z() + 2);
    const Box tower = upright_box(0, 0, w.tower_half_width, w.tower_height);
    if (segment_box_dist(a, b, tower) < R || segment_box_dist(m, b, tower) < wide) return LOST_TOWER;
    for (int i = -1; i <= 1; i += 2) {
        const Box arm = arm_box(w, (float)i, e.arm_angle, e.carriage_z);
        if (segment_box_dist(a, b, arm) < R || segment_box_dist(m, b, arm) < wide) return LOST_TOWER;
    }
    return LAUNCHING;
}

// One simulation step. Finished attempts stay frozen.
HD void step_stack(const LaunchConfig& c, StackState& s, const StackAction& a) {
    if (s.outcome != LAUNCHING) return;
    const SimConfig& k = c.sim;
    const VehicleConfig& v = k.vehicle;
    EnvState& e = s.b;
    e.step++;
    step_actuators(k, e, a.booster);
    step_outer(c, s, a);

    const MassProps m = stack_mass(c, e.f.prop);
    const V3 arm = rotate(e.q, v3(0, 0, m.cg));
    const V3 cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
    const Air air = atmosphere(cg.z);
    const V3 rel = vcg - mean_wind(k.wind, e.f, cg.z) - e.f.gust;
    step_gust(k, e, cg.z, length(rel));

    const Quat inv = conj(e.q);
    const V3 wb = rotate(inv, e.omega), flow_in = rotate(inv, rel);
    Loads L = no_loads();
    s.thrust = engine_loads(v, e, air.pressure, m.cg, L);
    for (int i = 0; i < kOuterEngines; ++i) {
        if (s.outer[i] <= 0) continue;
        float T = engine_thrust(v, s.outer[i], air.pressure);
        L.add(v3(0, 0, T), outer_pos(v, i), m.cg);
        s.thrust += T;
    }
    stack_aero(c, e.f, air, flow_in, wb, m.cg, L);

    const float speed = length(flow_in), across = sqrtf(flow_in.x * flow_in.x + flow_in.y * flow_in.y);
    s.q = 0.5f * air.density * speed * speed;
    s.mach = speed / air.sound;
    s.alpha = speed > 1 ? atan2f(across, flow_in.z) : 0.0f;
    e.f.bend = 0.5f * air.density * speed * across;

    // Exhaust leaving the tail carries some rotation away with it.
    const float flow = engine_flow(v, 1) * stack_burning(s), lever = m.cg - v.engine_z;
    L.torque = L.torque - v3(wb.x, wb.y, 0) * (flow * lever * lever);

    const float clock = launch_clock(c, s);
    if (s.held && clock >= c.stack.release) {
        int ready = 0;  // engines up to at least their lowest running level
        for (float l : e.f.level) ready += l >= v.min_throttle;
        for (float l : s.outer) ready += l >= v.min_throttle;
        if (ready < c.stack.min_engines || s.thrust < m.mass * kG0) { s.outcome = PAD_ABORT; return; }
        s.held = 0;
    }
    if (!s.held) {
        const V3 felt = rotate(e.q, L.force) * (1 / m.mass);
        e.f.load = length(felt) / kG0;
        move_body(e, m, cg, vcg, felt + gravity(cg, vcg), wb, L.torque, k.dt);
        if (s.q > s.max_q) { s.max_q = s.q; s.max_q_at = clock; }
    }
    e.f.prop = maxf(0.0f, e.f.prop - flow * k.dt);

    const bool melted = step_heat(k, e, stack_plume(c, s));
    const int hit = s.held ? (int)LAUNCHING : stack_collision(c, s);
    if (hit != LAUNCHING) s.outcome = hit;
    else if (melted) s.outcome = LOST_MELTED;
    else if (!s.held && e.f.bend > c.stack.max_q_alpha) s.outcome = LOST_BROKE;
    else if (s.phase == LP_MECO && stack_lit(s) <= 3) s.outcome = AT_STAGING;  // the centre three still push
    else if (clock >= c.stack.max_time) s.outcome = LOST_TIME;
}
