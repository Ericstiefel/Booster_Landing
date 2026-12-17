// Rigid-body flight of the booster: engines, grid fins, drag, changing mass,
// gravity, and contact with the arms. Forces and torques are summed about the
// centre of mass, then integrated once per step.
#pragma once
#include "sim/atmosphere.h"
#include "sim/catch.h"

constexpr float kG0 = 9.80665f;

struct MassProps { float mass, cg, It, Iz; };  // cg = height above the base

HD MassProps mass_props(const VehicleConfig& v, float prop) {
    MassProps m;
    float h = prop / (v.prop_density * kPi * v.prop_radius * v.prop_radius);
    float pz = v.prop_z + 0.5f * h;
    m.mass = v.dry_mass + prop;
    m.cg = (v.dry_mass * v.dry_cg_z + prop * pz) / m.mass;
    float a = v.dry_cg_z - m.cg, b = pz - m.cg, r2 = v.prop_radius * v.prop_radius;
    m.It = v.dry_mass * (v.gyration_t * v.gyration_t + a * a) + prop * (b * b + h * h / 12 + r2 / 4);
    m.Iz = v.dry_mass * v.gyration_z * v.gyration_z + prop * r2 / 2;
    return m;
}

// Thrust of one engine. Back-pressure takes a fixed bite out of vacuum thrust,
// which costs proportionally more at low throttle.
HD float engine_thrust(const VehicleConfig& v, float level, float pressure) {
    float vac = v.thrust_sl * v.isp_vac / v.isp_sl;
    float bite = (vac - v.thrust_sl) * pressure / 101325.0f;
    return maxf(0.0f, vac * level - bite * minf(1.0f, level / v.min_throttle));
}
HD float engine_flow(const VehicleConfig& v, float level) { return level * v.thrust_sl / (v.isp_sl * kG0); }

struct Loads {
    V3 force, torque;  // body frame, about the centre of mass
    HD void add(V3 f, V3 at, float cg) {
        force = force + f;
        torque = torque + cross(v3(at.x, at.y, at.z - cg), f);
    }
};
HD Loads no_loads() {
    Loads L;
    L.force = L.torque = v3(0, 0, 0);
    return L;
}

HD bool engine_ok(const EnvState& e, int i) { return !((e.failed >> i) & 1); }
HD V3 engine_pos(const VehicleConfig& v, int i) {
    // Cosine and sine of each engine's bearing: rings of 3 and 10, evenly spaced.
    const float c[kEngines] = {
        1.0000000f, -0.5000000f, -0.5000000f, 1.0000000f, 0.8090170f, 0.3090170f, -0.3090170f,
        -0.8090170f, -1.0000000f, -0.8090170f, -0.3090170f, 0.3090170f, 0.8090170f};
    const float s[kEngines] = {
        0.0000000f, 0.8660254f, -0.8660254f, 0.0000000f, 0.5877853f, 0.9510565f, 0.9510565f,
        0.5877853f, 0.0000000f, -0.5877853f, -0.9510565f, -0.9510565f, -0.5877853f};
    float r = i < 3 ? v.centre_radius : v.ring_radius;
    return v3(r * c[i], r * s[i], v.engine_z);
}
// Which way fin i sticks out: bearings 60, 120, 240 and 300 degrees. Sideways pushes
// therefore add up 1.7 times stronger along x, toward and away from the tower, than along y.
HD V3 fin_dir(int i) { return v3(i == 0 || i == 3 ? 0.5f : -0.5f, i < 2 ? 0.8660254f : -0.8660254f, 0); }
// Engines burning, as a number of engines at full flow.
HD float burning(const EnvState& e) {
    float n = 0;
    UNROLL for (int i = 0; i < kEngines; ++i) n += e.f.level[i];
    return n;
}

// Adds engine forces; returns total thrust.
HD float engine_loads(const VehicleConfig& v, const EnvState& e, float pressure, float cg, Loads& L) {
    float total = 0;
    UNROLL for (int i = 0; i < kEngines; ++i) {
        if (e.f.level[i] <= 0) continue;
        float T = engine_thrust(v, e.f.level[i], pressure);
        V3 p = engine_pos(v, i);
        float r = i < 3 ? v.centre_radius : v.ring_radius;
        float gx = e.f.gimbal[0] - p.y / r * e.f.gimbal[2];
        float gy = e.f.gimbal[1] + p.x / r * e.f.gimbal[2];
        float g = sqrtf(gx * gx + gy * gy);
        if (g > v.gimbal_max) { gx *= v.gimbal_max / g; gy *= v.gimbal_max / g; g = v.gimbal_max; }
        float s = g > 1e-6f ? sinf(g) / g : 1.0f;
        L.add(v3(gx * s, gy * s, cosf(g)) * T, p, cg);
        total += T;
    }
    return total;
}

// Drag coefficient of a blunt cylinder flying end-on [A: textbook flat-face values].
HD float axial_cd(float mach) {
    const float m[5] = {0.6f, 0.9f, 1.2f, 2.0f, 5.0f}, c[5] = {0.85f, 1.05f, 1.45f, 1.60f, 1.65f};
    if (mach <= m[0]) return c[0];
    for (int i = 1; i < 5; ++i)
        if (mach < m[i]) return c[i - 1] + (c[i] - c[i - 1]) * (mach - m[i - 1]) / (m[i] - m[i - 1]);
    return c[4];
}

// Grid fins. Lattice walls run both ways, so each fin resists flow along its
// arm as well as across it. They lose some bite near Mach 1.
HD void fin_loads(const VehicleConfig& v, const FlightState& f, float half_rho, float mach, V3 u, V3 w, float cg, Loads& L) {
    float cn = v.fin_cn * (1 - 0.3f * maxf(0.0f, 1 - fabsf(mach - 1) / 0.3f));
    float stall = sinf(v.fin_stall);
    for (int i = 0; i < 4; ++i) {
        float cd = cosf(f.fin[i]), sd = sinf(f.fin[i]);
        V3 r = fin_dir(i), t = v3(-r.y, r.x, 0), z = v3(0, 0, 1);
        V3 at = v3(r.x * v.fin_r, r.y * v.fin_r, v.fin_z);
        V3 uf = u + cross(w, v3(at.x, at.y, at.z - cg));
        V3 chord = z * cd - t * sd, normal = t * cd + z * sd;
        float s = length(uf);
        if (s < 1e-3f) continue;
        V3 F = normal * (-cn * clampf(dot(uf, normal) / s, -stall, stall)) +
               r * (-cn * clampf(dot(uf, r) / s, -stall, stall)) +
               chord * (-v.fin_ca * dot(uf, chord) / s);
        L.add(F * (half_rho * s * s * v.fin_area), at, cg);
    }
}

// u, w: velocity through the air and spin, both in the body frame.
HD void aero_loads(const VehicleConfig& v, const WorldConfig& g, const FlightState& f,
                   const Air& air, V3 u, V3 w, float thrust, float cg, Loads& L) {
    const float half_rho = 0.5f * air.density, R = g.booster_radius, A = kPi * R * R;
    float speed = length(u);
    if (speed < 1e-3f) return;
    float mach = speed / air.sound;

    // End-on drag. Engines firing into the flow push the bow shock away, and drag
    // all but disappears once thrust is a few times the drag (retropropulsion).
    float q_axial = half_rho * u.z * u.z;
    float shield = u.z < 0 ? 1 - 0.9f * clampf(thrust / (3 * q_axial * A + 1), 0.0f, 1.0f) : 1.0f;
    L.add(v3(0, 0, -half_rho * A * axial_cd(mach) * u.z * fabsf(u.z) * shield), v3(0, 0, 0), cg);

    // Sideways force where the leading end turns the flow (slender-body theory).
    V3 lead = v3(0, 0, u.z < 0 ? R : g.booster_length - R);
    float k = -half_rho * 2 * A * fabsf(u.z) * shield;
    L.add(v3(k * u.x, k * u.y, 0), lead, cg);

    // Flow across the tank, in strips so that rotation is damped too.
    const int strips = 5;
    const float dz = g.booster_length / strips;
    for (int i = 0; i < strips; ++i) {
        float z = (i + 0.5f) * dz;
        float ux = u.x + w.y * (z - cg), uy = u.y - w.x * (z - cg);
        float s = -half_rho * v.crossflow_cd * 2 * R * dz * sqrtf(ux * ux + uy * uy);
        L.add(v3(s * ux, s * uy, 0), v3(0, 0, z), cg);
    }

    fin_loads(v, f, half_rho, mach, u, w, cg, L);
}

// Pins on the rails, and the tank against the arm pads. World frame, about the
// centre of mass at cg. Returns false if a pin lands too hard.
HD bool contact_loads(const SimConfig& c, EnvState& e, V3 cg, V3 vcg, V3& force, V3& torque) {
    const WorldConfig& w = c.world;
    const ContactConfig& k = c.contact;
    bool ok = true;
    float lift = e.carriage_z != w.rail_z ? (w.rail_z > e.carriage_z ? w.carriage_rate : -w.carriage_rate) : 0.0f;

    for (int i = 0; i < 2; ++i) {
        V3 p = pin_pos(w, e, i);
        float depth = e.carriage_z - p.z;
        bool over = over_rail(w, p, 1.0f, e.arm_angle) || over_rail(w, p, -1.0f, e.arm_angle);
        if (!over || depth <= 0 || !((e.pins_above >> i) & 1)) continue;
        V3 v = vcg + cross(e.omega, p - cg);
        v.z -= lift;
        if (!((e.touched >> i) & 1)) {
            e.f.impact = maxf(e.f.impact, -v.z);
            if (-v.z > k.max_touchdown) ok = false;
        }
        e.touched |= 1 << i;
        float N = maxf(0.0f, k.pin_k * depth - k.pin_c * v.z);
        float slip = sqrtf(v.x * v.x + v.y * v.y);
        float s = slip > 1e-4f ? -minf(k.friction * N, k.pin_c * slip) / slip : 0.0f;
        V3 f = v3(v.x * s, v.y * s, N);
        force = force + f;
        torque = torque + cross(p - cg, f);
    }

    V3 up = rotate(e.q, v3(0, 0, 1));
    float along = (e.carriage_z - 0.5f * w.arm_depth - e.pos.z) / maxf(up.z, 0.1f);
    if (along <= 0 || along >= w.booster_length) return ok;
    V3 p = e.pos + up * along, v = vcg + cross(e.omega, p - cg);
    for (int s = -1; s <= 1; s += 2) {
        V3 d = v3(p.x - w.hinge_x, p.y - s * w.hinge_y, 0), out = arm_out((float)s, e.arm_angle);
        float reach = dot(d, arm_dir((float)s, e.arm_angle));
        float overlap = w.booster_radius + w.arm_half_width + dot(d, out);
        if (reach < 0 || reach > w.arm_length || overlap <= 0 || overlap > 1) continue;
        V3 f = out * -maxf(0.0f, k.bumper_k * overlap + k.bumper_c * dot(v, out));
        force = force + f;
        torque = torque + cross(p + out * w.booster_radius - cg, f);
    }
    return ok;
}

HD void step_actuators(const SimConfig& c, EnvState& e, const Action& a) {
    const VehicleConfig& v = c.vehicle;
    UNROLL for (int i = 0; i < kEngines; ++i) {
        float u = clampf(a.u[ACT_ENGINE0 + i], -1, 1), L = e.f.level[i];
        // A shutdown always runs to the end, and then the engine needs a while before it
        // can light again, so flicking it cannot fake a thrust below minimum throttle.
        float& rest = e.f.rest[i];
        if (rest > 0) rest = maxf(0.0f, rest - c.dt);
        else if (u <= 0 && L > 0) rest = v.relight_time;
        bool on = u > 0 && rest <= 0 && e.f.prop > 0 && engine_ok(e, i);
        if (on && (e.f.life[i] -= c.dt) <= 0) {  // fails, and shuts down by itself
            e.failed |= 1 << i;
            on = false;
        }
        if (on && L <= 0) {
            e.starts++;
            e.relights += e.lit >> i & 1;
            e.lit |= 1 << i;
        }
        float target = on ? v.min_throttle + (1 - v.min_throttle) * u : 0.0f;
        float rate = !on ? 1 / v.stop_time : L < v.min_throttle ? v.min_throttle / v.start_time : v.throttle_rate;
        e.f.level[i] = e.f.prop > 0 ? approach(L, target, rate * c.dt) : 0.0f;
        // Starting and stopping is charged per start instead.
        if (on && L >= v.min_throttle) e.f.wear += fabsf(e.f.level[i] - L) / ((1 - v.min_throttle) * kEngines);
    }
    auto move = [&](float& x, float u, float most, float rate, int count) {
        float was = x;
        x = approach(x, clampf(u, -1, 1) * most, rate * c.dt);
        e.f.wear += fabsf(x - was) / (2 * most * count);
    };
    for (int i = 0; i < 3; ++i) move(e.f.gimbal[i], a.u[ACT_GIMBAL_X + i], v.gimbal_max, v.gimbal_rate, 3);
    for (int i = 0; i < 4; ++i) move(e.f.fin[i], a.u[ACT_FIN0 + i], v.fin_max, v.fin_rate, 4);
}

// Gravity at Starbase (26 N), plus the Coriolis drift.
HD V3 gravity(V3 pos, V3 vel) {
    float s = 6371000.0f / (6371000.0f + pos.z);
    V3 spin = v3(0, 7.292e-5f * 0.8988f, 7.292e-5f * 0.4384f);
    return v3(0, 0, -9.7903f * s * s) - cross(spin, vel) * 2.0f;
}

// Moves a rigid body by one step, given its centre of mass and that point's velocity and
// acceleration in the world, and its spin and the torque on it in the body frame.
HD void move_body(EnvState& e, const MassProps& m, V3 cg, V3 vcg, V3 acc, V3 wb, V3 T, float dt) {
    cg = cg + vcg * dt + acc * (0.5f * dt * dt);
    vcg = vcg + acc * dt;

    // Midpoint step, so that a long tumble keeps its angular momentum.
    auto spin_up = [&](V3 w) {
        V3 t = T - cross(w, v3(m.It * w.x, m.It * w.y, m.Iz * w.z));
        return v3(t.x / m.It, t.y / m.It, t.z / m.Iz);
    };
    V3 mid = wb + spin_up(wb) * (0.5f * dt);
    wb = wb + spin_up(mid) * dt;
    float rate = length(mid);
    if (rate > 1e-7f) {
        Quat q = e.q * axis_angle(mid * (1 / rate), rate * dt);
        float n = 1 / sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        e.q = quat(q.w * n, q.x * n, q.y * n, q.z * n);
    }
    e.omega = rotate(e.q, wb);
    V3 arm = rotate(e.q, v3(0, 0, m.cg));
    e.pos = cg - arm;
    e.vel = vcg - cross(e.omega, arm);
}

// Advances actuators, weather and motion by one step. False = hard touchdown.
HD bool step_dynamics(const SimConfig& c, EnvState& e, const Action& a) {
    const VehicleConfig& v = c.vehicle;
    step_actuators(c, e, a);

    MassProps m = mass_props(v, e.f.prop);
    V3 arm = rotate(e.q, v3(0, 0, m.cg));
    V3 cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
    Air air = atmosphere(cg.z);
    V3 rel = vcg - mean_wind(c.wind, e.f, cg.z) - e.f.gust;
    step_gust(c, e, cg.z, length(rel));

    Quat inv = conj(e.q);
    V3 wb = rotate(inv, e.omega);
    Loads L = no_loads();
    float thrust = engine_loads(v, e, air.pressure, m.cg, L);
    V3 flow_in = rotate(inv, rel);
    aero_loads(v, c.world, e.f, air, flow_in, wb, thrust, m.cg, L);
    e.f.bend = 0.5f * air.density * length(flow_in) * sqrtf(flow_in.x * flow_in.x + flow_in.y * flow_in.y);

    // Exhaust leaving the tail carries some rotation away with it.
    float flow = engine_flow(v, 1) * burning(e), lever = m.cg - v.engine_z;
    L.torque = L.torque - v3(wb.x, wb.y, 0) * (flow * lever * lever);

    V3 push = v3(0, 0, 0), twist = v3(0, 0, 0);
    bool ok = contact_loads(c, e, cg, vcg, push, twist);

    V3 felt = (rotate(e.q, L.force) + push) * (1 / m.mass);
    V3 acc = felt + gravity(cg, vcg);
    e.f.load = length(felt) / kG0;
    move_body(e, m, cg, vcg, acc, wb, L.torque + rotate(inv, twist), c.dt);
    e.f.prop = maxf(0.0f, e.f.prop - flow * c.dt);
    return ok;
}
