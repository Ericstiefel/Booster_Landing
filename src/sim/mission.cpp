#include "sim/mission.h"
#include <algorithm>
#include <atomic>
#include <thread>

static const double kMu = 3.986004e14;  // m^3/s^2
static const V3d kSpin = {0, 7.292e-5 * 0.8988, 7.292e-5 * 0.4384};  // the Earth's, in the site's axes
// The flat world's distances are true at this height, where the two part, so that they
// drift apart on the screen only as they do in flight.
static const double kTrueAt = kEarth + 70000;

const char* ship_phase_name(int p) {
    static const char* n[] = {"On the booster", "Engines starting", "Flying to orbit", "Centre engines only", "Coasting", "Deploying satellites", "Mission complete"};
    return p >= 0 && p <= SP_DONE ? n[p] : "?";
}
const char* return_phase_name(int p) {
    static const char* n[] = {"Parting", "Turning over", "Boostback burn", "Coasting", "Gliding on its fins", "Landing", "Finished"};
    return p >= 0 && p <= RP_DONE ? n[p] : "?";
}

// ---- Geometry ----

static Quat between(V3 a, V3 b) {  // the shortest turn from a to b, both of length 1
    const V3 c = cross(a, b);
    const float w = 1 + dot(a, b);
    if (w < 1e-6f) return quat(0, 1, 0, 0);
    const float n = 1 / sqrtf(w * w + dot(c, c));
    return quat(w * n, c.x * n, c.y * n, c.z * n);
}
Quat place_under(V3d r) { return between(v3(0, 0, 1), narrow(r * (1 / length(r)))); }
V3 flat_of(V3d r) {
    const double side = std::hypot(r.x, r.y), along = std::atan2(side, r.z) * kTrueAt, k = side > 1e-6 ? along / side : 0.0;
    return v3((float)(r.x * k), (float)(r.y * k), (float)(length(r) - kEarth));
}
static V3d round_of(V3 p) {
    const double d = std::hypot((double)p.x, (double)p.y), a = d / kTrueAt, k = d > 1e-6 ? std::sin(a) / d : 0.0;
    return V3d{p.x * k, p.y * k, std::cos(a)} * (kEarth + p.z);
}

Quat facing(V3 z, V3 x) {
    const V3 y = normalize(cross(z, x));
    x = cross(y, z);
    const float t = x.x + y.y + z.z;
    Quat q;
    if (t > 0) { const float s = 2 * sqrtf(1 + t); q = quat(0.25f * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s); }
    else if (x.x > y.y && x.x > z.z) { const float s = 2 * sqrtf(1 + x.x - y.y - z.z); q = quat((y.z - z.y) / s, 0.25f * s, (y.x + x.y) / s, (z.x + x.z) / s); }
    else if (y.y > z.z) { const float s = 2 * sqrtf(1 + y.y - x.x - z.z); q = quat((z.x - x.z) / s, (y.x + x.y) / s, 0.25f * s, (z.y + y.z) / s); }
    else { const float s = 2 * sqrtf(1 + z.z - x.x - y.y); q = quat((x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25f * s); }
    return q;
}
static Quat unit(Quat q) {
    const float n = 1 / sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return quat(q.w * n, q.x * n, q.y * n, q.z * n);
}
static Quat mix(Quat a, Quat b, float f) {
    const float s = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0 ? -f : f, g = 1 - f;
    return unit(quat(a.w * g + b.w * s, a.x * g + b.x * s, a.y * g + b.y * s, a.z * g + b.z * s));
}

V3 turn_to(const MassProps& m, Quat q, V3 w, Quat to, float rate, float strong, float quick) {
    const Quat d = conj(q) * to;
    const float sign = d.w < 0 ? -2.0f : 2.0f;
    V3 err = v3(d.x, d.y, d.z) * sign;
    const float half = clampf(length(err) / 2, 0, 1), angle = 2 * asinf(half);
    if (half > 1e-6f) err = err * (angle / (2 * half));
    const float most = minf(rate, sqrtf(strong * angle)), want = quick * angle;
    const V3 go = angle > 1e-6f ? err * (minf(want, most) / angle) : v3(0, 0, 0), push = (go - w) * (2.5f * quick);
    return v3(m.It * push.x, m.It * push.y, m.Iz * push.z);
}

// ---- The booster on its way back ----

// Its masses with the ring on top, if that is still there.
static MassProps booster_mass(const LaunchConfig& c, float prop, bool ring) {
    MassProps m = mass_props(c.sim.vehicle, prop);
    if (!ring) return m;
    const float add = c.stack.ring_mass, z = c.sim.world.booster_length + 0.5f * c.stack.ring_length, R = c.sim.world.booster_radius;
    const float mass = m.mass + add, cg = (m.mass * m.cg + add * z) / mass, a = m.cg - cg, b = z - cg;
    m.It += m.mass * a * a + add * (R * R / 2 + b * b);
    m.Iz += add * R * R;
    m.mass = mass;
    m.cg = cg;
    return m;
}

// step_dynamics with the ring, thrusters, a push along the body from the ship's exhaust, and
// the ground curving away underneath, which counts on the long way back.
static void step_return(const LaunchConfig& c, BoosterFrame& s, const Action& a, V3 gas, float push) {
    const SimConfig& k = c.sim;
    const VehicleConfig& v = k.vehicle;
    EnvState& e = s.e;
    e.step++;
    step_actuators(k, e, a);
    e.arm_angle = approach(e.arm_angle, k.world.arm_open_angle, k.world.arm_rate * k.dt);  // the tower opens up again
    for (float& t : e.f.temp) t += (k.heat.ambient - t) * (k.dt / c.back.tower_cools);  // under the pad's water
    const MassProps m = booster_mass(c, e.f.prop, s.ring == 1);
    const V3 arm = rotate(e.q, v3(0, 0, m.cg)), cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
    const Air air = atmosphere(cg.z);
    const V3 rel = vcg - mean_wind(k.wind, e.f, cg.z) - e.f.gust;
    step_gust(k, e, cg.z, length(rel));
    const Quat inv = conj(e.q);
    const V3 wb = rotate(inv, e.omega), flow_in = rotate(inv, rel);
    Loads L = no_loads();
    const float thrust = engine_loads(v, e, air.pressure, m.cg, L);
    aero_loads(v, k.world, e.f, air, flow_in, wb, thrust, m.cg, L);
    const float speed = length(flow_in);
    e.f.bend = 0.5f * air.density * speed * sqrtf(flow_in.x * flow_in.x + flow_in.y * flow_in.y);
    s.q = 0.5f * air.density * speed * speed;
    s.mach = speed / air.sound;
    L.force.z -= push;
    const float flow = engine_flow(v, 1) * burning(e), lever = m.cg - v.engine_z;
    L.torque = L.torque - v3(wb.x, wb.y, 0) * (flow * lever * lever) + gas;
    const V3 felt = rotate(e.q, L.force) * (1 / m.mass);
    e.f.load = length(felt) / kG0;
    const float curve = (vcg.x * vcg.x + vcg.y * vcg.y) / (float)(kEarth + cg.z);
    move_body(e, m, cg, vcg, felt + gravity(cg, vcg) + v3(0, 0, curve), wb, L.torque, k.dt);
    e.f.prop = maxf(0.0f, e.f.prop - flow * k.dt);
}

// Where the booster passes height z if it just falls from here, tail first, and when.
struct Fall { V3 pos, vel; float time; };
static Fall fall_to(const LaunchConfig& c, const EnvState& e, float mass, float z) {
    const VehicleConfig& v = c.sim.vehicle;
    const float A = kPi * c.sim.world.booster_radius * c.sim.world.booster_radius, fins = 4 * v.fin_area * v.fin_ca;
    Fall f = {e.pos, e.vel, 0};
    auto pull = [&](V3 p, V3 u) {
        const Air air = atmosphere(p.z);
        const V3 rel = u - mean_wind(c.sim.wind, e.f, p.z);
        const float s = length(rel);
        return gravity(p, u) + v3(0, 0, (u.x * u.x + u.y * u.y) / (float)(kEarth + p.z)) -
               rel * (0.5f * air.density * s * (A * axial_cd(s / air.sound) + fins) / mass);
    };
    while (f.time < 600 && !(f.pos.z <= z && f.vel.z < 0)) {
        const float dt = f.pos.z > 45000 ? 1.0f : 0.25f;
        const V3 a = pull(f.pos, f.vel), mid = f.vel + a * (0.5f * dt), b = pull(f.pos + f.vel * (0.5f * dt), mid);
        f.pos = f.pos + mid * dt;
        f.vel = f.vel + b * dt;
        f.time += dt;
    }
    return f;
}

struct Returning {
    float burn_end = -1, next_look = -1;
    V3 back = {-1, 0, 0};  // level direction of the burn back
    V3 miss = {0, 0, 0};   // from where it would come down to where it should
    float fall_time = 0;
    bool ring_out = false;  // the ring of ten has done its part
};

static Action fly_back(const LaunchConfig& c, BoosterFrame& s, Returning& g, float since, V3& gas) {
    const VehicleConfig& v = c.sim.vehicle;
    const ReturnConfig& r = c.back;
    EnvState& e = s.e;
    Action out = no_action();
    gas = v3(0, 0, 0);
    const MassProps m = booster_mass(c, e.f.prop, s.ring == 1);
    const Quat inv = conj(e.q);
    const V3 up = rotate(e.q, v3(0, 0, 1)), wb = rotate(inv, e.omega);
    const Air air = atmosphere(e.pos.z);

    // Where it is headed: the point over the sea where a landing's last stretch begins.
    if (since > g.next_look) {
        const V3 entry = c.sim.approach.entry;
        const Fall f = fall_to(c, e, m.mass, entry.z);
        const float out_to_sea = s.phase < RP_GLIDE ? r.offshore : 0.0f;
        g.miss = v3(entry.x + out_to_sea - f.pos.x, entry.y - f.pos.y, 0);
        g.fall_time = f.time;
        g.next_look = since + (s.phase == RP_BOOSTBACK ? 0.05f : 0.25f);
        const float far = length(g.miss);
        if (s.phase <= RP_BOOSTBACK && far > 4000) g.back = g.miss * (1 / far);
    }

    float T = 0;
    for (int i = 0; i < kEngines; ++i) T += engine_thrust(v, e.f.level[i], air.pressure);
    V3 nose = up, side = v3(0, 1, 0);
    float rate = 4 * kDeg;
    const V3 home = normalize(v3(g.back.x * cosf(r.dip), g.back.y * cosf(r.dip), -sinf(r.dip)));
    if (s.phase == RP_PARTING && since > r.turn_after) s.phase = RP_TURN;
    if (s.phase == RP_TURN && dot(up, home) > cosf(12 * kDeg)) s.phase = RP_BOOSTBACK;
    if (s.phase == RP_TURN || s.phase == RP_BOOSTBACK) {
        nose = home;
        rate = r.turn_rate;
        side = normalize(cross(v3(0, 0, 1), g.back) * -1.0f);
        const bool ring = since > r.relight && dot(up, home) > cosf(r.relight_angle);
        const float a = T / m.mass, left = dot(g.miss, g.back) / maxf(a * g.fall_time, 1.0f);
        if (s.phase == RP_BOOSTBACK && g.fall_time > 0) {
            if (left < 2.0f) g.ring_out = true;
            if (g.ring_out && left < 0.12f) { s.phase = RP_COAST; g.burn_end = since; }
        }
        const float u = (r.burn_level - v.min_throttle) / (1 - v.min_throttle);
        for (int i = 0; i < kEngines; ++i)
            out.u[ACT_ENGINE0 + i] = s.phase == RP_COAST ? 0 : i < 3 ? u : ring && !g.ring_out ? u : 0;
    } else if (s.phase == RP_PARTING) {
        nose = rotate(e.q, v3(0, 0, 1));
        side = rotate(e.q, v3(0, 1, 0));
        rate = 0.5f * kDeg;
        for (int i = 0; i < 3; ++i) out.u[ACT_ENGINE0 + i] = 0.001f;
    }
    if (s.phase == RP_COAST && s.q > 1500 && e.vel.z < 0) s.phase = RP_GLIDE;

    if (s.phase == RP_GLIDE) {
        // Tail into the wind, leaning a little to slide toward the entry point.
        const V3 rel = e.vel - mean_wind(c.sim.wind, e.f, e.pos.z);
        const V3 path = normalize(rel * -1.0f);
        const float R = c.sim.world.booster_radius, t = maxf(g.fall_time, 2.0f);
        const float per = s.q * (4 * kPi * R * R + 0.25f * v.crossflow_cd * 2 * R * c.sim.world.booster_length) / m.mass;  // m/s^2 per rad
        V3 want = g.miss * (2.2f / (t * t));
        want = want - path * dot(want, path);
        V3 lean = want * (-1 / maxf(per, 0.5f));
        const float most = minf(r.lean_max, r.side_load / maxf(s.q, 1.0f)), far = length(lean);
        if (far > most) lean = lean * (most / far);
        const V3 aim = normalize(path + lean);
        const Flight f = read_flight(c.sim, e);
        out = steer(c.sim, e, f, aim, 0, 0, false);
        const V3 M = turn_to(m, e.q, wb, facing(aim, cross(v3(0, 1, 0), aim)), rate, r.gas_torque / m.It, 0.5f);
        const float k = r.gas_torque * clampf(1 - s.q / 20000, 0.0f, 1.0f);
        gas = v3(clampf(M.x, -k, k), clampf(M.y, -k, k), clampf(M.z, -0.1f * k, 0.1f * k));
        return out;
    }
    if (s.phase == RP_COAST) {
        // Once the ring is off, swing round to fall tail first.
        if (since > g.burn_end + r.ring_drop + 3) {
            const V3 to = fall_to(c, e, m.mass, 45000).vel;
            nose = normalize(to * -1.0f);
        } else nose = home;
        side = v3(0, 1, 0);
        rate = 2.5f * kDeg;
    }

    // Attitude: the engines' gimbal, and cold gas for what that cannot do.
    const float lever = m.cg - v.engine_z, can = T * v.gimbal_max * lever;
    const Quat to = facing(nose, cross(side, nose));
    const V3 M = turn_to(m, e.q, wb, to, rate, 0.8f * (0.5f * can + r.gas_torque) / m.It, 0.8f);
    V3 left = M;
    if (T > 1e5f) {
        out.u[ACT_GIMBAL_X] = clampf(-M.y / can, -1, 1);
        out.u[ACT_GIMBAL_Y] = clampf(M.x / can, -1, 1);
        left = v3(M.x - can * out.u[ACT_GIMBAL_Y], M.y + can * out.u[ACT_GIMBAL_X], M.z);
    }
    const float k = r.gas_torque;
    gas = v3(clampf(left.x, -k, k), clampf(left.y, -k, k), clampf(left.z, -0.15f * k, 0.15f * k));
    return out;
}

// Hands the booster over to whatever lands it: the same kind of start as a landing attempt
// on the realistic level.
static SimConfig landing_rules(const LaunchConfig& c) {
    SimConfig k = c.sim;
    set_level(k, LEVEL_REALISTIC);
    k.wind = c.sim.wind;
    k.vehicle.fail_min = c.sim.vehicle.fail_min;
    k.vehicle.fail_max = c.sim.vehicle.fail_max;
    return k;
}
static void begin_landing(const SimConfig& k, EnvState& e) {
    const EnvState was = e;
    e.hold_steps = e.step = e.cond = e.pins_above = e.touched = e.starts = e.relights = e.lit = 0;
    e.phase = PH_COAST;
    e.earned = 0;
    e.ceiling = k.approach.ceiling;
    e.time_limit = k.max_time;
    e.outcome = RUNNING;
    e.seed = hash_u(was.seed, 77, 7);
    FlightState& f = e.f;
    f.impact = f.strain = f.spun = f.wear = f.astray = 0;
    const VehicleConfig& v = k.vehicle;
    const float chance = v.fail_min + (v.fail_max - v.fail_min) * uniform01(e.seed, 0, 199);
    for (int i = 0; i < kEngines; ++i) {
        f.life[i] = 1e6f;
        if (uniform01(e.seed, 0, 200 + i) < chance) f.life[i] = (i < 3 ? v.fail_centre : v.fail_ring) * uniform01(e.seed, 0, 220 + i);
    }
}

// ---- The ship ----

MassProps ship_mass(const LaunchConfig& c, float prop, int sats) {
    const ShipConfig& u = c.ship;
    const StackConfig& k = c.stack;
    const float r2 = k.tank_radius * k.tank_radius, area = kPi * r2, share = u.lox / (u.lox + u.ch4);
    const float lox = prop * share, ch4 = prop - lox, h1 = lox / (k.lox_density * area), h2 = ch4 / (k.ch4_density * area);
    const float cargo = sats * c.orbit.sat_mass;
    const float mass[4] = {u.dry_mass, cargo, lox, ch4}, z[4] = {u.dry_cg_z, u.payload_z + 1, u.lox_z + 0.5f * h1, u.ch4_z + 0.5f * h2};
    const float gt[4] = {u.gyration_t * u.gyration_t, 4, h1 * h1 / 12 + r2 / 4, h2 * h2 / 12 + r2 / 4}, gz[4] = {u.gyration_z * u.gyration_z, 4, r2 / 2, r2 / 2};
    MassProps m = {0, 0, 0, 0};
    for (int i = 0; i < 4; ++i) { m.mass += mass[i]; m.cg += mass[i] * z[i]; }
    m.cg /= m.mass;
    for (int i = 0; i < 4; ++i) { m.It += mass[i] * (gt[i] + (z[i] - m.cg) * (z[i] - m.cg)); m.Iz += mass[i] * gz[i]; }
    return m;
}

void orbit_of(V3d r, V3d v, float& perigee, float& apogee) {
    const V3d u = v + cross(kSpin, r);  // as seen from the stars
    const double n = length(r), energy = dot(u, u) / 2 - kMu / n, a = -kMu / (2 * energy), h = length(cross(r, u));
    const double e = std::sqrt(std::max(0.0, 1 - h * h / (kMu * a)));
    perigee = (float)(a * (1 - e) - kEarth);
    apogee = (float)(a * (1 + e) - kEarth);
}

// Gravity and what comes from riding on a turning Earth.
static V3d fall(V3d r, V3d v) {
    const double n = length(r);
    return r * (-kMu / (n * n * n)) - cross(kSpin, v) * 2 - cross(kSpin, cross(kSpin, r));
}

V3 sat_in_bay(const OrbitConfig& o, int i, float feed, float pushed) {
    return v3(0.9f - pushed, 0, o.slot_z + maxf(i - feed, 0.0f) * (o.sat.z + 0.08f));
}

struct Sat { bool free = false; V3d r, v; V3 spin = {0, 0, 0}; };

struct ShipPilot {
    float cut = -1;        // when the wide engines stopped
    float climb = 0;       // m/s^2, the last upward push asked for
    Quat hold = {1, 0, 0, 0};
    bool holding = false;
    Sat sats[kSats];
};

static void step_ship(const LaunchConfig& c, ShipFrame& s, ShipPilot& g, float dt) {
    const OrbitConfig& o = c.orbit;
    s.clock += dt;
    const MassProps m = ship_mass(c, s.prop, kSats - s.sats_out);
    const V3 arm = rotate(s.q, v3(0, 0, m.cg));
    const V3 spin = rotate(s.q, s.omega);
    V3d r = s.r + wide(arm), v = s.v + wide(cross(spin, arm));
    const V3d up = r * (1 / length(r));
    const double n = length(r), climb = dot(v, up);
    const V3d u = v + cross(kSpin, r), flat = u - up * dot(u, up);
    const double across = length(flat);
    const V3 ahead = narrow(flat * (1 / across)), above = narrow(up);

    // ---- Guidance: reach the altitude level and fast enough, both at the same moment.
    const float full = 3 * (o.thrust_sl + o.thrust_vac) * o.level;
    const float flow_full = 3 * o.level * (o.thrust_sl / o.isp_sl + o.thrust_vac / o.isp_vac) / kG0;
    float level = 0, wide_level = 0;
    V3 nose = ahead;
    if (s.phase == SP_STARTING || s.phase == SP_BURN || s.phase == SP_CENTRE) {
        const double ra = kEarth + o.apogee, a = (n + ra) / 2, goal = std::sqrt(kMu * (2 / n - 1 / a));
        const float left = (float)(goal - across);
        const bool alone = s.phase == SP_CENTRE;
        float push = alone ? 3 * o.thrust_sl * 0.62f : full, top = alone ? 1e9f : o.load_limit;
        // Time left: full thrust until the load limit, then at that limit.
        const float ve = full / flow_full, dv = maxf(left, 0.0f) / 0.96f, light = full / o.load_limit;
        const float first = m.mass > light ? ve * logf(m.mass / light) : 0.0f;
        float t = dv < first ? m.mass / flow_full * (1 - expf(-dv / ve)) : maxf(m.mass - light, 0.0f) / flow_full + (dv - first) / o.load_limit;
        if (alone) t = dv * m.mass / push;
        else t += 0.5f * o.alone;
        const float thrust = minf(push, top * m.mass), pull = thrust / m.mass;
        const float heavy = (float)(kMu / (n * n) - across * across / n), dh = o.altitude - (float)(n - kEarth - m.cg);
        if (t > 18) g.climb = 6 * dh / (t * t) - 4 * (float)climb / t;
        else g.climb = -0.15f * (float)climb;
        const float sine = clampf((g.climb + heavy) / maxf(pull, 1.0f), -0.35f, 0.75f);
        nose = ahead * sqrtf(1 - sine * sine) + above * sine;
        level = wide_level = o.level * thrust / push;
        if (alone) { level = 0.62f; wide_level = 0; }
        if (s.phase == SP_STARTING) nose = rotate(s.q, v3(0, 0, 1));
        if (s.phase == SP_BURN && left < o.alone * 3 * o.thrust_sl * 0.62f / m.mass) { s.phase = SP_CENTRE; g.cut = s.clock; }
        if (s.phase == SP_CENTRE && left <= 0.3f * pull * 0.5f) s.phase = SP_COAST;
        if (s.prop <= 0) s.phase = SP_COAST;
    }
    const float ramp = dt / o.start_time;
    s.thrust = 0;
    float flow = 0, centre = 0;
    for (int i = 0; i < kShipEngines; ++i) {
        const float target = s.phase >= SP_COAST ? 0.0f : i < 3 ? level : wide_level;
        s.level[i] = approach(s.level[i], target, target > 0 ? ramp : dt / 0.3f);
        const float F = s.level[i] * (i < 3 ? o.thrust_sl : o.thrust_vac);
        s.thrust += F;
        if (i < 3) centre += F;
        flow += F / ((i < 3 ? o.isp_sl : o.isp_vac) * kG0);
    }

    // ---- Attitude: heat shield toward the Earth; in orbit the bare side rolls to the sun.
    V3 belly = above * -1.0f;
    float rate = o.turn_rate;
    if (s.phase >= SP_COAST) {
        nose = ahead;
        belly = rotate(axis_angle(nose, o.roll), belly);
        rate = 0.8f * kDeg;
    }
    const V3 track = cross(narrow(up), narrow(v * (1 / n)));  // turning with the horizon
    const float lever = m.cg - 2.3f, can = centre * o.gimbal_max * lever;
    V3 M = turn_to(m, s.q, s.omega - rotate(conj(s.q), track), facing(nose, belly), rate, 0.5f * (0.4f * can + o.gas_torque) / m.It, s.thrust > 0 ? 0.6f : 0.25f);
    float gx = 0, gy = 0;
    if (centre > 1e5f) { gx = clampf(-M.y / can, -1, 1) * o.gimbal_max; gy = clampf(M.x / can, -1, 1) * o.gimbal_max; }
    s.gimbal[0] = approach(s.gimbal[0], gx, o.gimbal_rate * dt);
    s.gimbal[1] = approach(s.gimbal[1], gy, o.gimbal_rate * dt);
    const V3 made = v3(centre * lever * sinf(s.gimbal[1]), -centre * lever * sinf(s.gimbal[0]), 0), rest = M - made;
    const float k = o.gas_torque;
    const V3 torque = made + v3(clampf(rest.x, -k, k), clampf(rest.y, -k, k), clampf(rest.z, -0.3f * k, 0.3f * k));
    const V3 body = v3(centre * sinf(s.gimbal[0]), centre * sinf(s.gimbal[1]), s.thrust - centre * (1 - cosf(s.gimbal[0]) * cosf(s.gimbal[1])));
    s.load = length(body) / m.mass / kG0;

    // ---- Motion: leapfrog for the centre of mass.
    const V3d felt = wide(rotate(s.q, body) * (1 / m.mass));
    V3d half = v + (fall(r, v) + felt) * (0.5 * dt);
    r = r + half * dt;
    v = half + (fall(r, half) + felt) * (0.5 * dt);
    V3 w = s.omega;
    const V3 gyro = cross(w, v3(m.It * w.x, m.It * w.y, m.Iz * w.z)), t = torque - gyro;
    w = w + v3(t.x / m.It, t.y / m.It, t.z / m.Iz) * dt;
    const float turn = length(w);
    if (turn > 1e-8f) s.q = unit(s.q * axis_angle(w * (1 / turn), turn * dt));
    s.omega = w;
    s.prop = maxf(0.0f, s.prop - flow * dt);
    const V3 arm2 = rotate(s.q, v3(0, 0, m.cg));
    s.r = r - wide(arm2);
    s.v = v - wide(cross(rotate(s.q, w), arm2));
    orbit_of(r, v, s.perigee, s.apogee);

    // ---- Cargo.
    if (s.phase == SP_COAST && s.clock >= o.door_opens) s.phase = SP_DEPLOY;
    s.door = clampf((s.clock - o.door_opens) / o.door_time, 0.0f, 1.0f);
    s.feed = 0;
    for (int i = 0; i < kSats; ++i) {
        Sat& z = g.sats[i];
        const float since = s.clock - o.first - i * o.every;
        // The stack moves down as soon as the one before is well clear.
        if (i > 0) { const float f = clampf((since + o.every - o.push_time - 12) / 10, 0.0f, 1.0f); s.feed += f * f * (3 - 2 * f); }
        if (z.free) {
            V3d h = z.v + fall(z.r, z.v) * (0.5 * dt);
            z.r = z.r + h * dt;
            z.v = h + fall(z.r, h) * (0.5 * dt);
            s.sat_q[i] = unit(axis_angle(normalize(z.spin), length(z.spin) * dt) * s.sat_q[i]);
            s.sat[i] = narrow(z.r - s.r);
            continue;
        }
        // Picks up speed over the push, then slides out at a steady pace.
        const float run = clampf(since, 0.0f, o.push_time), soft = 3.0f, pace = o.push_speed;
        const float moved = run < soft ? 0.5f * pace * run * run / soft : pace * (run - 0.5f * soft), speed = run < soft ? pace * run / soft : pace;
        const V3 at = sat_in_bay(o, i, s.feed, moved);
        s.sat[i] = rotate(s.q, at);
        s.sat_q[i] = s.q;
        if (since >= o.push_time) {
            z.free = true;
            z.r = s.r + wide(s.sat[i]);
            z.v = s.v + wide(cross(rotate(s.q, s.omega), s.sat[i]) + rotate(s.q, v3(-speed, 0, 0)));
            z.spin = rotate(s.q, v3(0.1f * uniform01(i, 1, 1), 0.5f * (uniform01(i, 1, 2) - 0.3f), 0.2f * uniform01(i, 1, 3)) * kDeg) + track;
            s.sats_out = i + 1;
        }
    }
    if (s.sats_out == kSats && s.phase == SP_DEPLOY) s.phase = SP_DONE;
}

// ---- All of it ----

MissionRecording fly_mission(const LaunchConfig& c, int id, unsigned seed, const Lander& lander, const Lander& ship) {
    MissionRecording r;
    r.up = fly_launch(c, id, seed);
    r.agent = (bool)lander;
    auto event = [&](float clock, const char* name) { r.events.push_back({clock, name}); };
    StackState s = r.up.frames.back();
    event(c.stack.ignition, "Engines start");
    event(c.stack.release, "Liftoff");
    if (s.max_q_at > 0) event(s.max_q_at, "Highest air pressure");
    if (s.outcome != AT_STAGING) {
        if (s.outcome != PAD_ABORT) r.blasts.push_back({r.up.end(), s.b.pos + rotate(s.b.q, v3(0, 0, 0.3f * c.length())), 2.0f});
        return r;
    }
    const float dt = c.sim.dt, cutoff = launch_clock(c, s);
    event(cutoff, "Main engines off");

    // ---- Hot staging: still joined, the ship lights its engines.
    const ReturnConfig& k = c.back;
    const OrbitConfig& o = c.orbit;
    const VehicleConfig& v = c.sim.vehicle;
    ShipFrame u = {};
    u.prop = c.ship.lox + c.ship.ch4;
    u.phase = SP_RIDING;
    auto ride = [&] {
        const Quat place = place_under(round_of(c.site.to_map(s.b.pos))) * axis_angle(v3(0, 0, 1), -c.site.turn);
        const V3 up = rotate(s.b.q, v3(0, 0, c.ship_z()));
        u.clock = launch_clock(c, s);
        u.r = round_of(c.site.to_map(s.b.pos + up));
        u.v = wide(rotate(place, s.b.vel + cross(s.b.omega, up)));
        u.q = place * s.b.q;
        u.omega = rotate(conj(s.b.q), s.b.omega);
        for (int i = 0; i < kSats; ++i) { u.sat[i] = rotate(u.q, sat_in_bay(o, i, 0, 0)); u.sat_q[i] = u.q; }
        orbit_of(u.r, u.v, u.perigee, u.apogee);
    };
    ride();
    r.ship.push_back(u);
    while (true) {
        Action a = no_action();
        for (int i = 0; i < 3; ++i) a.u[ACT_ENGINE0 + i] = maxf(0.001f, (k.idle - v.min_throttle) / (1 - v.min_throttle));
        EnvState& e = s.b;
        e.step++;
        const float clock = launch_clock(c, s);
        if (u.phase == SP_RIDING && clock >= cutoff + k.ship_start) { u.phase = SP_STARTING; event(clock, "Ship's engines start"); }
        step_actuators(c.sim, e, a);
        const MassProps m = stack_mass(c, e.f.prop);
        const V3 arm = rotate(e.q, v3(0, 0, m.cg)), cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
        const V3 wb = rotate(conj(e.q), e.omega);
        const Air air = atmosphere(cg.z);
        Loads L = no_loads();
        s.thrust = engine_loads(v, e, air.pressure, m.cg, L);
        u.thrust = 0;
        for (int i = 0; i < kShipEngines; ++i) {
            if (u.phase == SP_STARTING) u.level[i] = approach(u.level[i], o.level, dt / o.start_time);
            u.thrust += u.level[i] * (i < 3 ? o.thrust_sl : o.thrust_vac);
        }
        // The exhaust has nowhere to go but out through the ring, so part of the ship's push
        // is lost against the booster's nose.
        L.force.z += u.thrust * (1 - k.blast);
        const V3 felt = rotate(e.q, L.force) * (1 / m.mass);
        e.f.load = u.load = length(felt) / kG0;
        const float curve = (vcg.x * vcg.x + vcg.y * vcg.y) / (float)(kEarth + cg.z);
        move_body(e, m, cg, vcg, felt + gravity(cg, vcg) + v3(0, 0, curve), wb, v3(-wb.x * m.It * 0.2f, -wb.y * m.It * 0.2f, 0), dt);
        e.f.prop = maxf(0.0f, e.f.prop - engine_flow(v, 1) * burning(e) * dt);
        for (int i = 0; i < kOuterEngines; ++i) s.outer[i] = approach(s.outer[i], 0, dt / v.stop_time);
        s.q = 0.5f * air.density * dot(vcg, vcg);
        s.mach = length(vcg) / air.sound;
        ride();
        const bool go = u.thrust >= k.let_go * o.level * 3 * (o.thrust_sl + o.thrust_vac);
        if (e.step % 2 == 0 || go) { r.up.frames.push_back(s); r.ship.push_back(u); }
        if (go) break;
    }
    r.parted = true;
    r.part = u.clock;
    event(u.clock, "Ship and booster part");

    // ---- The booster.
    BoosterFrame b = {};
    b.clock = u.clock;
    b.e = s.b;
    b.q = s.q;
    b.mach = s.mach;
    b.ring = 1;
    b.ring_q = quat(1, 0, 0, 0);
    r.back.push_back(b);
    Returning g;
    V3 ring_v = {0, 0, 0}, ring_w = {0, 0, 0};
    float gap = 0, gap_speed = 0;
    const SimConfig rules = landing_rules(c);
    Action act = no_action();
    for (int n = 1; b.clock < r.part + 700; ++n) {
        b.clock = r.part + n * dt;
        const float since = n * dt;
        const int was = b.phase;
        if (b.phase == RP_LANDING) {
            EnvState& e = b.e;
            if (lander && e.step % rules.action_repeat == 0) act = lander(observe(rules, e));
            if (lander) step_env(rules, e, act);
            else step_env(rules, e);
            const Air air = atmosphere(e.pos.z);
            const float speed = length(e.vel - mean_wind(rules.wind, e.f, e.pos.z));
            b.q = 0.5f * air.density * speed * speed;
            b.mach = speed / air.sound;
            if (e.outcome != RUNNING) b.phase = RP_DONE;
        } else {
            V3 gas;
            const Action a = fly_back(c, b, g, since, gas);
            // The ship's exhaust pushes the booster back until it is some way off.
            const float blast = since < 8 ? k.blast * o.level * 3 * (o.thrust_sl + o.thrust_vac) * expf(-gap / k.blast_reach) : 0.0f;
            step_return(c, b, a, gas, blast);
            gap_speed += (8.0f + blast / 5.8e5f - 4.5f) * dt;
            gap += gap_speed * dt;
            if (b.e.pos.z < 1000) { b.e.outcome = CRASH_GROUND; b.phase = RP_DONE; }
            if (b.phase == RP_GLIDE && b.e.pos.z <= k.handover) {
                begin_landing(rules, b.e);
                if (c.sabotage == 1) for (float& life : b.e.f.life) life = 1.5f;
                b.phase = RP_LANDING;
            }
        }
        if (b.ring == 1 && b.phase == RP_COAST && since > g.burn_end + k.ring_drop) {
            b.ring = 2;
            b.ring_pos = b.e.pos;
            b.ring_q = b.e.q;
            ring_v = b.e.vel + rotate(b.e.q, v3(0.15f, 0.1f, 3.5f));
            ring_w = rotate(b.e.q, v3(2.1f, 3.4f, 0.4f) * kDeg) + b.e.omega;
            event(b.clock, "Staging ring thrown off");
        } else if (b.ring == 2) {
            // Tumbles about its own middle, 70 m up from where the base would be.
            const V3 mid = rotate(b.ring_q, v3(0, 0, c.sim.world.booster_length + 1));
            ring_v = ring_v + (gravity(b.ring_pos, ring_v) + v3(0, 0, (ring_v.x * ring_v.x + ring_v.y * ring_v.y) / (float)kEarth)) * dt;
            const float turn = length(ring_w);
            b.ring_q = unit(axis_angle(ring_w * (1 / turn), turn * dt) * b.ring_q);
            b.ring_pos = b.ring_pos + mid + ring_v * dt - rotate(b.ring_q, v3(0, 0, c.sim.world.booster_length + 1));
            if (since > g.burn_end + 60) b.ring = 0;
        }
        if (b.phase != was) {
            if (b.phase == RP_BOOSTBACK) event(b.clock, "Boostback burn");
            if (b.phase == RP_COAST) event(b.clock, "Boostback burn ends");
            if (b.phase == RP_LANDING) event(b.clock, r.agent ? "Trained agent takes over" : "Landing pilot takes over");
            if (b.phase == RP_DONE) event(b.clock, b.e.outcome == CAUGHT ? "Booster caught" : "Booster lost");
        }
        if (n % 2 == 0 || b.phase == RP_DONE) r.back.push_back(b);
        if (b.phase == RP_DONE) break;
    }
    r.landing = b.e.outcome;
    if (r.landing != CAUGHT) r.blasts.push_back({b.clock, b.e.pos + rotate(b.e.q, v3(0, 0, 0.2f * c.sim.world.booster_length)), 1.0f});

    // ---- The ship, at its own pace: finer while it is near the booster.
    ShipPilot p;
    const float last = o.first + (kSats - 1) * o.every + o.push_time + o.linger;
    u.phase = SP_BURN;
    int n = 0;
    while (u.clock < last) {
        const int was = u.phase, out = u.sats_out;
        step_ship(c, u, p, 0.02f);
        if (u.phase != was) {
            if (u.phase == SP_CENTRE) event(u.clock, "Ship's wide engines off");
            if (u.phase == SP_COAST) event(u.clock, "In orbit, engines off");
            if (u.phase == SP_DEPLOY) event(u.clock, "Payload door opens");
        }
        if (u.sats_out != out) event(u.clock, "Satellite out");
        if (++n % (u.clock < r.part + 20 ? 1 : u.phase < SP_COAST ? 5 : 20) == 0) r.ship.push_back(u);
        if (length(u.r) < kEarth + 40000) break;  // fell back: nothing more to see
    }
    if (r.ship.back().clock < u.clock) r.ship.push_back(u);

    // ---- The ship's way home, a day later.
    if (u.sats_out == kSats) {
        r.home = fly_home(c, hash_u(seed, id, 31), u.clock + 0.02f, ship);
        const HomeFrame& end = r.home.back();
        r.ship_landing = end.e.outcome;
        float touch = end.clock;
        int was = -1;
        bool agent = false;
        for (const HomeFrame& f : r.home) {
            if (f.agent && !agent) event(f.clock, "Trained agent flies the ship");
            agent = f.agent;
            if (f.phase == was) continue;
            was = f.phase;
            if (was == HP_ENTRY) event(f.clock, "Ship back in the air");
            if (was == HP_BELLY) event(f.clock, "Belly flop");
            if (was == HP_FLIP) event(f.clock, "Ship flips upright");
            if (was == HP_DOWN) event(f.clock, "Over tower 1");
            if (was == HP_HANG) { touch = f.clock; event(f.clock, "Ship caught"); }
            if (was == HP_LOST) event(f.clock, "Ship lost");
        }
        r.skipped = c.home.caught_at - touch;
        if (r.ship_landing != CAUGHT) r.blasts.push_back({end.clock, end.e.pos + rotate(end.e.q, v3(0, 0, 0.25f * c.ship.length)), 1.0f});
    }

    // ---- Where nothing happens for a while.
    auto when = [&](const char* name) { for (const FlightEvent& e : r.events) if (!std::strcmp(e.name, name)) return e.clock; return -1.0f; };
    auto cut = [&](float from, float to, const char* title) { if (to > from + 1) r.cuts.push_back({from, to, title}); };
    const float seen = r.watched(), off = when("In orbit, engines off"), wide_off = when("Ship's wide engines off");
    if (wide_off > 0) cut(seen, wide_off - 45, "The ship, nearly in orbit");
    if (off > 0 && u.sats_out) {
        cut(maxf(off + 12, seen), o.door_opens - 4, "The cargo door opens");
        // Four satellites in one go, then the last of the eight.
        cut(o.first + 3 * o.every + o.push_time + 6, o.first + (kSats - 1) * o.every - 5, "The last of the eight Starlinks");
    }
    std::stable_sort(r.events.begin(), r.events.end(), [](const FlightEvent& a, const FlightEvent& b) { return a.clock < b.clock; });
    return r;
}

std::vector<MissionRecording> fly_missions(const LaunchConfig& cfg, int count, unsigned seed, const Lander& lander, const Lander& ship) {
    std::vector<MissionRecording> all(count);
    std::atomic<int> next{0};
    auto work = [&] { for (int i; (i = next++) < count;) all[i] = fly_mission(cfg, i, seed, lander, ship); };
    std::vector<std::thread> crew(std::min(count, (int)std::max(1u, std::thread::hardware_concurrency())));
    for (auto& t : crew) t = std::thread(work);
    for (auto& t : crew) t.join();
    return all;
}

BoosterFrame MissionRecording::booster_at(float clock) const {
    auto hi = std::upper_bound(back.begin(), back.end(), clock, [](float t, const BoosterFrame& b) { return t < b.clock; });
    if (hi == back.begin()) return back.front();
    if (hi == back.end()) return back.back();
    const BoosterFrame &a = *(hi - 1), &b = *hi;
    const float f = (clock - a.clock) / (b.clock - a.clock);
    BoosterFrame s = a;
    s.clock = clock;
    s.e = blend(a.e, b.e, f);
    s.q = a.q + (b.q - a.q) * f;
    s.mach = a.mach + (b.mach - a.mach) * f;
    if (a.ring == 2 && b.ring == 2) { s.ring_pos = a.ring_pos + (b.ring_pos - a.ring_pos) * f; s.ring_q = mix(a.ring_q, b.ring_q, f); }
    return s;
}

ShipFrame MissionRecording::ship_at(float clock) const {
    auto hi = std::upper_bound(ship.begin(), ship.end(), clock, [](float t, const ShipFrame& b) { return t < b.clock; });
    if (hi == ship.begin()) return ship.front();
    if (hi == ship.end()) return ship.back();
    const ShipFrame &a = *(hi - 1), &b = *hi;
    const float f = (clock - a.clock) / (b.clock - a.clock);
    auto lerp = [&](float x, float y) { return x + (y - x) * f; };
    ShipFrame s = a;
    s.clock = clock;
    s.r = a.r + (b.r - a.r) * (double)f;
    s.v = a.v + (b.v - a.v) * (double)f;
    s.q = mix(a.q, b.q, f);
    s.omega = a.omega + (b.omega - a.omega) * f;
    for (int i = 0; i < kShipEngines; ++i) s.level[i] = lerp(a.level[i], b.level[i]);
    for (int i = 0; i < 2; ++i) s.gimbal[i] = lerp(a.gimbal[i], b.gimbal[i]);
    s.prop = lerp(a.prop, b.prop);
    s.thrust = lerp(a.thrust, b.thrust);
    s.load = lerp(a.load, b.load);
    s.door = lerp(a.door, b.door);
    s.feed = lerp(a.feed, b.feed);
    for (int i = 0; i < kSats; ++i) { s.sat[i] = a.sat[i] + (b.sat[i] - a.sat[i]) * f; s.sat_q[i] = mix(a.sat_q[i], b.sat_q[i], f); }
    s.perigee = lerp(a.perigee, b.perigee);
    s.apogee = lerp(a.apogee, b.apogee);
    return s;
}

float MissionRecording::end() const {
    if (!parted) return up.end() + (blasts.empty() ? 0 : kAftermath);
    if (home.empty()) return maxf(ship.back().clock, landed() + kAftermath);
    return home.back().clock + (ship_landing == CAUGHT ? 0 : kAftermath);
}

float MissionRecording::past_cut(float clock, bool backward) const {
    for (const Cut& c : cuts) if (clock > c.from && clock < c.to) return backward ? c.from : c.to;
    return clock;
}

HomeFrame MissionRecording::home_at(float clock) const {
    auto hi = std::upper_bound(home.begin(), home.end(), clock, [](float t, const HomeFrame& b) { return t < b.clock; });
    if (hi == home.begin()) return home.front();
    if (hi == home.end()) return home.back();
    const HomeFrame &a = *(hi - 1), &b = *hi;
    return blend(a, b, (clock - a.clock) / (b.clock - a.clock));
}
