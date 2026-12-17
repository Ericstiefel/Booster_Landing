#include "sim/home.h"
#include "sim/mission.h"
#include <algorithm>

const char* home_phase_name(int p) {
    static const char* n[] = {"Entry", "Belly flop", "Flipping upright", "Landing burn", "Into the arms", "Caught", "Lost"};
    return p >= 0 && p <= HP_LOST ? n[p] : "?";
}

// ---- Falling: where to point so that it comes down in the right place ----

// Attitude broadside to the air stream `v`, with the nose to the east, leaning by the tangents
// a (toward the nose's side) and b (to the left of it), which is also where that pushes it.
// bank: all of that turned about the air stream, to the left.
Quat broadside(const SiteConfig& site, V3 v, float a, float b, float bank) {
    const V3 path = normalize(v), nose0 = normalize(cross(path, site.north())), side0 = cross(nose0, path);
    const V3 nose = nose0 * cosf(bank) + side0 * sinf(bank), side = side0 * cosf(bank) - nose0 * sinf(bank);
    const V3 belly = normalize(path - nose * a - side * b);
    return facing(normalize(nose - belly * dot(nose, belly)), belly);
}
// Banking only steers while it flies fast and nose up; slower, the nose points east again.
static float bank_at(float bank, float speed) { return bank * clampf((speed - 280) / 400, 0.0f, 1.0f); }
static float trim_at(const HomeConfig& h, float speed) { return tanf(h.trim) * clampf((speed - 250) / 900, 0.0f, 1.0f); }

struct Glide { V3 pos, vel; float time; };
static Glide glide_to(const LaunchConfig& c, const EnvState& e, V3 cg, V3 vel, float mass, float z, float a, float bank) {
    Glide g = {cg, vel, 0};
    const float flap[4] = {c.home.spread, c.home.spread, c.home.spread, c.home.spread};
    auto pull = [&](V3 p, V3 u) {
        const Air air = atmosphere(p.z);
        const V3 rel = u - mean_wind(c.sim.wind, e.f, p.z);
        const Quat q = broadside(c.site, rel, a + trim_at(c.home, length(rel)), 0, bank_at(bank, length(rel)));
        const Loads L = ship_air(c, air, rotate(conj(q), rel), v3(0, 0, 0), 23, flap);
        return gravity(p, u) + v3(0, 0, (u.x * u.x + u.y * u.y) / (float)(kEarth + p.z)) + rotate(q, L.force) * (1 / mass);
    };
    while (g.time < 900 && g.pos.z > z) {
        const float dt = g.pos.z > 25000 ? 1.0f : 0.4f;
        const V3 k = pull(g.pos, g.vel), mid = g.vel + k * (0.5f * dt), m = pull(g.pos + g.vel * (0.5f * dt), mid);
        g.pos = g.pos + mid * dt;
        g.vel = g.vel + m * dt;
        g.time += dt;
    }
    return g;
}

// What the guidance remembers.
struct Homing {
    float a = 0, bank = 0, next_look = 0;
    V3 sum = v3(0, 0, 0);   // what it keeps missing by
    float pace = 0;         // coming down, m/s
    bool ready = false;     // over the spot and still: it may come down
    float lit = -1;         // when the landing burn began
    EngineCount engines;
};

// ---- One flight ----

// Working, and not resting after a shutdown.
static bool can_burn(const EnvState& e, int i) { return engine_ok(e, i) && e.f.rest[i] <= 0; }

// How many engines to burn, how hard, and where to point, to be pushed by `need` (m/s^2).
void push_ship(const Descent& d, const EnvState& e, const ShipFeel& felt, V3 need, bool flipping, float quick, float strong, EngineCount& n, ShipAim& aim) {
    const LaunchConfig& c = d.c;
    const HomeConfig& h = c.home;
    const OrbitConfig& o = c.orbit;
    const float dt = d.k.dt;
    const MassProps m = home_mass(c, e.f.prop);
    const V3 up = rotate(e.q, v3(0, 0, 1));
    const Air air = atmosphere((e.pos + rotate(e.q, v3(0, 0, m.cg))).z);

    // How many engines: as few as will do, as each can only be turned down so far.
    const float each = maxf(o.thrust_sl - h.nozzle_area * air.pressure, 1.0f), push = m.mass * length(need);
    int fit = 0;
    for (int i = 0; i < 3; ++i) fit += can_burn(e, i);
    n.since_change += dt;
    if (flipping) n.want = 3;
    else if (n.since_change > 0.7f) {
        if (n.want > 1 && push < 0.88f * (n.want - 1) * each) { --n.want; n.since_change = 0; }
        else if (n.want < 3 && push > 1.02f * n.want * each) { ++n.want; n.since_change = 0; }
    }
    aim.use = std::min(n.want, fit);
    aim.level = aim.use ? push / (aim.use * each) : 0;
    if (flipping) aim.level = maxf(up.z > 0.5f ? aim.level : 0.0f, 0.5f);
    aim.level = clampf(aim.level, h.min_throttle, 1.0f);

    // Turned down as far as they go they may still push too hard: then lean less.
    V3 aimed = need;
    if (aim.use && !flipping && push < h.min_throttle * aim.use * each) { const float k = push / (h.min_throttle * aim.use * each); aimed.x *= k; aimed.y *= k; }

    // Engines off to one side push along a line through the middle only if it leans.
    V3 lop = v3(0, 0, 0);
    float lit = 0;
    for (int i = 0; i < 3; ++i) { lop = lop + ship_engine_pos(i) * e.f.level[i]; lit += e.f.level[i]; }
    const V3 along = normalize(aimed);
    V3 nose = along;
    if (lit > 0.1f) nose = normalize(along + (rotate(e.q, v3(1, 0, 0)) * lop.x + rotate(e.q, v3(0, 1, 0)) * lop.y) * (1 / (lit * (m.cg - 2.3f))));
    aim.to = facing(nose, flipping ? normalize(c.site.east() * nose.z - v3(0, 0, dot(nose, c.site.east()))) : v3(1, 0, 0));
    aim.rate = h.flip_rate;
    aim.quick = flipping ? 1.5f : quick;
    aim.strong = clampf(strong * felt.thrust * o.gimbal_max * (m.cg - 2.3f) / m.It, 0.05f, 0.4f);
}

// Moves the engines, flaps and gas thrusters to get there.
ShipSticks work_ship(const Descent& d, const EnvState& e, const ShipFeel& felt, const ShipAim& aim) {
    const LaunchConfig& c = d.c;
    const HomeConfig& h = c.home;
    const OrbitConfig& o = c.orbit;
    const float dt = d.k.dt;
    const MassProps m = home_mass(c, e.f.prop);
    const V3 arm = rotate(e.q, v3(0, 0, m.cg)), cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
    const Quat inv = conj(e.q);
    const V3 wb = rotate(inv, e.omega);
    const Air air = atmosphere(cg.z);
    const V3 rel = vcg - mean_wind(c.sim.wind, e.f, cg.z) - e.f.gust;
    const float speed = length(rel), q = 0.5f * air.density * speed * speed;
    ShipSticks u = {};

    // ---- Engines. Those nearest the middle of the hull's far side from the tower go last.
    const int order[3] = {1, 2, 0};
    int off_now = 0, have = 0;
    for (int i = 0; i < 3; ++i) have += can_burn(e, i);
    for (int k = 0; k < 3; ++k) {
        const int i = order[k];
        float want = can_burn(e, i) && aim.use > 0 ? aim.level : 0.0f;
        if (want > 0 && off_now < have - aim.use) { want = 0; ++off_now; }
        if (want > 0 && aim.since < 0.12f * k) want = 0;
        u.level[i] = want;
    }
    float skew_x = 0, skew_y = 0;
    const float T = felt.thrust;
    for (int i = 0; i < 3; ++i) {
        const V3 at = ship_engine_pos(i);
        const float F = maxf(0.0f, e.f.level[i] * o.thrust_sl - h.nozzle_area * air.pressure * minf(1.0f, e.f.level[i] / h.min_throttle));
        skew_x += at.y * F;
        skew_y -= at.x * F;
    }

    // ---- Attitude: flaps where there is air to push on, the engines' gimbal, cold gas for the rest.
    const V3 flow_in = rotate(inv, rel);
    const V3 M = turn_to(m, e.q, wb, aim.to, aim.rate, aim.strong, aim.quick);
    const float lever = m.cg - 2.3f;
    const Loads now = ship_air(c, air, flow_in, wb, m.cg, e.f.fin);
    float made_x = 0, made_y = 0;
    if (T > 1e5f) {
        const float can = T * o.gimbal_max * lever;
        u.gimbal[0] = clampf(-(M.y - now.torque.y - skew_y) / can, -1, 1) * o.gimbal_max;
        u.gimbal[1] = clampf((M.x - now.torque.x - skew_x) / can, -1, 1) * o.gimbal_max;
        made_x = lever * T * sinf(e.f.gimbal[1]) + skew_x;
        made_y = -lever * T * sinf(e.f.gimbal[0]) + skew_y;
    }
    const float rest = aim.gliding ? h.spread : 78 * kDeg;  // out of the arms' way to land
    float goal[4] = {rest, rest, rest, rest};
    if (aim.gliding && q > 20) {
        // The least folding away from the usual that gives the torque, allowing for the stops.
        for (int pass = 0; pass < 3; ++pass) {
            float J[3][4], A[3][4];
            const Loads mid = ship_air(c, air, flow_in, wb, m.cg, goal);
            const V3 miss = M - mid.torque - v3(made_x, made_y, 0);
            const float level = aim.pitch_first;
            const float b[3] = {miss.x, miss.y * level, miss.z * 3};  // roll has the smallest lever
            for (int i = 0; i < 4; ++i) {
                float f[4] = {goal[0], goal[1], goal[2], goal[3]};
                f[i] += 0.1f;
                const V3 d = (ship_air(c, air, flow_in, wb, m.cg, f).torque - mid.torque) * 10.0f;
                const float way = d.x * b[0] + d.y * level * b[1] + d.z * 3 * b[2];
                const bool stuck = (goal[i] <= h.flap_min && way < 0) || (goal[i] >= h.flap_max && way > 0);
                J[0][i] = stuck ? 0 : d.x; J[1][i] = stuck ? 0 : d.y * level; J[2][i] = stuck ? 0 : d.z * 3;
            }
            const float soft = 0.002f * (q * 400 * q * 400);
            for (int r = 0; r < 3; ++r) {
                for (int k = 0; k < 3; ++k) { A[r][k] = r == k ? soft : 0; for (int i = 0; i < 4; ++i) A[r][k] += J[r][i] * J[k][i]; }
                A[r][3] = b[r];
            }
            for (int r = 0; r < 3; ++r) for (int k = 0; k < 3; ++k) if (k != r) {  // symmetric and positive: no pivoting
                const float f = A[k][r] / A[r][r];
                for (int i = r; i < 4; ++i) A[k][i] -= f * A[r][i];
            }
            for (int i = 0; i < 4; ++i) {
                for (int r = 0; r < 3; ++r) goal[i] += J[r][i] * A[r][3] / A[r][r];
                goal[i] = clampf(goal[i], h.flap_min, h.flap_max);
            }
        }
    }
    for (int i = 0; i < 4; ++i) u.flap[i] = e.f.fin[i] + (goal[i] - e.f.fin[i]) * minf(1.0f, dt / 0.15f);  // no chattering after every gust
    const V3 lack = M - now.torque - v3(made_x, made_y, 0);
    u.gas[0] = lack.x / h.gas_torque;
    u.gas[1] = lack.y / h.gas_torque;
    u.gas[2] = lack.z / (0.4f * h.gas_torque);
    return u;
}

// The guidance's hands on the sticks. Works from the state the step begins with.
static ShipSticks steer(const Descent& d, HomeFrame& s, Homing& g, const ShipFeel& felt) {
    const LaunchConfig& c = d.c;
    const HomeConfig& h = c.home;
    const OrbitConfig& o = c.orbit;
    const WorldConfig& w = d.k.world;
    const float dt = d.k.dt;
    const EnvState& e = s.e;
    const MassProps m = home_mass(c, e.f.prop);
    const V3 arm = rotate(e.q, v3(0, 0, m.cg)), cg = e.pos + arm, vcg = e.vel + cross(e.omega, arm);
    const Quat inv = conj(e.q);
    const V3 wb = rotate(inv, e.omega), up = rotate(e.q, v3(0, 0, 1));
    const Air air = atmosphere(cg.z);
    const V3 rel = vcg - mean_wind(c.sim.wind, e.f, cg.z) - e.f.gust;
    const float speed = length(rel), q = 0.5f * air.density * speed * speed;

    const V3 target = d.target(), pins = e.pos + up * w.pin_z;
    const float above = pins.z - target.z, g0 = 9.79f;
    // Leaning into the wind, the part of the hull that is between the arms has to be in the middle.
    const V3 waist = e.pos + up * clampf(w.pin_z - above, 0.0f, w.pin_z), off = v3(waist.x - target.x, waist.y - target.y, 0);

    // ---- When to do what.
    if (s.phase == HP_ENTRY && speed < air.sound) s.phase = HP_BELLY;
    const float top = target.z - w.pin_z + m.cg + h.gather, fall = -vcg.z;
    if (s.phase <= HP_BELLY && cg.z < top + 2.2f * fall + fall * fall / (2 * h.brake)) { s.phase = HP_FLIP; g.lit = s.clock; }
    const float since = g.lit < 0 ? 0 : s.clock - g.lit;

    ShipAim aim;
    aim.to = e.q;
    aim.since = since;
    if (s.phase <= HP_BELLY) {
        // Try the rest of the fall with the lean as it is and a little more each way, and
        // from what that changes find the lean that ends over the right spot.
        const float end = top + 2.2f * 95 + 95 * 95 / (2 * h.brake);
        // It cannot hold still against the wind from the side, so it lets that carry it on target.
        const V3 gale = c.site.to_map(mean_wind(c.sim.wind, e.f, 900)), drift = c.site.from_map(v3(h.flip_drift, 0.85f * gale.y, 0));
        const V3 goal = target + c.site.from_map(v3(h.flip_from - 3.5f * gale.x, -1.5f * 0.85f * gale.y - 45, 0));
        const float low = 14000;  // where it starts to steer for the spot itself
        const bool late = cg.z < low && s.phase == HP_BELLY;
        if (s.clock >= g.next_look && !late) {
            const float d = 0.03f, e2 = 0.06f;
            const Glide x = glide_to(c, e, cg, vcg, m.mass, low, g.a, g.bank), xa = glide_to(c, e, cg, vcg, m.mass, low, g.a + d, g.bank), xb = glide_to(c, e, cg, vcg, m.mass, low, g.a, g.bank + e2);
            const float axx = (xa.pos.x - x.pos.x) / d, ayx = (xa.pos.y - x.pos.y) / d, axy = (xb.pos.x - x.pos.x) / e2, ayy = (xb.pos.y - x.pos.y) / e2;
            const float T = (low - end) / 130;  // and from there with no more than a gentle push
            const float mx = goal.x - x.pos.x - T * (2 * x.vel.x + drift.x) / 3, my = goal.y - x.pos.y - T * (2 * x.vel.y + drift.y) / 3, det = axx * ayy - axy * ayx;
            if (fabsf(det) > 1 && speed > 350) {
                const float most = tanf(h.lean_max), turn = 0.08f;
                g.a = clampf(g.a + clampf((mx * ayy - my * axy) / det, -turn, turn), -most, most);
                // Banking stops working as it slows down: no use chasing the last metres with it.
                if (ayy > 1500) g.bank = clampf(g.bank + clampf((my * axx - mx * ayx) / det, -turn, turn), -0.5f, 0.5f);
            }
            g.next_look = s.clock + (cg.z > 20000 ? 2.0f : 0.5f);
        }
        float a = g.a + trim_at(h, speed), b = 0;
        if (late) {
            // Lower down: arrive over the spot at the speed the flip will take away again.
            const float T = maxf((cg.z - end) / maxf(fall, 30.0f), 3.0f), most = tanf(h.lean_max);
            const V3 push = v3(6 * (goal.x - cg.x) / (T * T) - (4 * vcg.x + 2 * drift.x) / T, 6 * (goal.y - cg.y) / (T * T) - (4 * vcg.y + 2 * drift.y) / T, g0);
            // What the wind does to it meanwhile counts too.
            const V3 path = rel * (1 / maxf(speed, 1.0f)), nose = normalize(cross(path, c.site.north())), side = cross(nose, path);
            const float along = maxf(-dot(push, path), 3.0f);
            g.a = a = clampf(dot(push, nose) / along, -most, most);
            // Rolling a round hull does nothing by itself: only the flaps push it sideways.
            b = clampf(dot(push, side) / along / h.side_share, -0.45f * most, 0.45f * most);
        }
        aim.to = broadside(c.site, rel, a, b, late ? 0.0f : bank_at(g.bank, speed));
    } else if (s.phase <= HP_DOWN) {
        // ---- Landing burn: the push it needs, from where it is to where it should be.
        if (s.phase == HP_FLIP && up.z > cosf(35 * kDeg)) s.phase = HP_BURN;
        const float slope = 0.5f * minf(maxf(length(off) - 3, 0.0f), 60.0f);  // come in from above, clear of both towers' arms
        const bool lined = length(off) < 4 && sqrtf(vcg.x * vcg.x + vcg.y * vcg.y) < 2.5f;
        if (s.phase == HP_BURN && ((above < h.gather + 8 && lined) || above < h.gather + slope + 1)) { s.phase = HP_DOWN; g.pace = fall; }
        // Sideways, no faster than it can stop again.
        // Close in, judge by the pins: the hull leans a little into the wind.
        const V3 gone = off * (length(off) < 10 ? 1.0f : 0.0f) + v3(cg.x - target.x, cg.y - target.y, 0) * (length(off) < 10 ? 0.0f : 1.0f);
        const float far = maxf(length(gone), 1e-3f), go = minf((far < 5 ? 0.26f : 0.16f + 0.5f / far) * far, minf(sqrtf(2 * 0.7f * far), 11.0f));
        // Turning takes time: count on the push it has now for a moment longer.
        const float lag = 0.5f * felt.thrust / m.mass;
        const V3 side = gone * (-go / far) - v3(vcg.x + lag * up.x, vcg.y + lag * up.y, 0);
        V3 need;
        if (s.phase != HP_DOWN) {
            const float dz = maxf(cg.z - top - slope, 1.0f), end = 3.0f;
            need = side * 0.7f + v3(0, 0, maxf((fall * fall - end * end) / (2 * dz), -3.0f) + g0);
        } else {
            // Straight down at a pace it can always stop from, waiting if it is not over the spot.
            const float wander = sqrtf(vcg.x * vcg.x + vcg.y * vcg.y);
            if (length(off) < 1.1f && wander < 0.6f) g.ready = true;
            if (length(off) > 2.2f) g.ready = false;
            const float want = g.ready || above < 1.0f ? minf(5.0f, 0.3f + sqrtf(2 * 0.6f * maxf(above, 0.0f)))
                             : clampf(0.4f * (above - h.gather - slope), -3.0f, 5.0f);
            const float pace = g.pace = approach(g.pace, want, 1.2f * dt);
            const V3 gale = rotate(e.q, ship_air(c, air, rotate(inv, rel), wb, m.cg, e.f.fin).force) * (1 / m.mass);
            if (length(off) < 5 && wander < 1) g.sum = g.sum + off * (-0.010f * dt);
            need = side * 0.5f + g.sum - v3(gale.x, gale.y, 0) + v3(0, 0, g0 + 1.8f * (fall - pace));
        }
        const bool near_by = length(off) < 8 && vcg.x * vcg.x + vcg.y * vcg.y < 16;
        const float tilt = s.phase != HP_DOWN ? 0.42f : near_by ? 0.12f : 0.22f, flat = sqrtf(need.x * need.x + need.y * need.y);
        need.z = maxf(need.z, 2.0f);
        if (flat > tilt * maxf(need.z, g0)) { const float k = tilt * maxf(need.z, g0) / flat; need.x *= k; need.y *= k; }

        push_ship(d, e, felt, need, s.phase == HP_FLIP, s.phase == HP_BURN ? 1.2f : 0.85f, s.phase == HP_DOWN ? 0.35f : 0.5f, g.engines, aim);  // gentler on one engine
    }
    if (s.phase >= HP_HANG) return ShipSticks{};
    aim.gliding = s.phase <= HP_FLIP;  // it may have moved on just now
    return work_ship(d, e, felt, aim);
}

// What an agent is doing, for the display.
static int agent_phase(const Descent& d, const EnvState& e, int was) {
    const V3 up = rotate(e.q, v3(0, 0, 1)), off = e.pos + up * d.k.world.pin_z - d.target();
    if (e.touched) return HP_HANG;
    int now = was;
    if (now <= HP_BELLY && (burning(e) > 0 || (up.z > 0.35f && off.z < 1200))) now = HP_FLIP;  // higher up it only rocks
    if (now == HP_FLIP && up.z > cosf(35 * kDeg)) now = HP_BURN;
    if (now == HP_BURN && off.z < d.c.home.gather + 8 && off.x * off.x + off.y * off.y < 64) now = HP_DOWN;
    return now;
}

std::vector<HomeFrame> fly_home(const LaunchConfig& c, unsigned seed, float clock, const Lander& agent) {
    const HomeConfig& h = c.home;
    HomeFrame s = {};
    EnvState& e = s.e;
    SimConfig k = c.sim;
    reset_env(k, e, 0, seed);  // for the weather: a day has gone by
    const FlightState weather = e.f;
    e = EnvState();
    e.f = FlightState();
    for (int i = 0; i < 2; ++i) { e.f.wind[i] = weather.wind[i]; e.f.aloft[i] = weather.aloft[i]; }
    for (float& t : e.f.temp) t = c.sim.heat.ambient;
    e.f.prop = h.prop;
    e.seed = seed;
    e.arm_angle = c.sim.world.arm_open_angle;
    e.carriage_z = c.sim.world.rail_z;
    const VehicleConfig& v = c.sim.vehicle;
    const float chance = v.fail_min + (v.fail_max - v.fail_min) * uniform01(seed, 1, 199);
    for (int i = 0; i < kEngines; ++i) {
        e.f.life[i] = 1e6f;
        if (i < 3 && uniform01(seed, 1, 200 + i) < chance) e.f.life[i] = 25 * uniform01(seed, 1, 220 + i);
        if (c.sabotage == 2) e.f.life[i] = 1.6f;
    }
    for (int i = 0; i < 4; ++i) s.flap[i] = e.f.fin[i] = h.spread;
    e.time_limit = 1e9f;
    s.clock = clock;

    // Start as far back as a plain fall with the usual trim reaches, give or take.
    const MassProps m = home_mass(c, e.f.prop);
    const V3 vel = c.site.from_map(v3(h.start_speed * cosf(h.start_dive), 0, -h.start_speed * sinf(h.start_dive)));
    const Glide g0 = glide_to(c, e, v3(0, 0, h.start_z), vel, m.mass, 1200, 0, 0);
    const V3 cg = Descent(c).target() - v3(g0.pos.x, g0.pos.y, 0) + c.site.from_map(v3(8000 * (uniform01(seed, 2, 1) - 0.5f), 3000 * (uniform01(seed, 2, 2) - 0.5f), 0));
    e.q = broadside(c.site, vel, trim_at(h, h.start_speed), 0, 0);
    e.pos = v3(cg.x, cg.y, h.start_z) - rotate(e.q, v3(0, 0, m.cg));
    e.vel = vel;

    std::vector<HomeFrame> all = {s};
    Homing g;
    double t = 0;
    float ended = -1;
    Descent d(c);
    ShipFeel feel = {};
    Action a = no_action();
    int since = -1;  // steps since the agent took over
    for (int n = 1; t < 900; ++n) {
        if (since < 0 && e.pos.z < h.agent_from && s.phase == HP_BELLY) {
            hand_over(d, e);
            s.agent = (bool)agent;
            since = 0;
        }
        const bool fine = s.phase > HP_BELLY || e.pos.z < (agent ? h.agent_from : 3000.0f);
        d.k.dt = fine ? 0.01f : 0.02f;
        t += d.k.dt;
        s.clock = clock + (float)t;
        const int was = s.phase;
        if (s.agent) {
            if (since++ % d.k.action_repeat == 0) a = agent(observe_ship(d, e));
            step_ship_down(d, e, ship_sticks(d, a), feel);
            s.phase = agent_phase(d, e, s.phase);
        } else {
            step_ship_down(d, e, steer(d, s, g, feel), feel);
            if (e.touched) s.phase = HP_HANG;
        }
        if (e.outcome != RUNNING && e.outcome != CAUGHT) s.phase = HP_LOST;
        s.q = feel.q;
        s.mach = feel.mach;
        s.thrust = feel.thrust;
        // Heating goes with the cube of the speed and the root of the density; 1 is about its worst here.
        const float speed = feel.mach * atmosphere(e.pos.z).sound;
        s.glow = clampf(sqrtf(2 * feel.q) * speed * speed / 7.5e8f, 0.0f, 1.0f);
        for (int i = 0; i < 4; ++i) s.flap[i] = e.f.fin[i];
        if (n % 4 == 0 || s.phase != was || s.phase == HP_LOST) all.push_back(s);
        if (s.phase == HP_LOST) break;
        if (e.outcome == CAUGHT && ended < 0) ended = s.clock;
        if (ended > 0 && s.clock > ended + h.hang) break;
    }
    if (e.outcome == RUNNING) { e.outcome = TIMEOUT; all.back().e.outcome = TIMEOUT; }
    return all;
}

HomeFrame blend(const HomeFrame& a, const HomeFrame& b, float f) {
    HomeFrame s = a;
    auto lerp = [&](float x, float y) { return x + (y - x) * f; };
    s.clock = lerp(a.clock, b.clock);
    s.e = blend(a.e, b.e, f);
    for (int i = 0; i < 4; ++i) s.flap[i] = lerp(a.flap[i], b.flap[i]);
    s.q = lerp(a.q, b.q);
    s.mach = lerp(a.mach, b.mach);
    s.thrust = lerp(a.thrust, b.thrust);
    s.glow = lerp(a.glow, b.glow);
    return s;
}
