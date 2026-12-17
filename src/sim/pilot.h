// Reference pilot: a hand-written controller using only the agent's actions. It
// shows the physics is flyable and gives learning a baseline. It knows the true
// state and sustained wind, but not the gusts.
#pragma once
#include "sim/heat.h"

enum PilotPhase : int { PH_COAST, PH_BURN13, PH_BURN3, PH_RESTING };
inline const char* phase_name(int p) {
    static const char* n[] = {"Coasting", "13-engine burn", "3-engine burn", "On the arms"};
    return p >= 0 && p < 4 ? n[p] : "?";
}

// Far starts: how far out on the open side to aim (m), how many seconds of its sideways
// speed the landing burn needs to take it out, and the height above the arms (m) from
// which it heads straight for them.
constexpr float kEntryAside = 130.0f, kEntryLead = 4.25f, kEntryFrom = 800.0f;
constexpr float kTrim = 0.3f;  // most a single engine's throttle action may differ

HD float throttle_action(const VehicleConfig& v, float thrust, int engines, float pressure) {
    float vac = v.thrust_sl * v.isp_vac / v.isp_sl, bite = (vac - v.thrust_sl) * pressure / 101325.0f;
    float level = (thrust / (engines > 0 ? engines : 1) + bite) / vac;
    return clampf((level - v.min_throttle) / (1 - v.min_throttle), 0.001f, 1.0f);
}

// What a flight computer works out about the booster before steering it.
struct Flight {
    MassProps m;
    Quat inv;           // world -> body
    V3 up;              // where the nose points
    float pressure;
    int alive, all;     // engines that work: how many, and which
    int cores, core;    // same for the three of the final descent
    float thrust, rest; // all engines, and those outside the core
    float skew_x, skew_y;  // twist from uneven thrust
    V3 slow, drag_twist;   // air drag: acceleration in the world, torque on the body
    float bite, by_fin, by_gimbal;  // force per fin angle, and how hard each can turn the booster
    float share, lf, le;   // the fins' share of the turning, and both lever arms
    V3 vel, rel;        // velocity of the centre of mass, over the ground and through the air
    V3 p, pv;           // the point to steer and its velocity
};

HD Flight read_flight(const SimConfig& c, const EnvState& e) {
    const VehicleConfig& v = c.vehicle;
    const WorldConfig& w = c.world;
    Flight s;
    s.m = mass_props(v, e.f.prop);
    s.inv = conj(e.q);
    s.up = rotate(e.q, v3(0, 0, 1));
    const V3 vel = s.vel = e.vel + cross(e.omega, s.up * s.m.cg);
    Air air = atmosphere(e.pos.z + s.m.cg);
    s.pressure = air.pressure;

    // Landing engines: every engine that works. The final descent uses the
    // centre three, with the nearest ring engine standing in for a dead one.
    s.alive = s.all = s.core = s.cores = 0;
    UNROLL for (int i = 0; i < kEngines; ++i) if (engine_ok(e, i)) { s.all |= 1 << i; ++s.alive; }
    for (int i = 0; i < 3; ++i) {
        int pick = i, beside = (10 * i + 1) / 3;
        for (int k = 0; k < 10 && !((s.all & ~s.core) >> pick & 1); ++k)
            pick = 3 + (beside + (k % 2 ? 10 - (k + 1) / 2 : k / 2)) % 10;
        if ((s.all & ~s.core) >> pick & 1) { s.core |= 1 << pick; ++s.cores; }
    }

    // Drag and sustained wind expected from the current motion.
    Loads engines = no_loads(), drag = no_loads();
    s.rel = vel - mean_wind(c.wind, e.f, e.pos.z + s.m.cg);
    s.thrust = engine_loads(v, e, air.pressure, s.m.cg, engines);
    aero_loads(v, w, e.f, air, rotate(s.inv, s.rel), rotate(s.inv, e.omega), s.thrust, s.m.cg, drag);
    s.slow = rotate(e.q, drag.force) * (1 / s.m.mass);
    s.drag_twist = drag.torque;

    // How much the fins and the engines can each turn the booster right now.
    s.bite = 0.5f * air.density * dot(s.rel, s.rel) * v.fin_area * v.fin_cn;
    s.lf = v.fin_z - s.m.cg;
    s.le = s.m.cg - v.engine_z;
    s.by_fin = 0.7f * s.bite * s.lf;
    s.by_gimbal = 0.2f * s.thrust * s.le;
    s.share = s.by_fin / (s.by_fin + s.by_gimbal + 1);

    // Steer the point on the body that a push from the controls does not kick
    // sideways (the centre of percussion); steering the centre of mass would
    // fight its own gimbal. Upright, every point on the axis lines up anyway.
    V3 to_p = s.up * (s.m.It / s.m.mass * ((1 - s.share) / s.le - s.share / s.lf));
    s.p = e.pos + s.up * s.m.cg + to_p;
    s.pv = vel + cross(e.omega, to_p);

    s.rest = s.skew_x = s.skew_y = 0;
    UNROLL for (int i = 0; i < kEngines; ++i) {
        if (e.f.level[i] <= 0) continue;
        float T = engine_thrust(v, e.f.level[i], s.pressure);
        V3 at = engine_pos(v, i);
        if (!(s.core >> i & 1)) s.rest += T;
        s.skew_x += at.y * T;
        s.skew_y -= at.x * T;
    }
    return s;
}

// Where to point the nose to speed up sideways by ax, ay. Engines off, it falls tail
// first, and the body glides away from the side its nose leans to.
HD V3 glide_aim(const Flight& s, float ax, float ay) {
    V3 path = s.rel * (-1 / maxf(length(s.rel), 1.0f));
    return normalize(v3(path.x + clampf(-0.06f * ax, -0.17f, 0.17f), path.y + clampf(-0.06f * ay, -0.17f, 0.17f), 1));
}
// Same for the long fall from high up, where the air pushes much harder: leans only as
// far as the push needs, and no further than the body can take.
HD V3 far_glide_aim(const SimConfig& c, const Flight& s, float ax, float ay) {
    const float hold = 0.55f;  // share of the lean asked for that it keeps against the air
    V3 path = s.rel * (-1 / maxf(length(s.rel), 1.0f));
    float q = maxf(s.bite / (c.vehicle.fin_area * c.vehicle.fin_cn), 1.0f);
    float most = minf(0.95f * c.reward.max_bend / q, 0.14f);
    float lx = -ax / (2.6e-4f * q), ly = -ay / (2.6e-4f * q), l = sqrtf(lx * lx + ly * ly);
    if (l > most) { lx *= most / l; ly *= most / l; }
    return normalize(v3(path.x + lx / hold, path.y + ly / hold, path.z));
}
// With engines: `need` is the push wanted from them, per kg. It comes back with its
// sideways part cut to the steepest lean allowed.
HD V3 burn_aim(V3& need, float tilt_max) {
    float side = sqrtf(need.x * need.x + need.y * need.y), cap = need.z * tanf(tilt_max);
    if (side > cap) { need.x *= cap / side; need.y *= cap / side; }
    return normalize(need);
}

// Turns the booster until its nose points along `aim` and its pins line up with the
// arms, with the engines in `use` at throttle action `level`.
HD Action steer(const SimConfig& c, const EnvState& e, const Flight& s, V3 aim, int use, float level, bool ring) {
    const VehicleConfig& v = c.vehicle;
    const V3 up = s.up;
    const Quat inv = s.inv;
    const MassProps m = s.m;
    const float share = s.share, lf = s.lf, le = s.le;
    Action out;
    for (int i = 0; i < ACT_COUNT; ++i) out.u[i] = 0;

    // Attitude: lean toward aim, and roll so the pins line up with the arms. Turn
    // no faster than can still be stopped in the angle that is left.
    const float k = 3.2f, d = 2.9f;
    V3 eb = rotate(inv, cross(up, aim)), wb = rotate(inv, e.omega), y = rotate(e.q, v3(0, 1, 0));
    float brake = 0.4f * (s.by_fin + s.by_gimbal) / m.It, lean = sqrtf(eb.x * eb.x + eb.y * eb.y);
    float most = d / k * minf(sqrtf(2 * brake * lean), 0.2f);
    if (lean > most) eb = eb * (most / lean);
    float roll = y.x * (y.y < 0 ? -1.0f : 1.0f);  // half a turn is as good as none
    V3 M = v3(m.It * (k * eb.x - d * wb.x) - 0.8f * s.drag_twist.x,
              m.It * (k * eb.y - d * wb.y) - 0.8f * s.drag_twist.y,
              m.Iz * (0.36f * roll - 1.1f * wb.z));
    float Fx = M.y * share / lf, Fy = -M.x * share / lf;
    for (int i = 0; i < 4; ++i) {
        V3 r = fin_dir(i);  // least effort: the squares of r.y add up to 3, those of r.x to 1
        float F = -r.y * Fx / 3 + r.x * Fy + M.z * share / (4 * v.fin_r);
        out.u[ACT_FIN0 + i] = clampf(F / maxf(s.bite, 1.0f) / v.fin_max, -1, 1);
    }
    // Engines: throttle up on one side and down on the other, which turns the booster
    // without pushing it sideways, and let the gimbal make up the difference.
    float Ex = M.x * (1 - share), Ey = M.y * (1 - share), r2 = 1;
    UNROLL for (int i = 0; i < kEngines; ++i)
        if (use >> i & 1) { V3 at = engine_pos(v, i); r2 += 0.5f * (at.x * at.x + at.y * at.y); }
    float per = 1 / (r2 * (1 - v.min_throttle) * v.thrust_sl), trim = minf(kTrim, minf(level, 1 - level));
    UNROLL for (int i = 0; i < kEngines; ++i) {
        if (!(use >> i & 1)) continue;
        V3 at = engine_pos(v, i);
        out.u[ACT_ENGINE0 + i] = clampf(level + clampf((Ex * at.y - Ey * at.x) * per, -trim, trim), 0.001f, 1.0f);
    }
    if (s.thrust > 1e5f) {
        float g = 1 / (s.thrust * v.gimbal_max), swirl = ring ? 2.1f : v.centre_radius;
        out.u[ACT_GIMBAL_X] = clampf(-(Ey - s.skew_y) * g / le, -1, 1);
        out.u[ACT_GIMBAL_Y] = clampf((Ex - s.skew_x) * g / le, -1, 1);
        out.u[ACT_GIMBAL_ROLL] = clampf(M.z * (1 - share) * g / swirl, -0.4f, 0.4f);
    }
    return out;
}

HD Action pilot(const SimConfig& c, EnvState& e) {
    const VehicleConfig& v = c.vehicle;
    const WorldConfig& w = c.world;
    Action out;
    for (int i = 0; i < ACT_COUNT; ++i) out.u[i] = 0;
    // Shut down at the first pin to land: hanging from the rails by its top, the
    // booster swings onto the other by itself.
    if (e.touched) e.phase = PH_RESTING;
    if (e.phase == PH_RESTING) return out;  // engines off

    const Flight s = read_flight(c, e);
    const MassProps m = s.m;
    const V3 p = s.p, pv = s.pv, pins = e.pos + s.up * w.pin_z;
    float ex = w.catch_x - p.x, ey = -p.y, err = sqrtf(ex * ex + ey * ey);
    float height = pins.z - w.rail_z, fall = -s.vel.z;

    // Like the real one: brake hard on 13 engines to 60 m/s, then slow steadily on
    // three all the way to the rails, easing off over the last metres.
    const float gate_speed = 60.0f, a3 = 5.0f, ease = 0.6f, touch = 0.7f;
    const float slow_v = a3 / ease, soft = (slow_v - touch) / ease;  // easing off starts here
    const float gate = (gate_speed * gate_speed - slow_v * slow_v) / (2 * a3) + soft;
    float a13 = s.alive * engine_thrust(v, 0.7f, s.pressure) / m.mass - 9.8f;
    float stop = (fall * fall - gate_speed * gate_speed) / (2 * a13) + fall * v.start_time * 0.8f;
    if (e.phase == PH_COAST && height - gate < stop) e.phase = PH_BURN13;
    if (e.phase == PH_BURN13 && fall < gate_speed) e.phase = PH_BURN3;

    // Sideways: the smoothest push-then-brake that arrives as the descent eases
    // off, which becomes a plain spring and damper for the last few metres.
    float left = e.phase == PH_BURN3 ? 2 * (height - soft) / maxf(fall + slow_v, 5.0f)
                                     : (gate_speed - slow_v) / a3 + maxf(fall - gate_speed, 0.0f) / a13;
    if (e.phase == PH_COAST) left += maxf(height - gate - stop, 0.0f) / fall + v.start_time;
    left = maxf(left, 5.0f);
    float ax = 6 * ex / (left * left) - 4 * pv.x / left, ay = 6 * ey / (left * left) - 4 * pv.y / left;

    // Coming from afar: glide round to the entry point off the open side. The fins can take
    // out only part of the sideways speed on the way, and the landing burn does the rest,
    // so the entry point moves back along the path by what that takes.
    const ApproachConfig& in = c.approach;
    const bool far_out = e.ceiling > 0 && e.phase == PH_COAST && e.pos.z > in.entry.z;
    if (e.ceiling > 0 && e.phase != PH_BURN3) {
        // Planned over height rather than time: drag slows it along its path, which
        // leaves the slope as it is, and only lift bends that.
        float aside = kEntryAside * clampf((height - kEntryFrom) / (1000 - kEntryFrom), 0.0f, 1.0f);
        if (far_out) {
            float h = maxf(e.pos.z - in.entry.z, 1500.0f), v = maxf(fall, 100.0f), keep = 1 - 0.4f * minf(h / 12500, 1.0f);
            float sx = pv.x / v, sy = pv.y / v, vx = clampf(sx * keep * 370, -90.0f, 90.0f), vy = clampf(sy * keep * 370, -90.0f, 90.0f);
            ax = v * v * (6 * (ex + aside - kEntryLead * vx) / (h * h) - (4 * sx + 2 * vx / 370) / h) + sx * kG0;
            ay = v * v * (6 * (ey - kEntryLead * vy) / (h * h) - (4 * sy + 2 * vy / 370) / h) + sy * kG0;
        } else {
            ax += 6 * aside / (left * left);
        }
    }

    // Vertical: stay above a slope down to the rails, so the descent only pauses if
    // the booster is late getting between the arms or the arms are late closing.
    float az;
    if (e.phase == PH_BURN13) {
        float vref = sqrtf(0.8f * gate_speed * gate_speed + 2 * a13 * maxf(height - gate, 0.0f));
        az = a13 * minf(1.0f, fall / vref) + 1.5f * (fall - vref);
    } else {
        float drift = sqrtf(pv.x * pv.x + pv.y * pv.y);
        float hold = clampf(1.5f * (err - 2) + 2 * (drift - 2), 0.0f, 60.0f);
        // Only the sea side is open. Coming from anywhere else, or with the tail swung
        // out, wait above the arms until the way down is clear.
        float blocked = maxf(maxf(fabsf(ey), fabsf(e.pos.y)) - 2, maxf(ex, w.catch_x - e.pos.x) - 6);
        if (height > 62) hold = maxf(hold, clampf(8 * blocked, 0.0f, 85.0f));
        if (e.arm_angle > 0.6f * kDeg && height < 30) hold = maxf(hold, 3.0f);
        float h = height - hold;
        float vref = h > soft ? sqrtf(slow_v * slow_v + 2 * a3 * (h - soft)) : h > 0 ? touch + ease * h : h;
        az = 1.5f * (fall - vref) + (h > soft ? a3 : h > 0 ? ease * vref : 0.0f);
    }

    V3 aim;  // direction the nose should point
    float level = 0;  // throttle action shared by the engines in use
    int use = e.phase == PH_COAST ? 0 : e.phase == PH_BURN13 ? s.all : s.core;
    if (e.phase == PH_COAST) {
        aim = far_out ? far_glide_aim(c, s, ax, ay) : glide_aim(s, ax, ay);
    } else {
        // The engines cannot push less than this, so lean for the thrust there is.
        float least = (s.cores * engine_thrust(v, v.min_throttle, s.pressure) + s.rest) / m.mass;
        V3 need = v3(ax - s.slow.x, ay - s.slow.y, maxf(az + 9.8f - s.slow.z, 0.95f * least));
        float room = maxf(height / 80, err / 40);  // lean hard only when far from the arms
        aim = burn_aim(need, (4 + 16 * clampf(room, 0.0f, 1.0f)) * kDeg);
        float T = m.mass * need.z / maxf(s.up.z, 0.5f);
        level = e.phase == PH_BURN13 ? throttle_action(v, T, s.alive, s.pressure) : throttle_action(v, T - s.rest, s.cores, s.pressure);
    }

    return steer(c, e, s, aim, use, level, e.phase == PH_BURN13);
}
