// What a learning agent sees and is paid for. Shared by CPU and GPU.
#pragma once
#include "sim/env.h"

enum ObsId : int {
    OBS_POS,                       // pins relative to the catch point, km
    OBS_POS_NEAR = OBS_POS + 3,    // same, / 20 m and capped at 1, for the last stretch
    OBS_VEL = OBS_POS_NEAR + 3,    // velocity at the pins, / 100 m/s
    OBS_VEL_NEAR = OBS_VEL + 3,    // same, / 5 m/s and capped at 1
    OBS_UP = OBS_VEL_NEAR + 3,     // where the nose points
    OBS_SIDE = OBS_UP + 3,         // where body +x points, which gives the roll
    OBS_SPIN = OBS_SIDE + 3,       // body frame, / 0.2 rad/s
    OBS_LEVEL = OBS_SPIN + 3,      // burn level of each engine
    OBS_READY = OBS_LEVEL + kEngines,  // 1 = lit or can light, 0..1 = was shut down, -1 = dead
    OBS_GIMBAL = OBS_READY + kEngines,
    OBS_FIN = OBS_GIMBAL + 3,
    OBS_PROP = OBS_FIN + 4,        // share of the propellant left
    OBS_WIND,                      // sustained wind at this height, / 20 m/s; gusts are not shown
    OBS_ARM = OBS_WIND + 2,        // 1 = open, 0 = closed
    OBS_HOLD,                      // progress of the catch timer
    OBS_PIN_N, OBS_PIN_S,          // 1 = this pin has landed on a rail
    OBS_TIME,                      // share of the time limit left
    OBS_ARM_HEAT, OBS_TOWER_HEAT,  // 1 = about to fail
    // Worked out from the rest, so that the network does not have to.
    OBS_HEIGHT,                    // above the arms; log scale, negative below them
    OBS_DIST,                      // to the catch point, log scale
    OBS_ASIDE,                     // sideways distance to it, log scale
    OBS_AIM,                       // direction to the catch point, seen from the booster
    OBS_DRIFT = OBS_AIM + 3,       // velocity seen from the booster, / 100 m/s
    OBS_SPEED = OBS_DRIFT + 3,     // log scale
    OBS_CLOSING,                   // how fast the distance shrinks, / 100 m/s
    OBS_ETA,                       // time until level with the arms at this speed, / 10 s
    OBS_MISS,                      // x, y: where it will then be, off the catch point, / 100 m
    OBS_BRAKE_ALL = OBS_MISS + 2,  // braking needed to stop at the arms / what all working engines give
    OBS_BRAKE_CORE,                // same for three engines
    OBS_LATE,                      // how far over the speed it can still stop from
    OBS_THRUST,                    // thrust / weight, / 3
    OBS_LIT,                       // share of the engines burning
    OBS_TILT,                      // lean, / 15 degrees
    OBS_RULE,                      // 1 = this level wants it to come in from the open side
    OBS_CEILING,                   // height left above where that starts to count, km; 0 without the rule
    OBS_OFF_SIDE,                  // how far outside the open side, / 200 m; negative inside it
    OBS_ENTRY,                     // x, y: where it will pass the ceiling at this speed, / 500 m; without the
                                   // rule or below the ceiling, where it is now
    OBS_COUNT = OBS_ENTRY + 2
};
struct Obs { float v[OBS_COUNT]; };

// 0 = cold steel, 1 = about to fail.
HD float heat_share(const SimConfig& c, float temp) {
    return clampf((temp - c.heat.ambient) / (c.heat.limit - c.heat.ambient), 0.0f, 1.0f);
}
HD float heat_share(const SimConfig& c, const EnvState& e, int from, int to) {
    float t = c.heat.ambient;
    for (int i = from; i < to; ++i) t = maxf(t, e.f.temp[i]);
    return heat_share(c, t);
}

HD float log_scale(float x, float most) { return (x < 0 ? -1.0f : 1.0f) * logf(1 + fabsf(x)) / logf(1 + most); }
// The fastest it can go at this distance from the catch point and still stop.
HD float safe_speed(const RewardConfig& r, float dist) { return 1.5f + sqrtf(2 * r.brake * dist); }

HD Obs observe(const SimConfig& c, const EnvState& e) {
    const WorldConfig& w = c.world;
    const VehicleConfig& v = c.vehicle;
    Obs o;
    auto put = [&](int at, V3 x) { o.v[at] = x.x; o.v[at + 1] = x.y; o.v[at + 2] = x.z; };
    auto cap = [](V3 x) { return v3(clampf(x.x, -1, 1), clampf(x.y, -1, 1), clampf(x.z, -1, 1)); };
    V3 up = rotate(e.q, v3(0, 0, 1));
    V3 p = e.pos + up * w.pin_z - v3(w.catch_x, 0, w.rail_z), vel = e.vel + cross(e.omega, up * w.pin_z);
    put(OBS_POS, p * 1e-3f);
    put(OBS_POS_NEAR, cap(p * 0.05f));
    put(OBS_VEL, vel * 0.01f);
    put(OBS_VEL_NEAR, cap(vel * 0.2f));
    put(OBS_UP, up);
    put(OBS_SIDE, rotate(e.q, v3(1, 0, 0)));
    V3 spin = rotate(conj(e.q), e.omega) * 5.0f;
    put(OBS_SPIN, v3(clampf(spin.x, -5, 5), clampf(spin.y, -5, 5), clampf(spin.z, -5, 5)));
    UNROLL for (int i = 0; i < kEngines; ++i) {
        o.v[OBS_LEVEL + i] = e.f.level[i];
        o.v[OBS_READY + i] = engine_ok(e, i) ? 1 - e.f.rest[i] / v.relight_time : -1.0f;
    }
    for (int i = 0; i < 3; ++i) o.v[OBS_GIMBAL + i] = e.f.gimbal[i] / v.gimbal_max;
    for (int i = 0; i < 4; ++i) o.v[OBS_FIN + i] = e.f.fin[i] / v.fin_max;
    o.v[OBS_PROP] = e.f.prop / v.landing_prop;
    V3 wind = mean_wind(c.wind, e.f, e.pos.z + 0.5f * w.booster_length);
    o.v[OBS_WIND] = wind.x * 0.05f;
    o.v[OBS_WIND + 1] = wind.y * 0.05f;
    o.v[OBS_ARM] = e.arm_angle / w.arm_open_angle;
    o.v[OBS_HOLD] = minf(1.0f, e.hold_steps * c.dt / c.rule.hold_time);
    o.v[OBS_PIN_N] = (float)(e.touched & 1);
    o.v[OBS_PIN_S] = (float)(e.touched >> 1 & 1);
    o.v[OBS_TIME] = 1 - e.step * c.dt / e.time_limit;
    o.v[OBS_ARM_HEAT] = heat_share(c, e, 0, 2);
    o.v[OBS_TOWER_HEAT] = heat_share(c, e, 2, kHeatZones);

    float dist = length(p), speed = length(vel), fall = -vel.z;
    V3 aim = p * (-1 / maxf(dist, 0.01f));
    Quat inv = conj(e.q);
    o.v[OBS_HEIGHT] = log_scale(p.z, 1000);
    o.v[OBS_DIST] = log_scale(dist, 1000);
    o.v[OBS_ASIDE] = log_scale(sqrtf(p.x * p.x + p.y * p.y), 1000);
    put(OBS_AIM, rotate(inv, aim));
    put(OBS_DRIFT, rotate(inv, vel) * 0.01f);
    o.v[OBS_SPEED] = log_scale(speed, 100);
    o.v[OBS_CLOSING] = dot(vel, aim) * 0.01f;
    float eta = clampf(p.z / maxf(fall, 1.0f), 0.0f, 20.0f);
    o.v[OBS_ETA] = 0.1f * eta;
    o.v[OBS_MISS] = clampf((p.x + vel.x * eta) * 0.01f, -5, 5);
    o.v[OBS_MISS + 1] = clampf((p.y + vel.y * eta) * 0.01f, -5, 5);
    MassProps m = mass_props(v, e.f.prop);
    float pressure = atmosphere(e.pos.z + m.cg).pressure, push = engine_thrust(v, 1, pressure) / m.mass, thrust = 0;
    int alive = 0, lit = 0;
    UNROLL for (int i = 0; i < kEngines; ++i) {
        alive += engine_ok(e, i);
        lit += e.f.level[i] > 0;
        if (e.f.level[i] > 0) thrust += engine_thrust(v, e.f.level[i], pressure);
    }
    float need = fall > 0 ? fall * fall / (2 * maxf(p.z, 1.0f)) : 0.0f;
    int core = alive < 3 ? alive : 3;
    o.v[OBS_BRAKE_ALL] = minf(need / maxf(alive * push - kG0, 1.0f), 3.0f);
    o.v[OBS_BRAKE_CORE] = minf(need / maxf(core * push - kG0, 1.0f), 3.0f);
    float safe = safe_speed(c.reward, dist);
    o.v[OBS_LATE] = clampf(speed / safe - 1, -1.0f, 3.0f);
    o.v[OBS_THRUST] = thrust / (m.mass * kG0 * 3);
    o.v[OBS_LIT] = (float)lit / kEngines;
    o.v[OBS_TILT] = minf(acosf(clampf(up.z, -1, 1)) / (15 * kDeg), 3.0f);
    const bool rule = e.ceiling > 0;
    float above = rule ? p.z - e.ceiling : 0.0f, until = clampf(above / maxf(fall, 1.0f), 0.0f, 60.0f);
    o.v[OBS_RULE] = rule ? 1.0f : 0.0f;
    o.v[OBS_CEILING] = clampf(above * 1e-3f, -1.0f, 20.0f);
    o.v[OBS_OFF_SIDE] = clampf(off_side(c, p) * 0.005f, -5, 5);
    o.v[OBS_ENTRY] = clampf((p.x + vel.x * until) * 0.002f, -5, 5);
    o.v[OBS_ENTRY + 1] = clampf((p.y + vel.y * until) * 0.002f, -5, 5);
    return o;
}

// How well the attempt is going, term by term. The reward for a decision is the
// change in the total, so an episode's rewards add up to its final score minus its
// first one, and no loop or hover can collect points twice.
enum ScoreTerm : int {
    S_APPROACH,   // near the catch point
    S_TOO_FAST,   // too fast to stop in time
    S_ALIGN,      // moving, leaning or badly rolled once close
    S_HEAT,       // from here to S_WEAR: how it was flown, never paid back
    S_FUEL,
    S_STARTS,
    S_STRAIN,     // too many g, or too much air across the body
    S_SPIN,
    S_SIDE,       // came in from behind or beside the tower
    S_WEAR,       // twitchy controls
    S_RESULT,     // caught or lost
    S_COUNT
};
inline const char* score_name(int t) {
    static const char* n[] = {"Getting near", "Too fast", "Alignment", "Heating steel", "Fuel", "Engine starts",
                              "Overload", "Spinning", "Wrong side", "Control wear", "Result"};
    return t >= 0 && t < S_COUNT ? n[t] : "?";
}
struct Score {
    float v[S_COUNT];
    HD float total() const {
        float s = 0;
        for (float x : v) s += x;
        return s;
    }
};

HD Score score_terms(const SimConfig& c, const EnvState& e) {
    const WorldConfig& w = c.world;
    const RewardConfig& r = c.reward;
    V3 up = rotate(e.q, v3(0, 0, 1)), y = rotate(e.q, v3(0, 1, 0));
    V3 p = e.pos + up * w.pin_z - v3(w.catch_x, 0, w.rail_z), vel = e.vel + cross(e.omega, up * w.pin_z);
    float d = length(p), speed = length(vel);
    float close = 1 / (1 + d / r.near_scale);  // how much the fine alignment matters
    float safe = safe_speed(r, d);  // faster than this cannot be stopped in time

    Score s;
    s.v[S_APPROACH] = r.approach / (1 + d / r.far_scale) + r.arrive * close;
    s.v[S_TOO_FAST] = -r.too_fast * clampf((speed - safe) / safe, 0.0f, 1.0f);
    s.v[S_ALIGN] = -close * (r.settle * minf(speed / 10, 1.0f) +
                             r.upright * minf(acosf(clampf(up.z, -1, 1)) / (15 * kDeg), 1.0f) +
                             r.roll * minf(fabsf(y.x), 1.0f));  // pins not facing the arms
    s.v[S_HEAT] = -r.heat * (heat_share(c, e.f.peak[0]) + heat_share(c, e.f.peak[1]));
    float full = c.vehicle.landing_prop, used = full - e.f.prop;
    s.v[S_FUEL] = -r.fuel * used / full - r.waste * maxf(used - r.fuel_budget, 0.0f) / maxf(full - r.fuel_budget, 1.0f);
    s.v[S_STARTS] = -r.start * e.starts - r.relight * e.relights;
    s.v[S_STRAIN] = -r.strain * e.f.strain;
    s.v[S_SPIN] = -r.spin * e.f.spun;
    s.v[S_SIDE] = -r.wrong_side * e.f.astray;
    s.v[S_WEAR] = -r.wear * e.f.wear;
    s.v[S_RESULT] = 0;
    if (e.outcome == CAUGHT)
        s.v[S_RESULT] = r.caught + r.soft * (1 - clampf(e.f.impact / c.contact.max_touchdown, 0.0f, 1.0f));
    else if (e.outcome != RUNNING)
        s.v[S_RESULT] = -r.lost - (e.outcome == CRASH_GROUND || e.outcome == TIMEOUT ? 0.0f : r.wreck);
    return s;
}
HD float score(const SimConfig& c, const EnvState& e) { return score_terms(c, e).total(); }

struct StepResult {
    float reward;
    int done;  // 0, or the Outcome that ended the attempt
};

// One decision: the action is held for action_repeat simulation steps.
HD StepResult advance_env(const SimConfig& c, EnvState& e, Action a) {
    float before = score(c, e);
    if (c.autopilot == 1) a = pilot(c, e);
    for (int i = 0; i < c.action_repeat && e.outcome == RUNNING; ++i) step_env(c, e, a);
    StepResult r;
    r.reward = score(c, e) - before;
    r.done = e.outcome;
    e.earned += r.reward;
    return r;
}

// Starts the environment's next attempt, with new weather.
HD void next_attempt(const SimConfig& c, EnvState& e) { reset_env(c, e, e.scenario, e.seed); }
