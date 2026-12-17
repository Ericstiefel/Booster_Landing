// Flying by hand. One person cannot work 13 throttles, a gimbal and four fins, so the
// player says which way to go and how hard to burn, and the same flight computer the
// reference pilot uses turns that into engine and fin commands. The physics is unchanged.
#pragma once
#include "sim/env.h"

struct Stick {
    float x = 0, y = 0;    // which way to go, east and north; length up to 1
    bool assist = true;    // the computer brakes and minds the height; off, the lever is yours
    float trim = 0;        // assist: -1 = come down faster, 0 = as it sees fit, 1 = slow down and climb
    bool burn = false;     // engines on; assist lights them itself in time
    float power = 0.8f;    // lever: 0..0.5 = three engines at 40-100 %, 0.5..1 = all 13 at 40-100 %
};

constexpr float kSide = 0.6f;     // 1/s, how eagerly it takes up the speed asked for
constexpr float kSettle = 0.8f, kCentre = 0.24f;  // damping and pull while it centres itself

constexpr float kCatchRadius = 14;                // m, it centres itself from this close
constexpr float kWaitLow = 38, kWaitHigh = 90;    // m above the rails
constexpr float kCruise = 60;                     // m/s, the descent after the first hard braking
constexpr float kLockHeight = 150;                // m, and from below this
constexpr float kClimb = 12;                      // m/s, the fastest it will go back up

// Fastest the arrows will take it sideways this far from the catch point: what can still be
// stopped in that distance, counting about 3 s to swing the lean over to the other side.
HD float player_pace(float err) { return clampf(sqrtf(36 + 4 * err) - 6, 1.5f, 45.0f); }

// Lever position at which three engines just carry the weight.
HD float hover_power(const SimConfig& c, const Flight& s) {
    float T = s.m.mass * (kG0 - s.slow.z) / maxf(s.up.z, 0.5f);
    return 0.5f * throttle_action(c.vehicle, T, s.cores, s.pressure);
}

// Metres needed to stop from the current fall, all engines at 85 %, allowing for start-up.
HD float stopping_distance(const SimConfig& c, const EnvState& e, const Flight& s) {
    float fall = maxf(-s.vel.z, 0.0f);
    float a = maxf(s.alive * engine_thrust(c.vehicle, 0.85f, s.pressure) / s.m.mass - kG0, 1.0f);
    float lag = s.thrust > 0.4f * s.alive * c.vehicle.thrust_sl ? 0.3f : 1.3f;
    return fall * fall / (2 * a) + fall * lag;
}

// How the booster sits over the arms. The computer waits above them, clear of the tower
// unless over the open sea side, until the way down is free.
struct Approach {
    float height, err;  // pins above the rails, and sideways distance to the catch point
    float wait;         // height to wait at
    bool locked;        // centring itself
    bool lined;         // free to come down
};
HD Approach read_approach(const SimConfig& c, const EnvState& e, const Flight& s) {
    const WorldConfig& w = c.world;
    Approach a;
    float ex = w.catch_x - s.p.x, ey = -s.p.y;
    a.err = sqrtf(ex * ex + ey * ey);
    a.height = e.pos.z + s.up.z * w.pin_z - w.rail_z;
    float blocked = maxf(maxf(fabsf(ey), fabsf(e.pos.y)) - 3, maxf(ex, w.catch_x - e.pos.x) - 6);
    a.wait = kWaitLow + clampf(8 * blocked, 0.0f, kWaitHigh - kWaitLow);
    if (fabsf(ey) < 25) a.wait += clampf(5 * (ex - 8), 0.0f, 50.0f);  // keep the exhaust off the tower top
    float drift = sqrtf(s.pv.x * s.pv.x + s.pv.y * s.pv.y), ease = a.height < 25 ? 1.8f : 1.0f;
    a.locked = a.err < kCatchRadius - 3 && a.height < kLockHeight;
    a.lined = a.err < 4 * ease && fabsf(e.pos.y) < 3 * ease && drift < 2 * ease &&
              (e.touched || a.height > lowest_for_arms(w, e.arm_angle));  // or else back up and try again
    return a;
}
// Fastest descent this far above a stop that still leaves an easy brake.
HD float descent_pace(float left, float brake, float most) {
    return left <= 0 ? 0.0f : minf(minf(sqrtf(2 * brake * left), 0.5f * left), most);
}

// Allowances for a human at the controls; everything else is as the agent has it.
inline void set_player(SimConfig& c) {
    c.max_time = 600;  // the propellant is the limit, not the clock
    c.autopilot = 2;
    c.vehicle.landing_prop = 100000;  // a person takes longer than the pilot
    if (c.level == LEVEL_EASY) c.spawn.pos.z = maxf(c.spawn.pos.z, 1800);  // time to find the keys
    c.world.arm_trigger_height = 30;  // arms wait until it is lined up, rather than closing on
    c.world.arm_trigger_lateral = 3;  // a booster that is still braking
}

HD Action player(const SimConfig& c, EnvState& e, const Stick& in) {
    const WorldConfig& w = c.world;
    if (e.touched) e.phase = PH_RESTING;  // a pin is down: engines off, let it settle
    if (e.phase == PH_RESTING) return no_action();

    const Flight s = read_flight(c, e);
    const Approach at = read_approach(c, e, s);
    const float ex = w.catch_x - s.p.x, ey = -s.p.y, err = at.err, height = at.height;

    // Sideways: the arrows set a speed, and letting go stops the drift. Close to the catch
    // point it centres itself. Assist ignores the arrows there: taps only set it swinging.
    const bool near_arms = err < 10 && height < 60;
    const bool free = in.assist || (in.x == 0 && in.y == 0);
    const float centre = free && height < kLockHeight ? clampf((kCatchRadius - err) / 6, 0.0f, 1.0f) : 0.0f;
    float least = 0.35f * player_pace(err);
    float wx = in.x * maxf(least, player_pace(fabsf(ex))), wy = in.y * maxf(least, player_pace(fabsf(ey)));
    if (in.assist && height < kWaitLow + 10) {  // between the arms: no flying into them or the tower
        wx = maxf(wx, kSide * (ex - 4));
        if (ex > -40) wy = clampf(wy, kSide * (ey - 4), kSide * (ey + 4));
    }
    float ax = kSide * (wx - s.pv.x), ay = kSide * (wy - s.pv.y);
    ax += centre * (kCentre * ex - kSettle * s.pv.x - ax);
    ay += centre * (kCentre * ey - kSettle * s.pv.y - ay);

    // Assist lights the engines in time to be down to the cruise speed where the final
    // braking starts.
    bool burn = in.burn;
    if (in.assist && !burn) {
        float fall = -s.vel.z, gate = kCruise * kCruise / 8 + at.wait;
        float a = maxf(s.alive * engine_thrust(c.vehicle, 0.8f, s.pressure) / s.m.mass - kG0, 1.0f);
        burn = e.phase != PH_COAST || in.trim > 0 || height < gate + maxf(fall * fall - kCruise * kCruise, 0.0f) / (2 * a) + 1.3f * fall;
    }
    if (!burn) {
        e.phase = PH_COAST;
        return steer(c, e, s, glide_aim(s, ax, ay), 0, 0, false);
    }

    float level, push;  // throttle action, and the push along z per kg it should give
    bool all;
    const float carry = kG0 - s.slow.z;
    if (in.assist) {
        float left = at.lined && in.trim < 0 ? height : height - at.wait, want;  // climb speed
        if (in.trim > 0) want = kClimb * in.trim;
        else if (in.trim < 0) want = at.lined ? -maxf(descent_pace(height, 3, 60), 0.9f) : -descent_pace(left, 6, 90);
        else want = -descent_pace(left, 4, kCruise);
        if (left < 0 && in.trim <= 0) want = at.lined ? 0.0f : minf(-0.4f * left, kClimb);  // drifted off: back up
        float ahead = want < -1 ? clampf(-0.5f * s.vel.z, 0.0f, 4.0f) : 0.0f;
        float late = want - s.vel.z;  // falling this much faster than asked
        all = late > (e.phase == PH_BURN13 ? 5 : 25);
        push = maxf(1.5f * late + ahead + carry, 0.0f);
    } else {
        all = in.power > 0.5f;
        level = clampf(all ? 2 * in.power - 1 : 2 * in.power, 0.001f, 1.0f);
        // Left alone it would shoot back up, turn over and be lost, so it never climbs fast.
        float ease = kG0 + 1.5f * (kClimb - s.vel.z);
        push = maxf(ease - s.slow.z, 0.0f);
        if (s.vel.z > 0) all = false;
    }
    float T = s.m.mass * push / maxf(s.up.z, 0.5f);
    float held = all ? throttle_action(c.vehicle, T, s.alive, s.pressure) : throttle_action(c.vehicle, T - s.rest, s.cores, s.pressure);
    level = in.assist ? held : minf(in.power > 0.5f && !all ? 1.0f : level, held);
    e.phase = all ? PH_BURN13 : PH_BURN3;

    // Lean for the thrust there is right now, gently near the arms and
    push = maxf(s.thrust, s.cores * engine_thrust(c.vehicle, c.vehicle.min_throttle, s.pressure)) / s.m.mass;
    V3 need = v3(ax - s.slow.x, ay - s.slow.y, push);
    // almost upright once they close, or the tail would swing into them.
    float room = clampf(maxf(height / 80, err / 40), 0.0f, 1.0f), open = e.arm_angle / w.arm_open_angle;
    float lean = near_arms ? 1.3f + 2.7f * open : 5 + 13 * room;
    return steer(c, e, s, burn_aim(need, lean * kDeg), all ? s.all : s.core, level, all);
}
