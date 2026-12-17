// Ascent guidance: flies the stack from the countdown to main engine cutoff. While the two
// are joined the booster's computer flies both, as only the booster has engines burning and
// fins in the air. Like pilot.h it uses only the controls an agent would have, so a trained
// one can take its place. It knows the sustained wind but not the gusts.
#pragma once
#include "sim/stack.h"

// Lean from vertical that the flight plan wants with the base h metres up.
HD float planned_lean(const AscentConfig& g, float h) {
    float t = clampf((h - g.clear) / (g.pitch_top - g.clear), 0.0f, 1.0f);
    return t > 0 ? g.pitch_end * powf(t, g.pitch_shape) : 0.0f;
}

HD StackAction ascend(const LaunchConfig& c, StackState& s) {
    const SimConfig& k = c.sim;
    const VehicleConfig& v = k.vehicle;
    const AscentConfig& g = c.ascent;
    const EnvState& e = s.b;
    StackAction out = no_stack_action();
    const float since = launch_clock(c, s) - c.stack.ignition;

    if (s.phase == LP_COUNTDOWN && since >= 0) s.phase = LP_IGNITION;
    if (s.phase == LP_IGNITION && !s.held) s.phase = LP_LIFTOFF;
    if (s.phase == LP_LIFTOFF && e.pos.z > g.clear) s.phase = LP_PITCH;
    if (s.phase == LP_PITCH && e.f.prop <= g.reserve) s.phase = LP_MECO;
    if (s.phase == LP_COUNTDOWN) return out;

    const MassProps m = stack_mass(c, e.f.prop);
    const Quat inv = conj(e.q);
    const V3 up = rotate(e.q, v3(0, 0, 1));
    const V3 vel = e.vel + cross(e.omega, up * m.cg), rel = vel - mean_wind(k.wind, e.f, e.pos.z + m.cg);
    const Air air = atmosphere(e.pos.z + m.cg);
    const float speed = length(rel), q = 0.5f * air.density * speed * speed;

    // Throttle: ease off as the air pressure nears its limit, then again as the tanks
    // empty and the load climbs.
    float level = 1;
    if (!s.held) {
        int alive = 0;
        for (int i = 0; i < kEngines; ++i) alive += engine_ok(e, i);
        for (int i = 0; i < kOuterEngines; ++i) alive += outer_ok(s, i);
        const float vac = v.thrust_sl * v.isp_vac / v.isp_sl;
        level = minf(g.cruise, g.cruise - 2.5f * (q / g.q_limit - 0.86f));
        level = minf(level, g.load_limit * kG0 * m.mass / (maxf((float)alive, 1.0f) * vac));
    }
    const float u = clampf((level - v.min_throttle) / (1 - v.min_throttle), 0.001f, 1.0f);

    // Engines start in groups, from the middle out. At the end all but the centre three stop.
    const bool cut = s.phase == LP_MECO;
    for (int i = 0; i < kEngines; ++i) {
        const float start = i < 3 ? 0.0f : 0.3f + 0.3f * (i & 1);
        out.booster.u[ACT_ENGINE0 + i] = since < start || (cut && i >= 3) ? 0.0f : cut ? 0.5f : u;
    }
    for (int i = 0; i < kOuterEngines; ++i)
        out.outer[i] = since < 0.9f + 0.25f * (i % 4) || cut ? 0.0f : u;
    if (s.held) return out;

    // Where to point. Straight up past the tower, holding its place against the wind; then
    // along the plan, but never far off the oncoming air while that pushes hard.
    const float way = c.site.turn - g.heading;  // down range, in the simulation's axes
    const V3 along = v3(cosf(way), sinf(way), 0);
    V3 aim;
    if (s.phase == LP_LIFTOFF) {
        const float x = e.pos.x - k.world.mount_x, y = e.pos.y - k.world.mount_y;
        aim = normalize(v3(clampf(-0.010f * x - 0.045f * vel.x, -0.05f, 0.05f), clampf(-0.010f * y - 0.045f * vel.y, -0.05f, 0.05f), 1));
    } else {
        const float lean = planned_lean(g, e.pos.z);
        const V3 plan = along * sinf(lean) + v3(0, 0, cosf(lean));
        // Where it is really going sags below the plan when engines are out or the wind pushes:
        // point as far to the other side.
        aim = normalize(plan + (plan - vel * (1 / maxf(length(vel), 1.0f))) * (g.path_gain * clampf(speed / 200 - 0.5f, 0.0f, 1.0f)));
        const V3 path = rel * (1 / maxf(speed, 1.0f)), axis = cross(path, aim);
        const float off = length(axis), most = minf(g.q_alpha / maxf(q, 1.0f), 0.5f);
        if (off > sinf(most)) aim = rotate(axis_angle(axis * (1 / off), most), path);
    }

    // Attitude: turn toward aim on the 13 engines that swivel, no faster than it can stop,
    // and allow for the push of the air and for uneven thrust. Roll keeps the heat shield
    // facing down range.
    const float kp = 0.55f, kd = 1.25f, farthest = 0.06f;
    const V3 wb = rotate(inv, e.omega), y = rotate(e.q, v3(0, 1, 0));
    V3 eb = rotate(inv, cross(up, aim));
    const float miss = sqrtf(eb.x * eb.x + eb.y * eb.y);
    if (miss > farthest) eb = eb * (farthest / miss);
    const V3 left = s.phase == LP_LIFTOFF ? v3(0, 1, 0) : v3(-along.y, along.x, 0);  // it rolls once clear of the tower
    const float roll = clampf(dot(cross(y, normalize(left * up.z - v3(0, 0, dot(left, up)))), up), -0.2f, 0.2f);
    Loads drag = no_loads();
    stack_aero(c, e.f, air, rotate(inv, rel), wb, m.cg, drag);
    const V3 M = v3(m.It * (kp * eb.x - kd * wb.x) - 0.9f * drag.torque.x,
                    m.It * (kp * eb.y - kd * wb.y) - 0.9f * drag.torque.y,
                    m.Iz * (0.25f * roll - 0.9f * wb.z));
    float T = 0, skew_x = 0, skew_y = 0, swirl = 0;
    auto add = [&](V3 at, float push) { skew_x += at.y * push; skew_y -= at.x * push; };
    for (int i = 0; i < kEngines; ++i) {
        if (e.f.level[i] <= 0) continue;
        const float push = engine_thrust(v, e.f.level[i], air.pressure);
        T += push;
        swirl += push * (i < 3 ? v.centre_radius : v.ring_radius);
        add(engine_pos(v, i), push);
    }
    for (int i = 0; i < kOuterEngines; ++i)
        if (s.outer[i] > 0) add(outer_pos(v, i), engine_thrust(v, s.outer[i], air.pressure));
    if (T > 1e5f) {
        const float by = 1 / (T * v.gimbal_max * (m.cg - v.engine_z));
        out.booster.u[ACT_GIMBAL_X] = clampf(-(M.y - skew_y) * by, -1, 1);
        out.booster.u[ACT_GIMBAL_Y] = clampf((M.x - skew_x) * by, -1, 1);
        out.booster.u[ACT_GIMBAL_ROLL] = clampf(M.z / (swirl * v.gimbal_max), -0.4f, 0.4f);
    }
    return out;
}
