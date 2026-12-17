// Arms, collisions and catch detection. Shared by the GPU kernel and the CPU
// reference so both run exactly the same rules.
#pragma once
#include "sim/state.h"

struct Box { V3 c, ax, ay, az, h; };  // centre, unit axes, half extents

HD float point_box_dist(V3 p, const Box& b) {
    V3 d = p - b.c;
    float dx = maxf(fabsf(dot(d, b.ax)) - b.h.x, 0.0f);
    float dy = maxf(fabsf(dot(d, b.ay)) - b.h.y, 0.0f);
    float dz = maxf(fabsf(dot(d, b.az)) - b.h.z, 0.0f);
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

// Distance from segment ab to a box. Distance to a convex set is convex along
// the segment, so a ternary search finds the minimum.
HD float segment_box_dist(V3 a, V3 b, const Box& box) {
    float lo = 0.0f, hi = 1.0f;
    V3 d = b - a;
    for (int i = 0; i < 28; ++i) {
        float m1 = lo + (hi - lo) / 3.0f, m2 = hi - (hi - lo) / 3.0f;
        if (point_box_dist(a + d * m1, box) <= point_box_dist(a + d * m2, box)) hi = m2;
        else lo = m1;
    }
    float e = minf(point_box_dist(a, box), point_box_dist(b, box));
    return minf(e, point_box_dist(a + d * (0.5f * (lo + hi)), box));
}

HD Box upright_box(float cx, float cy, float half, float height) {
    Box b;
    b.c = v3(cx, cy, 0.5f * height);
    b.ax = v3(1, 0, 0); b.ay = v3(0, 1, 0); b.az = v3(0, 0, 1);
    b.h = v3(half, half, 0.5f * height);
    return b;
}

// side = +1 for the north arm, -1 for the south arm.
HD V3 arm_dir(float side, float angle) { return v3(cosf(angle), side * sinf(angle), 0); }
HD V3 arm_out(float side, float angle) { return v3(-sinf(angle), side * cosf(angle), 0); }

HD Box arm_box(const WorldConfig& w, float side, float angle, float rail_z) {
    Box b;
    b.ax = arm_dir(side, angle);
    b.ay = arm_out(side, angle);
    b.az = v3(0, 0, 1);
    b.c = v3(w.hinge_x, side * w.hinge_y, rail_z - 0.5f * w.arm_depth) + b.ax * (0.5f * w.arm_length);
    b.h = v3(0.5f * w.arm_length, w.arm_half_width, 0.5f * w.arm_depth);
    return b;
}

HD bool over_rail(const WorldConfig& w, V3 p, float side, float angle) {
    V3 d = p - v3(w.hinge_x, side * w.hinge_y, p.z);
    float along = dot(d, arm_dir(side, angle));
    return along >= 0.0f && along <= w.arm_length &&
           fabsf(dot(d, arm_out(side, angle))) <= w.arm_half_width;
}

HD V3 pin_pos(const WorldConfig& w, const EnvState& e, int i) {
    return e.pos + rotate(e.q, v3(0, i == 0 ? w.pin_r : -w.pin_r, w.pin_z));
}

constexpr float kMissed = 1.5f;  // m the pins can be below the rails before it has gone past the arms

// Lowest the pins can be and still come down onto the rails, with the arms this far from closed.
HD float lowest_for_arms(const WorldConfig& w, float arm_angle) {
    return -kMissed + 4 * arm_angle / w.arm_open_angle;
}

// Automatic arm controller: raise the carriage to catch height, and close the
// arms when the booster is nearly in place.
HD void step_arms(const SimConfig& c, EnvState& e) {
    const WorldConfig& w = c.world;
    e.carriage_z = approach(e.carriage_z, w.rail_z, w.carriage_rate * c.dt);
    V3 p = e.pos + rotate(e.q, v3(0, 0, w.pin_z));
    float dx = p.x - w.catch_x;
    bool close = p.z - e.carriage_z < w.arm_trigger_height &&
                 (p.z - e.carriage_z > -kMissed || e.touched) &&  // gone past: open, so it can climb back out
                 dx * dx + p.y * p.y < w.arm_trigger_lateral * w.arm_trigger_lateral;
    // Ease off over the last few degrees so the pads meet the tank gently.
    float rate = close ? minf(w.arm_rate, 0.3f * kDeg + 1.5f * e.arm_angle) : w.arm_rate;
    e.arm_angle = approach(e.arm_angle, close ? 0.0f : w.arm_open_angle, rate * c.dt);
}

HD int check_collision(const SimConfig& c, const EnvState& e) {
    const WorldConfig& w = c.world;
    V3 up = rotate(e.q, v3(0, 0, 1));
    V3 top = e.pos + up * w.booster_length;

    // Lowest point of the cylinder's end rims.
    float rim = w.booster_radius * sqrtf(maxf(0.0f, 1.0f - up.z * up.z));
    if (minf(e.pos.z, top.z) - rim <= 0.0f) return CRASH_GROUND;

    // Nothing else is taller than the tower.
    if (minf(e.pos.z, top.z) - rim > w.tower_height) return RUNNING;

    // Body as a capsule fitted inside the cylinder's length.
    V3 a = e.pos + up * w.booster_radius, b = top - up * w.booster_radius;
    if (segment_box_dist(a, b, upright_box(0, 0, w.tower_half_width, w.tower_height)) < w.booster_radius)
        return CRASH_TOWER;
    if (segment_box_dist(a, b, upright_box(w.mount_x, w.mount_y, w.mount_half_width, w.mount_height)) < w.booster_radius)
        return CRASH_MOUNT;
    for (int s = -1; s <= 1; s += 2)
        if (segment_box_dist(a, b, arm_box(w, (float)s, e.arm_angle, e.carriage_z)) <
            w.booster_radius - w.arm_contact_slack)
            return CRASH_ARMS;
    return RUNNING;
}

// Evaluates the catch conditions, the hold timer and pins smashing through rails.
HD int check_catch(const SimConfig& c, EnvState& e) {
    const WorldConfig& w = c.world;
    const CatchConfig& r = c.rule;

    int over[2], above = 0;
    bool level = c.scripted || e.touched == 3, smashed = false;
    for (int i = 0; i < 2; ++i) {
        V3 p = pin_pos(w, e, i);
        over[i] = over_rail(w, p, 1.0f, e.arm_angle) ? 1 : over_rail(w, p, -1.0f, e.arm_angle) ? -1 : 0;
        float dz = p.z - e.carriage_z;
        if (dz < -r.max_height_err || dz > (c.scripted ? r.max_height_err : r.max_gap)) level = false;
        if (over[i] != 0) {
            if (dz >= -r.max_height_err) above |= 1 << i;
            else if (e.pins_above & (1 << i)) smashed = true;
        }
    }
    e.pins_above = above;

    V3 up = rotate(e.q, v3(0, 0, 1));
    V3 pv = e.vel + cross(e.omega, up * w.pin_z);
    bool moving = fabsf(w.rail_z - e.carriage_z) > 1e-4f;
    pv.z -= moving ? (w.rail_z > e.carriage_z ? w.carriage_rate : -w.carriage_rate) : 0.0f;

    e.cond = 0;
    if (over[0] * over[1] == -1) e.cond |= COND_PINS;  // one pin on each arm
    if (level) e.cond |= COND_HEIGHT;
    if (length(pv) <= r.max_speed) e.cond |= COND_SPEED;
    if (up.z >= cosf(r.max_tilt)) e.cond |= COND_TILT;
    if (length(e.omega) <= r.max_rate) e.cond |= COND_RATE;

    if (smashed) return CRASH_ARMS;
    e.hold_steps = e.cond == COND_ALL ? e.hold_steps + 1 : 0;
    int need = (int)ceilf(r.hold_time / c.dt - 1e-3f);
    return e.hold_steps >= need ? CAUGHT : RUNNING;
}
