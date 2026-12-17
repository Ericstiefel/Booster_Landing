// Scripted flights with no physics (SimConfig::scripted). Each one checks a
// specific success or failure path of the catch logic.
#pragma once
#include "sim/catch.h"

enum Scenario : int {
    SC_NOMINAL, SC_ARMS_PARKED_LOW, SC_OFFSET_SMALL, SC_HOLD_LONG_ENOUGH,
    SC_HOLD_TOO_SHORT, SC_TILTED, SC_ROLLED, SC_SPINNING,
    SC_TOO_FAST, SC_OFFSET_LARGE, SC_HITS_TOWER, SC_HITS_MOUNT, SC_MISSES,
    SC_COUNT
};
struct ScenarioInfo { const char* name; int expected; };
inline ScenarioInfo scenario_info(int i) {
    static const ScenarioInfo t[SC_COUNT] = {
        {"Nominal catch", CAUGHT},
        {"Arms start 20 m low", CAUGHT},
        {"0.5 m off centre", CAUGHT},
        {"Holds for 0.6 s", CAUGHT},
        {"Holds for only 0.4 s", TIMEOUT},
        {"Tilted 6 deg", TIMEOUT},
        {"Rolled 45 deg", TIMEOUT},
        {"Spinning 3 deg/s", TIMEOUT},
        {"Too fast (8 m/s)", CRASH_ARMS},
        {"3 m off centre", CRASH_ARMS},
        {"Drifts into tower", CRASH_TOWER},
        {"Comes down on mount", CRASH_MOUNT},
        {"Misses everything", CRASH_GROUND},
    };
    return t[i];
}

struct Pose { V3 pos; Quat q; };

HD Pose scenario_pose(const WorldConfig& w, int id, float t) {
    // p = midpoint between the pins; converted to the base pose at the end.
    V3 p = v3(w.catch_x, 0, w.rail_z);
    float roll = 0, tilt = 0;
    const float t_stop = 20.0f;                       // slow approach ends here
    const float slow = 1.5f * maxf(t_stop - t, 0.0f); // height left at 1.5 m/s

    switch (id) {
    case SC_NOMINAL:
    case SC_ARMS_PARKED_LOW:
    case SC_OFFSET_SMALL: {
        // 400 m drop at constant 3 m/s^2 deceleration, sliding in from the Gulf.
        const float T = sqrtf(2.0f * 400.0f / 3.0f);
        float left = maxf(T - t, 0.0f), f = left / T;
        p.z += 1.5f * left * left;
        p.x += 90.0f * f * f * f;
        p.y += 30.0f * f * f * f + (id == SC_OFFSET_SMALL ? 0.5f : 0.0f);
        tilt = 8.0f * kDeg * f * f;
        break;
    }
    case SC_HOLD_LONG_ENOUGH:
    case SC_HOLD_TOO_SHORT: {
        float hold = id == SC_HOLD_LONG_ENOUGH ? 0.6f : 0.4f;
        p.z += slow + clampf(3.0f * (t - t_stop - hold), 0.0f, 10.0f);
        break;
    }
    case SC_TILTED:       p.z += slow; tilt = 6.0f * kDeg; break;
    case SC_ROLLED:       p.z += slow; roll = 45.0f * kDeg; break;
    case SC_SPINNING:     p.z += slow; roll = 3.0f * kDeg * (t - t_stop); break;
    case SC_TOO_FAST:     p.z += 120.0f - 8.0f * t; break;
    case SC_OFFSET_LARGE: p.z += slow; p.y += 3.0f; break;
    case SC_HITS_TOWER:   p.z += 20.0f; p.x -= 5.0f * maxf(t - 5.0f, 0.0f); break;
    case SC_HITS_MOUNT:   p.z += 120.0f - 15.0f * t; p.x = w.mount_x; p.y = w.mount_y; break;
    default:              p.z += 400.0f - 40.0f * t; p.x += 60.0f; p.y += 15.0f; break;
    }
    Pose r;
    r.q = axis_angle(v3(0, 1, 0), tilt) * axis_angle(v3(0, 0, 1), roll);
    r.pos = p - rotate(r.q, v3(0, 0, w.pin_z));
    return r;
}

// Writes pose at time t, with velocities by finite difference.
HD void apply_scenario(const SimConfig& c, EnvState& e, float t) {
    Pose a = scenario_pose(c.world, e.scenario, t);
    Pose b = scenario_pose(c.world, e.scenario, t + c.dt);
    e.pos = a.pos;
    e.q = a.q;
    e.vel = (b.pos - a.pos) * (1.0f / c.dt);
    Quat d = b.q * conj(a.q);
    float s = (d.w < 0 ? -2.0f : 2.0f) / c.dt;
    e.omega = v3(d.x * s, d.y * s, d.z * s);
}
