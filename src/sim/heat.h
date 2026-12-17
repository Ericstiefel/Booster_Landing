// Exhaust heating of the tower and arms. The plume is a hot core that reaches a
// fixed number of nozzle diameters, then widens and fades; more engines make a
// wider, longer plume. Each zone is a steel plate that fails when too hot.
#pragma once
#include "sim/dynamics.h"

struct Plume { V3 from, dir; float diam, spread; };  // spread: typical distance of the burning engines from the middle

HD Plume plume_of(const SimConfig& c, const EnvState& e) {
    // Centred on whichever engines are burning.
    float flow = 0, r2 = 0;
    V3 mid = v3(0, 0, 0);
    UNROLL for (int i = 0; i < kEngines; ++i) {
        float L = e.f.level[i];
        if (L <= 0) continue;
        V3 at = engine_pos(c.vehicle, i);
        flow += L;
        mid = mid + v3(at.x, at.y, 0) * L;
        r2 += L * (at.x * at.x + at.y * at.y);
    }
    float k = flow > 0 ? 1 / flow : 0.0f;
    Plume p;
    p.diam = c.heat.nozzle_diam * sqrtf(flow);
    p.spread = sqrtf(r2 * k);
    p.from = e.pos + rotate(e.q, mid * k);
    p.dir = rotate(e.q, normalize(v3(-sinf(e.f.gimbal[0]), -sinf(e.f.gimbal[1]), -1)));
    return p;
}

// skin: how far the steel reaches out from the point.
HD float plume_flux(const HeatConfig& h, const Plume& p, V3 at, float skin = 0) {
    V3 d = at - p.from;
    float x = dot(d, p.dir);
    if (x <= 0) return 0.0f;
    V3 off = d - p.dir * x;
    float r = 0.5f * p.diam + h.spread * x, core = h.core_length * p.diam;
    float fade = x > core ? core / x : 1.0f;
    float gap = maxf(length(off) - skin, 0.0f);
    return h.core_flux * fade * fade * expf(-gap * gap / (r * r));
}

// Strongest heating anywhere on a zone: 0-1 are the arms, then the tower bands.
HD float zone_flux(const SimConfig& c, const EnvState& e, const Plume& p, int zone) {
    const WorldConfig& w = c.world;
    float flux = 0;
    if (zone < 2) {
        float s = zone == 0 ? 1.0f : -1.0f;
        V3 dir = arm_dir(s, e.arm_angle);
        for (int i = 0; i < 2; ++i) {  // top and bottom of the truss, where the plume passes closest
            V3 root = v3(w.hinge_x, s * w.hinge_y, e.carriage_z - i * w.arm_depth), d = p.from - root;
            float m = dot(dir, p.dir);
            float along = (dot(d, dir) - m * dot(d, p.dir)) / maxf(1 - m * m, 1e-3f);
            V3 at = root + dir * clampf(along, 0.0f, w.arm_length);
            flux = maxf(flux, plume_flux(c.heat, p, at, w.arm_half_width));
        }
        return flux;
    }
    const float band = w.tower_height / kTowerBands, H = w.tower_half_width;
    for (int i = 1; i <= 3; ++i) {
        // Point of the tower nearest the plume axis at this height.
        float h = band * (zone - 2 + i / 3.0f);
        V3 a = p.from + p.dir * maxf((p.from.z - h) / maxf(-p.dir.z, 0.2f), 0.0f);
        flux = maxf(flux, plume_flux(c.heat, p, v3(clampf(a.x, -H, H), clampf(a.y, -H, H), h)));
    }
    return flux;
}

// Warms every zone. True if something has failed.
HD bool step_heat(const SimConfig& c, EnvState& e, const Plume& p) {
    const HeatConfig& h = c.heat;
    bool failed = false;
    for (int z = 0; z < kHeatZones; ++z) {
        float flux = p.diam > 0.01f ? zone_flux(c, e, p, z) : 0.0f;
        e.f.temp[z] += (flux - h.cooling * (e.f.temp[z] - h.ambient)) / h.plate * c.dt;
        float& peak = e.f.peak[z < 2 ? 0 : 1];
        peak = maxf(peak, e.f.temp[z]);
        failed |= e.f.temp[z] > h.limit;
    }
    return failed;
}
HD bool step_heat(const SimConfig& c, EnvState& e) { return step_heat(c, e, plume_of(c, e)); }
