// Air, wind and gusts.
#pragma once
#include "sim/state.h"

struct Air { float pressure, density, sound; };

// US Standard Atmosphere 1976, 0-71 km, fading out exponentially above.
HD Air atmosphere(float z) {
    const float base[7]  = {0, 11000, 20000, 32000, 47000, 51000, 71000};
    const float temp[7]  = {288.15f, 216.65f, 216.65f, 228.65f, 270.65f, 270.65f, 214.65f};
    const float lapse[7] = {-0.0065f, 0, 0.001f, 0.0028f, 0, -0.0028f, 0};
    const float pres[7]  = {101325, 22632.06f, 5474.889f, 868.0187f, 110.9063f, 66.93887f, 3.956420f};
    const float g_R = 0.0341632f;  // g0 M / R, K/m
    float h = maxf(z, 0.0f);
    h = 6356766.0f * h / (6356766.0f + h);  // geopotential height
    int i = 0;
    while (i < 6 && h >= base[i + 1]) ++i;
    float dh = h - base[i], T = temp[i] + lapse[i] * dh;
    Air a;
    a.pressure = lapse[i] == 0.0f ? pres[i] * expf(-g_R * dh / T) : pres[i] * powf(T / temp[i], -g_R / lapse[i]);
    a.density = a.pressure / (287.0529f * T);
    a.sound = sqrtf(1.4f * 287.0529f * T);
    return a;
}

// Stateless random numbers: the same (seed, step, k) gives the same value on
// the CPU and the GPU.
HD unsigned hash_u(unsigned a, unsigned b, unsigned c) {
    unsigned h = a * 0x9E3779B1u ^ (b + 0x7F4A7C15u) * 0x85EBCA77u ^ (c + 0x165667B1u) * 0xC2B2AE3Du;
    h ^= h >> 15; h *= 0x2C1B3C6Du;
    h ^= h >> 12; h *= 0x297A2D39u;
    return h ^ (h >> 15);
}
HD float uniform01(unsigned seed, unsigned step, unsigned k) {
    return ((hash_u(seed, step, k) >> 9) + 0.5f) * (1.0f / 8388608.0f);  // never 0 or 1
}
HD float gaussian(unsigned seed, unsigned step, unsigned k) {
    return sqrtf(-2.0f * logf(uniform01(seed, step, 2 * k))) * cosf(2.0f * kPi * uniform01(seed, step, 2 * k + 1));
}

constexpr float kMph = 0.44704f;

HD void draw_wind(const WindConfig& w, EnvState& e) {
    float s = w.max_mph * kMph * uniform01(e.seed, 0, 100), a = 2 * kPi * uniform01(e.seed, 0, 101);
    float s2 = w.max_aloft * uniform01(e.seed, 0, 102), a2 = a + 60.0f * kDeg * (2 * uniform01(e.seed, 0, 103) - 1);
    e.f.wind[0] = s * cosf(a);    e.f.wind[1] = s * sinf(a);
    e.f.aloft[0] = s2 * cosf(a2); e.f.aloft[1] = s2 * sinf(a2);
    e.f.gust = v3(0, 0, 0);
}

// Sustained wind: power law through the lowest 600 m, then blending toward the
// wind at 10 km, then dying away in the thin air above 20 km.
HD V3 mean_wind(const WindConfig& w, const FlightState& f, float z) {
    float k = powf(clampf(z, 1.0f, 600.0f) / w.ref_height, w.shear_exp);
    float t = clampf((z - 600.0f) / 9400.0f, 0.0f, 1.0f);
    float fade = z > 20000.0f ? expf((20000.0f - z) / 8000.0f) : 1.0f;
    return v3(f.wind[0] * k * (1 - t) + f.aloft[0] * t, f.wind[1] * k * (1 - t) + f.aloft[1] * t, 0) * fade;
}

// Gusts with Dryden (MIL-F-8785C) strengths and lengths, each axis as a
// first-order process. The spec's low-altitude form is held above 1000 ft.
HD void step_gust(const SimConfig& c, EnvState& e, float z, float airspeed) {
    const float ft = 0.3048f;
    float h = clampf(z / ft, 20.0f, 1000.0f);
    float w20 = sqrtf(e.f.wind[0] * e.f.wind[0] + e.f.wind[1] * e.f.wind[1]) *
                powf(20.0f * ft / c.wind.ref_height, c.wind.shear_exp);
    float b = 0.177f + 0.000823f * h;
    float sw = 0.1f * w20 * c.wind.turbulence, su = sw / powf(b, 0.4f);
    float lw = h * ft, lu = lw / powf(b, 1.2f);
    float V = maxf(airspeed, 1.0f);
    float ah = expf(-V * c.dt / lu), av = expf(-V * c.dt / lw);
    float nh = su * sqrtf(1 - ah * ah), nv = sw * sqrtf(1 - av * av);
    unsigned s = (unsigned)e.step;
    e.f.gust.x = ah * e.f.gust.x + nh * gaussian(e.seed, s, 1);
    e.f.gust.y = ah * e.f.gust.y + nh * gaussian(e.seed, s, 2);
    e.f.gust.z = av * e.f.gust.z + nv * gaussian(e.seed, s, 3);
}
