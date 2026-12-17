#include "sim/recording.h"
#include <algorithm>
#include <cstdio>
#include <cstring>

// File layout: LogHeader, SimConfig, then `frames` EnvStates.
// Bump the version whenever EnvState or SimConfig changes meaning.
static constexpr unsigned kLogVersion = 8;
struct LogHeader {
    char magic[4];
    unsigned version, config_size, state_size, frames;
};

static V3 lerp(V3 a, V3 b, float f) { return a + (b - a) * f; }

EnvState Recording::sample(float t) const {
    if (frames.empty()) return EnvState{};
    float step = t / cfg.dt;
    auto hi = std::upper_bound(frames.begin(), frames.end(), step,
                               [](float s, const EnvState& e) { return s < (float)e.step; });
    if (hi == frames.begin()) return frames.front();
    if (hi == frames.end()) return frames.back();
    const EnvState &a = *(hi - 1), &b = *hi;
    return blend(a, b, (step - a.step) / (float)(b.step - a.step));
}

EnvState blend(const EnvState& a, const EnvState& b, float f) {
    EnvState e = a;  // discrete fields come from the earlier frame
    e.pos = lerp(a.pos, b.pos, f);
    e.vel = lerp(a.vel, b.vel, f);
    e.omega = lerp(a.omega, b.omega, f);
    e.arm_angle = a.arm_angle + (b.arm_angle - a.arm_angle) * f;
    e.carriage_z = a.carriage_z + (b.carriage_z - a.carriage_z) * f;
    static_assert(sizeof(FlightState) % sizeof(float) == 0, "FlightState must hold only floats");
    const float *fa = &a.f.prop, *fb = &b.f.prop;
    float* fe = &e.f.prop;
    for (size_t i = 0; i < sizeof(FlightState) / sizeof(float); ++i) fe[i] = fa[i] + (fb[i] - fa[i]) * f;
    float d = a.q.w * b.q.w + a.q.x * b.q.x + a.q.y * b.q.y + a.q.z * b.q.z;
    float ga = 1 - f, gb = d < 0 ? -f : f;  // take the short way round
    Quat q = quat(a.q.w * ga + b.q.w * gb, a.q.x * ga + b.q.x * gb, a.q.y * ga + b.q.y * gb, a.q.z * ga + b.q.z * gb);
    float n = 1.0f / sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    e.q = quat(q.w * n, q.x * n, q.y * n, q.z * n);
    return e;
}

std::string Recording::save(const char* path) const {
    FILE* f = std::fopen(path, "wb");
    if (!f) return std::string("could not create ") + path;
    LogHeader h = {{'R', 'L', 'O', 'G'}, kLogVersion, sizeof(SimConfig), sizeof(EnvState), (unsigned)frames.size()};
    bool ok = std::fwrite(&h, sizeof h, 1, f) == 1 && std::fwrite(&cfg, sizeof cfg, 1, f) == 1 &&
              std::fwrite(frames.data(), sizeof(EnvState), frames.size(), f) == frames.size();
    ok = std::fclose(f) == 0 && ok;
    return ok ? "" : std::string("could not write all of ") + path;
}

std::string Recording::load(const char* path) {
    FILE* f = std::fopen(path, "rb");
    if (!f) return std::string("could not open ") + path;
    LogHeader h = {};
    std::string err;
    SimConfig c;
    std::vector<EnvState> fr;
    if (std::fread(&h, sizeof h, 1, f) != 1 || std::memcmp(h.magic, "RLOG", 4) != 0)
        err = "not a recording";
    else if (h.version != kLogVersion || h.config_size != sizeof(SimConfig) || h.state_size != sizeof(EnvState))
        err = "recorded by a different version of the simulator";
    else if (h.frames == 0 || h.frames > 10000000 || std::fread(&c, sizeof c, 1, f) != 1)
        err = "recording is damaged";
    else {
        fr.resize(h.frames);
        if (std::fread(fr.data(), sizeof(EnvState), fr.size(), f) != fr.size()) err = "recording is cut short";
    }
    std::fclose(f);
    if (!err.empty()) return std::string(path) + ": " + err;
    cfg = c;
    frames.swap(fr);
    return "";
}
