// One recorded attempt: the state every few steps, plus the settings it ran with.
#pragma once
#include "sim/state.h"
#include <string>
#include <vector>

// The state a share f of the way from a to b.
EnvState blend(const EnvState& a, const EnvState& b, float f);

struct Recording {
    SimConfig cfg;
    std::vector<EnvState> frames;  // frames.back() is the state when the attempt ended

    float duration() const { return frames.empty() ? 0.0f : frames.back().step * cfg.dt; }
    // State at time t, interpolated between frames. Clamped to the recorded range.
    EnvState sample(float t) const;

    // Both return an empty string on success, otherwise what went wrong.
    std::string save(const char* path) const;
    std::string load(const char* path);
};
