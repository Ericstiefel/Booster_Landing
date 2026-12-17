// Fine map of how hot each part of the tower and arms is, for drawing scorch marks
// and glow. The simulation only keeps the hottest spot of each zone; this replays a
// recording with the same plume and steel, point by point. It also keeps track of
// the steam the exhaust raises off the pad.
#pragma once
#include "sim/mission.h"

class SteelMap {
public:
    static constexpr int kAround = 32, kUp = 64;  // tower: bearing from +x, height
    static constexpr int kAlong = 48;             // arm: hinge to tip

    void seek(const Recording& rec, float t);  // brings the map to time t
    void seek(const MissionRecording& rec, float clock);

    // Pairs of temperature now and hottest so far, deg C.
    const std::vector<float>& tower() const { return tower_; }  // [(up * kAround + around) * 2]
    const std::vector<float>& arms() const { return arms_; }    // rows: north top, north bottom, south top, south bottom

    struct Steam { float amount = 0, radius = 0; V3 pos = {0, 0, 0}; };  // amount 0..1
    const Steam& steam() const { return steam_; }

private:
    void restart(const void* rec, const HeatConfig& heat);
    void advance(const SimConfig& c, const EnvState& e, const Plume& p, float dt, float size);
    void warm(float& now, float& peak, float flux, float dt) const;

    const void* rec_ = nullptr;  // the recording it follows
    size_t done_ = 0;  // last frame included
    HeatConfig heat_;
    Steam steam_;
    std::vector<float> tower_, arms_;
};
