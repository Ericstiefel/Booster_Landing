// The agent's brain: how its network is laid out, how the network's output becomes an
// action, and flying with a trained one on the CPU.
#pragma once
#include "sim/agent.h"
#include <string>
#include <vector>

// Each engine gets two outputs: whether it should burn, and how hard if so. A plain
// noisy throttle would keep dropping below zero, and an engine that stops stays off
// for 3 s. The gimbal and fins get one output each.
constexpr int kOnOff = 0;         // outputs 0..12: log-odds that the engine burns
constexpr int kMeans = kEngines;  // then one mean per action, numbered as ActionId
constexpr int kActorOut = kEngines + ACT_COUNT;
// Built-in reluctance to switch: an untrained engine changes state about every 3 s.
constexpr float kSticky = 4.0f;

HD bool can_switch(float ready) { return ready > 0.98f; }  // not dead, not recovering from a shutdown
HD float engine_odds(float out, bool lit) { return out + (lit ? kSticky : -kSticky); }
HD float engine_action(bool on, float x) { return on ? clampf(0.5f + 0.5f * x, 0.001f, 1.0f) : -1.0f; }

HD float elu(float x) { return x > 0 ? x : expf(x) - 1; }
HD float normalize_obs(float x, float mean, float var) { return clampf((x - mean) / sqrtf(var + 1e-4f), -8.0f, 8.0f); }

struct NetShape {
    int hidden = 256, layers = 3;  // hidden layers
    // Weights of one network with `out` outputs: each layer's matrix, then its offsets.
    int count(int out) const {
        int n = 0, in = OBS_COUNT;
        for (int l = 0; l <= layers; ++l) {
            int o = l < layers ? hidden : out;
            n += (in + 1) * o;
            in = o;
        }
        return n;
    }
};

// What a training run saves. Weights: the actor, one log spread per action, the critic.
struct Checkpoint {
    NetShape shape;
    int iteration = 0;
    double decisions = 0;       // made in training so far
    float span = 0, whole = 0;  // where attempts began by then; see StartBank
    double seen = 0;            // observations behind the averages below
    std::vector<float> mean, var, weights;

    int actor_size() const { return shape.count(kActorOut); }
    int total_size() const { return actor_size() + ACT_COUNT + shape.count(1); }
    // Both return an empty string on success, otherwise what went wrong.
    std::string save(const char* path) const;
    std::string load(const char* path);

    Action act(const Obs& o) const;  // the best action, without exploring
};
