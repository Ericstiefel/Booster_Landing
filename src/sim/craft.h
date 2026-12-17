// Which vehicle the GPU simulation, the learner and the training program are built for: the
// booster, or with SHIP_AGENT defined, the ship. Both have the same state, inputs and outputs.
#pragma once
#include "sim/env.h"
#ifdef SHIP_AGENT
#include "sim/descent.h"

struct Craft {
    Descent d;
    HD explicit Craft(const SimConfig& c) : d(around(c)) {}
    HD static LaunchConfig around(const SimConfig& c) {
        LaunchConfig l;
        l.sim = c;
        return l;
    }
    HD Obs observe(const EnvState& e) const { return observe_ship(d, e); }
    HD float score(const EnvState& e) const { return score_ship(d, e); }
    HD StepResult advance(EnvState& e, const Action& a) const { return advance_ship(d, e, a); }
    HD void step(EnvState& e, const Action& a) const {
        ShipFeel feel;
        step_ship_down(d, e, ship_sticks(d, a), feel);
    }
};
inline SimConfig craft_config() {
    const LaunchConfig l;
    SimConfig c = l.sim;
    c.vehicle.landing_prop = l.home.prop;
    return c;
}
inline void craft_level(SimConfig& c, int level) {
    const float prop = c.vehicle.landing_prop;
    set_level(c, level);
    c.vehicle.landing_prop = prop;
    c.max_time = HomeConfig().agent_time;
}
constexpr int kCraftLevels = LEVEL_REALISTIC;  // which is the same as hard for the ship
constexpr const char *kCraftName = "ships", *kCraftPolicy = "policies/ship.policy";
#else
struct Craft {
    SimConfig c;
    HD explicit Craft(const SimConfig& cfg) : c(cfg) {}
    HD Obs observe(const EnvState& e) const { return ::observe(c, e); }
    HD float score(const EnvState& e) const { return ::score(c, e); }
    HD StepResult advance(EnvState& e, const Action& a) const { return advance_env(c, e, a); }
    HD void step(EnvState& e, const Action& a) const { step_env(c, e, a); }
};
inline SimConfig craft_config() { return SimConfig(); }
inline void craft_level(SimConfig& c, int level) { set_level(c, level); }
constexpr int kCraftLevels = LEVEL_COUNT;
constexpr const char *kCraftName = "boosters", *kCraftPolicy = "policies/agent.policy";
#endif
