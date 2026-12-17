// Flies whole attempts from a level's own start, without exploring, and counts catches.
#pragma once
#include "learn/ppo.h"

struct Exam {
    int attempts = 0, ended[OUTCOME_COUNT] = {};
    float score = 0, fuel = 0, touchdown = 0;  // averages; fuel (t) and touchdown (m/s) over the catches
    float caught() const { return attempts ? (float)ended[CAUGHT] / attempts : 0.0f; }
};

inline Exam examine(Ppo& ppo, int level, int attempts, unsigned seed) {
    SimConfig c;
    set_level(c, level);
    c.autopilot = 3;
    BatchSim sim(attempts, c);
    sim.reset(seed);
    for (int k = 0; k * c.action_repeat * c.dt <= c.max_time; ++k) {
        sim.observe();
        ppo.act(sim);
        sim.step(c.action_repeat);
    }
    Exam x;
    x.attempts = attempts;
    for (const EnvState& e : sim.read_all()) {
        x.ended[e.outcome]++;
        x.score += score(c, e) / attempts;
        if (e.outcome != CAUGHT) continue;
        x.fuel += (c.vehicle.landing_prop - e.f.prop) * 1e-3f;
        x.touchdown += e.f.impact;
    }
    if (x.ended[CAUGHT]) {
        x.fuel /= x.ended[CAUGHT];
        x.touchdown /= x.ended[CAUGHT];
    }
    return x;
}
