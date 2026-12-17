// Flies whole attempts from a level's own start, without exploring, and counts catches.
#pragma once
#include "learn/ppo.h"
#include "sim/craft.h"

struct Exam {
    int attempts = 0, ended[OUTCOME_COUNT] = {};
    float score = 0, fuel = 0, touchdown = 0;  // averages; fuel (t) and touchdown (m/s) over the catches
    float caught() const { return attempts ? (float)ended[CAUGHT] / attempts : 0.0f; }
};

// by_hand: taking over from a person, see StartBank.
inline Exam examine(Ppo& ppo, int level, int attempts, unsigned seed, bool by_hand = false) {
    SimConfig c = craft_config();
    craft_level(c, level);
    c.autopilot = 3;
    BatchSim sim(attempts, c);
#ifdef SHIP_AGENT
    // From where the guidance hands over, whether or not it would have made it from there.
    const bool from_bank = true;
#else
    const bool from_bank = by_hand;
#endif
    static StartBank tops[LEVEL_COUNT][2];
    StartBank& top = tops[level][by_hand];
    if (from_bank && !top.view.flights) top.fill(c, {level}, 2048, 4242, by_hand ? 1.0f : 0.0f);
    if (from_bank) sim.start_from(top, seed);
    else sim.reset(seed);
    for (int k = 0; k * c.action_repeat * c.dt <= c.max_time; ++k) {
        sim.observe();
        ppo.act(sim);
        sim.step(c.action_repeat);
    }
    Exam x;
    const Craft craft(c);
    x.attempts = attempts;
    for (const EnvState& e : sim.read_all()) {
        x.ended[e.outcome]++;
        x.score += craft.score(e) / attempts;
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
