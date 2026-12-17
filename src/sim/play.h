// One attempt of the game: the booster or the ship, flown by a person, by the trained agent, or
// by both in turn. No graphics; app/game.cpp draws it.
#pragma once
#include "learn/policy.h"
#include "sim/ship_player.h"
#include <memory>

struct Attempt {
    bool ship = false;
    LaunchConfig lc;            // the site and both vehicles
    SimConfig cfg;              // the booster's, with the allowances for a person
    SimConfig usual;            // and as its agent knows it
    std::shared_ptr<const Descent> d;  // the ship's
    EnvState e = {};
    Stick stick;                // what the person is doing
    const Checkpoint* brain = nullptr;  // who takes over; none: nobody can
    bool agent = false;         // is it flying?
    int agent_steps = 0;        // how long it has flown altogether
    ShipFeel feel = {};
    ShipHands hands;

    void start(bool ship, int level, int id, unsigned seed, const Checkpoint* brain);
    void step();                // 0.01 s
    void give(bool to_agent);   // at any moment
    bool lost() const { return e.outcome != RUNNING && e.outcome != CAUGHT; }

    // Either vehicle, in the scene's axes.
    const WorldConfig& world() const { return ship ? d->k.world : cfg.world; }
    V3 tower() const { return ship ? d->shift : v3(0, 0, 0); }
    V3 target() const { return tower() + v3(world().catch_x, 0, world().rail_z); }
    V3 pins() const { return e.pos + rotate(e.q, v3(0, 0, world().pin_z)); }
    V3 stop() const;            // where over the ground it ends up with the arrows let go now
    bool lined() const;         // free to come down
    float full() const { return ship ? lc.home.prop : cfg.vehicle.landing_prop; }  // kg at the start
    float gentle() const { return ship ? lc.home.max_touchdown : cfg.contact.max_touchdown; }  // m/s, the hardest it survives

private:
    int since_ = 0;             // steps since the agent took over
    Action act_ = {};
};

// Points for an attempt that was caught. `flown`: how much of it the person flew, 0..1.
struct Points { int caught = 0, soft = 0, fuel = 0, total = 0, stars = 0; float flown = 0; };
Points points(const Attempt& a, int crashes);
