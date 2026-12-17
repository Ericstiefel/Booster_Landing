// Flying the ship by hand, with the same stick as the booster (player.h): the arrows say which
// way to go, W and S how hard to burn. The ship's own flight computer works the flaps, engines
// and thrusters. First it falls on its belly, then it flips upright on its engines, once.
#pragma once
#include "sim/home.h"
#include "sim/player.h"

// What the computer remembers.
struct ShipHands {
    int phase = HP_BELLY;
    float lit = -1, clock = 0;       // s; when the flip began
    EngineCount engines;
    bool coming = false;             // down between the arms
    V3 sum = v3(0, 0, 0);            // push that holds it against what keeps shoving it aside
};

constexpr float kShipWait = 46;      // m above the rails, lining up: the tail is clear of the arms
constexpr float kShipLean = 14 * kDeg; // off level on its belly; much farther and the nose will not come back up
constexpr float kShipGlide = 25;     // m/s, the fastest the arrows take it along on its belly
constexpr float kFlipCarry = 320;    // m east, about how far the flip throws it
constexpr float kShipCruise = 80;    // m/s
constexpr float kShipProp = 40000;   // kg: a person takes longer than the agent

// How it hangs over the arms of Pad 1.
struct ShipApproach {
    V3 off;             // from the catch point to the hull, where it passes between the arms
    float height, err;  // fittings above the rails; sideways distance
    float wait;         // height to wait at
    float flip;         // m left to fall before it has to flip
    bool locked, lined; // centring itself; free to come down
};
// coming: it was lined up and has started down.
ShipApproach read_ship(const Descent& d, const EnvState& e, bool coming);

// Allowances for a person. The level is c.sim's.
void set_ship_player(LaunchConfig& c);
// On its belly a few kilometres up, somewhere near the tower. id and seed pick the weather too.
EnvState ship_start(const LaunchConfig& c, int id, unsigned seed);
// The memory of a computer that takes over in the middle of things, as from the agent.
ShipHands ship_hands(const Descent& d, const EnvState& e);
// in.burn asks for the flip; with in.assist the computer flips by itself when it has to.
ShipSticks fly_ship(const Descent& d, const EnvState& e, const ShipFeel& felt, const Stick& in, ShipHands& g);
// Where over the ground it would come to a stop with the arrows let go, flip included.
V3 ship_stop(const Descent& d, EnvState e, ShipFeel feel, ShipHands g, Stick in);
// What the agent sees when it takes over: as if `since` steps ago it had got the ship the usual
// way, with no more propellant than it knows.
Obs observe_ship_for(const Descent& d, EnvState e, int since);
