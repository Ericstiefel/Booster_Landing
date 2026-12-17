// The ship's way home. It falls broadside, steers by folding its flaps, flips upright on
// three engines and comes down between the arms of Pad 1's tower. Hand-written guidance flies
// it from the edge of space; for the last part a trained agent can take over.
// Flies in the flat world of the launch site, as the booster does.
#pragma once
#include "sim/descent.h"
#include <functional>
#include <vector>

enum HomePhase : int { HP_ENTRY, HP_BELLY, HP_FLIP, HP_BURN, HP_DOWN, HP_HANG, HP_LOST };
const char* home_phase_name(int p);

// What lands a vehicle; empty for the hand-written pilot or guidance.
using Lander = std::function<Action(const Obs&)>;

// ---- The ship's flight computer, shared by the guidance and a person's hands (ship_player.h).

// What it should be doing right now.
struct ShipAim {
    Quat to;                // the attitude to turn to,
    float rate = 6 * kDeg, quick = 0.9f, strong = 0.15f;  // and how briskly, see turn_to()
    int use = 0;            // engines
    float level = 0;        // their throttle
    bool gliding = true;    // steering with the flaps
    float pitch_first = 1;  // how much more keeping the nose up counts than heading and roll, when the flaps cannot do it all
    float since = 0;        // s since the engines were first called for: they light one after the other
};
struct EngineCount { int want = 3; float since_change = 0; };
// Attitude broadside to the air stream `v`, nose to the east; see home.cpp.
Quat broadside(const SiteConfig& site, V3 v, float a, float b, float bank);
void push_ship(const Descent& d, const EnvState& e, const ShipFeel& felt, V3 need, bool flipping, float quick, float strong, EngineCount& n, ShipAim& aim);
ShipSticks work_ship(const Descent& d, const EnvState& e, const ShipFeel& felt, const ShipAim& aim);

struct HomeFrame {
    float clock;            // s on the recording's clock
    EnvState e;             // base of the ship and how it moves, the weather, Pad 1's arms; see descent.h
    float flap[4];          // rad back from spread flat; 0, 1 the aft pair at +y and -y, 2, 3 the forward pair
    float q, mach, thrust;
    float glow;             // 0..1, how hard the air ahead of it burns
    int phase;              // HomePhase
    bool agent;             // the trained agent is flying
};

// Frames from the edge of space until it hangs from the arms, or is lost. `clock` is when the
// first one is; the catch is meant to come at c.home.caught_at on the mission's own clock.
// `agent` flies it from c.home.agent_from down; empty for the guidance all the way.
std::vector<HomeFrame> fly_home(const LaunchConfig& c, unsigned seed, float clock, const Lander& agent = nullptr);
HomeFrame blend(const HomeFrame& a, const HomeFrame& b, float f);
