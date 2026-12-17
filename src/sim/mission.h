// The whole flight: launch, the two parting, the booster's way back to the tower, and the
// ship's flight to orbit, where it hands out its satellites.
//
// The booster stays in the flat world of the landing. The ship goes a quarter of the way
// round, so it flies in three dimensions about the Earth's centre, in axes that turn with
// the Earth and match the launch site's: x east, y north, z up, as seen from the site.
#pragma once
#include "sim/agent.h"
#include "sim/home.h"
#include "sim/launch.h"
#include <functional>



struct V3d { double x, y, z; };
inline V3d operator+(V3d a, V3d b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3d operator-(V3d a, V3d b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3d operator*(V3d a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double dot(V3d a, V3d b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3d cross(V3d a, V3d b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double length(V3d a) { return std::sqrt(dot(a, a)); }
inline V3d wide(V3 a) { return {a.x, a.y, a.z}; }
inline V3 narrow(V3d a) { return v3((float)a.x, (float)a.y, (float)a.z); }

// Attitude with the nose along z and body +x as near `x` as it can be.
Quat facing(V3 z, V3 x);
// Torque that turns a body to the attitude `to`, no faster than `rate` or than it can stop
// with `strong` (rad/s^2) to brake with. Body frame.
V3 turn_to(const MassProps& m, Quat q, V3 w, Quat to, float rate, float strong, float quick);
// The level ground under a point: turns its own east, north and up into the site's axes.
Quat place_under(V3d r);
// A point about the Earth's centre as the flat world has it: distance along the ground, height.
V3 flat_of(V3d r);

enum ShipPhase : int { SP_RIDING, SP_STARTING, SP_BURN, SP_CENTRE, SP_COAST, SP_DEPLOY, SP_DONE };
const char* ship_phase_name(int p);
enum ReturnPhase : int { RP_PARTING, RP_TURN, RP_BOOSTBACK, RP_COAST, RP_GLIDE, RP_LANDING, RP_DONE };
const char* return_phase_name(int p);

struct ShipFrame {
    float clock;              // s from T-0
    V3d r, v;                 // base of the ship; velocity over the turning ground
    Quat q;                   // body -> site axes
    V3 omega;                 // body frame, rad/s
    float level[kShipEngines];
    float gimbal[2];
    float prop;               // kg
    float thrust, load;       // N, g
    float door;               // 0 shut, 1 open
    float feed;               // how many satellites the stack has moved down, with the move under way
    V3 sat[kSats];            // middle of each, seen from the ship's base, site axes
    Quat sat_q[kSats];        // body -> site axes
    int sats_out;             // clear of the ship
    int phase;                // ShipPhase
    float perigee, apogee;    // m above the ground, of the orbit it is on
};

struct BoosterFrame {
    float clock;
    EnvState e;
    float q, mach;
    int phase;                // ReturnPhase
    int ring;                 // 1 = the hot-staging ring is still on, 2 = thrown off and falling, 0 = gone
    V3 ring_pos;              // where it would have the booster's base
    Quat ring_q;
};

struct FlightEvent { float clock; const char* name; };
struct Blast { float clock; V3 at; float size; };  // something hit something; size 1 = a booster landing
struct Cut { float from, to; const char* title; };  // nothing to see in between; and what comes next

constexpr float kAftermath = 14.0f;  // s to keep watching after a crash

struct MissionRecording {
    LaunchRecording up;       // until they part; its last frames have the ship's engines starting
    std::vector<BoosterFrame> back;
    std::vector<ShipFrame> ship;  // from just before its engines start
    std::vector<HomeFrame> home;  // from the edge of space to Pad 1's tower; on from the last of `ship`
    std::vector<FlightEvent> events;
    std::vector<Blast> blasts;
    std::vector<Cut> cuts;        // in order
    float skipped = 0;            // between the two: what to add to the clock for s from T-0
    bool parted = false;
    float part = 0;           // when, s from T-0
    int landing = RUNNING;    // how the booster ended, an Outcome
    int ship_landing = RUNNING;  // and the ship
    bool agent = false;       // the trained agent landed it, not the hand-written pilot

    float begin() const { return up.begin(); }
    float end() const;
    float landed() const { return back.empty() ? end() : back.back().clock; }
    float watched() const { return landed() + (landing == CAUGHT ? 7.0f : kAftermath - 1); }  // enough seen of the booster
    bool is_home(float clock) const { return !home.empty() && clock >= home.front().clock; }
    float shown(float clock) const { return is_home(clock) ? clock + skipped : clock; }  // s from T-0
    float unshown(float clock) const { return !home.empty() && is_home(clock - skipped) ? clock - skipped : clock; }
    float past_cut(float clock, bool backward = false) const;  // the same, or the end of the cut it is in
    BoosterFrame booster_at(float clock) const;  // clamped to the recorded range
    ShipFrame ship_at(float clock) const;
    HomeFrame home_at(float clock) const;
};

// What lands the booster, and what lands the ship.
MissionRecording fly_mission(const LaunchConfig& cfg, int id, unsigned seed, const Lander& lander, const Lander& ship = nullptr);
std::vector<MissionRecording> fly_missions(const LaunchConfig& cfg, int count, unsigned seed, const Lander& lander, const Lander& ship = nullptr);  // on every core

// Ship alone, for the simulation and the tests.
MassProps ship_mass(const LaunchConfig& c, float prop, int sats);
void orbit_of(V3d r, V3d v, float& perigee, float& apogee);
// Where satellite i sits or moves inside the ship, s seconds after its turn began, and
// whether it is still on the dispenser. Body frame.
V3 sat_in_bay(const OrbitConfig& o, int i, float feed, float pushed);
