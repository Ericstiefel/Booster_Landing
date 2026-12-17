// Per-environment state. Every member must be 4 bytes wide: the batch stores
// this struct as structure-of-arrays, one 32-bit word per column.
#pragma once
#include "core/config.h"

enum Outcome : int {
    RUNNING = 0,
    CAUGHT,
    CRASH_GROUND,
    CRASH_TOWER,
    CRASH_MOUNT,
    CRASH_ARMS,
    BURNED_TOWER,
    TIMEOUT,
    OUTCOME_COUNT
};
inline bool is_crash(int o) { return o >= CRASH_GROUND && o <= CRASH_ARMS; }
inline const char* outcome_name(int o) {
    static const char* n[] = {"RUNNING", "CAUGHT", "CRASH: GROUND", "CRASH: TOWER",
                              "CRASH: MOUNT", "CRASH: ARMS", "BURNED TOWER", "TIMEOUT"};
    return (o >= 0 && o < OUTCOME_COUNT) ? n[o] : "?";
}

// Bits of EnvState::cond, one per catch requirement.
enum CatchCond : int {
    COND_PINS  = 1,   // each pin is over its own arm's rail
    COND_HEIGHT = 2,  // both pins are level with the rails
    COND_SPEED = 4,
    COND_TILT  = 8,
    COND_RATE  = 16,
    COND_ALL   = 31
};

// The engines that can light for a landing: 0-2 are the centre, 3-12 the middle
// ring. Each ring starts at body +x and runs counter-clockwise seen from above.
constexpr int kEngines = 13;
constexpr int kOuterEngines = 20;  // drawn, but never lit

// Put before a loop over engines: unrolled, the GPU can keep them in registers.
#ifdef __CUDACC__
#define UNROLL _Pragma("unroll")
#else
#define UNROLL
#endif

// What an agent controls, each in [-1, 1].
enum ActionId : int {
    ACT_ENGINE0,   // one per engine: <= 0 off, 0..1 = 40..100 % throttle
    ACT_GIMBAL_X = ACT_ENGINE0 + kEngines,  // push the tail toward body +x / +y
    ACT_GIMBAL_Y,
    ACT_GIMBAL_ROLL,  // swirl the engines to roll about the long axis
    ACT_FIN0, ACT_FIN1, ACT_FIN2, ACT_FIN3,
    ACT_COUNT
};
struct Action { float u[ACT_COUNT]; };

constexpr int kTowerBands = 4;
constexpr int kHeatZones = 2 + kTowerBands;  // north arm, south arm, tower from the bottom up

// Continuous vehicle and weather state; floats only, so playback can blend it.
struct FlightState {
    float prop;         // propellant left, kg
    float level[kEngines];  // burn level of each engine, 0..1
    float rest[kEngines];   // s until an engine that was shut down can light again
    float life[kEngines];   // s of burning left before it fails; huge if it will not. Hidden from the agent
    float gimbal[3];    // x, y, roll; rad
    float fin[4];       // rad; 0, 1 beside the +y pin, 2, 3 beside the -y pin; + pushes the fin counter-clockwise seen from above
    float wind[2];      // sustained wind at the reference height, m/s
    float aloft[2];     // wind at 10 km
    V3 gust;            // turbulence on top of the sustained wind
    float temp[kHeatZones];  // deg C
    float peak[2];      // hottest the arms and the tower have been, deg C
    float load;         // felt acceleration, g
    float impact;       // hardest pin touchdown so far, m/s
    float bend;         // air pushing sideways on the body, Pa
    // Running totals of rough handling, for the reward. They never go down.
    float strain;       // seconds over the load limits, weighted by how far over
    float spun;         // same, over the spin limit
    float wear;         // full strokes made by the throttles, gimbal and fins
    float astray;       // seconds spent low down outside the open side, weighted by how far
};

struct EnvState {
    V3 pos;             // centre of the booster's base
    V3 vel;             // velocity of that point
    Quat q;             // body -> world
    V3 omega;           // world frame
    float arm_angle;    // 0 = closed (parallel), same for both arms
    float carriage_z;   // current height of the rail surface
    int hold_steps;     // consecutive steps with every condition met
    int step;
    int outcome;        // Outcome
    int cond;           // CatchCond bits from the latest step
    int pins_above;     // bit i: pin i was over a rail and not below it
    int scenario;       // scripted flight, or the attempt number
    FlightState f;
    int phase;          // reference pilot only
    int failed;         // bit i: engine i is dead
    int starts;         // engine starts so far
    int relights;       // of those, engines that had already been lit once
    int lit;            // bit i: engine i has been lit
    int touched;        // bit i: pin i has landed on a rail
    unsigned seed;
    float earned;       // rewards so far in this attempt
    // Rules of this attempt's level, kept here so that levels can be mixed in one batch.
    float ceiling;      // ApproachConfig::ceiling
    float time_limit;   // s
};
