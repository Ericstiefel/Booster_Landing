// World dimensions and catch rules. Everything tunable lives here.
//
// Units: metres, seconds, radians. Frame: x = east (Gulf), y = north, z = up.
// Origin: centre of the catch tower at ground level.
//
// [R] = matches a published figure.  [A] = assumption, no source found yet.
// [P] = measured off photos of the Flight 5 catch, using the 9 m wide booster in
//       them as the ruler; good to a metre or two.
#pragma once
#include "core/math.h"

struct WorldConfig {
    // Catch tower: modelled as a square column for collision.
    float tower_half_width = 6.0f;    // [A]
    float tower_height     = 146.0f;  // [R] reports range from 134 to 146 m

    // Chopstick arms: hinged on a carriage that slides up and down the tower.
    float hinge_x          = 7.0f;    // [A]
    float hinge_y          = 6.0f;    // [A] lateral offset of each hinge
    float arm_length       = 33.0f;   // [P] hinge to tip; the published 36 m includes the root beside the tower
    float arm_half_width   = 1.0f;    // [A] also half the usable rail width
    float arm_depth        = 7.0f;    // [P] reported as 5-10 m tall
    float arm_open_angle   = 25.0f * kDeg;  // [A]
    float arm_rate         = 8.0f * kDeg;   // [A] rad/s
    float carriage_rate    = 1.5f;          // [A] m/s
    float rail_z           = 131.0f;  // [P] height of the rail surface at catch
    float catch_x          = 25.0f;   // [P] where the booster axis should end up
    // Arms close once the booster is this near the catch point.
    float arm_trigger_height  = 40.0f;
    float arm_trigger_lateral = 8.0f;
    float arm_contact_slack   = 0.3f; // overlap tolerated before it is a strike

    // Launch mount, beside the catch axis so it is clear of the descent path.
    float mount_x          = 14.3f;   // [A]
    float mount_y          = -20.5f;  // [A]
    float mount_half_width = 9.5f;    // [A]
    float mount_height     = 20.0f;   // [A]

    // Booster. Pose origin is the centre of the base, +z toward the nose.
    float booster_length   = 69.0f;   // [R] 71 m, less the ring dropped after hot staging
    float booster_radius   = 4.5f;    // [R]
    float pin_z            = 65.0f;   // [P] height of catch pins above the base
    float pin_r            = 5.7f;    // [A] pin contact point, from the axis

};

struct CatchConfig {
    float hold_time      = 0.5f;         // must hold continuously
    float max_height_err = 1.0f;         // pin vs rail surface
    float max_gap        = 0.25f;        // with physics: both pins must have landed, then may bounce this high
    float max_speed      = 1.0f;         // pin speed relative to the carriage
    float max_tilt       = 3.0f * kDeg;
    float max_rate       = 2.0f * kDeg;  // rad/s
};

// Super Heavy on its landing burn (the 33-engine, four-fin version).
struct VehicleConfig {
    // Mass. Dry parts are fixed; landing propellant is a column at the bottom.
    float dry_mass        = 275000.0f;  // [R] kg
    float landing_prop    = 75000.0f;   // [A] kg on board at the fixed start, ~2% of a full load
    float dry_cg_z        = 29.0f;      // [A] engines pull it below the middle (35.5)
    float gyration_t      = 20.8f;      // [A] transverse radius of gyration, thin cylinder
    float gyration_z      = 4.2f;       // [A] axial
    float prop_z          = 4.0f;       // [A] bottom of the propellant column
    float prop_radius     = 2.5f;       // [A]
    float prop_density    = 1000.0f;    // [A] kg/m^3

    // Raptor 2: 3 in the centre and 10 in the middle ring. The outer 20 cannot
    // relight in flight [R], so they are only drawn.
    float thrust_sl       = 2.256e6f;   // [R] N, 230 tf
    float isp_sl          = 327.0f;     // [R] s
    float isp_vac         = 347.0f;     // [R] s
    float min_throttle    = 0.4f;       // [R]
    float start_time      = 1.0f;       // [A] s from off to minimum throttle
    float stop_time       = 0.3f;       // [A] s
    float relight_time    = 3.0f;       // [A] s from shutdown until the same engine can light again
    float throttle_rate   = 1.0f;       // [A] 1/s
    float gimbal_max      = 15.0f * kDeg;  // [R]
    float gimbal_rate     = 20.0f * kDeg;  // [A] rad/s
    float engine_z        = 1.5f;       // [A] gimbal pivot height
    float centre_radius   = 0.95f;      // [A]
    float ring_radius     = 2.45f;      // [A]
    float outer_radius    = 3.85f;      // [A] drawing only

    // Failures: each attempt draws a chance between these two, and each engine then has
    // that chance of shutting off for good at a random moment of its burn.
    float fail_min        = 0.0f, fail_max = 0.0f;
    float fail_centre     = 24.0f;      // s, how long a centre engine normally burns
    float fail_ring       = 7.0f;       // s, same for the middle ring

    // Grid fins, each turning about its own arm on its own motor. They sit in two pairs,
    // 60 degrees apart within a pair with a catch pin midway between them [P: photos of
    // two boosters]; fin_dir in dynamics.h has the bearings.
    float fin_z           = 67.0f;      // [P]
    float fin_r           = 7.9f;       // [A] centre of pressure from the axis
    float fin_area        = 12.0f;      // [R] m^2, roughly 16 x 8 ft
    float fin_cn          = 2.5f;       // [A] side force slope per rad
    float fin_ca          = 1.0f;       // [A] drag coefficient, set so that a fall from 110 km passes
                                        // 2 km at about the speed telemetry has there
    float fin_stall       = 22.0f * kDeg;  // [A]
    float fin_max         = 25.0f * kDeg;  // [A]
    float fin_rate        = 30.0f * kDeg;  // [A] rad/s

    // Flow across the tank. Axial drag against Mach is in dynamics.h.
    float crossflow_cd    = 1.0f;       // [A]
};

struct WindConfig {
    // Each attempt draws a sustained wind of 0..max_mph from any direction. No
    // Starship limit is published; 30 mph is the Falcon 9 rule, at 49 m.
    float max_mph     = 30.0f;   // [R] Falcon 9
    float ref_height  = 49.0f;   // [R] m, 162 ft
    float shear_exp   = 0.14f;   // [A] standard open-terrain power law
    float max_aloft   = 35.0f;   // [A] m/s at 10 km
    float turbulence  = 1.0f;    // scales the gusts; 1 = MIL-F-8785C (Dryden)
};

// Exhaust heating of the tower and arms, as the temperature of a steel plate.
struct HeatConfig {
    float core_flux   = 15e6f;   // [A] W/m^2 inside the plume core
    float core_length = 14.0f;   // [A] nozzle diameters before the plume fades
    float spread      = 0.10f;   // [A] widening per metre
    float nozzle_diam = 1.3f;    // [R] m, one Raptor
    float plate       = 78500.0f;  // [A] J/m^2/K, 20 mm of steel
    float ambient     = 30.0f;   // deg C
    float limit       = 550.0f;  // [A] deg C, steel is down to about half strength
    float cooling     = 60.0f;   // [A] W/m^2/K
};

// Booster resting on, or bumping against, the arms.
struct ContactConfig {
    float pin_k     = 1.35e7f;   // [A] N/m per pin: sags about 10 cm under full weight
    float pin_c     = 1.4e6f;    // [A] N s/m
    float friction  = 0.3f;      // [A]
    float max_touchdown = 3.0f;  // [A] m/s; harder breaks the pins or rails
    float bumper_k  = 1.0e7f;    // [A] N/m, arm pads against the tank
    float bumper_c  = 1.0e6f;    // [A] N s/m
};

// Fixed start, a few seconds before the landing burn. Webcast telemetry has the
// booster lighting its engines below 2 km at about 347 m/s [R], still slowing at
// 1 g. With no burn it comes down about 120 m east of the catch point, so a
// failed booster misses the tower and the agent has to divert on purpose.
struct SpawnConfig {
    V3 pos = {367.0f, 0.0f, 2500.0f};   // [A] base of the booster
    V3 vel = {-35.0f, 0.0f, -370.0f};   // [A] sideways part; the fall speed fits [R]

    // Random starts, when area > 0: anywhere over a disc around the catch point, up to
    // `extra_height` above pos.z and falling faster the higher it is. The booster is
    // heading for a point up to `miss` away from the catch point, as if steered from afar.
    float area = 0.0f;          // m, radius
    float extra_height = 0.0f;  // m
    float miss = 0.0f;          // m

    // Far starts, when `closest` > 0: between `closest` and `area` metres out instead, and
    // heading for the entry point rather than the arms. The fall speed then grows with
    // height by `per_metre`, as it does on the way down through thin air.
    float closest = 0.0f;       // m
    float per_metre = 0.0f;     // m/s per m
};

// The way in. Only the Gulf side is open: the tower and the arms' hinges are on the other.
// A far start first swings round to the entry point high above, then comes in from there.
struct ApproachConfig {
    float ceiling = 0.0f;          // m above the rails; below this, stay on the open side. 0 = no such rule
    V3 entry = {367.0f, 0.0f, 2500.0f};      // base of the booster; the normal level's start
    V3 entry_vel = {-35.0f, 0.0f, -370.0f};
    float apex = 12.0f;            // m from the catch point toward the tower, where the open side begins;
                                   // it widens from there, 45 degrees to each side
};

// Points for a learning agent; agent.h shows how they combine.
struct RewardConfig {
    float caught    = 10.0f;
    float soft      = 2.0f;    // extra for a gentle touchdown
    float lost      = 5.0f;    // any crash, burned tower or timeout
    float wreck     = 1.0f;    // on top of that, for taking the tower, arms or mount along
    float approach  = 3.0f;    // getting nearer, felt from far away
    float arrive    = 2.0f;    // getting nearer, felt over the last metres
    float far_scale = 300.0f, near_scale = 15.0f;  // m
    float too_fast  = 4.0f;    // too fast to stop before the catch point
    float brake     = 40.0f;   // m/s^2, deceleration that rule assumes
    float settle    = 1.0f;    // still moving once close
    float upright   = 1.5f;    // leaning once close
    float roll      = 1.0f;    // pins not lined up with the arms once close

    // Penalties for how it was flown. These build up and are never paid back.
    float heat      = 3.0f;    // steel brought to its limit; the arms and the tower each count
    float fuel      = 1.0f;    // all of the landing propellant, at an even rate
    float waste     = 2.0f;    // on top of that, for what is burned past the budget
    float fuel_budget = 60000.0f;  // kg, about what the reference pilot needs
    float start     = 0.02f;   // each engine start
    float relight   = 0.10f;   // extra for lighting the same engine again
    float strain    = 0.5f;    // each second at twice the g or side load limit
    float spin      = 0.3f;    // each second at twice the spin limit
    float wrong_side = 1.0f;   // each second low down and well outside the open side
    float wear      = 0.03f;   // each full stroke of the throttles, gimbal or fins: no twitching
    float max_load  = 7.0f;    // [A] g
    float max_bend  = 15000.0f;     // [A] Pa of air pressure across the body
    float max_spin  = 10.0f * kDeg;  // [A] rad/s
};

struct SimConfig {
    WorldConfig world;
    CatchConfig rule;
    VehicleConfig vehicle;
    WindConfig wind;
    HeatConfig heat;
    ContactConfig contact;
    SpawnConfig spawn;
    ApproachConfig approach;
    RewardConfig reward;
    float dt       = 0.01f;
    float max_time = 60.0f;
    int action_repeat = 5;  // steps per agent decision: 20 decisions a second
    int scripted   = 0;   // 1 = canned motion that exercises the catch rules
    int autopilot  = 1;   // 1 = built-in reference pilot, 0 = external actions, 2 = a person (player.h), 3 = a trained agent
    int level      = 1;   // Level it was set to; only for display
};

// Difficulty presets. Normal is the plain SimConfig: the fixed start of a real landing,
// wind up to the flying limit, engines that never fail.
enum Level : int { LEVEL_EASY, LEVEL_NORMAL, LEVEL_HARD, LEVEL_REALISTIC, LEVEL_COUNT };
inline const char* level_name(int l) {
    static const char* n[] = {"easy", "normal", "hard", "realistic"};
    return l >= 0 && l < LEVEL_COUNT ? n[l] : "?";
}
inline void set_level(SimConfig& c, int level) {
    const SimConfig plain;
    c.level = level;
    c.spawn = plain.spawn;
    c.approach = plain.approach;
    c.max_time = plain.max_time;
    c.wind = plain.wind;
    c.vehicle.fail_min = c.vehicle.fail_max = 0;
    if (level == LEVEL_EASY) {  // low, slow and close in, nearly calm
        c.spawn.pos = {150.0f, 0.0f, 1000.0f};
        c.spawn.vel = {-15.0f, 0.0f, -200.0f};
        c.wind.max_mph = 10.0f;
        c.wind.max_aloft = 10.0f;
    } else if (level == LEVEL_HARD) {  // anywhere, even straight overhead
        c.spawn.area = 1000.0f;
        c.spawn.extra_height = 2500.0f;
        c.spawn.miss = 200.0f;
        c.vehicle.fail_min = 0.03f;
        c.vehicle.fail_max = 0.05f;
    } else if (level == LEVEL_REALISTIC) {
        // Engines off, high and supersonic, still far out on any side. Falling from the
        // 110 km of real flights [R], the simulator peaks at 1200 m/s 26 km up, where
        // telemetry has 1200 to 1240 [R], and passes 15 km at 1045.
        c.spawn.pos = {c.world.catch_x, 0.0f, 15000.0f};
        c.spawn.vel = {0.0f, 0.0f, -1045.0f};
        c.spawn.per_metre = 0.024f;
        c.spawn.extra_height = 3000.0f;
        c.spawn.closest = 1500.0f;
        c.spawn.area = 4000.0f;
        c.spawn.miss = 300.0f;
        c.approach.ceiling = 1000.0f;
        c.vehicle.fail_min = 0.03f;
        c.vehicle.fail_max = 0.05f;
        c.max_time = 90.0f;
    }
}
