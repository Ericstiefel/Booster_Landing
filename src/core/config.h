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

// Starship, the upper stage: the 52 m version (Block 2) that flew on this booster and
// carried the Starlink simulators. Origin is the centre of its base, +z toward the nose,
// heat shield on the +x side, flaps at +y and -y.
struct ShipConfig {
    float length        = 52.1f;      // [R] m
    float nose_length   = 14.1f;      // [A] the wall is straight below this
    float dry_mass      = 100000.0f;  // [A] kg; Musk gave about 100 t in 2021, Wikipedia has 85 t, poorly sourced
    float payload       = 16000.0f;   // [R] kg, the eight Starlink simulators of Flights 10 and 11
    float payload_z     = 35.0f;      // [A]
    float lox           = 1170000.0f; // [R] kg
    float ch4           = 330000.0f;  // [R] kg
    float lox_z         = 4.0f;       // [A] bottom of the oxygen, the lower tank
    float ch4_z         = 19.8f;      // [A] bottom of the methane
    float dry_cg_z      = 21.0f;      // [A] engines and aft flaps pull it below the middle
    float gyration_t    = 15.0f;      // [A] transverse radius of gyration, thin cylinder
    float gyration_z    = 4.2f;       // [A]

    // Flaps, hinged on the wall. Folded back for launch, away from the heat shield.
    float aft_flap_area = 37.0f;      // [A] m^2 each
    float fwd_flap_area = 16.0f;      // [A]
    float aft_flap_z    = 8.0f;       // [A] height of the middle of the flap
    float fwd_flap_z    = 42.5f;      // [A]
    float fwd_flap_back = 20.0f * kDeg;  // [R] that pair is 140 degrees apart, not 180
    float flap_reach    = 8.7f;       // [A] from the axis to the tip
    float flap_fold     = 35.0f * kDeg;  // [A] at launch
    float flap_cn       = 2.0f;       // [A] side force slope per rad, low aspect ratio
};
// Which way a flap sticks out: 0 and 1 are the aft pair at +y and -y, 2 and 3 the forward pair.
HD V3 flap_span(const ShipConfig& s, int i, float fold) {
    float a = fold + (i < 2 ? 0.0f : s.fwd_flap_back);
    return v3(-sinf(a), i & 1 ? -cosf(a) : cosf(a), 0);
}

// The booster with the ship on top, from the pad to the end of the booster's burn.
// Times marked [R] are from the published timelines of Flights 5, 10 and 11.
struct StackConfig {
    float ring_length   = 2.0f;       // [R] hot-staging ring: the booster is 71 m with it, 69 m without
    float ring_mass     = 9000.0f;    // [A] kg
    float prop          = 3400000.0f; // [R] kg, full booster tanks
    float lox_share     = 2650.0f / 3400.0f;  // [R]
    float lox_density   = 1205.0f;    // [A] kg/m^3, chilled below its boiling point
    float ch4_density   = 435.0f;     // [A]
    float tank_radius   = 4.48f;      // [A]
    float lox_z         = 3.5f;       // [A] bottom of the oxygen, the lower tank
    float ch4_z         = 38.7f;      // [A] bottom of the methane
    float max_q_alpha   = 4400.0f;    // [A] Pa: air pressure times angle to the air (rad) that snaps it,
                                      // about 250 kPa deg
    float countdown     = 10.0f;      // s before T-0 at which an attempt starts
    float ignition      = -3.0f;      // [R] s from T-0, first engines
    float release       = 2.0f;       // [R] the clamps let go
    int   min_engines   = 30;         // [A] fewer than this at release and the launch is called off
    float burn_time     = 160.0f;     // s, about how long an engine runs: a failing one stops somewhere in this
    float max_time      = 200.0f;     // an attempt that has not got to staging by then has failed
};

// What the ascent guidance aims for, set so that the flight passes the published times:
// highest air pressure at T+62 s and main engine cutoff at T+155 to 157 s [R].
struct AscentConfig {
    float heading       = 7.0f * kDeg;   // [A] south of east, out between Florida and Cuba
    float clear         = 170.0f;     // m, height of the base at which it may start to lean: past the tower
    float pitch_top     = 66000.0f;   // [A] m, about where the booster lets go; Flight 5 is given as 69 km
    float pitch_end     = 58.0f * kDeg;  // [A] lean from vertical by then
    float pitch_shape   = 0.65f;      // [A] below 1 leans early
    float cruise        = 0.92f;      // [A] engine level once off the clamps, 1 = full
    float q_limit       = 27000.0f;   // [A] Pa, throttles down to stay under this
    float load_limit    = 2.3f;       // [A] g, same
    float path_gain     = 1.0f;       // [A] how hard it steers back onto the planned path
    float q_alpha       = 1800.0f;    // [A] Pa rad it allows itself while steering
    float reserve       = 325000.0f;  // [A] kg kept for flying back: about 1750 m/s of boostback,
                                      // then the 75 t the landing starts with
};

// Splitting the two in flight, and the booster's way back to where its landing begins.
// DLR: the telemetry of Flights 2 to 4 in Herberhold et al., CEAS Space Journal 2025.
struct ReturnConfig {
    float ship_start   = 2.2f;       // [R] s from main engine cutoff until the ship lights its six: 2 to 5 on Flights 5 to 11
    float let_go       = 0.75f;      // [A] the two let go once the ship's engines are up to this share of their thrust
    float idle         = 0.40f;      // [A] level of the centre three meanwhile, or the ship could not pull away
    float blast        = 0.22f;      // [A] share of the ship's thrust that lands on the booster's nose as they part
    float blast_reach  = 14.0f;      // [A] m over which that fades
    float turn_after   = 1.2f;       // [A] s from letting go until the booster may turn over
    float turn_rate    = 13.0f * kDeg;  // [R] rad/s; DLR: 150 degrees in 15 s
    float relight      = 4.5f;       // [R] s from letting go until the ring of ten may light again
    float burn_level   = 0.52f;      // [A] engine level on the way back, so that it takes about the 55 s of real flights [R]
    float dip          = 5.0f * kDeg;   // [A] how far below level it points its nose, so that it peaks near 110 km [R: DLR]
    float relight_angle = 60.0f * kDeg; // [A] how near to that attitude the ring may light; [R] during the turn
    float ring_drop    = 2.0f;       // [R] s after that burn: the hot-staging ring is thrown off
    float gas_torque   = 3.0e6f;     // [A] N m, cold gas thrusters that turn it where there is no air
    float offshore     = 250.0f;     // [A] m farther out to sea than the landing's entry point, its aim without corrections
    float lean_max     = 12.0f * kDeg;  // [A] off the air stream while gliding
    float side_load    = 11000.0f;   // [A] Pa of air pressure across the body while gliding
    float tower_cools  = 40.0f;      // [A] s; the pad's water keeps running over the hot tower after liftoff
    float handover     = 16500.0f;   // m, height of its base where the landing's own pilot or agent takes over
};

// The ship's flight to orbit and its cargo.
struct OrbitConfig {
    float thrust_sl    = 2.394e6f;   // [R] N in vacuum, each of the three centre engines
    float isp_sl       = 347.0f;     // [R] s in vacuum
    float thrust_vac   = 2.530e6f;   // [R] N, each of the three with wide nozzles: 258 tf
    float isp_vac      = 369.0f;     // [R] s; DLR calculates 366 to 369, SpaceX has said 380
    float level        = 0.88f;      // [A] throttle: DLR has it at 4.5 m/s^2 at first
    float start_time   = 1.3f;       // [A] s to full thrust
    float gimbal_max   = 15.0f * kDeg;  // [R] the centre three only
    float gimbal_rate  = 12.0f * kDeg;  // [A] rad/s
    float load_limit   = 35.0f;      // [R] m/s^2, DLR
    float alone        = 10.0f;      // [R] s, the centre three burn on alone at the end; DLR: 10 to 30
    float altitude     = 150000.0f;  // [R] m when the engines stop
    float apogee       = 275000.0f;  // [R] m, as on Flight 14, the first to reach orbit
    float gas_torque   = 6.0e5f;     // [A] N m, cold gas thrusters
    float turn_rate    = 1.5f * kDeg;   // [A] rad/s
    float roll         = 32.0f * kDeg;  // [A] how far the cargo side rolls from straight up, to the sun

    // Cargo: the dispenser pushes the lowest of the stack out of a slot in the bare side,
    // then the rest move down one [R].
    float door_opens   = 1092.0f;    // [A] s from T-0
    float door_time    = 12.0f;      // [A] s
    float first        = 1107.0f;    // [R] s from T-0: Flight 10 began at 18:27
    float every        = 55.0f;      // [R] s; eight in about 7 minutes
    float push_time    = 11.0f;      // [A] s from the stack to clear of the slot
    float push_speed   = 0.75f;      // [A] m/s as it leaves
    float linger       = 8.0f;       // s to keep watching after the last one
    float slot_z       = 35.2f;      // [A] m above the ship's base
    float slot_half    = 0.80f;      // [A] rad, half its width seen from the axis: 6.5 m across
    float slot_height  = 0.84f;      // [A] m
    V3    sat          = {3.1f, 6.1f, 0.34f};  // [A] m, folded: along the push, across it, thick
    float sat_mass     = 2000.0f;    // [R] kg
};
// The ship's way home: falling broadside through the air on its four flaps, then flipping
// upright to be caught by the tower of Pad 1. Times: Flight 15, the first ship
// to be caught, https://en.wikipedia.org/wiki/Starship_flight_15
struct HomeConfig {
    float caught_at    = 81148.0f;   // [R] s from T-0 until the catch, about: 22 h 32 min 28 s
    // Where the recording picks it up again, over Mexico and most of the way down.
    float start_z      = 60000.0f;   // [A] m
    float start_speed  = 3600.0f;    // [A] m/s
    float start_dive   = 1.0f * kDeg;   // [A]
    float prop         = 30000.0f;   // [A] kg in the small tanks kept for landing
    float dregs        = 18000.0f;   // [A] kg left at the bottom of the main tanks
    float header_lox_z = 46.0f;      // [A] m, in the nose
    float header_ch4_z = 19.0f;      // [A]
    // Air. Across the body a round hull this big sheds the flow late, so it drags little.
    float body_cd      = 0.52f;      // [A] slower than sound: gives the 98 m/s seen 1 km up on Flight 5 [R]
    float body_cd_fast = 1.25f;      // [A] faster than sound
    float flap_cd      = 1.15f;      // [A] across a flap
    float flap_rate    = 25.0f * kDeg;  // [A] rad/s
    float spread       = 25.0f * kDeg;  // [A] usual fold while falling; much more and rolling over pushes it the wrong way
    float flap_min     = 0.0f, flap_max = 80.0f * kDeg;  // [A] 0 = spread flat, 90 = folded right back
    float trim         = 18.0f * kDeg;  // [A] nose-up attitude while fast: about 70 degrees to the air stream
    float lean_max     = 26.0f * kDeg;  // [A]
    float side_share   = 0.30f;      // share of the air's push that rolling over turns sideways
    float gas_torque   = 6.0e5f;     // [A] N m
    // Flip and landing burn on the three centre engines.
    float min_throttle = 0.40f;      // [A]
    float nozzle_area  = 1.33f;      // [R] m^2
    float gimbal_rate  = 45.0f * kDeg;  // [A] rad/s
    float flip_rate    = 38.0f * kDeg;  // [A] rad/s
    float brake        = 17.0f;      // [A] m/s^2, sets how late it lights: 12 s before the catch on Flight 15 [R]
    float flip_from    = -70.0f;      // [A] m east of the catch where it starts to flip in still air,
    float flip_drift   = -36.0f;     // [A] m/s, and how fast it moves east then: the flip pushes it toward its nose
    float gather       = 46.0f;      // [A] m above the rails where it should be lined up
    // Catching.
    float pin_z        = 37.3f;      // [A] m; right under the forward flaps [R]
    float pin_r        = 5.7f;       // [A]
    float arm_trigger  = 17.0f;      // m above the rails, when the aft flaps are past the arms
    float hang         = 14.0f;      // s to keep watching after the catch
    float max_touchdown = 3.5f;      // [A] m/s; harder breaks the fittings or the rails
    // The trained agent.
    float agent_from   = 10000.0f;   // m, where it takes over from the guidance
    float agent_time   = 180.0f;     // s it has from there
    float belly_above  = 1000.0f;    // m; higher up it loses points for falling any way but belly first
    float fuel_budget  = 16000.0f;   // kg, about what the guidance needs
    float max_spin     = 45.0f * kDeg;  // rad/s; flipping takes 38 degrees a second
    float steady_below = 110.0f;     // m above the rails; from here down, coming in rolled away from the
    float unsteady     = 2.0f;       // arms costs points, up to this many, and turning or leaning half of it
};
constexpr int kShipEngines = 6;      // 0-2 in the centre, 3-5 the wide ones between them
constexpr int kSats = 8;             // [R] as on Flights 10 and 11

// Where things stand at Starbase, measured off the outlines of the towers, arms and flame
// trenches in OpenStreetMap (November 2026). The rocket lifts off from Pad 2 and its booster
// comes back there, as on Flight 15; the ship goes to the tower of Pad 1. (On Flight 15 the
// ship came back to Pad 2 as well, a day later, when the booster would have been long gone.)
// The simulation's origin is Pad 2's tower and its x axis the way that tower faces, so that a
// landing is the same for the agent as the one it was trained on. Map: x east, y north.
struct SiteConfig {
    float turn   = 32.7f * kDeg;             // [R] both towers face this far south of east
    V3 pad1      = {333.7f, -101.8f, 0};     // [R] m on the map from Pad 2's tower to Pad 1's: 349 m
    V3 mount2    = {2.3f, -30.9f, 0};        // [R] from Pad 2's tower to its launch mount
    V3 mount1    = {31.9f, 0.0f, 0};         // [R] and at Pad 1
    HD V3 east() const { return v3(cosf(turn), sinf(turn), 0); }
    HD V3 north() const { return v3(-sinf(turn), cosf(turn), 0); }
    HD V3 from_map(V3 p) const { return east() * p.x + north() * p.y + v3(0, 0, p.z); }
    HD V3 to_map(V3 p) const { return v3(dot(p, east()), dot(p, north()), p.z); }
    HD V3 tower1() const { return from_map(pad1); }
};

struct LaunchConfig {
    HD LaunchConfig() {
        const V3 m = site.from_map(site.mount2);
        sim.world.mount_x = m.x;
        sim.world.mount_y = m.y;
    }
    SiteConfig site;
    SimConfig sim;      // world, booster, wind and heat, as for a landing
    ShipConfig ship;
    StackConfig stack;
    AscentConfig ascent;
    ReturnConfig back;
    OrbitConfig orbit;
    HomeConfig home;
    int sabotage = 0;   // for fun: 1 = the booster's engines die on its landing burn, 2 = the ship's
    HD float ship_z() const { return sim.world.booster_length + stack.ring_length; }  // its base above the booster's
    HD float length() const { return ship_z() + ship.length; }
};
