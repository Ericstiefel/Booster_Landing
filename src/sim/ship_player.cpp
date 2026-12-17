#include "sim/ship_player.h"
#include <algorithm>

void set_ship_player(LaunchConfig& c) {
    c.home.prop = kShipProp;
    c.home.agent_time = 600;  // the propellant is the limit, not the clock
}

EnvState ship_start(const LaunchConfig& c, int id, unsigned seed) {
    const HomeConfig& h = c.home;
    const Descent d(c);
    EnvState e = {};
    reset_env(c.sim, e, id, hash_u(seed, 77, 5));  // for the weather
    const FlightState weather = e.f;
    const unsigned mix = e.seed;
    e = EnvState();
    e.f = FlightState();
    for (int i = 0; i < 2; ++i) { e.f.wind[i] = weather.wind[i]; e.f.aloft[i] = weather.aloft[i]; }
    for (float& t : e.f.temp) t = c.sim.heat.ambient;
    e.f.prop = h.prop;
    e.scenario = id;
    e.seed = mix;
    e.arm_angle = c.sim.world.arm_open_angle;
    e.carriage_z = c.sim.world.rail_z;
    const VehicleConfig& v = c.sim.vehicle;
    const float chance = v.fail_min + (v.fail_max - v.fail_min) * uniform01(mix, 1, 199);
    for (int i = 0; i < kEngines; ++i) {
        e.f.life[i] = 1e6f;
        if (i < 3 && uniform01(mix, 1, 200 + i) < chance) e.f.life[i] = 25 * uniform01(mix, 1, 220 + i);
    }
    for (int i = 0; i < 4; ++i) e.f.fin[i] = h.spread;
    // Higher and farther off the harder it is, mostly east or west: see fly_ship().
    static const float from[] = {3000, 4000, 5500, 8000}, reach[] = {150, 250, 400, 600};
    const int level = std::min(std::max(c.sim.level, 0), (int)LEVEL_COUNT - 1);
    const float away = reach[level] * (0.5f + 0.5f * uniform01(mix, 2, 1)), side = uniform01(mix, 2, 2) < 0.5f ? -1.0f : 1.0f;
    const V3 at = c.site.from_map(v3(side * away - kFlipCarry, 0.2f * reach[level] * (2 * uniform01(mix, 2, 3) - 1), 0));
    const float z = from[level];
    const V3 wind = mean_wind(c.sim.wind, e.f, z);
    const V3 rel = v3(0, 0, -98 * sqrtf(atmosphere(1000).density / atmosphere(z).density));
    e.q = broadside(c.site, rel, 0, 0, 0);
    e.vel = rel + wind * 0.5f;
    e.pos = d.target() + at + v3(0, 0, z) - v3(0, 0, d.target().z) - rotate(e.q, v3(0, 0, home_mass(c, h.prop).cg));
    hand_over(d, e);
    return e;
}

ShipApproach read_ship(const Descent& d, const EnvState& e, bool coming) {
    const WorldConfig& w = d.k.world;
    const V3 up = rotate(e.q, v3(0, 0, 1)), target = d.target(), arm = up * home_mass(d.c, e.f.prop).cg;
    const V3 cg = e.pos + arm, v = e.vel + cross(e.omega, arm);
    ShipApproach a;
    a.height = e.pos.z + up.z * w.pin_z - target.z;
    const V3 waist = up.z > 0.8f ? e.pos + up * clampf(w.pin_z - a.height, 0.0f, w.pin_z) : cg;
    a.off = v3(waist.x - target.x, waist.y - target.y, 0);
    a.err = length(a.off);
    // Clear of the tower unless over the open side, as with the booster.
    const float blocked = maxf(maxf(fabsf(a.off.y), fabsf(e.pos.y - target.y)) - 3, maxf(-a.off.x, target.x - e.pos.x) - 6);
    a.wait = kShipWait + clampf(6 * blocked, 0.0f, 50.0f);
    const float ease = a.height < 25 ? 1.8f : 1.0f, drift = sqrtf(v.x * v.x + v.y * v.y), fall = maxf(-v.z, 0.0f);
    a.locked = a.err < kCatchRadius - 3 && a.height < kLockHeight && up.z > 0.9f;
    // Once on its way down it takes more to call it off: swaying a little is normal.
    a.lined = up.z > 0.98f && (coming ? a.err < 4 && drift < 3 : a.err < 1.8f * ease && drift < 1.1f * ease) &&
              (e.touched || a.height > lowest_for_arms(w, e.arm_angle));  // or else back up and try again
    a.flip = cg.z - (target.z + a.wait - w.pin_z * 0.5f) - 2.4f * fall - fall * fall / (2 * 0.85f * d.c.home.brake);
    return a;
}

ShipHands ship_hands(const Descent& d, const EnvState& e) {
    ShipHands g;
    const V3 up = rotate(e.q, v3(0, 0, 1));
    const int lit = burning(e);
    if (lit || up.z > 0.5f) {
        g.phase = up.z > cosf(35 * kDeg) ? HP_BURN : HP_FLIP;
        g.lit = -5;  // long ago: no need to light them one by one
        g.engines.want = std::max(lit, 1);
    }
    return g;
}

ShipSticks fly_ship(const Descent& d, const EnvState& e, const ShipFeel& felt, const Stick& in, ShipHands& g) {
    const LaunchConfig& c = d.c;
    const HomeConfig& h = c.home;
    const float dt = d.k.dt, g0 = 9.79f;
    g.clock += dt;
    if (e.touched) g.phase = HP_HANG;
    if (g.phase >= HP_HANG) return ShipSticks{};
    const MassProps m = home_mass(c, e.f.prop);
    const V3 arm = rotate(e.q, v3(0, 0, m.cg)), cg = e.pos + arm, v = e.vel + cross(e.omega, arm), up = rotate(e.q, v3(0, 0, 1));
    const V3 rel = v - mean_wind(c.sim.wind, e.f, cg.z) - e.f.gust;
    const ShipApproach at = read_ship(d, e, g.coming);
    g.coming = at.lined && (g.coming || in.trim < 0) && in.trim <= 0;
    ShipAim aim;
    if (g.phase == HP_BELLY && (in.burn || (in.assist && (at.flip < 0 || in.trim > 0)))) { g.phase = HP_FLIP; g.lit = g.clock; }

    // The speed the arrows ask for, faster the farther away.
    const float ex = -at.off.x, ey = -at.off.y, least = 0.35f * player_pace(at.err);
    V3 pace = v3(in.x * maxf(least, player_pace(fabsf(ex))), in.y * maxf(least, player_pace(fabsf(ey))), 0) * 0.8f;
    if (g.phase == HP_BELLY) {
        // Dipping or lifting the nose slides it along its length, east or west. Rolling a round
        // hull over does next to nothing, so north and south have to wait for the engines.
        const V3 east = c.site.east();
        const float push = in.x * east.x + in.y * east.y, way = fabsf(push) < 0.3f ? 0.0f : push > 0 ? 1.0f : -1.0f;
        const float most = tanf(kShipLean), ask = 0.4f * (kShipGlide * way - dot(v, east)) / g0;
        aim.to = broadside(c.site, rel, clampf(ask, -most, most), 0, 0);
        // Pitch comes first: the flaps can run out of travel putting roll, heading and pitch right at
        // once (after the agent hands it back, say), and a nose that drops is a dive.
        aim.pitch_first = 8;
        return work_ship(d, e, felt, aim);
    }
    if (g.phase == HP_FLIP && up.z > cosf(35 * kDeg)) g.phase = HP_BURN;
    if (g.phase == HP_BURN && at.err < 8 && at.height < kShipWait + 12) g.phase = HP_DOWN;
    const bool flipping = g.phase == HP_FLIP;

    // Sideways: let go and it stops. Near the catch point it centres itself.
    const bool free = in.assist || (in.x == 0 && in.y == 0);
    const float centre = free && at.height < kLockHeight ? clampf((kCatchRadius - at.err) / 6, 0.0f, 1.0f) : 0.0f;
    if (in.assist && at.height < kShipWait + 10) {  // no flying into the arms or the tower
        pace.x = maxf(pace.x, 0.5f * (ex - 4));
        if (ex > -40) pace.y = clampf(pace.y, 0.5f * (ey - 4), 0.5f * (ey + 4));
    }
    const float far = maxf(at.err, 1e-3f), go = minf((far < 5 ? 0.26f : 0.16f + 0.5f / far) * far, 5.0f);
    pace = pace * (1 - centre) + at.off * (-go / far * centre);
    const float lag = 0.5f * felt.thrust / m.mass;  // turning takes time: count on today's push a moment longer
    const bool slow = length(v) < 25;
    const Air air = atmosphere(cg.z);
    const V3 gale = slow ? rotate(e.q, ship_air(c, air, rotate(conj(e.q), rel), rotate(conj(e.q), e.omega), m.cg, e.f.fin).force) * (1 / m.mass) : v3(0, 0, 0);
    if (at.err < 5 && centre > 0.9f && length(v) < 3) g.sum = g.sum + at.off * (-0.010f * dt);
    V3 need = (pace - v3(v.x + lag * up.x, v.y + lag * up.y, 0)) * (centre > 0.5f ? 0.5f : 0.6f) + g.sum - v3(gale.x, gale.y, 0);

    if (in.assist) {
        const float left = at.lined && in.trim < 0 ? at.height : at.height - at.wait;
        float want;  // climb speed
        if (in.trim > 0) want = kClimb * in.trim;
        else if (in.trim < 0) want = at.lined ? -maxf(descent_pace(at.height, 2.0f, 20), 0.9f) : -descent_pace(left, 10, 110);
        else want = -descent_pace(left, 7, kShipCruise);
        if (left < 0 && in.trim <= 0) want = at.lined ? 0.0f : minf(-0.4f * left, kClimb);
        const float ahead = want < -1 ? clampf(-0.5f * v.z, 0.0f, 8.0f) : 0.0f;
        need.z = g0 + 1.6f * (want - v.z) + (want < v.z ? 0.0f : ahead);
    } else {
        const float each = maxf(c.orbit.thrust_sl - h.nozzle_area * air.pressure, 1.0f);
        need.z = minf(maxf(in.power, 0.0f) * 3 * each / m.mass, g0 + 1.5f * (kClimb - v.z));  // it never shoots back up
    }
    need.z = maxf(need.z, 2.0f);
    const bool near_by = at.err < 8 && v.x * v.x + v.y * v.y < 16 && at.height < kShipWait + 20;
    const float tilt = near_by ? 0.12f : at.height < kShipWait + 20 ? 0.28f : 0.36f, flat = sqrtf(need.x * need.x + need.y * need.y), room = tilt * maxf(need.z, g0);
    if (flat > room) { need.x *= room / flat; need.y *= room / flat; }
    push_ship(d, e, felt, need, flipping, g.phase == HP_BURN ? 1.2f : 0.85f, g.phase == HP_DOWN ? 0.35f : 0.5f, g.engines, aim);
    aim.gliding = flipping;
    aim.since = g.clock - g.lit;
    return work_ship(d, e, felt, aim);
}

V3 ship_stop(const Descent& d, EnvState e, ShipFeel feel, ShipHands g, Stick in) {
    in.x = in.y = in.trim = 0;
    in.assist = true;
    Descent quick = d;
    quick.k.dt = 0.02f;
    const bool fell = g.phase == HP_BELLY;
    for (int i = 0; i < (fell ? 4500 : 700) && e.outcome == RUNNING; ++i) {
        step_ship_down(quick, e, fly_ship(quick, e, feel, in, g), feel);
        if (g.phase >= HP_BURN && e.vel.x * e.vel.x + e.vel.y * e.vel.y < 4 && e.vel.z > -20) break;
    }
    return e.pos + rotate(e.q, v3(0, 0, d.k.world.pin_z));
}

Obs observe_ship_for(const Descent& d, EnvState e, int since) {
    const HomeConfig usual;
    e.time_limit = usual.agent_time;
    e.step = std::min(since, (int)(0.6f * usual.agent_time / d.k.dt));
    Obs o = observe_ship(d, e);
    o.v[OBS_PROP] = minf(e.f.prop / usual.prop, 1.0f);
    return o;
}
