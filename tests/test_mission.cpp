// Checks the whole flight: the conversions between the flat world and the round one, the
// parting, the booster's way home, the ship's orbit and its satellites, against the
// published timelines of Flights 5 to 11 and the DLR's study of Flights 5 and 7.
// Usage: test_mission [policy file]   (without one, the hand-written pilot lands the booster)
#include "learn/policy.h"
#include "sim/mission.h"
#include <cstdio>
#include <cstring>

static int fails = 0;
static void within(const char* what, double got, double lo, double hi) {
    const bool ok = got >= lo && got <= hi;
    fails += !ok;
    std::printf("  [%s] %-58s %.5g (%.5g to %.5g)\n", ok ? "ok" : "FAIL", what, got, lo, hi);
}
static void check(bool ok, const char* what) {
    fails += !ok;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}
static float when(const MissionRecording& r, const char* name) {
    for (const FlightEvent& e : r.events) if (!std::strcmp(e.name, name)) return e.clock;
    return -1;
}

int main(int argc, char** argv) {
    const LaunchConfig c;

    std::printf("The round Earth\n");
    {
        const V3 home = flat_of({0, 0, kEarth + 100});
        within("straight up is straight up, m", length(home - v3(0, 0, 100)), 0, 1);
        const double a = 0.2;
        const V3 east = flat_of({kEarth * std::sin(a), 0, kEarth * std::cos(a)});
        within("a fifth of a radian east, km (true where the two part, 70 km up)", east.x / 1000, 1288, 1288.4);
        const V3 up = rotate(place_under({kEarth * std::sin(a), 0, kEarth * std::cos(a)}), v3(0, 0, 1));
        within("up there leans east by as much, rad", asinf(up.x), a - 1e-4, a + 1e-4);
        // A circular orbit, seen from the turning ground. It has to come out as a circle.
        const double lat = 25.9962 * kPi / 180, turn = 7.2921159e-5, r = kEarth + 200000;
        const V3d spin = {0, turn * std::cos(lat), turn * std::sin(lat)}, at = {0, 0, r};
        const V3d v = V3d{std::sqrt(3.986004418e14 / r), 0, 0} - cross(spin, at);
        float lo, hi;
        orbit_of(at, v, lo, hi);
        within("circular orbit at 200 km, lowest, km", lo / 1000, 198, 202);
        within("and highest, km", hi / 1000, 198, 202);
    }

    Checkpoint ck;
    Lander lander;
    if (argc > 1) {
        const std::string err = ck.load(argv[1]);
        if (!err.empty()) { std::printf("Error: %s\n", err.c_str()); return 1; }
        lander = [&](const Obs& seen) { return ck.act(seen); };
    }

    const int n = 60;
    std::printf("%d whole flights, wind up to 30 mph, %s lands the booster\n", n, argc > 1 ? "the trained agent" : "the hand-written pilot");
    const std::vector<MissionRecording> all = fly_missions(c, n, 7, lander);
    int parted = 0, caught = 0, orbits = 0, sats = 0;
    double part = 0, height = 0, speed = 0, boost = 0, peak = 0, drop = 0, landed = 0, cut = 0, load = 0;
    double closest = 1e9, lowest = 1e9, highest = 0, gap = 1e9, bend = 0, left = 0;
    for (const MissionRecording& r : all) {
        if (!r.parted) continue;
        ++parted;
        caught += r.landing == CAUGHT;
        const EnvState& b = r.back.front().e;
        part += r.part / n;
        height += b.pos.z / 1000 / n;
        speed += length(b.vel) / n;
        boost += (when(r, "Boostback burn ends") - r.part) / n;
        drop += when(r, "Staging ring thrown off") / n;
        landed += r.landed() / n;
        cut += when(r, "In orbit, engines off") / n;
        double top = 0;
        for (const BoosterFrame& f : r.back) {
            top = maxf((float)top, f.e.pos.z);
            if (f.phase < RP_LANDING) bend = maxf((float)bend, f.e.f.bend);
            // Once apart, the ship's tail must never come back to the booster.
            const ShipFrame s = r.ship_at(f.clock);
            if (f.clock > r.part + 2 && f.clock < r.part + 40) closest = std::fmin(closest, length(flat_of(s.r) - (f.e.pos + rotate(f.e.q, v3(0, 0, c.sim.world.booster_length)))));
        }
        peak += top / 1000 / n;
        for (const ShipFrame& s : r.ship) load = maxf((float)load, s.load);
        const ShipFrame& end = r.ship.back();
        left += end.prop / 1000 / n;
        orbits += end.perigee > 140000;
        lowest = std::fmin(lowest, end.perigee / 1000);
        highest = std::fmax(highest, end.apogee / 1000);
        sats += end.sats_out;
        for (int i = 0; i < kSats; ++i) for (int j = i + 1; j < kSats; ++j) gap = std::fmin(gap, length(end.sat[i] - end.sat[j]));
    }
    check(parted == n, "every ship and booster part");
    within("parting, s (real: 158 to 160)", part, 154, 162);
    within("height there, km (DLR: 71 to 74)", height, 69, 75);
    within("speed there, m/s (DLR: 1520 to 1590)", speed, 1470, 1590);
    within("closest the booster's top gets to the ship again, m", closest, 5, 1e9);
    within("boostback over, s after parting (real: 60 to 62)", boost, 55, 72);
    within("ring thrown off, s (real: 220 to 223)", drop, 215, 232);
    within("booster's highest, km (DLR: 110)", peak, 102, 118);
    within("side load on the way down, share of the limit", bend / c.sim.reward.max_bend, 0, 0.9);
    within("booster down, s (real: 414 to 415; the pilot is slower)", landed, 405, 440);
    within("boosters caught", caught, n - 2, n);
    within("ship's engines off, s (real: 537)", cut, 520, 555);
    within("hardest acceleration of the ship, g (DLR: 35 m/s2)", load, 3, 3.7);
    check(orbits == n, "every ship reaches orbit");
    within("lowest point of any orbit, km", lowest, 145, 155);
    within("highest point of any orbit, km (Flight 14: 275)", highest, 262, 285);
    within("propellant left for coming home, t", left, 50, 200);
    check(sats == n * kSats, "every satellite gets out");
    within("closest two satellites at the end, m", gap, 10, 1e9);

    {
        const MissionRecording again = fly_mission(c, 3, 7, lander);
        check(!std::memcmp(&again.ship.back().r, &all[3].ship.back().r, sizeof(V3d)) &&
              !std::memcmp(&again.back.back().e.pos, &all[3].back.back().e.pos, sizeof(V3)), "the same seed gives the same flight");
    }
    std::printf(fails ? "%d FAILED\n" : "All passed\n", fails);
    return fails != 0;
}
