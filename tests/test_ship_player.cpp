// Flying the ship by hand: the arrows go where they say, a newcomer can land it with the
// computer's help, and someone skilled can without.
#include "sim/ship_player.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <random>
#include <string>
#include <thread>
#include <vector>

static int fails = 0;
static void check(bool ok, const char* what, float got) {
    if (!ok) ++fails;
    std::printf("  [%s] %s (%.3g)\n", ok ? "ok" : "FAIL", what, got);
}
static LaunchConfig setup(int level) {
    LaunchConfig c;
    set_level(c.sim, level);
    set_ship_player(c);
    return c;
}

struct Flying {
    Descent d;
    EnvState e;
    ShipFeel feel = {};
    ShipHands g;
    Stick k;
    Flying(const LaunchConfig& c, int id) : d(c), e(ship_start(c, id, 9)) {}
    void step() { step_ship_down(d, e, fly_ship(d, e, feel, k, g), feel); }
};

static void arrows(bool burn) {
    std::printf("%s\n", burn ? "Arrows, upright" : "Arrows, on its belly");
    static const char* names[] = {"east", "west", "north", "south"};
    for (int i = 0; i < 4; ++i) {
        LaunchConfig c = setup(LEVEL_EASY);
        c.sim.wind.max_mph = c.sim.wind.max_aloft = 0;
        Flying f(c, 0);
        f.e.pos = f.e.pos + v3(0, 0, burn ? 0 : 3000) + c.site.from_map(v3(1500, 0, 0));
        f.k.burn = burn;
        if (burn) for (int n = 0; n < 1600; ++n) f.step();
        const V3 way = c.site.from_map(v3(i == 0 ? 1.0f : i == 1 ? -1.0f : 0, i == 2 ? 1.0f : i == 3 ? -1.0f : 0, 0));
        f.k.x = way.x; f.k.y = way.y;
        for (int n = 0; n < 800; ++n) f.step();
        const float along = dot(f.e.vel, way);
        if (burn || i < 2) check(along > 6, names[i], along);  // on its belly it only steers along its length
        f.k.x = f.k.y = 0;
        for (int n = 0; n < 1000; ++n) f.step();
        const float left = fabsf(dot(f.e.vel, way));
        check(left < 3, "  letting go stops it", left);
    }
}

// Sees the dot of where it will stop, some time late and some way off, and steers it to the middle.
struct Newcomer {
    std::mt19937 rng;
    float by, off_x, off_y, late;
    V3 seen[3] = {};
    explicit Newcomer(int id) : rng(id) {
        std::normal_distribution<float> n(0, 1);
        by = 1 + 0.12f * n(rng); off_x = 2 * n(rng); off_y = 2 * n(rng);
        late = 0;
    }
    void press(Flying& f, bool manual) {
        if (f.e.step % 20) return;
        seen[0] = seen[1]; seen[1] = seen[2];
        seen[2] = f.d.target() - ship_stop(f.d, f.e, f.feel, f.g, f.k);
        if (f.e.step < 60) return;
        const ShipApproach at = read_ship(f.d, f.e, f.g.coming);
        const float ex = seen[0].x * by + off_x, ey = seen[0].y * by + off_y, dead = f.g.phase == HP_BELLY ? 25.0f : at.height > 150 ? 8.0f : 4.0f;
        f.k.x = ex > dead ? 1.0f : ex < -dead ? -1.0f : 0.0f;
        f.k.y = ey > dead ? 1.0f : ey < -dead ? -1.0f : 0.0f;
        if (f.k.x != 0 && f.k.y != 0) { f.k.x *= 0.7071f; f.k.y *= 0.7071f; }
        f.k.trim = !manual && at.lined ? -1.0f : 0.0f;
        if (!manual) return;
        f.k.assist = false;
        if (at.flip < 40) f.k.burn = true;
        const float fall = -f.e.vel.z, want = at.lined || at.height < 20 ? clampf(0.25f * at.height, 1.0f, 12.0f) : clampf(0.3f * (at.height - at.wait), -4.0f, 45.0f);
        const float hover = home_mass(f.d.c, f.e.f.prop).mass * 9.79f / (3 * 2.26e6f);
        const float goal = clampf(hover * (1 + 0.16f * (fall - want)), 0.1f, 1.0f);
        f.k.power += clampf(goal - f.k.power, -0.09f, 0.09f);  // 0.45 a second, as the key moves it
    }
};

// body(i) for every i below n, on every core.
template <class F> static void each(int n, F body) {
    std::atomic<int> next{0};
    std::vector<std::thread> crew(std::max(1u, std::thread::hardware_concurrency()));
    for (auto& t : crew) t = std::thread([&] { for (int i; (i = next++) < n;) body(i); });
    for (auto& t : crew) t.join();
}

static void landings(int level, bool manual, float least) {
    const LaunchConfig c = setup(level);
    const int n = 200;
    std::vector<EnvState> end(n);
    each(n, [&](int i) {
        Flying f(c, i);
        Newcomer who(i);
        while (f.e.outcome == RUNNING) { who.press(f, manual); f.step(); }
        end[i] = f.e;
    });
    int how[OUTCOME_COUNT] = {};
    float time = 0, left = 0, hard = 0;
    std::string lost;
    for (int i = 0; i < n; ++i) {
        const EnvState& e = end[i];
        ++how[e.outcome];
        if (e.outcome == CAUGHT) { time += e.step * 0.01f; left += e.f.prop / 1000; hard += e.f.impact; }
        else if (lost.size() < 60) lost += " " + std::to_string(i);
    }
    const float caught = (float)how[CAUGHT], per = 1 / maxf(caught, 1);
    char s[300];
    std::snprintf(s, sizeof s, "%s, %s: share caught; %.0f s, %.1f t left, %.1f m/s; ground %d tower %d mount %d arms %d, lost%s", level_name(level),
                  manual ? "skilled on manual" : "newcomer with help", time * per, left * per, hard * per, how[CRASH_GROUND], how[CRASH_TOWER], how[CRASH_MOUNT], how[CRASH_ARMS], lost.c_str());
    check(caught >= least * n, s, caught / n);
}

static void hands_off(int level) {
    const LaunchConfig c = setup(level);
    const int n = 100;
    std::atomic<int> safe{0};
    each(n, [&](int i) {
        Flying f(c, i);
        while (f.e.outcome == RUNNING && !(f.g.phase >= HP_BURN && f.g.clock - f.g.lit > 15)) f.step();
        safe += f.e.outcome == CAUGHT || (f.e.outcome == RUNNING && fabsf(f.e.vel.z) < 15);
    });
    char s[80];
    std::snprintf(s, sizeof s, "%s, hands off: share that flips by itself and waits", level_name(level));
    check(safe >= 0.95f * n, s, (float)safe / n);
}

int main() {
    arrows(false);
    arrows(true);
    {
        Flying f(setup(LEVEL_REALISTIC), 1);
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 20; ++i) ship_stop(f.d, f.e, f.feel, f.g, f.k);
        std::printf("Looking ahead takes %.1f ms from the top\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / 20);
    }
    std::printf("Landing with the keys alone\n");
    for (int level = 0; level < LEVEL_COUNT; ++level) {
        static const float manual[] = {0.65f, 0.6f, 0.55f, 0.4f}, helped[] = {0.94f, 0.9f, 0.9f, 0.75f};
        landings(level, false, helped[level]);
        landings(level, true, manual[level]);
        hands_off(level);
    }
    std::printf(fails ? "%d FAILED\n" : "All passed\n", fails);
    return fails != 0;
}
