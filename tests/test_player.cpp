// Checks the hand controls: the arrows go where they say, a newcomer can land it with the
// computer's help, and someone skilled can on full manual.
#include "sim/player.h"
#include <cstdio>
#include <cstring>
#include <deque>
#include <random>

static int fails = 0;
static void check(bool ok, const char* what, float got) {
    if (!ok) ++fails;
    std::printf("  [%s] %s (%.3g)\n", ok ? "ok" : "FAIL", what, got);
}
static EnvState start(const SimConfig& c, int id) {
    EnvState e;
    std::memset(&e, 0, sizeof e);
    reset_env(c, e, id, 9);
    return e;
}

static void arrows(bool burn) {
    std::printf("%s\n", burn ? "Arrows, hovering" : "Arrows, falling with the engines off");
    static const char* names[] = {"east", "west", "north", "south"};
    for (int d = 0; d < 4; ++d) {
        SimConfig c;
        set_player(c);
        c.wind.max_mph = c.wind.max_aloft = 0;
        EnvState e = start(c, 0);
        e.pos = v3(1500, 0, burn ? c.world.rail_z - c.world.pin_z + kWaitHigh : 3000);
        e.vel = v3(0, 0, burn ? -5.0f : -250.0f);
        Stick k;
        k.burn = k.assist = burn;
        V3 way = v3(d == 0 ? 1.0f : d == 1 ? -1.0f : 0, d == 2 ? 1.0f : d == 3 ? -1.0f : 0, 0);
        k.x = way.x; k.y = way.y;
        for (int i = 0; i < 600; ++i) step_env(c, e, player(c, e, k));
        V3 vel = read_flight(c, e).vel;
        float along = dot(vel, way), across = fabsf(dot(vel, v3(-way.y, way.x, 0)));
        check(along > 5 && across < 1, names[d], along);
        k.x = k.y = 0;
        for (int i = 0; i < 1200; ++i) step_env(c, e, player(c, e, k));
        float left = fabsf(dot(read_flight(c, e).vel, way));
        check(left < 3, "  letting go stops it", left);
        if (burn) check(fabsf(e.vel.z) < 2, "  and it held its height", e.vel.z);
    }
}

// Full manual, seven times a second, by someone who knows what they are doing.
static void press(const SimConfig& c, const EnvState& e, Stick& k) {
    Flight s = read_flight(c, e);
    float ex = c.world.catch_x - s.p.x, ey = -s.p.y, err = sqrtf(ex * ex + ey * ey);
    float h = e.pos.z + s.up.z * c.world.pin_z - c.world.rail_z, fall = -s.vel.z;
    auto key = [](float d) { return d > 4 ? 1.0f : d < -4 ? -1.0f : 0.0f; };
    k.x = key(ex); k.y = key(ey);
    if (k.x != 0 && k.y != 0) { k.x *= 0.7071f; k.y *= 0.7071f; }
    if (h - 40 < stopping_distance(c, e, s)) k.burn = true;
    float drift = sqrtf(s.pv.x * s.pv.x + s.pv.y * s.pv.y);
    bool clear = h < 20 || (fabsf(ey) < 2 && fabsf(e.pos.y) < 2.5f && err < 5 && drift < 1.5f);
    float wait = ex < 3 && fabsf(ey) < 12 ? 35.0f : 88.0f;  // stay above the tower unless coming from the sea
    float want = clear ? clampf(0.25f * h, 1, 40) : clampf(0.3f * (h - wait), -4, 40);
    float goal = fall > want + 25 ? 0.9f : clampf(hover_power(c, s) + 0.05f * (fall - want), 0.01f, 0.5f);
    k.power += clampf(goal - k.power, -0.07f, 0.07f);
}

// A first-time player: sees everything 0.35 s late, misjudges distances by about 12 %,
// changes keys three times a second, steers straight at the target and holds S once over it.
struct Newcomer {
    struct Seen { float ex, ey, height, drift; };
    std::mt19937 rng;
    std::deque<Seen> seen;
    float by_x, by_y, off_x, off_y;
    int next = 0;
    explicit Newcomer(int id) : rng(id) {
        std::normal_distribution<float> n(0, 1);
        by_x = 1 + 0.12f * n(rng); by_y = 1 + 0.12f * n(rng);
        off_x = 2 * n(rng); off_y = 2 * n(rng);
    }
    void press(const SimConfig& c, const EnvState& e, Stick& k) {
        Flight s = read_flight(c, e);
        V3 pins = e.pos + s.up * c.world.pin_z;
        seen.push_back({c.world.catch_x - pins.x, -pins.y, pins.z - c.world.rail_z, sqrtf(s.vel.x * s.vel.x + s.vel.y * s.vel.y)});
        if (seen.size() > 36) seen.pop_front();
        if (e.step < next) return;
        next = e.step + 25 + (int)(rng() % 15);
        const Seen v = seen.front();
        float ex = v.ex * by_x + off_x, ey = v.ey * by_y + off_y, dead = v.height > 150 ? 8.0f : 4.0f;
        k.x = ex > dead ? 1.0f : ex < -dead ? -1.0f : 0.0f;
        k.y = ey > dead ? 1.0f : ey < -dead ? -1.0f : 0.0f;
        if (k.x != 0 && k.y != 0) { k.x *= 0.7071f; k.y *= 0.7071f; }
        k.trim = v.ex * v.ex + v.ey * v.ey < 16 && v.drift < 2 ? -1.0f : 0.0f;
    }
};

static void landings(int level, bool assist, float least) {
    SimConfig c;
    set_level(c, level);
    set_player(c);
    const int n = 200;
    int caught = 0;
    for (int i = 0; i < n; ++i) {
        EnvState e = start(c, i);
        Stick k;
        k.assist = assist;
        Newcomer person(i);
        while (e.outcome == RUNNING) {
            if (assist) person.press(c, e, k);
            else if (e.step % 15 == 0) press(c, e, k);
            step_env(c, e, player(c, e, k));
        }
        caught += e.outcome == CAUGHT;
    }
    char s[80];
    std::snprintf(s, sizeof s, "%s, %s: share caught", level_name(level), assist ? "newcomer with help" : "skilled on manual");
    check(caught >= least * n, s, (float)caught / n);
}

// Nobody at the keys: it must brake and wait rather than crash.
static void hands_off(int level) {
    SimConfig c;
    set_level(c, level);
    set_player(c);
    int safe = 0, n = 100;
    for (int i = 0; i < n; ++i) {
        EnvState e = start(c, i);
        while (e.outcome == RUNNING && e.step < 3500) step_env(c, e, player(c, e, Stick()));
        safe += e.outcome == RUNNING || e.outcome == CAUGHT;
    }
    char s[80];
    std::snprintf(s, sizeof s, "%s, hands off: share still flying after 35 s", level_name(level));
    check(safe >= 0.95f * n, s, (float)safe / n);
}

int main() {
    arrows(false);
    arrows(true);
    std::printf("Landing with the keys alone\n");
    for (int level = 0; level < LEVEL_COUNT; ++level) {
        static const float manual[] = {0.95f, 0.80f, 0.45f, 0.60f}, helped[] = {0.97f, 0.97f, 0.97f, 0.65f};
        landings(level, true, helped[level]);
        landings(level, false, manual[level]);
        hands_off(level);
    }
    std::printf(fails ? "%d FAILED\n" : "All passed\n", fails);
    return fails != 0;
}
