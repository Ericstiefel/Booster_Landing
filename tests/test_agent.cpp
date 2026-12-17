// Checks what a learning agent is given: observations, rewards, automatic restarts.
#include "sim/sim.h"
#include <algorithm>
#include <chrono>
#include <cstdio>

static int fails = 0;
static float ditch = 0, near_miss = 0;  // average scores: engines never lit; clipped an arm
static void check(bool ok, const char* what) {
    if (!ok) ++fails;
    std::printf("  [%s] %s\n", ok ? "ok" : "FAIL", what);
}

static Action random_action(int i, int k) {
    Action a;
    for (int j = 0; j < ACT_COUNT; ++j) a.u[j] = 2 * uniform01(77, i * 1000 + k, j) - 1;
    return a;
}

struct Range { float lo = 1e9f, hi = -1e9f, sum = 0; int n = 0; };

int main() {
    SimConfig c;
    std::printf("%d actions, %d observations, %.0f decisions a second\n", ACT_COUNT, OBS_COUNT, 1 / (c.dt * c.action_repeat));

    std::printf("Catch rule\n");
    {
        // Hang level 10 cm above the closed arms: lined up and still, but not caught.
        EnvState e;
        reset_env(c, e, 0);
        e.arm_angle = 0;
        e.vel = v3(0, 0, 0);
        int got = RUNNING;
        e.pos = v3(c.world.catch_x, 0, c.world.rail_z - c.world.pin_z + 0.1f);
        for (int i = 0; i < 200 && got == RUNNING; ++i) got = check_catch(c, e);
        check(got == RUNNING, "hovering 10 cm over the rails is not a catch");
        e.pos.z -= 0.15f;
        e.touched = 3;
        for (int i = 0; i < 200 && got == RUNNING; ++i) got = check_catch(c, e);
        check(got == CAUGHT, "resting on them is");
    }

    std::printf("Rewards\n");
    {
        // Final scores of every kind of ending, from the pilot and from poor flying.
        Range r[OUTCOME_COUNT], clipped;  // clipped: the pilot hit an arm without cooking it first
        float worst = 0, biggest = 0;
        bool finite = true;
        float obs_max = 0;
        for (int mode = 0; mode < 5; ++mode) {  // 3: hard with the pilot; 4: realistic without
            SimConfig s = c;
            if (mode > 2) set_level(s, mode % 2 ? LEVEL_HARD : LEVEL_REALISTIC);
            s.autopilot = mode != 1 && mode != 4;
            if (mode == 2) { s.wind.max_mph = 60; s.vehicle.fail_min = s.vehicle.fail_max = 0.05f; }
            for (int i = 0; i < 400; ++i) {
                EnvState e;
                reset_env(s, e, i);
                float first = score(s, e), sum = 0;
                StepResult q = {0, 0};
                for (int k = 0; !q.done; ++k) {
                    q = advance_env(s, e, random_action(i, k / 10));
                    sum += q.reward;
                    if (!q.done) biggest = maxf(biggest, fabsf(q.reward));
                    Obs o = observe(s, e);
                    for (float x : o.v) { finite &= x == x; obs_max = maxf(obs_max, fabsf(x)); }
                }
                float total = score(s, e);
                worst = maxf(worst, fabsf(sum - (total - first)));
                Range& g = r[q.done];
                g.lo = minf(g.lo, total); g.hi = maxf(g.hi, total); g.sum += total; g.n++;
                if (s.autopilot && q.done == CRASH_ARMS && heat_share(s, e.f.peak[0]) < 0.5f) { clipped.sum += total; clipped.n++; }
            }
        }
        near_miss = clipped.sum / clipped.n;
        float best_loss = -1e9f;
        for (int k = 1; k < OUTCOME_COUNT; ++k) if (r[k].n) {
            std::printf("       %-14s %4d attempts, score %6.2f to %6.2f, average %6.2f\n", outcome_name(k), r[k].n, r[k].lo, r[k].hi, r[k].sum / r[k].n);
            if (k != CAUGHT) best_loss = maxf(best_loss, r[k].hi);
        }
        std::printf("       largest reward before the end %.2f, largest observation %.1f\n", biggest, obs_max);
        check(r[CAUGHT].lo > best_loss + 5, "every catch scores well above every failure");
        check(worst < 1e-2f, "rewards add up to the change in score");
        check(finite && obs_max <= 20.0f, "observations are finite and not huge");
    }

    std::printf("Penalties\n");
    {
        // Fly the pilot's approach, then misbehave for a moment in mid-descent and
        // compare with the same moment flown properly.
        EnvState mid;
        reset_env(c, mid, 0);
        while (mid.phase != PH_BURN3) step_env(c, mid);
        while (mid.f.rest[12] > 0) step_env(c, mid);  // until the ring could light again
        auto lost_to = [&](int term, auto&& act, int steps) {  // points lost on one term, beyond the pilot's
            EnvState good = mid, bad = mid;
            for (int i = 0; i < steps; ++i) { step_env(c, good); step_env(c, bad, act(bad, i)); }
            return score_terms(c, good).v[term] - score_terms(c, bad).v[term];
        };
        auto flown = [&](EnvState& e) { EnvState copy = e; return pilot(c, copy); };
        check(lost_to(S_WEAR, [&](EnvState& e, int i) {
            Action a = flown(e);
            for (int k = 0; k < 4; ++k) a.u[ACT_FIN0 + k] = i / 50 % 2 ? 1.0f : -1.0f;
            return a; }, 200) > 0.005f, "twitching the fins costs points");
        check(lost_to(S_FUEL, [&](EnvState&, int) {
            Action a = no_action();
            for (int k = 0; k < kEngines; ++k) a.u[k] = 1;
            return a; }, 200) > 0.1f, "burning more than needed costs points");
        check(lost_to(S_STARTS, [&](EnvState& e, int i) {
            Action a = flown(e);
            if (i < 10) for (int k = 0; k < kEngines; ++k) a.u[k] = -1;
            return a; }, 350) > 0.25f, "switching engines off and on costs points");

        // Hold the engines on the north arm for a second, then let the steel cool.
        EnvState e;
        reset_env(c, e, 0);
        e.pos = v3(c.world.hinge_x, c.world.hinge_y, c.world.rail_z + 25) + arm_dir(1, e.arm_angle) * 20;
        for (int i = 0; i < 3; ++i) e.f.level[i] = 0.5f;
        for (int i = 0; i < 100; ++i) step_heat(c, e);
        float hot = score_terms(c, e).v[S_HEAT], now = e.f.temp[0];
        for (int i = 0; i < 3; ++i) e.f.level[i] = 0;
        for (int i = 0; i < 60000; ++i) step_heat(c, e);
        std::printf("       a second of exhaust on an arm: %.0f C, %.2f points\n", now, hot);
        check(hot < -0.5f, "heating the arms costs points");
        check(e.f.temp[0] < now - 50 && score_terms(c, e).v[S_HEAT] == hot, "and they do not come back as it cools");

        EnvState s = mid;
        for (int i = 0; i < 100; ++i) { s.omega = v3(0.5f, 0, 0); s.f.load = 12; track_handling(c, s); }
        check(score_terms(c, s).v[S_SPIN] < score_terms(c, mid).v[S_SPIN] - 0.1f, "spinning costs points");
        check(score_terms(c, s).v[S_STRAIN] < score_terms(c, mid).v[S_STRAIN] - 0.2f, "overloading the booster costs points");

        auto side = [&](V3 at, int level) {  // points lost by two seconds there
            SimConfig r;
            set_level(r, level);
            EnvState a;
            reset_env(r, a, 0);
            a.pos = at;
            a.q = quat(1, 0, 0, 0);
            for (int i = 0; i < 200; ++i) track_handling(r, a);
            return -score_terms(r, a).v[S_SIDE];
        };
        check(side(v3(-200, 0, 600), LEVEL_REALISTIC) > 1.5f, "low down behind the tower costs points");
        check(side(v3(25, 200, 600), LEVEL_REALISTIC) > 1.5f, "so does low down beside it");
        check(side(v3(-200, 0, 2500), LEVEL_REALISTIC) == 0, "crossing far above it is free");
        check(side(v3(225, 80, 600), LEVEL_REALISTIC) == 0 && side(v3(25, 0, 70), LEVEL_REALISTIC) == 0, "and so is the open side, down to the arms");
        check(side(v3(-200, 0, 600), LEVEL_HARD) == 0, "the hard level has no such rule");
    }
    {
        // Where a normal catch loses points, and whether giving up could ever pay.
        Score sum = {};
        int caught = 0;
        for (int i = 0; i < 200; ++i) {
            EnvState e;
            reset_env(c, e, i);
            while (e.outcome == RUNNING) step_env(c, e);
            if (e.outcome != CAUGHT) continue;
            ++caught;
            Score t = score_terms(c, e);
            for (int k = 0; k < S_COUNT; ++k) sum.v[k] += t.v[k];
        }
        float penalties = 0;
        for (int k = 0; k < S_COUNT; ++k) {
            std::printf("       %-14s %6.2f\n", score_name(k), sum.v[k] / caught);
            if (k >= S_HEAT && k <= S_WEAR) penalties += sum.v[k] / caught;
        }
        check(penalties > -0.4f * c.reward.caught, "a normal catch is worth far more than it costs to fly");
        SimConfig idle = c;
        idle.autopilot = 0;
        EnvState e;
        reset_env(idle, e, 0);
        while (e.outcome == RUNNING) step_env(idle, e, no_action());
        std::printf("       doing nothing at all: %.2f\n", score(c, e));
        ditch = score(c, e);
        std::printf("       clipping an arm at the last moment: %.2f\n", near_miss);
        check(near_miss > ditch + 1, "trying and just failing beats not trying");
    }

    std::printf("On the GPU\n");
    {
        // Random actions, through several restarts, against the CPU.
        const int n = 256, decisions = 1200;
        SimConfig s = c;
        set_level(s, LEVEL_HARD);
        s.autopilot = 0;
        BatchSim sim(n, s);
        std::vector<EnvState> e(n);
        for (int i = 0; i < n; ++i) reset_env(s, e[i], i);
        float d_obs = 0, d_reward = 0;
        int d_done = 0, restarts = 0, same_weather = 0, same_place = 0;
        double total = 0;
        for (int k = 0; k < decisions; ++k) {
            std::vector<Action> a(n);
            for (int i = 0; i < n; ++i) a[i] = random_action(i, k / 10);
            sim.set_actions(a);
            sim.advance();
            auto res = sim.read_results();
            auto obs = sim.read_observations();
            for (int i = 0; i < n; ++i) {
                StepResult h = advance_env(s, e[i], a[i]);
                total += h.reward;
                if (h.done) {
                    ++restarts;
                    float was = e[i].f.wind[0], from = e[i].pos.x;
                    next_attempt(s, e[i]);
                    same_weather += e[i].f.wind[0] == was;
                    same_place += e[i].pos.x == from;
                }
                Obs o = observe(s, e[i]);
                d_done += h.done != res[i].done;
                d_reward = maxf(d_reward, fabsf(h.reward - res[i].reward));
                for (int j = 0; j < OBS_COUNT; ++j) d_obs = maxf(d_obs, fabsf(o.v[j] - obs[i].v[j]));
            }
        }
        BatchStats st = sim.stats();
        std::printf("       %d restarts; largest difference: observation %.4f, reward %.4f\n", restarts, d_obs, d_reward);
        check(restarts > 2 * n, "attempts restart by themselves");
        check(same_weather == 0 && same_place == 0, "on the hard level each restart has new weather and a new place");
        check(d_done == 0 && d_obs < 0.05f && d_reward < 0.05f, "matches the CPU");
        check(st.attempts() == restarts, "statistics count every attempt");
        check(sim.stats().attempts() == 0, "and start again after being read");
    }
    {
        const int n = 16384;
        for (int repeat : {1, 5, 10}) {
            SimConfig s = c;
            s.action_repeat = repeat;
            BatchSim sim(n, s);
            for (int k = 0; k < 9000 / repeat; ++k) sim.advance();
            BatchStats st = sim.stats();
            double share = (double)st.ended[CAUGHT] / st.attempts();
            std::printf("       pilot at %3.0f decisions a second: %.1f%% of %lld caught, average reward %.2f\n",
                        1 / (s.dt * repeat), 100 * share, st.attempts(), st.reward / st.attempts());
            if (repeat == c.action_repeat) check(share > 0.9, "20 decisions a second are enough to fly it");
        }
    }
    {
        SimConfig s = c;
        s.autopilot = 0;
        BatchSim sim(65536, s);
        sim.sync();
        auto t0 = std::chrono::steady_clock::now();
        for (int k = 0; k < 400; ++k) sim.advance();
        sim.sync();
        double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::printf("       %.1f M decisions/s (%.0f M steps/s) with observations and rewards\n",
                    65536.0 * 400 / sec / 1e6, 65536.0 * 400 * c.action_repeat / sec / 1e6);
    }

    std::printf(fails ? "\n%d FAILED\n" : "\nAll passed\n", fails);
    return fails != 0;
}
