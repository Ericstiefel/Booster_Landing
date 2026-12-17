#include "sim/play.h"
#include <algorithm>
#include <cstring>

void Attempt::start(bool ship_, int level, int id, unsigned seed, const Checkpoint* who) {
    const bool assist = stick.assist;
    *this = Attempt();
    ship = ship_;
    brain = who;
    stick.assist = assist;
    set_level(lc.sim, level);
    usual = cfg = lc.sim;
    usual.autopilot = 3;
    set_player(cfg);
    std::memset(&e, 0, sizeof e);
    if (ship) {
        set_ship_player(lc);
        d = std::make_shared<const Descent>(lc);
        e = ship_start(lc, id, seed);
    } else {
        reset_env(cfg, e, id, seed);
    }
}

void Attempt::give(bool to_agent) {
    if (to_agent == agent || (to_agent && !brain) || e.outcome != RUNNING) return;
    agent = to_agent;
    since_ = 0;
    if (agent) return;
    // Back in a person's hands: carry on with the engines that are burning.
    const int lit = burning(e) > 0 ? [&] { int n = 0; for (float l : e.f.level) n += l > 0.01f; return n; }() : 0;
    if (ship) hands = ship_hands(*d, e);
    else e.phase = lit > 3 ? PH_BURN13 : lit ? PH_BURN3 : PH_COAST;
    const bool assist = stick.assist;
    stick = Stick();
    stick.assist = assist;
    stick.burn = lit > 0;
    if (lit && ship) stick.power = home_mass(lc, e.f.prop).mass * kG0 / (3 * lc.orbit.thrust_sl);
    if (lit && !ship) stick.power = hover_power(cfg, read_flight(cfg, e));
}

void Attempt::step() {
    if (e.outcome != RUNNING && !(ship && e.outcome == CAUGHT)) return;
    if (agent) {
        if (since_ % usual.action_repeat == 0) {
            if (ship) act_ = brain->act(observe_ship_for(*d, e, since_));
            else {  // as if it had just begun, whatever came before
                EnvState seen = e;
                seen.time_limit = usual.max_time;
                seen.step = std::min(since_, (int)(0.6f * usual.max_time / usual.dt));
                act_ = brain->act(observe(usual, seen));
            }
        }
        ++since_;
        if (e.outcome == RUNNING) ++agent_steps;
        if (ship) step_ship_down(*d, e, ship_sticks(*d, act_), feel);
        else step_env(usual, e, act_);
    } else if (ship) {
        step_ship_down(*d, e, fly_ship(*d, e, feel, stick, hands), feel);
    } else {
        step_env(cfg, e, player(cfg, e, stick));
    }
}

V3 Attempt::stop() const {
    if (ship) return ship_stop(*d, e, feel, agent ? ship_hands(*d, e) : hands, stick);
    EnvState s = e;
    Stick k = stick;
    k.x = k.y = 0;
    if (agent) { k = Stick(); s.phase = burning(s) > 0 ? PH_BURN3 : PH_COAST; }
    for (int i = 0; i < 600 && s.outcome == RUNNING; ++i) step_env(cfg, s, player(cfg, s, k));
    return s.pos + rotate(s.q, v3(0, 0, cfg.world.pin_z));
}

bool Attempt::lined() const {
    if (ship) return hands.phase > HP_FLIP && read_ship(*d, e, hands.coming).lined;
    return e.phase != PH_COAST && read_approach(cfg, e, read_flight(cfg, e)).lined;
}

Points points(const Attempt& a, int crashes) {
    Points p;
    p.flown = 1 - (float)a.agent_steps / std::max(a.e.step, 1);
    if (a.e.outcome != CAUGHT) return p;
    p.caught = 1000;
    p.soft = (int)(300 * clampf(1 - a.e.f.impact / a.gentle(), 0.0f, 1.0f));
    p.fuel = (int)(300 * clampf(a.e.f.prop / a.full() / 0.6f, 0.0f, 1.0f));
    const int raw = p.caught + p.soft + p.fuel;
    p.stars = raw >= 1450 ? 3 : raw >= 1250 ? 2 : 1;
    static const float worth[] = {1.0f, 1.5f, 2.0f, 2.5f};
    p.total = std::max(0, (int)(raw * worth[std::min(std::max(a.lc.sim.level, 0), 3)] * (a.stick.assist ? 1.0f : 1.25f) * p.flown) - 250 * crashes);
    return p;
}
