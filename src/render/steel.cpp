#include "render/steel.h"
#include "sim/heat.h"
#include <algorithm>

void SteelMap::restart(const void* rec, const HeatConfig& heat) {
    rec_ = rec;
    heat_ = heat;
    done_ = 0;
    steam_ = Steam();
    tower_.assign(kAround * kUp * 2, heat_.ambient);
    arms_.assign(kAlong * 4 * 2, heat_.ambient);
}

void SteelMap::warm(float& now, float& peak, float flux, float dt) const {
    now += (flux - heat_.cooling * (now - heat_.ambient)) / heat_.plate * dt;
    peak = maxf(peak, now);
}

void SteelMap::seek(const Recording& rec, float t) {
    if (&rec != rec_ || tower_.empty() || (done_ < rec.frames.size() && rec.frames[done_].step * rec.cfg.dt > t)) restart(&rec, rec.cfg.heat);
    const SimConfig& c = rec.cfg;
    while (done_ + 1 < rec.frames.size() && rec.frames[done_ + 1].step * c.dt <= t) {
        const float dt = (rec.frames[done_ + 1].step - rec.frames[done_].step) * c.dt;
        const EnvState& e = rec.frames[++done_];
        advance(c, e, plume_of(c, e), dt, 1);
    }
}

// The launch, then the booster's return; frames of the two are counted as one list.
void SteelMap::seek(const MissionRecording& rec, float clock) {
    const LaunchConfig& c = rec.up.cfg;
    const size_t up = rec.up.frames.size(), all = up + rec.back.size();
    auto time = [&](size_t i) { return i < up ? launch_clock(c, rec.up.frames[i]) : rec.back[i - up].clock; };
    if (&rec != rec_ || tower_.empty() || (done_ < all && time(done_) > clock)) restart(&rec, c.sim.heat);
    while (done_ + 1 < all && time(done_ + 1) <= clock) {
        const size_t i = done_ + 1;
        const EnvState& e = i < up ? rec.up.frames[i].b : rec.back[i - up].e;
        if (e.pos.z > 3000) {  // too far up to touch anything: only the steam thins out and the steel cools
            const size_t to = std::min(i + 50, all - 1);
            if (time(to) > clock) break;
            const float dt = time(to) - time(done_), wet = expf(-dt / c.back.tower_cools);
            steam_.amount *= expf(-0.035f * dt);
            for (size_t k = 0; k < tower_.size(); k += 2) tower_[k] = heat_.ambient + (tower_[k] - heat_.ambient) * wet;
            for (size_t k = 0; k < arms_.size(); k += 2) arms_[k] = heat_.ambient + (arms_[k] - heat_.ambient) * wet;
            done_ = to;
            continue;
        }
        const float dt = maxf(time(i) - time(done_), 0.0f);
        done_ = i;
        if (i >= up) { advance(c.sim, e, plume_of(c.sim, e), dt, 1); continue; }
        const StackState& s = rec.up.frames[i];
        advance(c.sim, s.b, stack_plume(c, s), dt, 1.7f);
        // The water that protects the pad comes on before the engines do, as a low white mist.
        if (s.held && launch_clock(c, s) > c.stack.ignition - 3) {
            if (steam_.amount <= 0) { steam_.pos = v3(s.b.pos.x, s.b.pos.y, 0); steam_.radius = 18; }
            steam_.amount = maxf(steam_.amount, minf(0.22f, steam_.amount + 0.10f * dt));
        }
    }
}

// size: how much farther than under a landing booster the steam is thrown.
void SteelMap::advance(const SimConfig& c, const EnvState& e, const Plume& p, float dt, float size) {
    const WorldConfig& w = c.world;
    const bool lit = p.diam > 0.01f;
    // Steam and dust off the pad: more the stronger and nearer the jet, spreading
    // and drifting off downwind. For looks only, so the rates are judged by eye.
    const float down = e.pos.z / maxf(-p.dir.z, 0.2f);
    const float blast = lit ? clampf(1.25f - down / (100 * p.diam), 0.0f, 1.0f) : 0.0f;
    if (blast > 0) {
        V3 hit = p.from + p.dir * down;
        hit.z = 0;
        if (steam_.amount < 0.01f) { steam_.pos = hit; steam_.radius = 25; }
        steam_.pos = steam_.pos + (hit - steam_.pos) * (0.5f * dt);
    }
    steam_.amount += (blast * (1 - steam_.amount) * 0.40f - 0.035f * steam_.amount) * dt;
    steam_.radius = minf(150.0f * size, steam_.radius + (2.0f + 16.0f * blast) * size * dt);
    steam_.pos = steam_.pos + v3(e.f.wind[0], e.f.wind[1], 0) * (0.12f * dt);
    for (int j = 0; j < kUp; ++j)
        for (int i = 0; i < kAround; ++i) {
            float a = 2 * kPi * (i + 0.5f) / kAround, x = cosf(a), y = sinf(a);
            float out = w.tower_half_width / maxf(fabsf(x), fabsf(y));
            float* s = &tower_[(j * kAround + i) * 2];
            V3 at = v3(x * out, y * out, w.tower_height * (j + 0.5f) / kUp);
            warm(s[0], s[1], lit ? plume_flux(c.heat, p, at) : 0.0f, dt);
        }
    for (int row = 0; row < 4; ++row)
        for (int i = 0; i < kAlong; ++i) {
            float side = row < 2 ? 1.0f : -1.0f;
            V3 at = v3(w.hinge_x, side * w.hinge_y, e.carriage_z - (row & 1) * w.arm_depth) +
                    arm_dir(side, e.arm_angle) * (w.arm_length * (i + 0.5f) / kAlong);
            float* s = &arms_[(row * kAlong + i) * 2];
            warm(s[0], s[1], lit ? plume_flux(c.heat, p, at, w.arm_half_width) : 0.0f, dt);
        }
}
