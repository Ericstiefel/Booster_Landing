#include "render/steel.h"
#include "sim/heat.h"

void SteelMap::restart(const Recording& rec) {
    rec_ = &rec;
    heat_ = rec.cfg.heat;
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
    if (&rec != rec_ || tower_.empty() || (done_ < rec.frames.size() && rec.frames[done_].step * rec.cfg.dt > t)) restart(rec);
    const SimConfig& c = rec.cfg;
    const WorldConfig& w = c.world;
    while (done_ + 1 < rec.frames.size() && rec.frames[done_ + 1].step * c.dt <= t) {
        const float dt = (rec.frames[done_ + 1].step - rec.frames[done_].step) * c.dt;
        const EnvState& e = rec.frames[++done_];
        const Plume p = plume_of(c, e);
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
        steam_.radius = minf(150.0f, steam_.radius + (2.0f + 16.0f * blast) * dt);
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
}
