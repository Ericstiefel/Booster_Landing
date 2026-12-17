#include "app/film.h"
#include "app/view.h"
#include "sim/env.h"
#include <algorithm>
#include <cstdio>

static int lit(const EnvState& e) {
    int n = 0;
    for (int i = 0; i < kEngines; ++i) n += e.f.level[i] > 0.01f;
    return n;
}

Film::Film(const Recording& rec) : rec_(rec) {
    const float end = rec.duration();
    const WorldConfig& w = rec.cfg.world;
    // The flight's own landmarks: first engine lit, 600 m and 25 m above the arms.
    float ignition = -1, low = -1, close = -1;
    for (const EnvState& e : rec.frames) {
        float t = e.step * rec.cfg.dt, above = pins_off(w, e).z;
        if (ignition < 0 && lit(e)) ignition = t;
        if (low < 0 && above < 600) low = t;
        if (close < 0 && above < 25) close = t;
    }
    if (ignition < 0) ignition = 0;
    if (low < 0) low = end;
    if (close < 0) close = end;
    const float lead = ignition - 1.0f;  // time spent falling before the engines shot
    auto add = [&](Kind k, float a, float b, float speed, const char* name, const char* s) {
        a = std::max(a, shots_.empty() ? 0.0f : shots_.back().to);
        if (b - a > 0.3f) shots_.push_back({k, a, b, speed, name, s});
    };
    if (lead > 10) {
        add(HIGH, 0, 0.18f * lead, 1, "chase", "Engines off. Only the four grid fins steer it, by leaning it into the air");
        add(ONBOARD, 0, 0.36f * lead, 1, "onboard", "Onboard, looking down at the coast");
        add(FINS, 0, 0.73f * lead, 1, "grid fins", "Each fin turns on its own, up to 25 degrees either way");
    }
    add(ABOVE, 0, lead, 1, "above", "Swinging round to the open side of the tower");
    add(ENGINES, 0, ignition + 2.2f, 0.5f, "engines", "Landing burn: up to 13 engines, each with its own throttle");
    add(LENS, 0, low, 1, "ground", "Braking hard");
    add(TOWER, 0, close, 1, "tower", "Sliding in between the arms");
    add(CATCH, 0, end + 0.6f, 0.5f, "catch", "Both pins on the rails, then engines off");
    // The panels close here, and the state stands still.
    add(AROUND, 0, end + 8.6f, 1, nullptr, "");
    add(SHORE, 0, end + 13.6f, 1, nullptr, "");
    add(AERIAL, 0, end + 18.1f, 1, nullptr, "");
}

float Film::length() const {
    float s = 0;
    for (const Shot& k : shots_) s += (k.to - k.from) / k.speed;
    return s;
}

Film::Moment Film::at(float film_time) const {
    size_t i = 0;
    for (; i + 1 < shots_.size(); ++i) {
        float d = (shots_[i].to - shots_[i].from) / shots_[i].speed;
        if (film_time < d) break;
        film_time -= d;
    }
    const Shot& s = shots_[i];
    float t = minf(s.from + film_time * s.speed, s.to), u = (t - s.from) / (s.to - s.from);
    return {t, s.speed, view(s.kind, rec_.sample(t), t, u), s.name, s.caption};
}

Camera Film::view(Kind kind, const EnvState& e, float t, float u) const {
    const WorldConfig& w = rec_.cfg.world;
    const V3 mid = e.pos + rotate(e.q, v3(0, 0, 0.5f * w.booster_length));
    const float ease = u * u * (3 - 2 * u);
    Camera c;
    auto circle = [&](V3 about, float deg, float away, float up) {
        return about + v3(cosf(deg * kDeg) * away, sinf(deg * kDeg) * away, up);
    };
    switch (kind) {
    // The early shots stay on the sunlit (south-east) side and nearly level: bare
    // steel only looks like steel with the sun, a horizon and some sky to reflect.
    case HIGH:
        c.pos = circle(mid, -95 + 40 * u, 100, 8);
        c.fov_y = 48 * kDeg;
        c.look_at(mid);
        break;
    case ONBOARD: return scene_camera(CAM_ONBOARD, w, e);
    case FINS: {  // level with two of the fins, seen nearly end on so that their turning shows
        V3 hub = e.pos + rotate(e.q, v3(0, 0, rec_.cfg.vehicle.fin_z));
        c.pos = circle(hub, -80 + 22 * u, 23, 4.5f);
        c.fov_y = 46 * kDeg;
        c.look_at(hub - v3(0, 0, 2));
        break;
    }
    case ABOVE: {  // over the top: all four fins, with the launch site sliding by below
        V3 hub = e.pos + rotate(e.q, v3(0, 0, rec_.cfg.vehicle.fin_z));
        c.pos = circle(hub, -70 + 35 * u, 21, 17);
        c.fov_y = 50 * kDeg;
        c.look_at(hub - v3(0, 0, 6));
        break;
    }
    case ENGINES: {  // level with the engine bay
        V3 base = e.pos + rotate(e.q, v3(0, 0, 4));
        c.pos = circle(base, -50 + 25 * u, 44, -15);
        c.fov_y = 45 * kDeg;
        c.look_at(base - v3(0, 0, 3));
        break;
    }
    case LENS: return scene_camera(CAM_GROUND, w, e);
    case TOWER: return scene_camera(CAM_TOWER, w, e);
    case CATCH:  // above the arm tips, circling slowly
        c.pos = circle(v3(w.catch_x, 0, w.rail_z), -58 + 26 * u, 112, 6);
        c.fov_y = 48 * kDeg;
        c.look_at(v3(w.catch_x - 4, 0, w.rail_z - 22));
        break;
    case AROUND:  // on from the catch shot, round to the land side until the sea is behind it
        c.pos = circle(v3(12, 0, 0), -32 - 118 * ease, 125 + 95 * ease, 137 - 10 * ease);
        c.fov_y = (48 - 3 * ease) * kDeg;
        c.look_at(v3(18, 0, 109 - 32 * ease));
        break;
    case SHORE:  // low over the breakers, looking back at the tower
        c.pos = v3(800 - 40 * u, -400 + 150 * u, 7 + 5 * u);
        c.fov_y = 30 * kDeg;
        c.look_at(v3(20, 10, 70));
        break;
    case AERIAL:  // rising and drawing back over the Gulf
        c.pos = v3(430 + 620 * ease, 330 + 260 * ease, 130 + 270 * ease);
        c.fov_y = 42 * kDeg;
        c.look_at(v3(10, 0, 60));
        break;
    }
    c.pos.z = maxf(c.pos.z, 3);
    return c;
}
