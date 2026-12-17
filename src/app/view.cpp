#include "app/view.h"
#include "sim/agent.h"
#include <cstdio>
#include <cstring>

static const char* kNames[CAM_COUNT] = {"tower", "chase", "onboard", "catch", "free", "auto", "ground", "orbit"};
const char* camera_name(int m) { return kNames[m]; }
int camera_from_name(const char* n) {
    for (int k = 0; k < CAM_COUNT; ++k) if (!std::strcmp(n, kNames[k])) return k;
    return -1;
}

static V3 middle(const WorldConfig& w, const EnvState& e) { return e.pos + rotate(e.q, v3(0, 0, 0.5f * w.booster_length)); }

Camera Orbit::view(const WorldConfig& w, const EnvState& e, float ground) const {
    Camera c;
    V3 mid = middle(w, e), f = v3(cosf(pitch) * cosf(yaw), cosf(pitch) * sinf(yaw), sinf(pitch));
    c.pos = mid - f * dist;
    c.pos.z = maxf(c.pos.z, ground + 2);
    c.fov_y = 50 * kDeg;
    c.look_at(mid);
    return c;
}
void Orbit::face_tower(const WorldConfig& w, const EnvState& e) {
    float x = w.catch_x - e.pos.x, y = -e.pos.y;
    *this = Orbit();
    yaw = x * x + y * y > 30 * 30 ? atan2f(y, x) : kPi;  // right above it: look in from the sea
}
void Orbit::take_over(const Camera& c, const WorldConfig& w, const EnvState& e) {
    V3 d = middle(w, e) - c.pos;
    dist = clampf(length(d), 60, 900);
    yaw = atan2f(d.y, d.x);
    pitch = asinf(clampf(d.z / maxf(length(d), 1), -0.99f, 0.99f));
    drag(0, 0, 0);
}
void Orbit::drag(float dx, float dy, float wheel) {
    yaw -= dx * 0.005f;
    pitch = clampf(pitch - dy * 0.005f, -1.5f, 1.2f);
    dist = clampf(dist * powf(0.88f, wheel), 40, 2000);
}

Camera scene_camera(int mode, const WorldConfig& w, const EnvState& e) {
    Camera c;
    V3 mid = middle(w, e);
    switch (mode) {
    case CAM_CHASE:
        c.pos = mid + v3(75, -95, 45);
        c.pos.z = maxf(c.pos.z, 3);
        c.look_at(mid);
        break;
    case CAM_ONBOARD: {
        // Mounted under the interstage, looking down the body.
        V3 out = rotate(e.q, normalize(v3(1, -0.35f, 0)));
        c.pos = e.pos + rotate(e.q, v3(0, 0, w.pin_z - 3)) + out * (w.booster_radius + 1.6f);
        c.fov_y = 75 * kDeg;
        c.look_at(e.pos + out * (w.booster_radius + 9), out);
        break;
    }
    case CAM_GROUND: {
        // A long lens on a tripod in the dunes, following the booster down.
        c.pos = v3(330, -640, 5);
        float away = length(mid - c.pos), size = 2 * atanf(0.5f * w.booster_length / away), t = e.step * 0.01f;
        c.fov_y = clampf(size * 3.4f, 3 * kDeg, 45 * kDeg);
        // The operator lags and wobbles a little.
        V3 off = v3(sinf(t * 1.7f) + 0.5f * sinf(t * 4.1f), 0, sinf(t * 2.3f + 1) + 0.4f * sinf(t * 5.3f)) * (0.010f * c.fov_y * away);
        c.look_at(mid - v3(0, 0, 0.25f * w.booster_length) + off);
        break;
    }
    case CAM_ORBIT: {
        Orbit o;
        o.face_tower(w, e);
        return o.view(w, e);
    }
    case CAM_CATCH:
        c.pos = v3(w.catch_x + 42, -34, w.rail_z + 20);
        c.look_at(v3(w.catch_x - 6, 0, w.rail_z - 4));
        break;
    default: {
        // Frame the tower and the booster together, widening as they separate.
        c.pos = v3(210, -230, 14);
        V3 a = normalize(v3(0, 0, 78) - c.pos), b = normalize(mid - c.pos);
        float apart = acosf(clampf(dot(a, b), -1, 1));
        c.fov_y = clampf(0.9f * apart + 32 * kDeg, 42 * kDeg, 85 * kDeg);
        c.look_at(c.pos + a + b);
        break;
    }
    }
    return c;
}

int Director::pick(const WorldConfig& w, const EnvState& e, float t) {
    V3 p = e.pos + rotate(e.q, v3(0, 0, w.pin_z));
    float above = p.z - w.rail_z, dx = p.x - w.catch_x;
    bool lined_up = dx * dx + p.y * p.y < 15.0f * 15.0f;
    int want = above > 9000 ? CAM_CHASE : above > 4000 ? CAM_ONBOARD :  // a speck from the ground
               above > 170 || dx > 150 ? CAM_GROUND : (above > 12 || above < -8 || !lined_up) ? CAM_TOWER : CAM_CATCH;
    // Hold each shot for a moment so the view never flickers.
    if (mode_ < 0 || (want != mode_ && t - since_ > 1.5f)) { mode_ = want; since_ = t; }
    return mode_;
}

static std::string fmt(const char* f, float a, float b = 0) {
    char s[128];
    std::snprintf(s, sizeof s, f, a, b);
    return s;
}

void draw_hud(Renderer& r, const SimConfig& cfg, const EnvState& e, const HudInfo& info, int w, int h) {
    const V3 white = v3(0.92f, 0.94f, 0.96f), dim = v3(0.60f, 0.65f, 0.70f);
    const V3 green = v3(0.35f, 0.90f, 0.45f), red = v3(1.0f, 0.40f, 0.35f), amber = v3(1.0f, 0.75f, 0.30f);
    const float lh = r.char_h() + 3, x = 26;
    float y = 24;
    r.panel(12, 12, 36 * r.char_w(), (cfg.scripted ? 17 : 18) * lh + 24, 0.62f);
    auto line = [&](const std::string& s, V3 c) { r.text(x, y, s, c); y += lh; };

    V3 up = rotate(e.q, v3(0, 0, 1));
    if (cfg.scripted) line(fmt("%.0f/%.0f  ", e.scenario + 1.0f, (float)SC_COUNT) + scenario_info(e.scenario).name, white);
    else line(fmt("Attempt %.0f, ", e.scenario + 1.0f) + level_name(cfg.level), white);
    line(outcome_name(e.outcome), e.outcome == RUNNING ? amber : e.outcome == CAUGHT ? green : red);
    if (!cfg.scripted) line(cfg.autopilot == 3 ? "Trained agent" : cfg.autopilot == 2 ? "Flown by hand" : cfg.autopilot ? phase_name(e.phase) : "No control", dim);
    y += lh * 0.5f;
    line(fmt("Time         %8.2f s", e.step * cfg.dt), white);
    line(fmt("Base height  %8.1f m", e.pos.z), white);
    line(fmt("Vert. speed  %8.1f m/s", e.vel.z), white);
    line(fmt("Horiz. speed %8.1f m/s", sqrtf(e.vel.x * e.vel.x + e.vel.y * e.vel.y)), white);
    line(fmt("Tilt         %8.1f deg", acosf(clampf(up.z, -1, 1)) / kDeg), white);
    line(fmt("Arm opening  %8.1f deg", e.arm_angle / kDeg), white);
    line(fmt("Rail height  %8.1f m", e.carriage_z), white);
    y += lh * 0.5f;
    const CatchConfig& q = cfg.rule;
    const struct { int bit; std::string name; } cond[] = {
        {COND_PINS, "Pins over rails"},
        {COND_HEIGHT, cfg.scripted ? fmt("Height within %.2g m", q.max_height_err) : "Resting on rails"},
        {COND_SPEED, fmt("Speed under %.2g m/s", q.max_speed)},
        {COND_TILT, fmt("Tilt under %.2g deg", q.max_tilt / kDeg)},
        {COND_RATE, fmt("Spin under %.2g deg/s", q.max_rate / kDeg)}};
    for (auto& c : cond) {
        bool ok = (e.cond & c.bit) != 0;
        line((ok ? "[x] " : "[ ] ") + c.name, ok ? green : dim);
    }
    float held = e.hold_steps * cfg.dt;
    line(fmt("Held %.2f / %.2f s", held, q.hold_time), held > 0 ? green : dim);
    line(std::string("Camera: ") + (info.cam_name ? info.cam_name : camera_name(info.cam)) + fmt("  %.3gx", info.speed) + (info.paused ? "  PAUSED" : ""), dim);

    if (!cfg.scripted) {
        const float width = 34 * r.char_w(), left = w - width - 12;
        const FlightState& f = e.f;
        const float map = 8.5f * lh;  // height of the engine diagram
        r.panel(left, 12, width, 14 * lh + map + 24, 0.62f);
        y = 24;
        auto row = [&](const std::string& s, V3 c) { r.text(left + 14, y, s, c); y += lh; };
        // The engines seen from above, body +x to the right. The outer 20 never light.
        int lit = 0;
        float low = 1, high = 0;
        const float zoom = 0.43f * map / cfg.vehicle.outer_radius;
        auto mark = [&](V3 p, float level, bool dead) { r.lamp(left + 0.5f * width + p.x * zoom, y + 0.5f * map - p.y * zoom, 0.40f * zoom, level, dead); };
        for (int i = 0; i < kOuterEngines; ++i) {
            float a = 2 * kPi * i / kOuterEngines;
            mark(v3(cosf(a), sinf(a), 0) * cfg.vehicle.outer_radius, 0, false);
        }
        for (int i = 0; i < kEngines; ++i) {
            float L = f.level[i];
            if (L > 0.01f) { ++lit; low = minf(low, L); high = maxf(high, L); }
            mark(engine_pos(cfg.vehicle, i), L, !engine_ok(e, i));
        }
        y += map;
        row(fmt("Engines      %5.0f of %.0f", (float)lit, (float)(kEngines + kOuterEngines)), lit ? amber : dim);
        row(lit ? fmt("Throttle     %5.0f to %.0f %%", low * 100, high * 100) : "Throttle       off", white);
        row(fmt("Gimbal       %5.1f  %5.1f deg", f.gimbal[0] / kDeg, f.gimbal[1] / kDeg), white);
        row(fmt("North fins   %5.1f  %5.1f deg", f.fin[0] / kDeg, f.fin[1] / kDeg), white);
        row(fmt("South fins   %5.1f  %5.1f deg", f.fin[2] / kDeg, f.fin[3] / kDeg), white);
        row(fmt("Propellant   %5.1f t", f.prop / 1000), f.prop < 3000 ? red : white);
        row(fmt("Felt load    %5.1f g", f.load), white);
        y += lh * 0.5f;
        V3 wind = mean_wind(cfg.wind, f, e.pos.z) + f.gust;
        float mph = sqrtf(wind.x * wind.x + wind.y * wind.y) / kMph;
        float from = atan2f(-wind.x, -wind.y) / kDeg;
        row(fmt("Wind here    %5.0f mph from %03.0f", mph, from < 0 ? from + 360 : from), white);
        row(fmt("Tower wind   %5.0f mph", sqrtf(f.wind[0] * f.wind[0] + f.wind[1] * f.wind[1]) / kMph), white);
        row(fmt("Gust         %5.1f mph", length(f.gust) / kMph), white);
        y += lh * 0.5f;
        float arms = maxf(f.temp[0], f.temp[1]), tower = f.temp[2];
        for (int i = 3; i < kHeatZones; ++i) tower = maxf(tower, f.temp[i]);
        auto heat = [&](float t) { return t > 0.6f * cfg.heat.limit ? red : t > 100 ? amber : white; };
        row(fmt("Arm steel    %5.0f C", arms), heat(arms));
        row(fmt("Tower steel  %5.0f C", tower), heat(tower));
        row(fmt("Fails at     %5.0f C", cfg.heat.limit), dim);
    }

    // What a learning agent is paid for, and what it is losing points on.
    if (!cfg.scripted) {
        const float top = 12 + 18 * lh + 24 + 10;
        Score s = score_terms(cfg, e);
        // In a small window, leave out the lines that are at zero.
        const bool all = top + (S_COUNT + 1) * lh + 24 < h - lh - 8;
        auto shown = [&](int i) { return all || fabsf(s.v[i]) >= 0.005f; };
        int rows = 1;
        for (int i = 0; i < S_COUNT; ++i) rows += shown(i);
        r.panel(12, top, 36 * r.char_w(), rows * lh + 24, 0.62f);
        y = top + 12;
        for (int i = 0; i < S_COUNT; ++i) {
            if (!shown(i)) continue;
            std::string name = score_name(i);
            name.resize(16, ' ');
            line(name + fmt("%+8.2f", fabsf(s.v[i]) < 0.005f ? 0.0f : s.v[i]), s.v[i] > 0.005f ? green : s.v[i] < -0.5f ? red : s.v[i] < -0.005f ? amber : dim);
        }
        line(fmt("Score           %+8.2f", s.total()), white);
    }

    if (!info.help.empty()) {
        r.panel(0, h - lh - 8, (float)w, lh + 8, 0.55f);
        r.text(x, h - lh - 2, info.help, dim);
    }
    if (!info.notice.empty()) {
        r.panel(12, h - 2 * lh - 26, (info.notice.size() + 3) * r.char_w(), lh + 8, 0.62f);
        r.text(x, h - 2 * lh - 20, info.notice, white);
    }
}

Camera stand_back(Camera c, V3 at, float age, float size) {
    if (at.z < 170) at.z = 15;  // it spreads along the ground
    const float root = sqrtf(size), need = 330 * root, d = maxf(length(c.pos - at), 1.0f), s = clampf(age / 1.1f, 0.0f, 1.0f), k = s * s * (3 - 2 * s);
    V3 way = (c.pos - at) * (1 / d);
    way.z = clampf(way.z, 0.06f, 0.16f);
    way = normalize(way);
    const float away = d < need ? d + (need - d) * k : d;
    const V3 fwd = c.fwd;
    if (d < need) c.pos = at + (c.pos - at) * ((1 - k) * away / d) + way * (k * away);
    c.pos.z = maxf(c.pos.z, 2.0f);
    c.fov_y += (clampf(maxf(c.fov_y, 2 * atanf(195 * root / away)), 0.0f, 68 * kDeg) - c.fov_y) * k;
    const V3 aim = normalize(at + v3(0, 0, root * (28 + 11 * minf(age, 10.0f))) - c.pos);
    c.look_at(c.pos + normalize(fwd * (1 - k) + aim * k));
    return c;
}
