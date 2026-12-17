#include "app/game_hud.h"
#include <algorithm>
#include <cstdio>
using namespace ui;

std::string fmt(const char* f, float a, float b) {
    char s[160];
    std::snprintf(s, sizeof s, f, a, b);
    return s;
}

// The booster's lever setting that matches what the engines are doing.
static float lever_of(const EnvState& e) {
    float sum = 0;
    int lit = 0;
    for (float l : e.f.level) if (l > 0.01f) { sum += clampf((l - 0.4f) / 0.6f, 0, 1); ++lit; }
    const float u = lit ? sum / lit : 0.25f;
    return lit > 3 ? 0.505f + 0.495f * u : 0.5f * u;
}

Status read_status(const Attempt& a, const EnvState& shown, V3 stop, V3 right) {
    Status s = {};
    const EnvState& e = s.e = shown;
    const WorldConfig& w = a.world();
    s.a = &a;
    s.up = rotate(e.q, v3(0, 0, 1));
    s.pins = e.pos + s.up * w.pin_z;
    s.target = a.target();
    s.stop = stop;
    s.lean = acosf(clampf(s.up.z, -1, 1));
    V3 vel;
    for (float l : e.f.level) s.lit += l > 0.01f;
    s.burning = s.lit > 0;
    if (a.ship) {
        const MassProps m = home_mass(a.lc, e.f.prop);
        const V3 arm = s.up * m.cg;
        vel = e.vel + cross(e.omega, arm);
        const ShipApproach at = read_ship(*a.d, e, a.hands.coming);
        s.engines = 3;
        for (int i = 0; i < 3; ++i) { s.dead += !engine_ok(e, i); s.run += e.f.level[i] / 3; }
        const float full = 3 * (a.lc.orbit.thrust_sl - a.lc.home.nozzle_area * atmosphere(e.pos.z).pressure);
        s.hover = clampf(m.mass * kG0 / full, 0, 1);
        s.lever = a.stick.assist || a.agent ? s.run : a.stick.power;
        s.belly = !s.burning && s.up.z < 0.5f;
        s.flip = at.flip / maxf(-vel.z, 20.0f);
        s.locked = at.locked;
        s.err = s.belly ? fabsf(dot(s.target - stop, a.lc.site.east())) : at.err;
        s.low = 5000;
    } else {
        const Flight f = read_flight(a.cfg, e);
        const Approach at = read_approach(a.cfg, e, f);
        vel = f.vel;
        s.engines = kEngines;
        s.dead = kEngines - f.alive;
        s.run = f.thrust / (kEngines * engine_thrust(a.cfg.vehicle, 1, f.pressure));
        s.hover = clampf(hover_power(a.cfg, f), 0, 0.5f);
        s.lever = a.stick.assist || a.agent ? (s.burning ? lever_of(e) : 0.0f) : a.stick.power;
        s.locked = at.locked;
        s.err = at.err;
        s.low = 12000;
        s.arm_heat = heat_share(a.cfg, e, 0, 2);
        s.tower_heat = heat_share(a.cfg, e, 2, kHeatZones);
    }
    s.lined = a.lined();
    s.height = s.pins.z - w.rail_z;
    s.fall = -vel.z;
    s.side = sqrtf(vel.x * vel.x + vel.y * vel.y);
    const V3 wind = mean_wind(a.lc.sim.wind, e.f, e.pos.z) + e.f.gust;
    s.wind = sqrtf(wind.x * wind.x + wind.y * wind.y);
    // Judge by where it will stop, not where it is: that is what the keys change.
    const V3 d = s.target - s.stop;
    const float dead = s.belly ? 25.0f : s.height > 150 ? 8.0f : 4.0f;
    auto hold = [&](const char* name, bool on) { if (on) s.way += s.way.empty() ? name : std::string(" + ") + name; };
    if (s.belly) {  // along its length only, which is east
        const V3 east = a.lc.site.east();
        const float u = dot(d, east) * (dot(east, right) < 0 ? -1.0f : 1.0f);
        hold("RIGHT", u > dead);
        hold("LEFT", u < -dead);
    } else {
        const float u = d.x * right.x + d.y * right.y, v = -d.x * right.y + d.y * right.x;
        hold("RIGHT", u > dead);
        hold("LEFT", u < -dead);
        hold("UP", v > dead);
        hold("DOWN", v < -dead);
    }
    return s;
}

std::string advice(const Status& s, V3& color) {
    const Attempt& a = *s.a;
    const EnvState& e = s.e;
    const bool help = a.stick.assist;
    color = kAmber;
    if (e.touched) { color = kGreen; return "On the arms: hold still"; }
    if (a.agent) { color = kBlue; return "The agent is flying.  G: take over"; }
    if (e.f.prop <= 0) { color = kRed; return "Out of propellant!"; }
    if (s.belly) {
        if (s.flip < 1.2f && help) return "Here comes the flip";
        if (s.flip < 1.2f) { color = kRed; return "FLIP NOW:  Space"; }
        if (s.flip < 5) return fmt(help ? "Flips by itself in %.0f" : "Flip in %.0f:  Space", ceilf(s.flip));
        if (!s.way.empty()) return "Hold " + s.way + fmt("     %.0f m off", s.err);
        color = kGreen;
        return "On course.  Let it fall";
    }
    if (a.ship && s.up.z < 0.8f) return "Flipping...";
    if (!help && !a.ship) {
        const Flight f = read_flight(a.cfg, e);
        const float spare = s.height - 25 - stopping_distance(a.cfg, e, f);  // leaves room to line up
        if (s.height > 0 && s.fall > 40 && spare < 0) {
            color = kRed;
            if (!s.burning) return "BRAKE NOW:  Space";
            if (a.stick.power < 0.9f) return "TOO FAST:  hold W";
        }
        if (!s.burning) return s.height < 0 ? "Engines are off:  Space" : spare < 2.0f * s.fall ? "Get ready to brake (Space)" : "Falling.  Steer with the arrows";
        if (e.phase == PH_BURN13 && s.fall < 40) return "Slow enough:  hold S for 3 engines";
    }
    if (!help && a.ship && s.height > 60 && s.fall > 25 + 0.45f * s.height) { color = kRed; return "TOO FAST:  hold W"; }
    if (s.tower_heat > 0.4f) { color = kRed; return "Your exhaust is burning the tower: move away"; }
    if (s.arm_heat > 0.4f) { color = kRed; return help && s.lined ? "The arms are getting hot:  hold S to land" : "Your exhaust is burning the arms: move or land"; }
    if (e.f.prop < s.low) { color = kRed; return s.lined ? "Low on propellant:  hold S to land" : "Low on propellant!"; }
    if (help) {
        if (s.height < -1.5f && !s.lined) return "Too low for the arms: it is climbing back up";
        if (s.lined) { color = kGreen; return a.stick.trim < 0 && s.height < 30 ? "Coming down between the arms" : "LINED UP:  hold S to come down"; }
        if (s.locked) { color = kGreen; return "Locked on: it is lining itself up"; }
        if (s.way.empty()) return "Let go: it will stop over the arms";
        return "Hold " + s.way + fmt("     %.0f m to go", s.err);
    }
    if (s.height < -2) return "Below the arms: climb back up";
    if (s.fall < -8) return "Climbing:  hold S for less power";
    if (s.height < 100 && s.fall < 30) {
        if (s.err > 10) return fmt("Move over the arms: %.0f m to go", s.err);
        if (s.err > 3) return "Let go of the arrows: it lines itself up";
        color = kGreen;
        return s.fall > 2.5f && s.height < 6 ? "Slower!  Touch down under 3 m/s" : "Lined up: come down gently";
    }
    if (!s.way.empty()) return "Hold " + s.way + fmt("     %.0f m to go", s.err);
    return "";
}

std::string verdict(const Attempt& a) {
    const EnvState& e = a.e;
    switch (e.outcome) {
    case CAUGHT: return fmt("Touched down at %.1f m/s with %.0f t of propellant left", e.f.impact, e.f.prop / 1000);
    case CRASH_GROUND: return e.f.prop <= 0 ? "Ran out of propellant and fell" : "Hit the ground";
    case CRASH_TOWER: return "Flew into the tower";
    case CRASH_MOUNT: return "Hit the launch mount";
    case CRASH_ARMS: return e.f.impact > a.gentle() ? fmt("Landed too hard: %.1f m/s, the limit is %.1f", e.f.impact, a.gentle()) : "Hit the arms";
    case BURNED_TOWER: return "The exhaust melted the tower";
    default: return "Out of time";
    }
}

void GameHud::centred(float y, const std::string& s, V3 c, float scale) { r_.text(0.5f * (w_ - s.size() * r_.char_w() * scale), y, s, c, scale); }
void GameHud::banner(float y, const std::string& s, V3 c, float scale) {
    const float height = r_.char_h() * scale * 1.15f, width = r_.title_w(s, height) + 40;
    r_.panel(0.5f * (w_ - width), y - 8, width, height + 16, 0.62f);
    headline(y, s, c, height);
}
void GameHud::headline(float y, const std::string& s, V3 c, float height, float alpha) { r_.title(0.5f * (w_ - r_.title_w(s, height)), y, s, c, height, alpha); }

void GameHud::numbers(const Status& s, const std::string& name) {
    const EnvState& e = s.e;
    r_.panel(12, 12, 31 * r_.char_w(), 10.5f * lh_ + 24, 0.62f);
    float y = 24;
    auto row = [&](const std::string& t, V3 col) { r_.text(26, y, t, col); y += lh_; };
    row(name, kDim);
    y += 0.5f * lh_;
    row(fmt("Above the arms %7.0f m", s.height), kWhite);
    row(fmt(s.fall >= 0 ? "Falling       %8.1f m/s" : "Climbing      %8.1f m/s", fabsf(s.fall)), s.height < 15 && s.fall > 3 ? kRed : kWhite);
    row(fmt("Sideways      %8.1f m/s", s.side), kWhite);
    row(fmt(s.belly ? "Will be off by %7.0f m" : "To catch point %7.0f m", s.err), s.err < 3 ? kGreen : kWhite);
    row(fmt("Lean          %8.1f deg", s.lean / kDeg), kWhite);
    row(fmt("Engines lit    %7.0f", (float)s.lit) + (s.dead ? fmt(", %.0f dead", (float)s.dead) : ""), s.dead ? kRed : s.lit ? kAmber : kDim);
    row(fmt("Propellant    %8.1f t", e.f.prop / 1000), e.f.prop < s.low ? kRed : kWhite);
    row(fmt("Wind          %8.0f mph", s.wind / kMph), kWhite);
    if (s.a->ship) row(fmt("Time          %8.1f s", e.step * 0.01f), kDim);
    else row(fmt("Arm steel     %8.0f C", maxf(e.f.temp[0], e.f.temp[1])), s.arm_heat > 0.4f ? kRed : s.arm_heat > 0.1f ? kAmber : kWhite);
}

void GameHud::pilot(const Status& s, bool can) {
    const bool agent = s.a->agent;
    const std::string who = agent ? "AGENT IS FLYING" : s.a->stick.assist ? "YOU ARE FLYING" : "YOU, FULL MANUAL", how = agent ? "G  take over" : can ? "G  let the agent fly" : "";
    const float width = 24 * r_.char_w(), x = w_ - width - 12, big = 1.25f * r_.char_h();
    r_.panel(x, 12, width, (how.empty() ? 1.6f : 2.7f) * lh_ + 10, 0.62f);
    r_.bar(x, 12, 4, (how.empty() ? 1.6f : 2.7f) * lh_ + 10, agent ? kBlue : kGreen);
    r_.title(x + 16, 18, who, agent ? kBlue : kGreen, big);
    if (!how.empty()) r_.text(x + 16, 22 + big, how, kDim);
}

// Height and distance right beside the vehicle, where the eyes already are.
void GameHud::middle(const Status& s) {
    const std::string up = fmt(s.height < -0.5f ? "%.0f m below" : "%.0f m", fabsf(s.height)), side = fmt(s.belly ? "%.0f m off course" : "%.0f m to side", s.err);
    const float wide = maxf(up.size() * 2.0f, (float)side.size()) * r_.char_w() + 20, y = 0.5f * h_ - 1.5f * lh_, big = 2.1f * r_.char_h(), x = 0.5f * w_ + 0.17f * h_ + (s.belly ? 0.16f * h_ : 0.0f), mid = x + 0.5f * wide;
    r_.panel(x, y - 6, wide, 3.2f * lh_ + 8, 0.50f);
    r_.title(mid - 0.5f * r_.title_w(up, big), y - 2, up, s.height < -0.5f ? kRed : kWhite, big);
    r_.text(mid - 0.5f * side.size() * r_.char_w(), y + 2.1f * lh_, side, s.err < (s.belly ? 25 : 3) ? kGreen : kWhite);
}

// The power lever. Booster: three engines on the left half, all 13 on the right. Ship: its three.
void GameHud::lever(const Status& s) {
    const Attempt& a = *s.a;
    const float width = minf(480, w_ - 40), x = 0.5f * (w_ - width), y = h_ - 96, tall = 20;
    r_.panel(x - 14, y - lh_ - 12, width + 28, tall + 2 * lh_ + 24, 0.62f);
    const bool cut = s.e.touched != 0, auto_ = a.stick.assist && !a.agent;
    std::string say;
    if (cut) say = "ENGINES CUT";
    else if (a.agent) say = fmt("AGENT'S THRUST %.0f %%", 100 * s.run);
    else if (s.belly) say = a.stick.assist ? "ON ITS BELLY - flips by itself, Space flips now" : "ON ITS BELLY - Space flips it";
    else if (!s.burning) say = auto_ ? "FALLING - it brakes by itself, W brakes now" : "ENGINES OFF - W or Space to light";
    else if (auto_) say = (a.stick.trim > 0 ? "MORE POWER" : a.stick.trim < 0 ? "LESS POWER" : "POWER") + fmt("   thrust %.0f %%", 100 * s.run);
    else say = fmt("MANUAL POWER %.0f %%   thrust %.0f %%", 100 * a.stick.power, 100 * s.run);
    centred(y - lh_ - 4, say, cut ? kDim : s.burning ? kWhite : kAmber);
    r_.bar(x, y, width, tall, {0.25f, 0.28f, 0.32f}, 0.8f);
    if (!cut) r_.bar(x, y, width * clampf(s.lever, 0, 1), tall, s.burning ? kAmber : kDim, s.burning ? 0.95f : 0.5f);
    if (!a.ship) r_.bar(x + 0.5f * width - 1, y - 3, 2, tall + 6, kWhite);
    const float hold = x + width * s.hover, below = y + tall + 3;
    r_.bar(hold - 1.5f, y - 3, 3, tall + 6, kGreen);
    const float most = a.ship ? width - 12 * r_.char_w() : 0.5f * width - 6 * r_.char_w();
    r_.text(clampf(hold - 2.5f * r_.char_w(), x + 10 * r_.char_w(), x + most), below, "hover", kGreen);
    r_.text(x, below, a.ship ? "1 engine" : "3 engines", kDim);
    if (a.ship) r_.text(x + width - 9 * r_.char_w(), below, "3 engines", kDim);
    else r_.text(x + 0.5f * width + 8, below, "all 13 engines", kDim);
}

// Seen from above and turned like the camera, so the arrows match it.
void GameHud::map(const Status& s, V3 right) {
    const WorldConfig& w = s.a->world();
    const V3 fwd = v3(-right.y, right.x, 0), centre = v3(s.target.x, s.target.y, 0), tower = s.a->tower();
    auto away = [&](V3 p) { return sqrtf((p.x - centre.x) * (p.x - centre.x) + (p.y - centre.y) * (p.y - centre.y)); };
    const float size = 210, x = 12, y = h_ - size - lh_ - 22, range = maxf(45, 1.25f * maxf(away(s.pins), away(s.stop)));
    r_.panel(x, y, size, size, 0.62f);
    auto dot_at = [&](V3 p, float half, V3 col) {
        p = p - centre;
        const float u = dot(p, right) / range, v = dot(p, fwd) / range;
        if (fabsf(u) > 0.97f || fabsf(v) > 0.97f) return;
        r_.disc(x + 0.5f * size * (1 + u), y + 0.5f * size * (1 - v), half, col);
    };
    const float m2px = 0.5f * size / range;
    dot_at(tower, maxf(3, w.tower_half_width * m2px), kDim);
    for (int side = -1; side <= 1; side += 2)
        for (int i = 0; i <= 20; ++i)
            dot_at(tower + v3(w.hinge_x, side * w.hinge_y, 0) + arm_dir((float)side, s.e.arm_angle) * (w.arm_length * i / 20), maxf(1.2f, 0.8f * m2px), kDim);
    dot_at(centre, 7, kGreen);
    dot_at(centre, 4.5f, v3(0.02f, 0.03f, 0.05f));
    for (int i = 1; i < 12; ++i) dot_at(s.pins + (s.stop - s.pins) * (i / 12.0f), 1.2f, kWhite);
    dot_at(s.e.pos, maxf(2.5f, 0.6f * w.booster_radius * m2px), kRed);
    dot_at(s.pins, maxf(3.5f, 0.8f * w.booster_radius * m2px), kAmber);
    dot_at(s.stop, 4.5f, kWhite);  // where it stops if you let go
    r_.text(x + 8, y + 5, fmt("%.0f m across", 2 * range), kDim);
}

// Points out the catch point, at the edge of the view if it is out of sight.
void GameHud::marker(const Status& s, const Camera& cam) {
    const V3 d = v3(s.target.x, s.target.y, s.e.carriage_z) - cam.pos, right = cam.right(), up = cross(right, cam.fwd);
    const float z = dot(d, cam.fwd), t = tanf(0.5f * cam.fov_y), a = w_ / h_;
    float u = dot(d, right) / (t * a), v = dot(d, up) / t;
    const bool inside = z > 1 && fabsf(u) < 0.94f * z && v > -0.72f * z && v < 0.80f * z;
    if (inside) { u /= z; v /= z; }
    else { const float k = 1 / maxf(maxf(fabsf(u) / 0.90f, v < 0 ? -v / 0.50f : v / 0.70f), 1e-3f); u *= k; v *= k; }
    const float px = 0.5f * w_ * (1 + u), py = 0.5f * h_ * (1 - v), arm = 12;
    if (inside) {
        for (int i = -1; i <= 1; i += 2) {
            r_.bar(px + i * arm - 1, py - arm, 2, 2 * arm, kGreen, 0.9f);
            r_.bar(px - arm, py + i * arm - 1, 2 * arm, 2, kGreen, 0.9f);
        }
        return;  // the beam and the number in the middle say the rest
    }
    const std::string tag = fmt("< catch %.0f m >", sqrtf(s.height * s.height + s.err * s.err));
    const float tx = clampf(px - 0.5f * tag.size() * r_.char_w(), 8, w_ - tag.size() * r_.char_w() - 8);
    r_.panel(tx - 4, py + arm + 2, tag.size() * r_.char_w() + 8, r_.char_h() + 4, 0.62f);
    r_.text(tx, py + arm + 4, tag, kGreen);
}

void GameHud::stars(float y, int n, float size) {
    for (int i = 0; i < 3; ++i) {
        const float x = 0.5f * w_ + (i - 1) * 1.5f * size;
        r_.disc(x, y, 0.60f * size, v3(0, 0, 0), 0.5f);
        r_.disc(x, y, 0.50f * size, i < n ? kAmber : v3(0.22f, 0.25f, 0.29f));
        if (i < n) r_.disc(x, y, 0.36f * size, v3(1.0f, 0.88f, 0.50f));
    }
}

void GameHud::foot(const std::string& s, V3 col) {
    r_.panel(0, h_ - r_.char_h() - 11, w_, r_.char_h() + 11, 0.55f);
    r_.text(12, h_ - r_.char_h() - 5, s, col);
}
