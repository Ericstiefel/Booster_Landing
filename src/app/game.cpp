#include "app/game.h"
#include "app/capture.h"
#include "app/view.h"
#include "sim/agent.h"
#include "sim/player.h"
#include <chrono>
#include <cstdio>
#include <cstring>

static const V3 kWhite = {0.92f, 0.94f, 0.96f}, kDim = {0.60f, 0.65f, 0.70f};
static const V3 kGreen = {0.35f, 0.90f, 0.45f}, kRed = {1.0f, 0.40f, 0.35f}, kAmber = {1.0f, 0.75f, 0.30f};

static std::string fmt(const char* f, float a = 0, float b = 0) {
    char s[160];
    std::snprintf(s, sizeof s, f, a, b);
    return s;
}

// Flies a copy ahead with the arrows released.
static V3 let_go(const SimConfig& c, EnvState e, Stick k) {
    k.x = k.y = 0;
    for (int i = 0; i < 600 && e.outcome == RUNNING; ++i) step_env(c, e, player(c, e, k));
    return e.pos + rotate(e.q, v3(0, 0, c.world.pin_z));
}

// Everything the display needs to know about the attempt.
struct Status {
    EnvState e;
    Flight f;
    Stick stick;
    Approach at;
    V3 stop;          // where it would come to rest sideways if you let go now
    std::string way;  // the arrow keys to hold for the catch point
    float height;     // pins above the rails
    float err;        // sideways distance to the catch point
    float fall, side; // speeds
    float arm_heat;   // 0..1
};
static Status read_status(const SimConfig& c, const EnvState& e, const Stick& stick, V3 right) {
    Status s;
    s.e = e;
    s.f = read_flight(c, e);
    s.stick = stick;
    s.at = read_approach(c, e, s.f);
    V3 pins = e.pos + s.f.up * c.world.pin_z;
    s.height = pins.z - c.world.rail_z;
    s.err = sqrtf((pins.x - c.world.catch_x) * (pins.x - c.world.catch_x) + pins.y * pins.y);
    s.fall = -s.f.vel.z;
    s.side = sqrtf(s.f.vel.x * s.f.vel.x + s.f.vel.y * s.f.vel.y);
    s.arm_heat = heat_share(c, e, 0, 2);
    s.stop = let_go(c, e, stick);
    // Judge by where it will stop, not where it is: that is what the keys change.
    V3 d = v3(c.world.catch_x, 0, 0) - s.stop;
    float u = d.x * right.x + d.y * right.y, v = -d.x * right.y + d.y * right.x, dead = 8;
    if (u > dead) s.way += "RIGHT ";
    if (u < -dead) s.way += "LEFT ";
    if (v > dead) s.way += "UP ";
    if (v < -dead) s.way += "DOWN ";
    s.way = s.way.empty() ? "Let go: it will stop over the arms" : "Hold " + s.way;
    return s;
}

// The one thing worth knowing right now.
static std::string advice(const SimConfig& c, const Status& s, V3& color) {
    const EnvState& e = s.e;
    const bool help = s.stick.assist, lit = e.phase != PH_COAST;
    color = kAmber;
    if (e.phase == PH_RESTING) { color = kGreen; return "On the arms - hold still"; }
    if (e.f.prop <= 0) { color = kRed; return "Out of propellant"; }
    if (!help) {
        float spare = s.height - 25 - stopping_distance(c, e, s.f);  // leaves room to line up
        if (s.height > 0 && s.fall > 40 && spare < 0) {
            color = kRed;
            if (!lit) return "BRAKE NOW: Space";
            if (s.stick.power < 0.9f) return "TOO FAST: hold W";
        }
        if (!lit) return s.height < 0 ? "Engines are off: Space" : spare < 2.0f * s.fall ? "Get ready to brake (Space)" : "Falling. Steer with the arrows";
    }
    if (heat_share(c, e, 2, kHeatZones) > 0.4f) { color = kRed; return "Your exhaust is burning the tower: move away"; }
    if (s.arm_heat > 0.4f) { color = kRed; return help && s.at.lined ? "The arms are getting hot: hold S to land" : "Your exhaust is burning the arms: move or land"; }
    if (e.f.prop < 12000) { color = kRed; return help && s.at.lined ? "Low on propellant: hold S to land" : "Low on propellant"; }
    if (help) {
        if (s.at.lined) { color = kGreen; return "LINED UP: hold S to come down"; }
        if (s.at.locked) { color = kGreen; return "LOCKED ON: it is lining itself up"; }
        return s.way + fmt("   %.0f m to the arms", s.err);
    }
    if (s.height < -2) return "Below the arms: climb back up";
    if (s.fall < -8) return "Climbing: hold S for less power";
    if (e.phase == PH_BURN13 && s.fall < 40) return "Slow enough: hold S for 3 engines";
    if (s.height < 100 && s.fall < 30) {
        if (s.err > 10) return fmt("Move over the arms: %.0f m to go", s.err);
        if (s.err > 3) return "Let go of the arrows: it lines itself up";
        color = kGreen;
        return s.fall > 2.5f && s.height < 6 ? "Slower! Touch down under 3 m/s" : "Lined up: come down gently";
    }
    return "";
}

static std::string verdict(const SimConfig& c, const EnvState& e) {
    switch (e.outcome) {
    case CAUGHT: return fmt("Touched down at %.1f m/s with %.0f t of propellant left", e.f.impact, e.f.prop / 1000);
    case CRASH_GROUND: return e.f.prop <= 0 ? "Ran out of propellant and hit the ground" : "Hit the ground";
    case CRASH_TOWER: return "Flew into the tower";
    case CRASH_MOUNT: return "Hit the launch mount";
    case CRASH_ARMS: return e.f.impact > c.contact.max_touchdown ? fmt("Landed too hard: %.1f m/s, the limit is %.0f", e.f.impact, c.contact.max_touchdown)
                                                                 : "Struck the arms";
    case BURNED_TOWER: return "Your exhaust melted the steel";
    case TIMEOUT: return "Out of time";
    }
    return "";
}

class GameHud {
public:
    GameHud(Renderer& r, int w, int h) : r_(r), w_((float)w), h_((float)h), lh_(r.char_h() + 3) {}

    void centred(float y, const std::string& s, V3 c, float scale = 1) {
        r_.text(0.5f * (w_ - s.size() * r_.char_w() * scale), y, s, c, scale);
    }
    void banner(float y, const std::string& s, V3 c, float scale) {
        float width = s.size() * r_.char_w() * scale + 32;
        r_.panel(0.5f * (w_ - width), y - 8, width, r_.char_h() * scale + 16, 0.62f);
        centred(y, s, c, scale);
    }

    void numbers(const SimConfig& c, const Status& s, int attempt) {
        const EnvState& e = s.e;
        r_.panel(12, 12, 31 * r_.char_w(), 11.5f * lh_ + 24, 0.62f);
        float y = 24;
        auto row = [&](const std::string& t, V3 col) { r_.text(26, y, t, col); y += lh_; };
        row(fmt("Attempt %.0f, ", (float)attempt) + level_name(c.level), kDim);
        y += 0.5f * lh_;
        row(fmt("Above the arms %7.0f m", s.height), kWhite);
        row(fmt(s.fall >= 0 ? "Falling       %8.1f m/s" : "Climbing      %8.1f m/s", fabsf(s.fall)), s.height < 15 && s.fall > 3 ? kRed : kWhite);
        row(fmt("Sideways      %8.1f m/s", s.side), kWhite);
        row(fmt("To catch point %7.0f m", s.err), s.err < 3 ? kGreen : kWhite);
        row(fmt("Lean          %8.1f deg", acosf(clampf(s.f.up.z, -1, 1)) / kDeg), kWhite);
        int lit = 0;
        for (float l : e.f.level) lit += l > 0.01f;
        row(fmt("Engines lit    %7.0f", (float)lit) + (s.f.alive < kEngines ? fmt(", %.0f dead", (float)(kEngines - s.f.alive)) : ""), s.f.alive < kEngines ? kRed : lit ? kAmber : kDim);
        row(fmt("Propellant    %8.1f t", e.f.prop / 1000), e.f.prop < 12000 ? kRed : kWhite);
        V3 wind = mean_wind(c.wind, e.f, e.pos.z) + e.f.gust;
        row(fmt("Wind          %8.0f mph", sqrtf(wind.x * wind.x + wind.y * wind.y) / kMph), kWhite);
        float arms = maxf(e.f.temp[0], e.f.temp[1]);
        row(fmt("Arm steel     %8.0f C", arms), s.arm_heat > 0.4f ? kRed : s.arm_heat > 0.1f ? kAmber : kWhite);
        row(fmt("Time          %8.1f s", e.step * c.dt), kDim);
    }

    // Height and distance in the middle of the view, where the eyes already are.
    void middle(const Status& s) {
        std::string up = fmt(s.height < -0.5f ? "%.0f m below" : "%.0f m", fabsf(s.height)), side = fmt("%.0f m to side", s.err);
        float wide = maxf(up.size() * 2.0f, (float)side.size()) * r_.char_w() + 20, y = 0.5f * h_ - 1.5f * lh_;
        r_.panel(0.5f * (w_ - wide), y - 6, wide, 3.2f * lh_ + 8, 0.40f);
        centred(y, up, s.height < -0.5f ? kRed : kWhite, 2);
        centred(y + 2.1f * lh_, side, s.err < 3 ? kGreen : kWhite);
    }

    // The power lever: three engines on the left half, all 13 on the right.
    void lever(const SimConfig& c, const Status& s) {
        const float width = minf(480, w_ - 40), x = 0.5f * (w_ - width), y = h_ - 96, tall = 20;
        r_.panel(x - 14, y - lh_ - 12, width + 28, tall + 2 * lh_ + 24, 0.62f);
        float run = s.f.thrust / (kEngines * engine_thrust(c.vehicle, 1, s.f.pressure));
        const bool cut = s.e.phase == PH_RESTING, lit = s.e.phase != PH_COAST;
        centred(y - lh_ - 4, cut ? std::string("ENGINES CUT") : !lit ? std::string(s.stick.assist ? "FALLING - it brakes by itself, W brakes now" : "ENGINES OFF - W or Space to light")
                             : s.stick.assist ? (s.stick.trim > 0 ? "MORE POWER" : s.stick.trim < 0 ? "LESS POWER" : "POWER") + fmt("   thrust %.0f %%", 100 * run)
                                              : fmt("MANUAL ") + fmt("POWER %.0f %%   thrust %.0f %%", 100 * s.stick.power, 100 * run),
                cut ? kDim : lit ? kWhite : kAmber);
        r_.bar(x, y, width, tall, {0.25f, 0.28f, 0.32f}, 0.8f);
        float at = s.stick.assist ? (lit ? hand_over(s.e) : 0.0f) : s.stick.power;
        V3 fire = lit ? kAmber : kDim;
        if (!cut) r_.bar(x, y, width * at, tall, fire, lit ? 0.95f : 0.5f);
        r_.bar(x + 0.5f * width - 1, y - 3, 2, tall + 6, kWhite);
        float hold = x + width * clampf(hover_power(c, s.f), 0, 0.5f);
        r_.bar(hold - 1.5f, y - 3, 3, tall + 6, kGreen);
        float below = y + tall + 3;
        r_.text(x, below, "3 engines", kDim);
        r_.text(clampf(hold - 2.5f * r_.char_w(), x + 10 * r_.char_w(), x + 0.5f * width - 6 * r_.char_w()), below, "hover", kGreen);
        r_.text(x + 0.5f * width + 8, below, "all 13 engines", kDim);
    }
    // The lever setting that matches what the engines are doing.
    static float hand_over(const EnvState& e) {
        float sum = 0;
        int lit = 0;
        for (float l : e.f.level) if (l > 0.01f) { sum += clampf((l - 0.4f) / 0.6f, 0, 1); ++lit; }
        float u = lit ? sum / lit : 0.25f;
        return e.phase == PH_BURN13 ? 0.505f + 0.495f * u : 0.5f * u;
    }

    // Seen from above and turned like the camera, so the arrows match it.
    void map(const SimConfig& c, const Status& s, V3 right) {
        const float size = 210, x = 12, y = h_ - size - lh_ - 22, range = maxf(45, 1.25f * s.err);
        r_.panel(x, y, size, size, 0.62f);
        V3 fwd = v3(-right.y, right.x, 0), centre = v3(c.world.catch_x, 0, 0);
        auto dot_at = [&](V3 p, float half, V3 col) {
            p = p - centre;
            float u = dot(p, right) / range, v = dot(p, fwd) / range;
            if (fabsf(u) > 0.97f || fabsf(v) > 0.97f) return;
            r_.bar(x + 0.5f * size * (1 + u) - half, y + 0.5f * size * (1 - v) - half, 2 * half, 2 * half, col);
        };
        const float m2px = 0.5f * size / range;
        dot_at(v3(0, 0, 0), maxf(2.5f, c.world.tower_half_width * m2px), kDim);
        for (int side = -1; side <= 1; side += 2)
            for (int i = 0; i <= 20; ++i)
                dot_at(v3(c.world.hinge_x, side * c.world.hinge_y, 0) + arm_dir((float)side, s.e.arm_angle) * (c.world.arm_length * i / 20), maxf(1, 0.8f * m2px), kDim);
        dot_at(centre, 3, kGreen);
        V3 p = s.e.pos + s.f.up * c.world.pin_z;
        for (int i = 1; i < 12; ++i) dot_at(p + (s.stop - p) * (i / 12.0f), 1, kWhite);
        dot_at(s.stop, 4, kWhite);  // where it stops if you let go
        dot_at(s.e.pos, maxf(2, 0.6f * c.world.booster_radius * m2px), kRed);
        dot_at(p, maxf(3, 0.8f * c.world.booster_radius * m2px), kAmber);
        r_.text(x + 8, y + 5, fmt("%.0f m across", 2 * range), kDim);
    }

    // Points out the catch point, at the edge of the view if it is out of sight.
    void marker(const SimConfig& c, const Status& s, const Camera& cam) {
        V3 d = v3(c.world.catch_x, 0, s.e.carriage_z) - cam.pos, right = cam.right(), up = cross(right, cam.fwd);
        float z = dot(d, cam.fwd), t = tanf(0.5f * cam.fov_y), a = w_ / h_;
        float u = dot(d, right) / (t * a), v = dot(d, up) / t;
        bool inside = z > 1 && fabsf(u) < 0.94f * z && fabsf(v) < 0.80f * z;
        if (inside) { u /= z; v /= z; }
        else { float k = 1 / maxf(maxf(fabsf(u) / 0.90f, fabsf(v) / 0.76f), 1e-3f); u *= k; v *= k; }
        float px = 0.5f * w_ * (1 + u), py = 0.5f * h_ * (1 - v);
        const float arm = 12;
        if (inside) for (int i = -1; i <= 1; i += 2) {
            r_.bar(px + i * arm - 1, py - arm, 2, 2 * arm, kGreen, 0.9f);
            r_.bar(px - arm, py + i * arm - 1, 2 * arm, 2, kGreen, 0.9f);
        }
        if (inside) return;  // the beam and the number in the middle say the rest
        std::string tag = fmt("< catch %.0f m >", sqrtf(s.height * s.height + s.err * s.err));
        float tx = clampf(px - 0.5f * tag.size() * r_.char_w(), 8, w_ - tag.size() * r_.char_w() - 8);
        r_.panel(tx - 4, py + arm + 2, tag.size() * r_.char_w() + 8, r_.char_h() + 4, 0.62f);
        r_.text(tx, py + arm + 4, tag, kGreen);
    }

    void controls(float y) {
        static const char* rows[] = {
            "Arrows         fly that way, as seen on screen; let go to stop",
            "S              less power: come down",
            "W              more power: brake, or climb back up",
            "H              full manual: the throttle is yours, Space lights engines",
            "Drag, wheel    look around, zoom       C  face the tower",
            "1-8            other cameras           [ ]  slow motion",
            "R  try again   N  new weather   L  level   P  pause",
            "G  watch the autopilot fly      F3  save a video   Esc  quit"};
        const float width = 78 * r_.char_w(), x = 0.5f * (w_ - width);
        r_.panel(x, y, width, 12.5f * lh_ + 24, 0.78f);
        y += 14;
        centred(y, "Catch the booster", kWhite, 1.5f);
        y += 2 * lh_;
        for (auto s : rows) { r_.text(x + 18, y, s, kWhite); y += lh_; }
        y += 0.5f * lh_;
        centred(y, "It brakes by itself. Put the white dot on the green one, then hold S.", kDim);
        y += 1.2f * lh_;
        centred(y, "Press any flight key to start", kGreen);
    }

private:
    Renderer& r_;
    float w_, h_, lh_;
};

bool run_game(SimConfig& cfg, unsigned seed, Window& win, Renderer& ren) {
    Recording rec;
    EnvState e;
    Stick stick;
    SteelMap steel;
    Orbit orbit;
    Director director;
    int cam = CAM_ORBIT, attempt = 0;
    float t = 0, speed = 1, notice_left = 0;
    bool started = false, paused = false, telemetry = false;
    std::string notice;
    auto say = [&](const std::string& s) { notice = s; notice_left = 5; std::puts(s.c_str()); };
    auto restart = [&] {
        set_player(cfg);
        rec.cfg = cfg;
        std::memset(&e, 0, sizeof e);
        reset_env(cfg, e, attempt, seed);
        rec.frames.assign(1, e);
        bool assist = stick.assist;
        stick = Stick();
        stick.assist = assist;
        steel = SteelMap();
        director = Director();
        orbit.face_tower(cfg.world, e);
        t = 0;
        paused = false;
    };
    restart();

    auto last = std::chrono::steady_clock::now();
    while (win.open) {
        win.poll();
        auto now = std::chrono::steady_clock::now();
        float dt = minf(std::chrono::duration<float>(now - last).count(), 0.1f);
        last = now;
        const bool* hit = win.pressed;
        auto axis = [&](int a, int b) { return (win.down[a] ? 1.0f : 0.0f) - (win.down[b] ? 1.0f : 0.0f); };

        if (hit[VK_ESCAPE]) return false;
        if (hit['G']) return true;
        if (hit['L']) { set_level(cfg, (cfg.level + 1) % LEVEL_COUNT); restart(); }
        if (hit['N']) { ++attempt; restart(); }
        if (hit['R']) restart();
        if (hit['P'] && started) paused = !paused;
        if (hit[VK_F1]) telemetry = !telemetry;
        if (hit[VK_OEM_4]) speed = maxf(speed * 0.5f, 0.125f);
        if (hit[VK_OEM_6]) speed = minf(speed * 2.0f, 2.0f);

        const bool flying = e.outcome == RUNNING && !paused;
        if (!started)
            for (int k : {VK_LEFT, VK_RIGHT, VK_UP, VK_DOWN, VK_SPACE, (int)'W', (int)'S', (int)'H'}) started |= hit[k];
        if (flying && started) {
            if (hit[VK_SPACE]) {
                stick.burn = stick.assist || !stick.burn;
                if (stick.burn && stick.power <= 0) stick.power = hover_power(cfg, read_flight(cfg, e));
            }
            if (hit['H']) {
                if (stick.assist && e.phase != PH_COAST) { stick.burn = true; stick.power = GameHud::hand_over(e); }
                stick.assist = !stick.assist;
            }
        }

        EnvState shown = rec.sample(t);
        for (int k = 0; k < CAM_COUNT; ++k) if (hit['1' + k]) {
            cam = k == CAM_FREE ? CAM_ORBIT : k;  // W and S are the throttle here
            director = Director();
        }
        if (hit['C']) { cam = CAM_ORBIT; orbit.face_tower(cfg.world, shown); }
        auto look = [&](const EnvState& s) {
            return cam == CAM_ORBIT ? orbit.view(cfg.world, s) : scene_camera(cam == CAM_AUTO ? director.pick(cfg.world, s, t) : cam, cfg.world, s);
        };
        Camera view = look(shown);
        if (win.mouse_dx != 0 || win.mouse_dy != 0 || win.wheel != 0) {
            if (cam != CAM_ORBIT) orbit.take_over(view, cfg.world, shown);
            cam = CAM_ORBIT;
            orbit.drag(win.mouse_dx, win.mouse_dy, win.wheel);
            view = look(shown);
        }

        // The arrows follow the screen: up is away from the camera.
        V3 right = view.right();
        float flat = maxf(sqrtf(right.x * right.x + right.y * right.y), 1e-3f);
        right = v3(right.x / flat, right.y / flat, 0);
        float kx = axis(VK_RIGHT, VK_LEFT), ky = axis(VK_UP, VK_DOWN), both = kx != 0 && ky != 0 ? 0.7071f : 1.0f;
        stick.x = (right.x * kx - right.y * ky) * both;
        stick.y = (right.y * kx + right.x * ky) * both;
        float ws = axis('W', 'S');
        stick.trim = ws;
        if (flying && started && !stick.assist && ws != 0) {
            // Going up, it stops at full power on three engines until W is pressed again.
            float top = stick.power <= 0.5f && !hit['W'] ? 0.5f : 1.0f;
            if (hit['W'] && stick.power == 0.5f) stick.power = 0.505f;
            stick.power = clampf(stick.power + 0.45f * ws * dt * speed, 0, top);
            // Engines cannot run below 40 %, so the bottom of the lever shuts them down.
            if (ws > 0) stick.burn = true;
            else if (stick.power <= 0) stick.burn = false;
        }

        if (started && !paused) t += dt * speed;
        while (e.outcome == RUNNING && e.step * cfg.dt < t) {
            step_env(cfg, e, player(cfg, e, stick));
            rec.frames.push_back(e);
        }
        if (win.width < 8 || win.height < 8) { Sleep(20); continue; }  // minimised
        if (hit[VK_F3]) say(start_capture(rec));
        shown = rec.sample(t);
        view = look(shown);
        steel.seek(rec, t);
        ren.draw(shown, steel, view, t, win.width, win.height);
        ren.beam(v3(cfg.world.catch_x, 0, cfg.world.rail_z), view);

        const Status s = read_status(cfg, shown, stick, right);
        GameHud hud(ren, win.width, win.height);
        const float h = (float)win.height, mid = 26;
        notice_left -= dt;
        if (telemetry) {
            HudInfo info;
            info.cam = cam; info.speed = speed; info.paused = paused;
            draw_hud(ren, cfg, shown, info, win.width, win.height);
        } else {
            hud.numbers(cfg, s, attempt + 1);
            hud.map(cfg, s, right);
        }
        hud.marker(cfg, s, view);
        hud.lever(cfg, s);
        if (started && shown.outcome == RUNNING && cam != CAM_ONBOARD) hud.middle(s);
        if (!started) hud.controls(0.22f * h);
        else if (shown.outcome != RUNNING) {
            bool won = shown.outcome == CAUGHT;
            hud.banner(mid, won ? "CAUGHT!" : "LOST", won ? kGreen : kRed, 3);
            hud.banner(mid + 80, verdict(cfg, shown), kWhite, 1);
            hud.banner(mid + 120, fmt("Score %.1f     R try again   N new weather   L level   F3 save a video", score(cfg, shown)), kDim, 1);
        } else if (paused) hud.banner(mid, "PAUSED", kWhite, 2);
        else {
            V3 col;
            std::string tip = advice(cfg, s, col);
            if (!tip.empty()) hud.banner(26, tip, col, 1.5f);
        }
        std::string foot = notice_left > 0 ? notice
            : "Arrows steer  S down  W up  H manual/assisted  Drag look  C face tower  R retry  N new  L level  P pause  F1 telemetry  G autopilot";
        if (speed != 1) foot = fmt("%.3gx speed   ", speed) + foot;
        ren.panel(0, h - ren.char_h() - 11, (float)win.width, ren.char_h() + 11, 0.55f);
        ren.text(12, h - ren.char_h() - 5, foot, notice_left > 0 ? kWhite : kDim);
        ren.flush_overlay();
        if (hit[VK_F2]) say(save_shot(ren));
        ren.present(win.width, win.height);
        win.swap();
    }
    return false;
}
