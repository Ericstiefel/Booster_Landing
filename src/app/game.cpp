#include "app/game.h"
#include "app/capture.h"
#include "app/game_hud.h"
#include "app/sound.h"
#include "app/video.h"
#include "render/image.h"
#include "render/window.h"
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <future>
using namespace ui;

namespace {

enum Mode { BOTH, BOOSTER_ONLY, SHIP_ONLY, MODES };
enum Screen { MENU, BRIEF, FLYING, OVER };
enum Item { PLAY_BOTH, PLAY_BOOSTER, PLAY_SHIP, WATCH, LEVEL, SOUND, QUIT, ITEMS };

// The best results so far, one line per mode and level, next to the program.
struct Best {
    int points[MODES][LEVEL_COUNT] = {};
    static std::string path() { return data_path("best_scores.txt"); }
    void load() {
        FILE* f = std::fopen(path().c_str(), "r");
        if (!f) return;
        for (int m, l, p; std::fscanf(f, "%d %d %d", &m, &l, &p) == 3;) if (m >= 0 && m < MODES && l >= 0 && l < LEVEL_COUNT) points[m][l] = p;
        std::fclose(f);
    }
    void save() const {
        FILE* f = std::fopen(path().c_str(), "w");
        if (!f) return;
        for (int m = 0; m < MODES; ++m) for (int l = 0; l < LEVEL_COUNT; ++l) std::fprintf(f, "%d %d %d\n", m, l, points[m][l]);
        std::fclose(f);
    }
};

class Game {
public:
    Game(Renderer& ren, const GameOptions& o, Sound* sound) : ren_(ren), o_(o), sound_(sound), level_(o.level) {
        best_.load();
        demo();
    }
    bool over() const { return quit_; }
    void frame(Window& win, float dt);      // one picture
    void bot(Window& win, float dt) const;  // presses the keys itself

private:
    void demo();                       // the agent flies behind the menu
    void play(Mode m, bool watch);
    void begin(bool ship);             // a round; or again
    void next();                       // after a round
    void fly(Window& win, float dt);   // keys in flight, and time
    void menu(Window& win);
    void advance(float dt);
    void look_ahead();
    EnvState shown() const { return rec_.sample(t_); }
    EnvState local(EnvState e) const { e.pos = e.pos - a_.tower(); return e; }
    Camera camera(const EnvState& e) const;
    void face();
    void draw_scene(const EnvState& e, const Camera& cam, int w, int h);
    void draw_menu(GameHud& hud, int w, int h);
    void draw_brief(GameHud& hud, int w, int h);
    void draw_over(GameHud& hud, int w, int h);
    void say(const std::string& s) { notice_ = s; notice_left_ = 5; std::puts(s.c_str()); }
    void blip(bool good = true) { if (sound_) sound_->blip(good); }
    bool started() const { return screen_ == FLYING || screen_ == OVER || screen_ == MENU; }
    V3 blast_at() const { const EnvState& e = rec_.frames.back(); return e.pos + rotate(e.q, v3(0, 0, 0.22f * a_.world().booster_length)); }

    Renderer& ren_;
    GameOptions o_;
    Sound* sound_;
    Best best_;
    Screen screen_ = MENU;
    Mode mode_ = BOTH;
    int level_, item_ = 0, weather_ = 0, demos_ = 0;
    bool quit_ = false, watch_ = false;

    Attempt a_;
    Recording rec_;               // of the attempt on screen
    Recording pad2_;              // what stands at Pad 2 while the ship flies: the booster, if it was caught
    bool parked_ = false;
    SteelMap steel_;
    float t_ = 0, ended_ = -1, speed_ = 1, clock_ = 0, over_for_ = 0;
    bool paused_ = false, telemetry_ = false, touched_ = false, record_ = false;
    int crashes_[2] = {};
    Points won_[2];

    Orbit orbit_;
    int cam_ = CAM_ORBIT;
    Camera view_;                 // the latest, for the keys and the bot
    V3 right_ = {1, 0, 0};
    V3 stop_ = {0, 0, 0}, stop_goal_ = {0, 0, 0};
    std::future<V3> looking_;
    Status status_ = {};

    std::string notice_;
    float notice_left_ = 0;
};

// ---- Rounds ----

void Game::demo() {
    screen_ = MENU;
    mode_ = BOTH;
    parked_ = false;
    crashes_[0] = crashes_[1] = 0;
    weather_ = 100 + demos_++;
    watch_ = true;
    begin(demos_ % 2 == 0);
    screen_ = MENU;
}

void Game::play(Mode m, bool watch) {
    mode_ = m;
    watch_ = watch;
    crashes_[0] = crashes_[1] = 0;
    won_[0] = won_[1] = Points();
    parked_ = false;
    weather_ = (int)(clock_ * 7) % 1000;
    record_ = false;
    begin(m == SHIP_ONLY);
}

void Game::begin(bool ship) {
    if (looking_.valid()) looking_.wait();
    looking_ = std::future<V3>();
    if (ship && !parked_) {  // nobody at Pad 2
        Attempt none;
        none.start(false, level_, weather_, o_.seed, nullptr);
        pad2_.cfg = none.cfg;
        pad2_.frames.assign(1, none.e);
    }
    a_.start(ship, level_, weather_, o_.seed, ship ? o_.ship : o_.booster);
    if (watch_) a_.give(true);
    rec_.cfg = a_.cfg;
    rec_.frames.assign(1, a_.e);
    steel_ = SteelMap();
    t_ = 0;
    ended_ = -1;
    over_for_ = 0;
    paused_ = touched_ = false;
    speed_ = 1;
    stop_ = stop_goal_ = a_.stop();
    cam_ = CAM_ORBIT;
    face();
    screen_ = BRIEF;
}

// Looks toward the tower; with the ship, from the side it glides past, so that left and right steer it.
void Game::face() {
    if (a_.ship) {
        orbit_ = Orbit();
        orbit_.yaw = a_.lc.site.turn - 0.5f * kPi;  // from the north, its bare side
        orbit_.pitch = -0.28f;
        orbit_.dist = 150;
    } else orbit_.face_tower(a_.cfg.world, a_.e);
}

void Game::next() {
    const bool caught = a_.e.outcome == CAUGHT;
    if (!caught) { begin(a_.ship); return; }
    if (mode_ == BOTH && !a_.ship) {
        pad2_ = rec_;
        parked_ = true;
        begin(true);
        return;
    }
    demo();
}

void Game::advance(float dt) {
    if (ended_ >= 0) over_for_ += dt;
    if (paused_ || screen_ == BRIEF) return;
    t_ += dt * speed_;
    while (a_.e.step * 0.01f < t_ && (a_.e.outcome == RUNNING || (a_.ship && a_.e.outcome == CAUGHT && t_ < ended_ + 15))) {
        a_.step();
        rec_.frames.push_back(a_.e);
        if (a_.e.touched && !touched_) { touched_ = true; if (sound_ && screen_ != MENU) sound_->clang(); }
        if (a_.e.outcome == RUNNING || ended_ >= 0) continue;
        ended_ = a_.e.step * 0.01f;
        if (screen_ == MENU) continue;
        screen_ = OVER;
        if (a_.lost()) {
            if (!watch_) ++crashes_[a_.ship];
            if (sound_) sound_->boom(minf(length(blast_at() - view_.pos) / 340, 1.5f));
            continue;
        }
        won_[a_.ship] = points(a_, crashes_[a_.ship]);
        const int total = won_[0].total + won_[1].total;
        if (mode_ == BOTH && !a_.ship) continue;
        int& top = best_.points[mode_][level_];
        record_ = total > top;
        if (record_) { top = total; best_.save(); }
    }
}

// Where it would stop takes a few milliseconds to work out, so that happens on the side.
void Game::look_ahead() {
    if (a_.e.outcome != RUNNING) return;
    if (looking_.valid() && looking_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) stop_goal_ = looking_.get();
    if (!looking_.valid()) looking_ = std::async(std::launch::async, [a = a_] { return a.stop(); });
    if (!sound_) stop_goal_ = looking_.get();  // without a window, the same every time
    stop_ = stop_ + (stop_goal_ - stop_) * 0.25f;
}

// ---- Keys ----

void Game::menu(Window& win) {
    const bool* hit = win.pressed;
    if (hit[VK_ESCAPE]) { quit_ = true; return; }
    const int was = item_;
    if (hit[VK_DOWN]) item_ = (item_ + 1) % ITEMS;
    if (hit[VK_UP]) item_ = (item_ + ITEMS - 1) % ITEMS;
    if (item_ != was) blip();
    const int turn = (hit[VK_RIGHT] ? 1 : 0) - (hit[VK_LEFT] ? 1 : 0);
    const bool go = hit[VK_RETURN] || hit[VK_SPACE];
    if (item_ == LEVEL && (turn || go)) { level_ = (level_ + (turn ? turn : 1) + LEVEL_COUNT) % LEVEL_COUNT; blip(); }
    if (item_ == SOUND && (turn || go) && sound_) sound_->mute(!sound_->muted());
    if (!go) return;
    if (item_ == QUIT) quit_ = true;
    if (item_ <= PLAY_SHIP) { blip(); play((Mode)item_, false); }
    if (item_ == WATCH) { blip(); play(BOTH, true); }
}

void Game::fly(Window& win, float dt) {
    const bool* hit = win.pressed;
    auto axis = [&](int a, int b) { return (win.down[a] ? 1.0f : 0.0f) - (win.down[b] ? 1.0f : 0.0f); };
    if (hit[VK_ESCAPE]) { demo(); return; }
    if (hit['N']) { ++weather_; begin(a_.ship); }
    if (hit['R']) begin(a_.ship);
    if (screen_ == OVER && over_for_ > 1 && hit[VK_RETURN]) { next(); return; }
    if (hit['P'] && screen_ == FLYING) paused_ = !paused_;
    if (hit[VK_F1]) telemetry_ = !telemetry_;
    if (hit['M'] && sound_) { sound_->mute(!sound_->muted()); say(sound_->muted() ? "Sound off" : "Sound on"); }
    if (hit[VK_OEM_4]) speed_ = maxf(speed_ * 0.5f, 0.125f);
    if (hit[VK_OEM_6]) speed_ = minf(speed_ * 2.0f, 2.0f);
    if (screen_ == BRIEF) {
        bool go = hit[VK_RETURN];
        for (int k : {VK_LEFT, VK_RIGHT, VK_UP, VK_DOWN, VK_SPACE, (int)'W', (int)'S', (int)'H', (int)'G'}) go |= hit[k];
        if (go) { screen_ = FLYING; blip(); if (hit[VK_SPACE]) return; }  // Space here only means go
    }
    Stick& k = a_.stick;
    const EnvState& e = a_.e;
    if (screen_ == FLYING && !paused_ && e.outcome == RUNNING) {
        if (hit['G']) {
            if (a_.agent) { a_.give(false); watch_ = false; blip(); }
            else if (a_.brain) { a_.give(true); blip(); }
            else say("No trained agent to hand over to: its file in policies is missing");
        }
        const bool lit = burning(e) > 0;
        if (hit['H'] && !a_.agent) {
            if (k.assist && lit) { k.burn = true; k.power = status_.lever; }
            k.assist = !k.assist;
        }
        if (hit[VK_SPACE] && !a_.agent) {
            if (a_.ship) k.burn = true;  // the flip happens once
            else {
                k.burn = k.assist || !k.burn;
                if (k.burn && k.power <= 0) k.power = hover_power(a_.cfg, read_flight(a_.cfg, e));
            }
        }
        // The arrows follow the screen: up is away from the camera.
        const float kx = axis(VK_RIGHT, VK_LEFT), ky = axis(VK_UP, VK_DOWN), both = kx != 0 && ky != 0 ? 0.7071f : 1.0f;
        k.x = (right_.x * kx - right_.y * ky) * both;
        k.y = (right_.y * kx + right_.x * ky) * both;
        const float ws = axis('W', 'S');
        k.trim = ws;
        if (a_.ship && status_.belly && k.trim > 0 && !hit['W']) k.trim = 0;  // W flips it too, but not by being held down since before
        if (!k.assist && ws != 0 && !a_.agent && !(a_.ship && status_.belly)) {
            if (a_.ship) k.power = clampf(k.power + 0.45f * ws * dt * speed_, 0.10f, 1);
            else {
                // Going up, it stops at full power on three engines until W is pressed again.
                const float top = k.power <= 0.5f && !hit['W'] ? 0.5f : 1.0f;
                if (hit['W'] && k.power == 0.5f) k.power = 0.505f;
                k.power = clampf(k.power + 0.45f * ws * dt * speed_, 0, top);
                // Engines cannot run below 40 %, so the bottom of the lever shuts them down.
                if (ws > 0) k.burn = true;
                else if (k.power <= 0) k.burn = false;
            }
        }
    }
    for (int c = 0; c < CAM_COUNT; ++c) if (hit['1' + c] && c != CAM_FREE && c != CAM_AUTO) {
        if (c == CAM_ORBIT) orbit_.take_over(view_, a_.world(), shown());
        cam_ = c;
    }
    if (hit['C']) { face(); cam_ = CAM_ORBIT; }
    if (win.mouse_dx != 0 || win.mouse_dy != 0 || win.wheel != 0) {
        if (cam_ != CAM_ORBIT) orbit_.take_over(view_, a_.world(), shown());
        cam_ = CAM_ORBIT;
        orbit_.drag(win.mouse_dx, win.mouse_dy, win.wheel);
    }
    if (hit[VK_F3]) say(a_.ship ? "Only the booster's round can be saved as a video" : start_capture(rec_));
}

// Reads the display as a person would, and presses the keys it says.
void Game::bot(Window& win, float dt) const {
    std::memset(win.down, 0, sizeof win.down);
    std::memset(win.pressed, 0, sizeof win.pressed);
    auto every = [&](float s) { return floorf((clock_ + dt) / s) != floorf(clock_ / s); };
    if (screen_ != FLYING) { win.pressed[VK_RETURN] = every(screen_ == OVER ? 6.0f : 2.5f); return; }
    for (auto& k : {std::make_pair("RIGHT", VK_RIGHT), {"LEFT", VK_LEFT}, {"UP", VK_UP}, {"DOWN", VK_DOWN}})
        win.down[k.second] = status_.way.find(k.first) != std::string::npos;
    win.down['S'] = status_.lined;
}

// ---- Picture ----

Camera Game::camera(const EnvState& e) const {
    const WorldConfig& w = a_.world();
    Camera c;
    if (cam_ == CAM_ORBIT) c = orbit_.view(w, e);
    else if (cam_ == CAM_ONBOARD && a_.ship) {  // on the bare side, along the hull to the aft flap
        auto body = [&](float x, float y, float z) { return e.pos + rotate(e.q, v3(x, y, z)); };
        c.pos = body(-6.2f, 3.8f, 27);
        c.fov_y = 46 * kDeg;
        c.look_at(body(-2.6f, 5.4f, 9), rotate(e.q, v3(-1, 0, 0)));
    } else {
        c = scene_camera(cam_, w, local(e));
        c.pos = c.pos + a_.tower();
    }
    if (a_.lost() && t_ >= ended_) c = stand_back(c, blast_at(), t_ - ended_, 1.4f);
    return c;
}

void Game::draw_scene(const EnvState& e, const Camera& cam, int w, int h) {
    const LaunchConfig& c = a_.lc;
    const bool wreck = a_.lost() && t_ >= ended_;
    FlightView v;
    ShipView u;
    EnvState pad;
    v.twin = true;
    v.place = axis_angle(v3(0, 0, 1), -c.site.turn);
    v.twin_arm = c.sim.world.arm_open_angle;
    v.twin_rail = c.sim.world.rail_z;
    if (a_.ship) {
        pad = pad2_.frames.back();
        for (int i = 0; i < 2; ++i) { pad.f.wind[i] = e.f.wind[i]; pad.f.aloft[i] = e.f.aloft[i]; }
        v.booster = &pad;
        v.show_booster = parked_;
        v.steam = false;
        v.twin_arm = e.arm_angle;
        v.twin_rail = e.carriage_z;
        u.pos = e.pos;
        u.q = e.q;
        for (int i = 0; i < 3; ++i) u.level[i] = e.f.level[i];
        for (int i = 0; i < 4; ++i) u.flap[i] = e.f.fin[i];
        u.tint = 1;
        if (!wreck) v.ship = &u;
        steel_.seek(pad2_, pad2_.duration());
        v.reach = 46;
    } else {
        v.booster = &e;
        v.show_booster = !wreck;
        steel_.seek(rec_, t_);
    }
    if (wreck) v.blasts.push_back({t_ - ended_, blast_at(), 1.4f, blast_at().z < 170});
    v.look = e.pos + rotate(e.q, v3(0, 0, 0.5f * a_.world().booster_length));
    ren_.draw(v, steel_, cam, clock_, w, h);
}

void Game::draw_menu(GameHud& hud, int w, int h) {
    const float big = 0.105f * h, row = 0.052f * h, x = 0.07f * w;
    ren_.bar(0, 0, 0.44f * w, (float)h, v3(0.02f, 0.03f, 0.05f), 0.55f);
    ren_.title(x, 0.10f * h, "Rocket Landing", kWhite, big);
    ren_.title(x, 0.10f * h + 1.1f * big, "Catch the booster. Then the ship.", kAmber, 0.036f * h);
    float y = 0.36f * h;
    for (int i = 0; i < ITEMS; ++i) {
        const int best = i <= PLAY_SHIP ? best_.points[i][level_] : 0;
        std::string s = i == PLAY_BOTH ? "Play: booster, then ship" : i == PLAY_BOOSTER ? "Booster only" : i == PLAY_SHIP ? "Ship only" : i == WATCH ? "Watch the agent"
                      : i == LEVEL ? std::string("Level:  < ") + level_name(level_) + " >" : i == SOUND ? std::string("Sound:  ") + (sound_ && !sound_->muted() ? "on" : "off") : "Quit";
        const bool on = i == item_;
        if (on) ren_.bar(x - 18, y + 0.1f * row, 5, 0.72f * row, kAmber);
        ren_.title(x, y, s, on ? kWhite : kDim, 0.85f * row);
        if (best) ren_.title(x + maxf(ren_.title_w(s, 0.85f * row) + 24, 0.22f * w), y + 0.14f * row, fmt("best %.0f", (float)best), kGreen, 0.6f * row);
        y += row * (i == PLAY_SHIP || i == WATCH ? 1.5f : 1.15f);
    }
    hud.foot("Up / Down choose   Left / Right change   Enter go   Esc quit", kDim);
}

void Game::draw_brief(GameHud& hud, int w, int h) {
    static const char* booster[] = {
        "Arrows     fly that way, as you see it; let go to stop",
        "S          come down            W   more power, climb back up",
        "It brakes by itself. Put the white dot on the green ring, then hold S."};
    static const char* ship[] = {
        "It falls on its belly: LEFT and RIGHT slide it along.",
        "Space      flip it upright on its engines. Later saves propellant;",
        "           if you wait too long it flips by itself",
        "Then       arrows move it over the arms, S comes down, W climbs"};
    static const char* both[] = {
        "G          hand over to the agent, or take over from it, at any moment",
        "H          full manual: your hand on the throttle, 25 % more points",
        "Drag, wheel  look around, zoom     C  straighten the view     P  pause",
        "R  try again     N  other weather     M  sound     Esc  menu"};
    const float lh = ren_.char_h() + 3, width = 76 * ren_.char_w(), x = 0.5f * (w - width), big = 0.06f * h;
    const int n = a_.ship ? 4 : 3;
    const float tall = big * 1.5f + (n + 4 + 2.6f) * lh + 34;
    float y = maxf(0.5f * (h - tall) - 0.04f * h, 12);
    ren_.panel(x, y, width, tall, 0.80f);
    y += 14;
    hud.headline(y, std::string(mode_ == BOTH ? a_.ship ? "Round 2:  " : "Round 1:  " : "") + (a_.ship ? "catch the ship" : "catch the booster"), kWhite, big);
    y += 1.4f * big;
    for (int i = 0; i < n; ++i) { ren_.text(x + 22, y, (a_.ship ? ship : booster)[i], kWhite); y += lh; }
    y += 0.6f * lh;
    for (const char* s : both) { ren_.text(x + 22, y, s, kDim); y += lh; }
    y += 0.6f * lh;
    hud.headline(y, watch_ ? "Enter: watch the agent.  G takes over" : "Enter, or any flight key, to start", kGreen, 1.35f * lh);
}

void Game::draw_over(GameHud& hud, int w, int h) {
    const bool won = a_.e.outcome == CAUGHT, finale = won && mode_ == BOTH && a_.ship;
    const float in = minf(1, over_for_ / 0.4f), big = 0.11f * h, small = 0.034f * h;
    float y = 0.10f * h;
    if (!won) {  // the fireball first, with nothing in front of it, and then small and out of its way
        const float show = clampf((over_for_ - 2.2f) / 0.5f, 0.0f, 1.0f), lost = 0.06f * h, line = 0.026f * h;
        if (show <= 0) return;
        y = 0.02f * h;
        ren_.panel(0.5f * w - 0.34f * h, y - 0.01f * h, 0.68f * h, 1.05f * lost + 3.0f * line, 0.50f * show);
        hud.headline(y, "LOST", kRed, lost, show);
        hud.headline(y + 1.05f * lost, verdict(a_), kWhite, line, show);
        hud.headline(y + 1.05f * lost + 1.4f * line, "Enter: try again     N: other weather     Esc: menu", kDim, 0.85f * line, show);
        return;
    }
    hud.headline(y, finale ? "BOTH CAUGHT!" : "CAUGHT!", kGreen, big, in);
    hud.headline(y + 1.05f * big, verdict(a_), kWhite, small, in);
    if (over_for_ < 1.2f) return;
    const Points& p = won_[a_.ship];
    const float lh = ren_.char_h() + 4, width = 46 * ren_.char_w();
    const int rows = 5 + (finale ? 2 : 0);
    y += 1.05f * big + 1.7f * small;
    ren_.panel(0.5f * (w - width), y, width, 1.9f * small + rows * lh + 3.4f * small, 0.72f);
    hud.stars(y + 1.1f * small, p.stars, 1.05f * small);
    y += 2.2f * small;
    auto row = [&](const char* name, const std::string& v, V3 c) {
        ren_.text(0.5f * (w - width) + 20, y, name, c);
        ren_.text(0.5f * (w + width) - 20 - v.size() * ren_.char_w(), y, v, c);
        y += lh;
    };
    row("Catch", fmt("%.0f", (float)p.caught), kWhite);
    row("Soft touch", fmt("%.0f", (float)p.soft), kWhite);
    row("Propellant saved", fmt("%.0f", (float)p.fuel), kWhite);
    static const char* worth[] = {"x 1.0", "x 1.5", "x 2.0", "x 2.5"};
    row((std::string("Level: ") + level_name(level_)).c_str(), worth[level_], kDim);
    const int lost = crashes_[a_.ship];
    row(p.flown < 0.995f ? "Share you flew yourself" : a_.stick.assist ? "Crashes before this" : "Full manual x 1.25; crashes before this",
        p.flown < 0.995f ? fmt("%.0f %%", 100 * p.flown) : lost ? fmt("-%.0f", 250.0f * lost) : std::string("none"), kDim);
    if (finale) {
        row("Booster", fmt("%.0f", (float)won_[0].total), kWhite);
        row("Ship", fmt("%.0f", (float)won_[1].total), kWhite);
    }
    const int total = finale ? won_[0].total + won_[1].total : p.total;
    hud.headline(y + 0.2f * small, fmt("%.0f points", (float)total) + (record_ && total && (mode_ != BOTH || finale) ? "   New best!" : ""), kAmber, 1.2f * small);
    hud.headline(y + 1.7f * small, mode_ == BOTH && !a_.ship ? "Enter: now the ship" : "Enter: back to the menu     R: again", kGreen, 0.85f * small);
}

void Game::frame(Window& win, float dt) {
    const bool* hit = win.pressed;
    clock_ += dt;
    if (screen_ == MENU) menu(win);
    else fly(win, dt);
    if (quit_) return;
    advance(dt);
    if (screen_ == MENU) {
        orbit_.yaw += 0.05f * dt;
        if (ended_ >= 0 && over_for_ > 9) demo();
    }
    const int w = win.width, h = win.height;
    if (w < 8 || h < 8) { Sleep(20); return; }  // minimised
    look_ahead();
    const EnvState e = shown();
    view_ = camera(e);
    const V3 r = view_.right();
    const float flat = maxf(sqrtf(r.x * r.x + r.y * r.y), 1e-3f);
    right_ = v3(r.x / flat, r.y / flat, 0);
    status_ = read_status(a_, e, stop_, right_);
    const Status& s = status_;
    if (sound_) {
        const float near_by = 1 / (1 + length(view_.pos - e.pos) / 500), quiet = screen_ == MENU ? 0.35f : 1.0f;
        const bool gone = paused_ || screen_ == BRIEF || (a_.lost() && t_ >= ended_);
        sound_->set(gone ? 0 : quiet * near_by * 1.3f * sqrtf(s.run), gone ? 0 : quiet * clampf(length(e.vel) / 350, 0, 1));
    }

    draw_scene(e, view_, w, h);
    const bool wreck = a_.lost() && t_ >= ended_;
    if (!wreck && screen_ != MENU) ren_.beam(a_.target(), view_);
    GameHud hud(ren_, w, h);
    notice_left_ -= dt;
    if (screen_ == MENU) draw_menu(hud, w, h);
    else {
        if (telemetry_ && !a_.ship) {
            HudInfo info;
            info.cam = cam_; info.speed = speed_; info.paused = paused_;
            draw_hud(ren_, a_.cfg, e, info, w, h);
        } else if (!wreck) {
            hud.numbers(s, std::string(a_.ship ? "Ship, " : "Booster, ") + level_name(level_));
            hud.map(s, right_);
            hud.pilot(s, a_.brain != nullptr);
        }
        if (screen_ == BRIEF) draw_brief(hud, w, h);
        else if (screen_ == OVER) draw_over(hud, w, h);
        else {
            hud.marker(s, view_);
            hud.lever(s);
            if (cam_ != CAM_ONBOARD) hud.middle(s);
            V3 col = kWhite;
            const std::string tip = paused_ ? "PAUSED" : advice(s, col);
            if (!tip.empty()) hud.banner(22, tip, col, 1.7f);
        }
        std::string foot = notice_left_ > 0 ? notice_
            : "Arrows steer   S down   W up   " + std::string(a_.ship ? "Space flip   " : "") + "G agent   H manual   Drag look   C straighten   R retry   N weather   P pause   Esc menu";
        if (speed_ != 1) foot = fmt("%.3gx speed   ", speed_) + foot;
        hud.foot(foot, notice_left_ > 0 ? kWhite : kDim);
    }
    ren_.flush_overlay();
    if (hit[VK_F2]) say(save_shot(ren_));
}

// "2:ENTER 5-7.5:LEFT": a key pressed at a moment, or held down for a while.
struct Press { float from, to; int key; };
std::vector<Press> read_keys(const std::string& text) {
    static const struct { const char* name; int key; } names[] = {{"ENTER", VK_RETURN}, {"SPACE", VK_SPACE}, {"LEFT", VK_LEFT}, {"RIGHT", VK_RIGHT}, {"UP", VK_UP}, {"DOWN", VK_DOWN}, {"ESC", VK_ESCAPE}, {"F1", VK_F1}};
    std::vector<Press> all;
    for (size_t i = 0; i < text.size();) {
        const size_t end = std::min(text.find(' ', i), text.size()), colon = text.find(':', i);
        if (colon < end) {
            const std::string when = text.substr(i, colon - i), key = text.substr(colon + 1, end - colon - 1);
            const size_t dash = when.find('-');
            Press p = {(float)std::atof(when.c_str()), 0, key.empty() ? 0 : (int)key[0]};
            p.to = dash == std::string::npos ? p.from + 0.05f : (float)std::atof(when.c_str() + dash + 1);
            for (auto& n : names) if (key == n.name) p.key = n.key;
            all.push_back(p);
        }
        i = end + 1;
    }
    return all;
}

int fail(const std::string& s) { std::fprintf(stderr, "Error: %s\n", s.c_str()); return 1; }

}  // namespace

int play_game(const GameOptions& o) {
    const bool hidden = o.video || o.shot;
    Window win;
    win.create(o.w, o.h, !hidden);
    Renderer ren;
    ren.init(LaunchConfig().sim);
    if (!hidden) {
        Sound sound;
        Game game(ren, o, &sound);
        auto last = std::chrono::steady_clock::now();
        while (win.open && !game.over()) {
            win.poll();
            const auto now = std::chrono::steady_clock::now();
            const float dt = minf(std::chrono::duration<float>(now - last).count(), 0.1f);
            last = now;
            game.frame(win, dt);
            if (win.width < 8 || win.height < 8) continue;
            ren.present(win.width, win.height);
            win.swap();
        }
        return 0;
    }
    Game game(ren, o, nullptr);
    const bool bot = o.keys && !std::strcmp(o.keys, "bot");
    const std::vector<Press> keys = read_keys(o.keys ? o.keys : "");
    VideoWriter video;
    if (o.video) { const std::string err = video.open(o.video, o.w, o.h, o.fps); if (!err.empty()) return fail(err); }
    std::vector<unsigned char> px;
    const float dt = 1.0f / o.fps;
    for (int i = 0; i * dt < o.seconds && !game.over(); ++i) {
        const float t = i * dt;
        if (bot) game.bot(win, dt);
        else for (int k = 0; k < 256; ++k) {
            bool on = false;
            for (const Press& p : keys) on |= p.key == k && t >= p.from && t < p.to;
            win.pressed[k] = on && !win.down[k];
            win.down[k] = on;
        }
        game.frame(win, dt);
        if (!o.video) continue;
        ren.read_pixels(px);
        if (!video.frame(px.data())) { video.close(); return fail("ffmpeg stopped early"); }
    }
    if (o.video) { const std::string err = video.close(); if (!err.empty()) return fail(err); std::printf("%s\n", o.video); }
    if (o.shot) { if (!ren.save_png(o.shot)) return fail(std::string("could not write ") + o.shot); std::printf("%s\n", o.shot); }
    return 0;
}
