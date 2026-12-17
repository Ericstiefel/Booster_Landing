// Viewer: flies a set of attempts (or loads a saved recording), then
// plays them back, renders a video, or saves a screenshot. Or lets a person fly.
#include "app/capture.h"
#include "app/film.h"
#include "app/game.h"
#include "app/launch.h"
#include "app/video.h"
#include "app/view.h"
#include "render/image.h"
#include "render/window.h"
#include "learn/policy.h"
#include "sim/env.h"
#include "sim/fly.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>

struct Options {
    int pick = 0, cam = -1, w = 1600, h = 900, fps = 60;
    float time = 0, speed = 1;
    bool overlay = true, play = false, film = false, launch = false;
    bool timed = false;  // --time was given
    int follow = FOLLOW_AUTO, crash = 0;
    unsigned seed = 1;
    SimConfig cfg;
    Checkpoint agent;                // the trained one, if there is any
    std::string agent_file = data_path("policies/agent.policy");
    std::string ship_file = data_path("policies/ship.policy");
    const char *shot = nullptr, *video = nullptr, *replay = nullptr, *log = nullptr, *keys = nullptr;
    V3 pos = {150, -120, 60}, target = {20, 0, 70};
};

static void usage() {
    std::puts(
        "viewer [options]             play attempts in a window\n"
        "  --play                     the game: catch the booster and the ship yourself (starts on easy)\n"
        "  --launch                   launch the whole rocket instead, booster and ship; --time is then s from T-0\n"
        "  --attempt N                attempt to start with (1-12)\n"
        "  --seed N                   different weather\n"
        "  --level NAME               easy, normal, hard or realistic: start, wind and engine failures together (default normal)\n"
        "  --wind MPH                 strongest sustained wind (instead of the level's)\n"
        "  --engine-fail P            chance that each engine shuts off mid-burn\n"
        "  --spawn x,y,z --spawn-vel x,y,z\n"
        "  --agent                    flown by the trained agent instead of the reference pilot\n"
        "  --policy file.policy       same, with another one than policies/agent.policy\n"
        "  --ship-policy file.policy  in a launch, lands the ship (default policies/ship.policy)\n"
        "  --no-control               leave the engines and fins alone\n"
        "  --scenario 1-13            scripted flights that test the catch rules\n"
        "  --replay file.rlog         play a saved recording instead\n"
        "  --cam tower|chase|onboard|catch|free|auto|ground|orbit (in a launch, catch looks at the pad)\n"
        "  --follow booster|ship      whom to watch once they have parted in a launch\n"
        "  --crash booster|ship       in a launch, its engines die on the way down\n"
        "  --pos x,y,z --target x,y,z free camera placement\n"
        "  --size WxH --speed X --no-overlay\n"
        "Without a window:\n"
        "  --video out.mp4 [--fps N]  render the attempt to video\n"
        "  --film out.mp4             the same as a short film; with --launch, the best of the whole mission\n"
        "  --shot out.png --time S    render one image\n"
        "  --save-log out.rlog        save the recording\n"
        "  --play --video out.mp4 | --shot out.png  --time S --keys bot|\"2:ENTER 5-7:LEFT\"  play by itself for S seconds");
    std::exit(1);
}

// How many attempts to simulate and step through with N and P.
static int attempts(const SimConfig& c) { return c.scripted ? SC_COUNT : 12; }

static Options parse(int argc, char** argv) {
    Options o;
    auto vec = [](const char* s, V3& v) { if (std::sscanf(s, "%f,%f,%f", &v.x, &v.y, &v.z) != 3) usage(); };
    for (int i = 1; i < argc; ++i)  // a person starts on easy
        if (!std::strcmp(argv[i], "--play")) { o.play = true; set_level(o.cfg, LEVEL_EASY); }
    for (int i = 1; i + 1 < argc; ++i) {  // first, so that other options can change it
        if (std::strcmp(argv[i], "--level")) continue;
        int l = 0;
        while (l < LEVEL_COUNT && std::strcmp(argv[i + 1], level_name(l))) ++l;
        if (l == LEVEL_COUNT) usage();
        set_level(o.cfg, l);
    }
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--no-overlay") { o.overlay = false; continue; }
        if (a == "--play") continue;
        if (a == "--launch") { o.launch = true; continue; }
        if (a == "--agent") { o.cfg.autopilot = 3; continue; }
        if (a == "--no-control") { o.cfg.autopilot = 0; continue; }
        if (++i >= argc) usage();
        const char* v = argv[i];
        if (a == "--scenario") { o.pick = std::atoi(v) - 1; o.cfg.scripted = 1; }
        else if (a == "--attempt") o.pick = std::atoi(v) - 1;
        else if (a == "--seed") o.seed = (unsigned)std::atoi(v);
        else if (a == "--level") continue;
        else if (a == "--policy") { o.agent_file = v; o.cfg.autopilot = 3; }
        else if (a == "--ship-policy") o.ship_file = v;
        else if (a == "--wind") o.cfg.wind.max_mph = (float)std::atof(v);
        else if (a == "--engine-fail") o.cfg.vehicle.fail_min = o.cfg.vehicle.fail_max = (float)std::atof(v);
        else if (a == "--spawn") { vec(v, o.cfg.spawn.pos); o.cfg.spawn.area = 0; }
        else if (a == "--spawn-vel") vec(v, o.cfg.spawn.vel);
        else if (a == "--cam") { o.cam = camera_from_name(v); if (o.cam < 0) usage(); }
        else if (a == "--size") { if (std::sscanf(v, "%dx%d", &o.w, &o.h) != 2) usage(); }
        else if (a == "--fps") o.fps = std::atoi(v);
        else if (a == "--time") { o.time = (float)std::atof(v); o.timed = true; }
        else if (a == "--speed") o.speed = (float)std::atof(v);
        else if (a == "--follow") {
            o.follow = !std::strcmp(v, "ship") ? FOLLOW_SHIP : !std::strcmp(v, "booster") ? FOLLOW_BOOSTER : FOLLOW_AUTO;
            if (o.follow == FOLLOW_AUTO) usage();
        }
        else if (a == "--crash") {
            o.crash = !std::strcmp(v, "booster") ? 1 : !std::strcmp(v, "ship") ? 2 : 0;
            if (!o.crash) usage();
        }
        else if (a == "--pos") vec(v, o.pos);
        else if (a == "--target") vec(v, o.target);
        else if (a == "--shot") o.shot = v;
        else if (a == "--video") o.video = v;
        else if (a == "--film") { o.video = v; o.film = true; }
        else if (a == "--replay") o.replay = v;
        else if (a == "--keys") o.keys = v;
        else if (a == "--save-log") o.log = v;
        else usage();
    }
    if (o.launch && (o.play || o.cfg.scripted || o.replay || o.log || o.cfg.autopilot != 1)) usage();
    if (o.play ? o.cfg.scripted || o.film || o.replay || o.log : o.keys != nullptr) usage();
    if (o.pick < 0 || o.pick >= attempts(o.cfg) || o.w < 64 || o.h < 64 || o.fps < 1 || o.fps > 240 || !(o.speed > 0)) usage();
    return o;
}

static int fail(const std::string& msg) {
    std::fprintf(stderr, "Error: %s\n", msg.c_str());
    return 1;
}

// Every attempt, start to finish.
static std::vector<Recording> simulate_all(const SimConfig& cfg, unsigned seed, const Checkpoint& agent) {
    return fly_attempts(cfg, attempts(cfg), seed, [&](const Obs& o) { return agent.act(o); });
}

// A crash goes off with a bang, which takes a while to burn out. Scripted flights only test the rules.
static float aftermath(const Recording& rec) {
    const int o = rec.frames.back().outcome;
    return !rec.cfg.scripted && is_crash(o) ? 12.0f : 0.0f;
}
static float wrecked(const Recording& rec, float t) { return aftermath(rec) > 0 && t >= rec.duration() ? t - rec.duration() : -1; }
static Camera thrown(const Camera& c, const EnvState& e, float since) { return since < 0 ? c : stand_back(c, e.pos + v3(0, 0, 10), since, 1); }

static int export_video(const Options& o, const Recording& rec, Renderer& ren, const Camera& free_cam) {
    VideoWriter video;
    std::string err = video.open(o.video, o.w, o.h, o.fps);
    if (!err.empty()) return fail(err);
    const float tail = 2.0f;  // linger on the result
    const Film film(rec);
    const int frames = (int)ceilf((o.film ? film.length() : (rec.duration() + aftermath(rec)) / o.speed + tail) * o.fps);
    Director director;
    SteelMap steel;
    std::vector<unsigned char> px;
    auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < frames; ++i) {
        if (o.film) {
            Film::Moment m = film.at((float)i / o.fps);
            EnvState e = rec.sample(m.t);
            steel.seek(rec, m.t);
            ren.draw(e, steel, m.cam, m.t, o.w, o.h);
            if (o.overlay && m.name) {
                HudInfo hud;
                hud.speed = m.speed; hud.cam_name = m.name; hud.help = m.caption;
                draw_hud(ren, rec.cfg, e, hud, o.w, o.h);
                ren.flush_overlay();
            }
            ren.read_pixels(px);
            if (!video.frame(px.data())) { video.close(); return fail("ffmpeg stopped early"); }
            continue;
        }
        float t = (float)i / o.fps * o.speed;
        EnvState e = rec.sample(t);
        HudInfo hud;
        hud.speed = o.speed;
        hud.cam = o.cam == CAM_AUTO ? director.pick(rec.cfg.world, e, (float)i / o.fps) : o.cam;
        steel.seek(rec, t);
        const float since = wrecked(rec, t);
        ren.draw(e, steel, hud.cam == CAM_FREE ? free_cam : thrown(scene_camera(hud.cam, rec.cfg.world, e), e, since), t, o.w, o.h, since);
        if (o.overlay) { draw_hud(ren, rec.cfg, e, hud, o.w, o.h); ren.flush_overlay(); }
        ren.read_pixels(px);
        if (!video.frame(px.data())) { video.close(); return fail("ffmpeg stopped early"); }
    }
    err = video.close();
    if (!err.empty()) return fail(err);
    double sec = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::printf("%s: %s, %d frames in %.1f s\n", o.video, outcome_name(rec.frames.back().outcome), frames, sec);
    return 0;
}

// Plays the attempts back. Returns true if the person wants to fly instead.
static bool run_window(const Options& o, std::vector<Recording>& recs, Window& win, Renderer& ren, Camera free_cam) {
    const int count = (int)recs.size();
    int cur = o.replay ? 0 : o.pick, cam = o.cam;
    float t = o.time, speed = o.speed, notice_left = 0;
    float yaw = atan2f(free_cam.fwd.y, free_cam.fwd.x), pitch = asinf(clampf(free_cam.fwd.z, -1, 1));
    bool paused = false;
    Director director;
    Orbit orbit;
    orbit.face_tower(recs[cur].cfg.world, recs[cur].sample(t));
    SteelMap steel;
    std::string notice;
    auto last = std::chrono::steady_clock::now();
    while (win.open) {
        win.poll();
        auto now = std::chrono::steady_clock::now();
        float dt = minf(std::chrono::duration<float>(now - last).count(), 0.1f);
        last = now;

        if (win.pressed[VK_ESCAPE]) break;
        if (win.pressed['G'] && !o.replay && !o.cfg.scripted) return true;
        int before = cur;
        if (win.pressed['N']) cur = (cur + 1) % count;
        if (win.pressed['P']) cur = (cur + count - 1) % count;
        if (win.pressed['L'] && !o.replay && !o.cfg.scripted) {  // same attempts, next level
            SimConfig cfg = recs[0].cfg;
            set_level(cfg, (cfg.level + 1) % LEVEL_COUNT);
            recs = simulate_all(cfg, o.seed, o.agent);
            steel = SteelMap();
            before = -1;
        }
        if (win.pressed['T'] && !o.replay && !o.cfg.scripted) {  // same attempts, other pilot
            SimConfig cfg = recs[0].cfg;
            cfg.autopilot = cfg.autopilot == 3 ? 1 : 3;
            if (cfg.autopilot == 3 && o.agent.weights.empty()) {
                notice = "No trained agent yet: run train.exe";
                notice_left = 5;
            } else {
                recs = simulate_all(cfg, o.seed, o.agent);
                steel = SteelMap();
                before = -1;
            }
        }
        if (win.pressed['R'] || cur != before) { t = 0; director = Director(); }
        if (win.pressed[VK_SPACE]) paused = !paused;
        if (win.pressed[VK_OEM_4]) speed = maxf(speed * 0.5f, 0.125f);
        if (win.pressed[VK_OEM_6]) speed = minf(speed * 2.0f, 8.0f);
        const Recording& rec = recs[cur];
        const WorldConfig& world = rec.cfg.world;

        float scrub = (win.down[VK_RIGHT] ? 5.0f : 0.0f) - (win.down[VK_LEFT] ? 5.0f : 0.0f);
        if (scrub != 0) { t += scrub * dt; director = Director(); }
        else if (!paused) t += dt * speed;
        t = clampf(t, 0, rec.duration() + aftermath(rec));
        const float since = wrecked(rec, t);
        EnvState e = rec.sample(t);

        int shown = cam == CAM_AUTO ? director.pick(world, e, t) : cam;
        for (int k = 0; k < CAM_COUNT; ++k) if (win.pressed['1' + k]) {
            if (k == CAM_FREE && cam != CAM_FREE) {  // start from the current view
                free_cam = scene_camera(shown, world, e);
                yaw = atan2f(free_cam.fwd.y, free_cam.fwd.x);
                pitch = asinf(clampf(free_cam.fwd.z, -1, 1));
            }
            if (k == CAM_ORBIT && cam != CAM_ORBIT) orbit.face_tower(world, e);
            cam = k;
            director = Director();
            shown = cam == CAM_AUTO ? director.pick(world, e, t) : cam;
        }
        if (cam != CAM_FREE && (win.mouse_dx != 0 || win.mouse_dy != 0 || win.wheel != 0)) {  // swing around the booster
            if (cam != CAM_ORBIT) orbit.take_over(scene_camera(shown, world, e), world, e);
            cam = shown = CAM_ORBIT;
            orbit.drag(win.mouse_dx, win.mouse_dy, win.wheel);
        }
        if (cam == CAM_FREE) {
            yaw -= win.mouse_dx * 0.003f;
            pitch = clampf(pitch - win.mouse_dy * 0.003f, -1.55f, 1.55f);
            V3 f = v3(cosf(pitch) * cosf(yaw), cosf(pitch) * sinf(yaw), sinf(pitch));
            free_cam.look_at(free_cam.pos + f);
            float v = (win.down[VK_SHIFT] ? 400.0f : 60.0f) * dt;
            V3 r = free_cam.right();
            auto axis = [&](int a, int b) { return (win.down[a] ? v : 0.0f) - (win.down[b] ? v : 0.0f); };
            free_cam.pos = free_cam.pos + f * axis('W', 'S') + r * axis('D', 'A') + v3(0, 0, axis('E', 'Q'));
            free_cam.pos.z = maxf(free_cam.pos.z, 1.5f);
        }

        if (win.width < 8 || win.height < 8) { Sleep(20); continue; }  // minimised
        if (win.pressed[VK_F3]) { notice = start_capture(rec); notice_left = 5; std::puts(notice.c_str()); }
        steel.seek(rec, t);
        ren.draw(e, steel, cam == CAM_FREE ? free_cam : thrown(cam == CAM_ORBIT ? orbit.view(world, e) : scene_camera(shown, world, e), e, since), t, win.width, win.height, since);
        if (o.overlay) {
            HudInfo hud;
            hud.cam = shown; hud.speed = speed; hud.paused = paused;
            hud.help = "N/P attempt  L level  T agent/autopilot  R restart  Space pause  Left/Right scrub  [ ] speed  1-8 camera  Drag look  Wheel zoom  F2 image  F3 video  G fly it yourself";
            notice_left -= dt;
            if (notice_left > 0) hud.notice = notice;
            draw_hud(ren, rec.cfg, e, hud, win.width, win.height);
            ren.flush_overlay();
        }
        if (win.pressed[VK_F2]) {
            notice = save_shot(ren);
            notice_left = 5;
            std::puts(notice.c_str());
        }
        ren.present(win.width, win.height);
        win.swap();
    }
    return false;
}

static int play(Options& o) {
    static Checkpoint ship;
    const std::string err = o.agent.load(o.agent_file.c_str()), ship_err = ship.load(o.ship_file.c_str());
    for (const std::string& e : {err, ship_err}) if (!e.empty()) std::fprintf(stderr, "No trained agent to hand over to: %s\n", e.c_str());
    GameOptions g;
    g.level = o.cfg.level; g.w = o.w; g.h = o.h; g.fps = o.fps; g.seed = o.seed;
    g.booster = err.empty() ? &o.agent : nullptr;
    g.ship = ship_err.empty() ? &ship : nullptr;
    g.keys = o.keys; g.video = o.video; g.shot = o.shot;
    if (o.timed) g.seconds = o.time;
    return play_game(g);
}

int main(int argc, char** argv) {
    Options o = parse(argc, argv);
    if (o.play) return play(o);
    if (o.cam < 0) o.cam = o.shot ? CAM_TOWER : CAM_AUTO;
    if (o.launch) {
        LaunchConfig c;
        c.sim = o.cfg;
        c.sabotage = o.crash;
        LaunchView v;
        v.pick = o.pick; v.cam = o.cam; v.w = o.w; v.h = o.h; v.fps = o.fps;
        v.time = o.timed ? o.time : -c.stack.countdown;
        v.speed = o.speed; v.overlay = o.overlay; v.seed = o.seed;
        v.shot = o.shot; v.video = o.video; v.film = o.film;
        v.follow = o.follow;
        // The trained agent lands the booster; without its file, the hand-written pilot does.
        const std::string err = o.agent.load(o.agent_file.c_str());
        if (err.empty()) v.lander = [&](const Obs& seen) { return o.agent.act(seen); };
        else std::fprintf(stderr, "No trained agent (%s): the hand-written pilot lands the booster\n", err.c_str());
        static Checkpoint ship;
        const std::string ship_err = ship.load(o.ship_file.c_str());
        if (ship_err.empty()) v.ship_lander = [&](const Obs& seen) { return ship.act(seen); };
        else std::fprintf(stderr, "No trained agent for the ship (%s): its guidance lands it\n", ship_err.c_str());
        v.free_cam.pos = o.pos;
        v.free_cam.look_at(o.target);
        return run_launch(c, v);
    }

    if (!o.replay) {
        std::string err = o.agent.load(o.agent_file.c_str());
        if (!err.empty() && o.cfg.autopilot == 3) return fail(err);
    }

    std::vector<Recording> recs;
    if (o.replay) {
        recs.resize(1);
        std::string err = recs[0].load(o.replay);
        if (!err.empty()) return fail(err);
    } else {
        recs = simulate_all(o.cfg, o.seed, o.agent);
    }
    if (!o.shot && !o.video && !o.log) {
        Window win;
        win.create(o.w, o.h, true);
        Renderer ren;
        ren.init(o.cfg);
        Camera free_cam;
        free_cam.pos = o.pos;
        free_cam.look_at(o.target);
        if (!run_window(o, recs, win, ren, free_cam)) return 0;
        DestroyWindow(win.hwnd);  // the game opens its own
        return play(o);
    }
    const Recording& rec = recs[o.replay ? 0 : o.pick];
    if (o.log) {
        std::string err = rec.save(o.log);
        if (!err.empty()) return fail(err);
        std::printf("%s: %s, %.2f s, %zu frames\n", o.log, outcome_name(rec.frames.back().outcome), rec.duration(), rec.frames.size());
        if (!o.shot && !o.video) return 0;
    }

    Window win;
    win.create(o.w, o.h, false);
    Renderer ren;
    ren.init(rec.cfg);
    Camera free_cam;
    free_cam.pos = o.pos;
    free_cam.look_at(o.target);

    if (o.shot) {
        EnvState e = rec.sample(o.time);
        const float since = wrecked(rec, o.time);
        HudInfo hud;
        hud.cam = o.cam == CAM_AUTO ? Director().pick(rec.cfg.world, e, 0) : o.cam;
        SteelMap steel;
        steel.seek(rec, o.time);
        ren.draw(e, steel, hud.cam == CAM_FREE ? free_cam : thrown(scene_camera(hud.cam, rec.cfg.world, e), e, since), o.time, o.w, o.h, since);
        if (o.overlay) { draw_hud(ren, rec.cfg, e, hud, o.w, o.h); ren.flush_overlay(); }
        if (!ren.save_png(o.shot)) return fail(std::string("could not write ") + o.shot);
        std::printf("%s: %s at t=%.2f s\n", o.shot, outcome_name(e.outcome), e.step * rec.cfg.dt);
        if (!o.video) return 0;
    }
    return export_video(o, rec, ren, free_cam);
}
