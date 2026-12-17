#include "app/launch.h"
#include "app/capture.h"
#include "app/video.h"
#include "app/view.h"
#include "render/window.h"
#include <algorithm>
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
static float ease(float x, float from, float to) {
    const float t = clampf((x - from) / (to - from), 0.0f, 1.0f);
    return t * t * (3 - 2 * t);
}

// ---- What is in the picture at one moment ----

struct Scene {
    bool on_ship = false, joined = true;
    bool homing = false;  // the ship is on its way back down
    HomeFrame back;       // and how it does then
    StackState stack;     // while joined
    BoosterFrame booster;
    ShipFrame ship;
    ShipView ship_view;
    EnvState hull;        // what is being watched, as a hull of `length` metres with its base at pos
    float length = 0;
    FlightView view;
};

static void compose(const MissionRecording& r, float clock, bool on_ship, Scene& s) {
    const LaunchConfig& c = r.up.cfg;
    const WorldConfig& g = c.sim.world;
    FlightView& v = s.view = FlightView();
    ShipView& u = s.ship_view = ShipView();
    v.swing = ease(clock, 0, 5);
    s.joined = !r.parted || clock < r.part;
    s.on_ship = on_ship && !s.joined;
    u.prop = c.ship.lox + c.ship.ch4;
    if (r.parted) s.ship = r.ship_at(clock);
    v.twin = true;
    v.place = axis_angle(v3(0, 0, 1), -c.site.turn);
    v.twin_arm = g.arm_open_angle;
    v.twin_rail = g.rail_z;
    for (const Blast& b : r.blasts) if (clock >= b.clock) v.blasts.push_back({clock - b.clock, b.at, b.size, b.at.z < 170});
    if (s.joined) {
        s.stack = r.up.sample(clock);
        const EnvState& e = s.hull = s.stack.b;
        s.length = c.length();
        v.booster = &s.stack.b;
        v.joined = &s.stack;
        v.ship = &u;
        v.worn = 0.30f;  // it has flown before, but not today
        v.ring = 1;
        u.pos = e.pos + rotate(e.q, v3(0, 0, c.ship_z()));
        u.q = e.q;
        if (r.parted && clock >= r.ship.front().clock) for (int i = 0; i < kShipEngines; ++i) u.level[i] = s.ship.level[i];
        v.look = e.pos + rotate(e.q, v3(0, 0, 0.5f * s.length));
        v.reach = 72;
        if (!v.blasts.empty()) { v.show_booster = false; v.joined = nullptr; v.ship = nullptr; v.ring = 0; }
        return;
    }
    s.booster = r.booster_at(clock);
    s.homing = r.is_home(clock);
    const bool wrecked = r.landing != CAUGHT && clock > r.landed();
    if (s.homing) {
        const HomeFrame& b = s.back = r.home_at(clock);
        v.booster = &s.booster.e;
        v.show_booster = !wrecked;
        v.twin_arm = b.e.arm_angle;
        v.twin_rail = b.e.carriage_z;
        v.steam = false;  // that was yesterday
        u.pos = b.e.pos;
        u.q = b.e.q;
        u.prop = 0;
        for (int i = 0; i < 3; ++i) u.level[i] = b.e.f.level[i];
        for (int i = 0; i < 4; ++i) u.flap[i] = b.flap[i];
        u.glow = b.glow;
        u.tint = ease(clock - r.home.front().clock, 10, 90);
        u.flow = normalize(b.e.vel);
        if (r.ship_landing == CAUGHT || clock <= r.home.back().clock) v.ship = &u;
        s.hull = on_ship ? b.e : s.booster.e;
        s.length = on_ship ? c.ship.length : g.booster_length;
        v.look = s.hull.pos + rotate(s.hull.q, v3(0, 0, 0.5f * s.length));
        v.reach = 46;
        return;
    }
    const Quat place = place_under(s.ship.r), to_local = conj(place), to_map = v.place, from_map = conj(to_map);
    const V3 at = flat_of(s.ship.r);
    for (int i = 0; i < kShipEngines; ++i) u.level[i] = s.ship.level[i];
    u.prop = s.ship.prop;
    u.tint = 0;
    u.door = s.ship.door;
    u.feed = s.ship.feed;
    u.q = to_local * s.ship.q;
    u.cargo = true;
    for (int i = 0; i < kSats; ++i) { u.sat[i] = rotate(to_local, s.ship.sat[i]); u.sat_q[i] = to_local * s.ship.sat_q[i]; }
    const bool close = clock < r.part + 60;
    v.booster = &s.booster.e;
    v.show_booster = !wrecked;
    v.ring = s.booster.ring;
    v.ring_pos = s.booster.ring_pos;
    v.ring_q = s.booster.ring_q;
    v.worn = 0.30f + 0.70f * (s.booster.phase >= RP_GLIDE ? ease(-s.booster.e.pos.z, -40000, -8000) : 0.0f);
    if (s.on_ship) {
        v.home = false;
        v.place = place;
        v.blasts.clear();
        u.pos = v3(0, 0, at.z);
        const V3 shift = u.pos - at;
        EnvState& b = s.booster.e;  // here x is east, not the way the tower faces
        b.pos = rotate(to_map, b.pos) + shift;
        b.vel = rotate(to_map, b.vel);
        b.omega = rotate(to_map, b.omega);
        b.q = to_map * b.q;
        v.ring_pos = rotate(to_map, v.ring_pos) + shift;
        v.ring_q = to_map * v.ring_q;
        v.show_booster = close;
        if (!close) v.ring = 0;
        v.ship = &u;
        s.hull = s.booster.e;
        s.hull.pos = u.pos;
        s.hull.vel = rotate(to_local, narrow(s.ship.v));
        s.hull.q = u.q;
        s.length = c.ship.length;
        v.reach = 42;
    } else {
        u.pos = rotate(from_map, at);
        u.q = from_map * u.q;
        if (close) v.ship = &u;
        s.hull = s.booster.e;
        s.length = g.booster_length;
        v.reach = 48;
    }
    v.look = s.hull.pos + rotate(s.hull.q, v3(0, 0, 0.5f * s.length));
}

// High up everything is counted from the ship instead of from the ground.
static void start_at_ship(Scene& s) {
    if (!s.on_ship || s.hull.pos.z < 3000) return;
    FlightView& v = s.view;
    const V3 o = v.origin = s.hull.pos;
    s.hull.pos = v3(0, 0, 0);
    s.booster.e.pos = s.booster.e.pos - o;
    s.ship_view.pos = s.ship_view.pos - o;
    v.ring_pos = v.ring_pos - o;
    v.look = v.look - o;
    for (Explosion& x : v.blasts) x.at = x.at - o;
}

// ---- Cameras ----

// The orbit camera swings around the middle of what it takes for the booster.
static WorldConfig hull_of(const LaunchConfig& c, const Scene& s) {
    WorldConfig w = c.sim.world;
    w.booster_length = s.length;
    return w;
}
static Orbit start_orbit(const Scene& s) {
    Orbit o;
    o.yaw = 2.2f;  // from the sea, on the sunny side
    o.pitch = s.on_ship ? -0.30f : -0.08f;
    o.dist = s.joined ? 290.0f : 150.0f;
    return o;
}

// Cameras only the director uses.
enum { CAM_SPLIT = CAM_COUNT, CAM_FLIP, CAM_WIDE, CAM_SLOT, CAM_BAY, CAM_LATE_CHASE, CAM_TOUR };

static Camera ship_camera(int mode, const LaunchConfig& c, const Scene& s, float clock) {
    const OrbitConfig& o = c.orbit;
    const V3 base = s.hull.pos, mid = base + rotate(s.hull.q, v3(0, 0, 0.5f * s.length)), up = v3(0, 0, 1);
    const V3 ahead = normalize(v3(s.hull.vel.x, s.hull.vel.y, 0)), right = cross(ahead, up);
    auto body = [&](float x, float y, float z) { return base + rotate(s.hull.q, v3(x, y, z)); };
    Camera cam;
    switch (mode) {
    case CAM_ONBOARD:  // under a forward flap, looking back along the bare side
        cam.pos = body(-5.6f, 4.3f, 41);
        cam.fov_y = 70 * kDeg;
        cam.look_at(body(-5.2f, 1.0f, 0), rotate(s.hull.q, v3(-1, 0, 0)));
        break;
    case CAM_CATCH: case CAM_SLOT: {  // the slot, with the Earth behind
        const float drift = 2.0f * sinf(clock * 0.05f);
        cam.pos = body(-17.0f, 11.0f + drift, 47.5f);
        cam.fov_y = 48 * kDeg;
        cam.look_at(body(-5.5f, 0, o.slot_z - 1.5f), rotate(s.hull.q, v3(-1, 0, 0.25f)));
        break;
    }
    case CAM_BAY:  // inside, looking out
        cam.pos = body(3.2f, -2.6f, o.slot_z + 0.10f);
        cam.fov_y = 72 * kDeg;
        cam.look_at(body(-5.0f, 0.4f, o.slot_z + 0.02f), rotate(s.hull.q, v3(0, 0, 1)));
        break;
    case CAM_GROUND: case CAM_WIDE:  // far off and above: the ship small over the Earth
        cam.pos = mid - ahead * 150 + right * 190 + up * 120;
        cam.fov_y = 40 * kDeg;
        cam.look_at(mid + ahead * 25);
        break;
    case CAM_TOWER:  // ahead of it, looking back at where it came from
        cam.pos = mid + ahead * 85 + right * 60 + up * 52;
        cam.look_at(mid - up * 6);
        break;
    case CAM_ORBIT: return start_orbit(s).view(hull_of(c, s), s.hull, -s.view.origin.z);
    default:
        cam.pos = mid - ahead * 46 + right * 88 + up * 30;
        cam.look_at(mid + ahead * 6);
        break;
    }
    return cam;
}

static float event_at(const MissionRecording& r, const char* name, float otherwise) {
    for (const FlightEvent& e : r.events) if (!std::strcmp(e.name, name)) return e.clock;
    return otherwise;
}

// From the booster's catch to the last satellite: one camera that keeps moving round the ship,
// instead of a string of shots.
static Camera tour_camera(const LaunchConfig& c, const Scene& s, const MissionRecording& r, float t) {
    const OrbitConfig& o = c.orbit;
    const V3 base = s.hull.pos, mid = base + rotate(s.hull.q, v3(0, 0, 0.5f * s.length)), up = v3(0, 0, 1);
    const V3 ahead = normalize(v3(s.hull.vel.x, s.hull.vel.y, 0)), right = cross(ahead, up), out = rotate(s.hull.q, v3(-1, 0, 0));
    auto body = [&](float x, float y, float z) { return base + rotate(s.hull.q, v3(x, y, z)); };
    auto way = [&](float a, float b, float h) { return mid + ahead * a + right * b + up * h; };
    struct View { float at; V3 pos, look, up; float fov; };
    const float off = event_at(r, "In orbit, engines off", 535), F = o.first, E = o.every;
    const V3 slot = body(-5.5f, 0, o.slot_z - 1.5f), tip = normalize(out + up * 0.25f);
    const View keys[] = {
        {off - 60, way(-120, 130, 55), mid, up, 42}, {off - 12, way(-40, 95, 26), mid, up, 45}, {off + 14, way(45, 78, 30), mid, up, 45},
        {o.door_opens - 8, way(30, 60, 62), mid, up, 45}, {F - 1, body(-17.0f, 11.0f, 47.5f), slot, tip, 48}, {F + 18, body(-21.0f, 6.0f, 50.5f), slot, tip, 50},
        {F + E - 3, body(-11.0f, 8.5f, 33.5f), body(-5.5f, -1.0f, o.slot_z + 1.0f), rotate(s.hull.q, v3(-0.3f, 0, 1)), 58}, {F + E + 14, body(-15.0f, 10.0f, 31.0f), body(-7.5f, -1.0f, o.slot_z + 2.5f), rotate(s.hull.q, v3(-0.3f, 0, 1)), 56},
        {F + 2 * E - 3, way(-46, 70, 46), mid + up * 6, up, 45}, {F + 2 * E + 13, way(-20, 74, 44), mid + up * 6, up, 45},
        {F + 3 * E - 3, way(62, 70, 46), mid, up, 45}, {F + 3 * E + 18, way(85, 60, 56), mid, up, 45},
        {F + (kSats - 1) * E - 6, body(-26.0f, 15.0f, 52.0f), slot, tip, 48}, {F + (kSats - 1) * E + 16, way(-60, 130, 60), mid, up, 42},
        {F + (kSats - 1) * E + 60, way(-150, 260, 130), mid, up, 40}};
    const int n = (int)(sizeof keys / sizeof *keys);
    int i = 0;
    while (i < n - 2 && t >= keys[i + 1].at) ++i;
    const View &a = keys[i], &b = keys[i + 1];
    const float u = clampf((t - a.at) / (b.at - a.at), 0.0f, 1.0f), f = u * u * (3 - 2 * u);
    Camera cam;
    cam.pos = a.pos + (b.pos - a.pos) * f;
    cam.fov_y = (a.fov + (b.fov - a.fov) * f) * kDeg;
    const V3 from = normalize(a.look - a.pos), to = normalize(b.look - b.pos);
    cam.look_at(cam.pos + normalize(from + (to - from) * f) * 50, normalize(a.up + (b.up - a.up) * f));
    return cam;
}

// Coming home. Near the ground, the cameras around the first tower have twins at the second.
static Camera home_camera(int mode, const LaunchConfig& c, const Scene& s) {
    const V3 base = s.hull.pos, mid = base + rotate(s.hull.q, v3(0, 0, 0.5f * s.length));
    auto body = [&](float x, float y, float z) { return base + rotate(s.hull.q, v3(x, y, z)); };
    Camera cam;
    if (mode == CAM_ONBOARD) {  // on the bare side, along the hull to the aft flap
        cam.pos = body(-6.2f, 3.8f, 27);
        cam.fov_y = 46 * kDeg;
        cam.look_at(body(-2.6f, 5.4f, 9), rotate(s.hull.q, v3(-1, 0, 0)));
        return cam;
    }
    if (mode == CAM_ORBIT) return start_orbit(s).view(hull_of(c, s), s.hull, -s.view.origin.z);
    if (s.view.origin.z == 0 && (mode == CAM_TOWER || mode == CAM_CATCH || mode == CAM_GROUND)) {
        EnvState e = s.hull;
        e.pos = e.pos - c.site.tower1();
        cam = scene_camera(mode, second_tower(c), e);
        cam.pos = cam.pos + c.site.tower1();
        return cam;
    }
    if (mode == CAM_WIDE || mode == CAM_GROUND) {
        cam.pos = mid + v3(40, -175, 60);
        cam.fov_y = 38 * kDeg;
    } else if (mode == CAM_FLIP || mode == CAM_TOWER) {
        cam.pos = mid + v3(62, -70, -24);
        cam.fov_y = 52 * kDeg;
    } else {  // ahead and below: the side with the tiles, which meets the air
        cam.pos = mid + v3(66, -62, -14);
    }
    cam.pos.z = maxf(cam.pos.z, 3 - s.view.origin.z);
    cam.look_at(mid);
    return cam;
}

static Camera launch_camera(int mode, const LaunchConfig& c, const Scene& s, float clock) {
    if (s.homing && s.on_ship) return home_camera(mode, c, s);
    if (s.on_ship) return ship_camera(mode, c, s, clock);
    const WorldConfig& w = c.sim.world;
    const EnvState& e = s.hull;
    const V3 up = rotate(e.q, v3(0, 0, 1)), mid = e.pos + up * (0.5f * s.length), pad = v3(w.mount_x, w.mount_y, w.mount_height);
    const V3 joint = e.pos + up * w.booster_length;
    Camera cam;
    switch (mode) {
    case CAM_SPLIT: {  // square on to the joint, drawing back as the two part
        const float back = s.joined ? 0.0f : ease(s.booster.phase == RP_PARTING ? length(s.ship_view.pos - joint) : 200.0f, 0, 120);
        const V3 side = normalize(cross(up, v3(0, 0, 1)));
        const V3 at = s.joined ? joint : joint * (1 - 0.5f * ease(length(s.ship_view.pos - joint), 0, 60)) + s.ship_view.pos * (0.5f * ease(length(s.ship_view.pos - joint), 0, 60));
        cam.pos = at + side * (112 + 45 * back) + v3(0, 0, 13 + 14 * back) - up * 10;
        cam.fov_y = 50 * kDeg;
        cam.look_at(at - up * 6);
        break;
    }
    case CAM_FLIP:  // wide: the booster turning over, the ship pulling away
        cam.pos = mid + v3(-70, -165, 34);
        cam.fov_y = 48 * kDeg;
        cam.look_at(mid);
        break;
    case CAM_LATE_CHASE:  // falling alongside, engines toward the camera
        cam.pos = mid + v3(95, -105, -38);
        cam.pos.z = maxf(cam.pos.z, 3);
        cam.look_at(mid);
        break;
    case CAM_CHASE:
        cam.pos = mid + (s.joined ? v3(70, -205, 25) : v3(60, -125, 32));
        cam.pos.z = maxf(cam.pos.z, 3);
        cam.look_at(mid - up * (s.joined ? 18.0f : 0.0f));
        break;
    case CAM_ONBOARD: return scene_camera(CAM_ONBOARD, w, e);  // below the booster's grid fins, looking down
    case CAM_CATCH:
        if (!s.joined) return scene_camera(CAM_CATCH, w, e);
        // Beside the mount, until the engines have gone past.
        cam.pos = pad + v3(74, -92, -4);
        cam.fov_y = 46 * kDeg;
        cam.look_at(v3(pad.x, pad.y, maxf(e.pos.z, pad.z) + 14));
        break;
    case CAM_GROUND: {
        if (!s.joined && e.pos.z < 3000) return scene_camera(CAM_GROUND, w, e);
        // A long lens on the beach, five kilometres down the coast.
        cam.pos = c.site.from_map(v3(894, -5000, 5));
        const float away = length(mid - cam.pos);
        cam.fov_y = clampf(2 * atanf(0.5f * s.length / away) * 2.6f, 0.25f * kDeg, 45 * kDeg);
        const V3 off = v3(sinf(clock * 1.7f) + 0.5f * sinf(clock * 4.1f), 0, sinf(clock * 2.3f + 1) + 0.4f * sinf(clock * 5.3f)) * (0.006f * cam.fov_y * away);
        cam.look_at(mid - up * (0.24f * s.length) + off);
        break;
    }
    case CAM_ORBIT: return start_orbit(s).view(hull_of(c, s), e);
    default: {  // the tower and the rocket, following it once it has left
        if (!s.joined) return scene_camera(CAM_TOWER, w, e);
        cam.pos = v3(470, -560, 24);
        const float gone = clampf((e.pos.z - 60) / 700, 0.0f, 1.0f);
        const V3 a = normalize(v3(9, -14, 72) - cam.pos), b = normalize(mid - cam.pos);
        cam.fov_y = (19 + 14 * gone) * kDeg;
        cam.look_at(cam.pos + a * (1 - gone) + b * (0.35f + gone));
        break;
    }
    }
    return cam;
}

// Which camera tells this part of the story, whom it follows, and how fast time runs: the
// long quiet stretches go by quicker.
struct Shot { int cam; bool ship; float rate; };

static Shot direct(const MissionRecording& r, float t) {
    const float end_up = r.parted ? r.part : r.up.end();
    if (t < end_up - 5 || !r.parted) {
        if (r.up.sample(t).held && t > -4.5f && t < -1.5f) return {CAM_CATCH, false, 1};
        return {t < 17 ? CAM_TOWER : t < 42 ? CAM_GROUND : t < 70 ? CAM_CHASE : t < 100 ? CAM_ONBOARD : CAM_CHASE, false, 1};
    }
    const float burn = event_at(r, "Boostback burn ends", r.part + 70), ring = burn + r.up.cfg.back.ring_drop;
    float land = r.landed();
    for (const BoosterFrame& b : r.back) if (b.phase == RP_LANDING) { land = b.clock; break; }
    // Eases from one rate to another and back over a stretch.
    auto skip = [&](float from, float to, float most) {
        const float in = ease(t, from, from + most * 0.8f), out = 1 - ease(t, to - most * 1.2f, to);
        return 1 + (most - 1) * minf(in, out);
    };
    if (t < r.part + 4) return {CAM_SPLIT, false, 1};
    if (t < r.part + 18) return {CAM_FLIP, false, 1};
    if (t < burn - 8) return {CAM_CHASE, false, skip(r.part + 22, burn - 8, 3)};
    if (t < ring + 9) return {CAM_FLIP, false, 1};
    if (t < land - 22) return {CAM_CHASE, false, skip(ring + 9, land - 22, 10)};
    if (t < land) return {CAM_LATE_CHASE, false, 1};
    if (t < r.watched()) {
        const BoosterFrame b = r.booster_at(t);
        const float h = b.e.pos.z;
        return {h > 2600 ? CAM_LATE_CHASE : h > 700 ? CAM_GROUND : h > 110 ? CAM_TOWER : CAM_CATCH, false, 1};
    }
    const OrbitConfig& o = r.up.cfg.orbit;
    if (r.is_home(t)) {
        const float air = r.home.front().clock, belly = event_at(r, "Belly flop", r.end()), flip = event_at(r, "Ship flips upright", r.end());
        const float h = r.home_at(t).e.pos.z;
        if (t < belly) {
            const float f = (t - air) / (belly - air);
            return {f < 0.22f ? CAM_CHASE : f < 0.40f ? CAM_ONBOARD : f < 0.58f ? CAM_CHASE : f < 0.8f ? CAM_WIDE : CAM_CHASE, true, skip(air + 5, belly + 8, 11)};
        }
        if (t < flip - 9) return {t < belly + 0.45f * (flip - belly) ? CAM_WIDE : CAM_CHASE, true, skip(belly + 2, flip - 9, 9)};
        if (t < flip - 0.5f) return {CAM_GROUND, true, 1};
        if (h > 300) return {CAM_FLIP, true, 1};
        if (r.ship_landing != CAUGHT && t > r.home.back().clock) return {CAM_TOWER, true, 1};
        return {t < event_at(r, "Over tower 1", r.end()) + 9 ? CAM_TOWER : CAM_CATCH, true, 1};
    }
    // In space the camera never jumps: see tour_camera().
    const float off = event_at(r, "In orbit, engines off", r.watched() + 70), F = o.first, E = o.every;
    if (t < off - 10) return {CAM_TOUR, true, skip(r.watched(), off - 10, 3)};
    if (t < F + 16) return {CAM_TOUR, true, 1};
    for (int i = 0; i < 3; ++i) {  // quicker between one satellite and the next
        if (t < F + (i + 1) * E - 1) return {CAM_TOUR, true, skip(F + i * E + (i ? 14 : 16), F + (i + 1) * E - 1, 7)};
        if (t < F + (i + 1) * E + 14) return {CAM_TOUR, true, 1};
    }
    return {CAM_TOUR, true, 1};
}

static const char* cam_label(int mode, const Scene& s) {
    switch (mode) {
    case CAM_SPLIT: return "staging";
    case CAM_FLIP: if (s.homing) return "close by"; return "chase";
    case CAM_LATE_CHASE: return "chase";
    case CAM_WIDE: return "far off";
    case CAM_SLOT: return "cargo slot";
    case CAM_BAY: return "cargo bay";
    case CAM_TOUR: return "round the ship";
    case CAM_CATCH: return s.homing ? "catch" : s.on_ship ? "cargo slot" : s.joined ? "pad" : "catch";
    case CAM_TOWER: return s.homing ? "tower" : s.on_ship ? "ahead" : "tower";
    case CAM_GROUND: return s.homing ? "ground" : s.on_ship ? "far off" : "ground";
    default: return camera_name(mode);
    }
}

// ---- Telemetry ----

static std::string clock_text(float t) {
    const int s = (int)floorf(fabsf(t) + 1e-3f);
    char b[32];
    std::snprintf(b, sizeof b, "T%c%02d:%02d:%02d", t < 0 ? '-' : '+', s / 3600, s / 60 % 60, s % 60);
    return b;
}

struct LaunchHud { int cam; float speed; bool paused; std::string help, notice; };

static void draw_launch_hud(Renderer& r, const MissionRecording& rec, const Scene& s, float clock, const LaunchHud& info, int w, int h) {
    const LaunchConfig& c = rec.up.cfg;
    const bool homing = s.homing && s.on_ship;
    const EnvState& e = s.joined ? s.stack.b : homing ? s.back.e : s.booster.e;
    const VehicleConfig& v = c.sim.vehicle;
    const WorldConfig& g = c.sim.world;
    const ShipFrame& u = s.ship;
    const StackConfig& k = c.stack;
    const float lh = r.char_h() + 3;
    float y = 24;
    auto line = [&](const std::string& t, V3 col) { r.text(26, y, t, col); y += lh; };
    auto km = [&](const char* name, float m) { line(name + (fabsf(m) < 10000 ? fmt("%8.0f m", m) : fmt(fabsf(m) < 1e6f ? "%8.1f km" : "%8.0f km", m / 1000)), kWhite); };

    // ---- Left: where it is and how it moves.
    r.panel(12, 12, 36 * r.char_w(), 18 * lh + 24, 0.62f);
    r.text(26, y, clock_text(rec.shown(clock)), kWhite, 2);
    y += 2.2f * lh;
    line(fmt("Launch %.0f, ", rec.up.frames[0].b.scenario + 1.0f) + level_name(c.sim.level), kDim);
    const bool lost = !s.joined && !s.on_ship && s.booster.phase == RP_DONE && s.booster.e.outcome != CAUGHT;
    const bool caught = !s.joined && !s.on_ship && s.booster.phase == RP_DONE && !lost;
    if (s.joined) {
        const int o = s.stack.outcome;
        const bool lighting = rec.parted && u.phase == SP_STARTING;
        line(o == LAUNCHING ? launch_phase_name(s.stack.phase) : o == AT_STAGING ? (lighting ? "Hot staging" : "Main engine cutoff") : launch_outcome_name(o),
             o == LAUNCHING || o == AT_STAGING ? kAmber : kRed);
    } else if (homing) {
        const int o = s.back.e.outcome;
        line(std::string("Ship: ") + (o == CAUGHT || o == RUNNING ? home_phase_name(s.back.phase) : outcome_name(o)), s.back.phase == HP_HANG ? kGreen : s.back.phase == HP_LOST ? kRed : kAmber);
    } else if (s.on_ship) line(std::string("Ship: ") + ship_phase_name(u.phase), u.phase == SP_DONE ? kGreen : kAmber);
    else line(std::string("Booster: ") + (caught ? "caught" : lost ? outcome_name(s.booster.e.outcome) : return_phase_name(s.booster.phase)), caught ? kGreen : lost ? kRed : kAmber);
    line(s.joined ? "Booster's computer flies both" : s.on_ship ? (homing && s.back.agent ? "Trained agent" : homing ? "Ship's guidance" : "Ship's computer") : s.booster.phase < RP_LANDING ? "Return guidance" : rec.agent ? "Trained agent" : "Hand-written pilot", kDim);
    y += 0.5f * lh;
    const V3 up = rotate(s.hull.q, v3(0, 0, 1)), vel = s.hull.vel;
    const float speed = length(vel);
    float high, across;
    if (homing) {
        const V3 to = e.pos - c.site.tower1() - v3(g.catch_x, 0, 0);
        high = e.pos.z;
        across = sqrtf(to.x * to.x + to.y * to.y);
    } else if (s.on_ship) {
        const V3 at = flat_of(u.r);
        high = at.z;
        across = sqrtf(at.x * at.x + at.y * at.y);
    } else {
        const V3 off = e.pos - v3(g.mount_x, g.mount_y, g.mount_height);
        high = off.z;
        across = sqrtf(off.x * off.x + off.y * off.y);
    }
    km("Altitude     ", high);
    line(fmt("Speed        %8.0f km/h", speed * 3.6f), kWhite);
    line(fmt("             %8.1f m/s", speed), kDim);
    line(fmt("Climbing     %8.1f m/s", vel.z), kWhite);
    km(s.joined || (s.on_ship && !homing) ? "Downrange    " : "From tower   ", across);
    line(fmt("Lean         %8.1f deg", acosf(clampf(up.z, -1, 1)) / kDeg), kWhite);
    if (homing) {
        const HomeFrame& b = s.back;
        line(fmt("Mach         %8.1f", b.mach), kWhite);
        line(fmt("Air pressure %8.1f kPa", b.q / 1000), kWhite);
        line(fmt("Felt load    %8.2f g", e.f.load), kWhite);
        line(fmt("Aft flaps    %5.0f  %5.0f deg", b.flap[0] / kDeg, b.flap[1] / kDeg), kWhite);
        line(fmt("Front flaps  %5.0f  %5.0f deg", b.flap[2] / kDeg, b.flap[3] / kDeg), kWhite);
    } else if (s.on_ship) {
        if (u.perigee > 0) line("Orbit       " + fmt("%4.0f x %.0f km", u.perigee / 1000, u.apogee / 1000), kGreen);
        else line(fmt("Would peak at%8.0f km", u.apogee / 1000), kWhite);
        line(fmt("Felt load    %8.2f g", u.load), kWhite);
        line(fmt("Cargo door   %8.0f %%", 100 * u.door), u.door > 0 ? kWhite : kDim);
        line(fmt("Satellites   %5.0f of %.0f out", (float)u.sats_out, (float)kSats), u.sats_out ? kGreen : kDim);
    } else {
        const float q = s.joined ? s.stack.q : s.booster.q, mach = s.joined ? s.stack.mach : s.booster.mach;
        const float bend_most = s.joined ? k.max_q_alpha : c.sim.reward.max_bend;
        line(fmt("Mach         %8.1f", mach), kWhite);
        line(fmt("Air pressure %8.1f kPa", q / 1000), s.joined && q > 0.8f * c.ascent.q_limit ? kAmber : kWhite);
        const bool past = s.joined && s.stack.max_q_at > 0 && clock > s.stack.max_q_at + 1 && q < 0.97f * s.stack.max_q;
        line(past ? fmt("  highest %.1f kPa at T+%.0f s", s.stack.max_q / 1000, s.stack.max_q_at) : "", kDim);
        line(fmt("Side load    %8.0f %% of limit", 100 * e.f.bend / bend_most), e.f.bend > 0.6f * bend_most ? kRed : kWhite);
    }
    if (info.cam < 0) line(info.speed == 1 ? "" : fmt("Shown at %.1fx speed", info.speed), kDim);
    else line(std::string("Camera: ") + cam_label(info.cam, s) + fmt("  %.3gx", info.speed >= 10 ? roundf(info.speed) : roundf(info.speed * 10) / 10) + (info.paused ? "  PAUSED" : ""), kDim);

    // What has happened lately.
    int last = -1;
    for (size_t i = 0; i < rec.events.size(); ++i) if (rec.events[i].clock <= clock) last = (int)i;
    if (last >= 0) {
        const int shown = 4, first = std::max(0, last - shown + 1);
        y = 18 * lh + 24 + 12 + 10;
        r.panel(12, y, 36 * r.char_w(), (last - first + 1) * lh + 16, 0.62f);
        y += 8;
        for (int i = first; i <= last; ++i) {
            const FlightEvent& ev = rec.events[i];
            const float age = clock - ev.clock;
            const std::string at = clock_text(rec.shown(ev.clock));
            line((rec.is_home(ev.clock) ? at : at.substr(0, 2) + at.substr(5)) + " " + ev.name, age < 5 ? kAmber : i == last ? kWhite : kDim);
        }
    }

    // ---- Right: the engines, seen from above, body +x to the right.
    const float width = 34 * r.char_w(), left = w - width - 12, map = 9.0f * lh;
    r.panel(left, 12, width, 13 * lh + map + 24, 0.62f);
    y = 24;
    float low = 1, most = 0, thrust = 0;
    int lit = 0;
    const float cx = left + 0.5f * width, cy = y + 0.5f * map;
    auto mark = [&](V3 p, float zoom, float size, float level, bool dead) {
        r.lamp(cx + p.x * zoom, cy - p.y * zoom, size, level, dead);
        if (level > 0.01f) { low = minf(low, level); most = maxf(most, level); ++lit; }
    };
    if (homing) {
        const float zoom = 0.40f * map / 4.0f;
        for (int i = 0; i < kShipEngines; ++i) mark(ship_engine_pos(i), zoom, (i < 3 ? 0.62f : 1.15f) * zoom, i < 3 ? e.f.level[i] : 0.0f, i < 3 && !engine_ok(e, i));
        thrust = s.back.thrust;
    } else if (s.on_ship) {
        const float zoom = 0.40f * map / 4.0f;
        for (int i = 0; i < kShipEngines; ++i) mark(ship_engine_pos(i), zoom, (i < 3 ? 0.62f : 1.15f) * zoom, u.level[i], false);
        thrust = u.thrust;
    } else {
        const float zoom = 0.43f * map / v.outer_radius, size = 0.40f * zoom;
        for (int i = 0; i < kOuterEngines; ++i) mark(outer_pos(v, i), zoom, size, s.joined ? s.stack.outer[i] : 0.0f, s.joined && !outer_ok(s.stack, i));
        for (int i = 0; i < kEngines; ++i) mark(engine_pos(v, i), zoom, size, e.f.level[i], !engine_ok(e, i));
        if (s.joined) thrust = s.stack.thrust;
        else for (float l : e.f.level) thrust += engine_thrust(v, l, atmosphere(e.pos.z).pressure);
    }
    y += map;
    auto row = [&](const std::string& t, V3 col) { r.text(left + 14, y, t, col); y += lh; };
    const float mass = s.joined ? stack_mass(c, e.f.prop).mass : homing ? home_mass(c, e.f.prop).mass : s.on_ship ? ship_mass(c, u.prop, kSats - u.sats_out).mass
                                : mass_props(v, e.f.prop).mass + (s.booster.ring == 1 ? k.ring_mass : 0.0f);
    row(fmt("Engines      %5.0f of %.0f", (float)lit, s.on_ship ? (float)kShipEngines : (float)(kEngines + kOuterEngines)), lit ? kAmber : kDim);
    row(lit ? fmt("Throttle     %5.0f to %.0f %%", low * 100, most * 100) : "Throttle       off", kWhite);
    row(fmt("Thrust       %5.1f MN", thrust / 1e6f), kWhite);
    const float gx = s.on_ship && !homing ? u.gimbal[0] : e.f.gimbal[0], gy = s.on_ship && !homing ? u.gimbal[1] : e.f.gimbal[1];
    row(fmt("Gimbal       %5.1f  %5.1f deg", gx / kDeg, gy / kDeg), kWhite);
    if (s.joined || s.on_ship) row(fmt("Felt load    %5.2f g", s.on_ship && !homing ? u.load : e.f.load), kWhite);
    else row(fmt("Fins         %5.1f to %.1f deg", minf(minf(e.f.fin[0], e.f.fin[1]), minf(e.f.fin[2], e.f.fin[3])) / kDeg,
                 maxf(maxf(e.f.fin[0], e.f.fin[1]), maxf(e.f.fin[2], e.f.fin[3])) / kDeg), kWhite);
    row(fmt("Mass         %5.0f t", mass / 1000), kWhite);
    y += 0.5f * lh;
    auto gauge = [&](const char* name, float tonnes, float full) {
        row(std::string(name) + fmt("%5.0f t", tonnes), kWhite);
        const float x = left + 14 + 21 * r.char_w(), wide = width - 28 - 21 * r.char_w();
        r.bar(x, y - lh + 4, wide, lh - 8, {0.25f, 0.28f, 0.32f}, 0.8f);
        r.bar(x, y - lh + 4, wide * clampf(tonnes / full, 0, 1), lh - 8, kWhite, 0.85f);
    };
    const float share = c.ship.lox / (c.ship.lox + c.ship.ch4);
    const float in_booster = s.joined ? e.f.prop : s.booster.e.f.prop;
    gauge("Booster LOX  ", in_booster * k.lox_share / 1000, k.prop * k.lox_share / 1000);
    gauge("Booster CH4  ", in_booster * (1 - k.lox_share) / 1000, k.prop * (1 - k.lox_share) / 1000);
    const float left_in = s.homing ? s.back.e.f.prop : rec.parted && !s.joined ? u.prop : c.ship.lox + c.ship.ch4;
    const float held = s.homing ? c.home.prop / (c.ship.lox + c.ship.ch4) : 1.0f;  // only its small tanks are for landing
    gauge(s.homing ? "Landing LOX  " : "Ship LOX     ", left_in * share / 1000, held * c.ship.lox / 1000);
    gauge(s.homing ? "Landing CH4  " : "Ship CH4     ", left_in * (1 - share) / 1000, held * c.ship.ch4 / 1000);
    y += 0.5f * lh;
    if (s.on_ship) {
        row(std::string("Booster ") + (s.booster.phase < RP_DONE ? "on its way back" : s.booster.e.outcome == CAUGHT ? "caught at " + clock_text(rec.landed()).substr(5) : "lost"),
            s.booster.phase < RP_DONE ? kDim : s.booster.e.outcome == CAUGHT ? kGreen : kRed);
    } else {
        const V3 wind = c.site.to_map(mean_wind(c.sim.wind, e.f, e.pos.z) + e.f.gust);
        const float from = atan2f(-wind.x, -wind.y) / kDeg;
        row(fmt("Wind here    %5.0f mph from %03.0f", sqrtf(wind.x * wind.x + wind.y * wind.y) / kMph, from < 0 ? from + 360 : from), kWhite);
        const float hot = maxf(e.f.peak[0], e.f.peak[1]);
        row(fmt("Tower got to %5.0f C of %.0f", hot, c.sim.heat.limit), hot > 0.8f * c.sim.heat.limit ? kRed : hot > 200 ? kAmber : kDim);
    }

    if (!info.help.empty()) {
        r.panel(0, h - lh - 8, (float)w, lh + 8, 0.55f);
        r.text(26, h - lh - 2, info.help, kDim);
    }
    if (!info.notice.empty()) {
        r.panel(12, h - 2 * lh - 26, (info.notice.size() + 3) * r.char_w(), lh + 8, 0.62f);
        r.text(26, h - 2 * lh - 20, info.notice, kWhite);
    }
}

static int fail(const std::string& msg) {
    std::fprintf(stderr, "Error: %s\n", msg.c_str());
    return 1;
}

static bool wants_ship(const MissionRecording& r, int follow, float t) {
    return follow == FOLLOW_SHIP || (follow == FOLLOW_AUTO && r.parted && t > r.watched());
}

// The latest explosion pushes the camera back.
static Camera thrown(const Camera& cam, const Scene& s) {
    if (s.view.origin.z > 0) return cam;
    const Explosion* last = nullptr;
    for (const Explosion& x : s.view.blasts) if (x.age < kAftermath + 1 && (!last || x.age < last->age)) last = &x;
    return last ? stand_back(cam, last->at, last->age, last->size) : cam;
}

// The free camera keeps its place over the ground.
static Camera from_ground(Camera c, const Scene& s) { c.pos = c.pos - s.view.origin; return c; }

// Draws one moment. Returns the scene, for the telemetry.
struct Frame { Shot shot; Camera cam; };
static Frame frame_at(const MissionRecording& r, const LaunchView& o, float t, Scene& s) {
    Frame f;
    f.shot = direct(r, t);  // time runs the same for every camera
    if (o.cam != CAM_AUTO) f.shot = {o.cam, wants_ship(r, o.follow, t), f.shot.rate};
    else if (o.follow != FOLLOW_AUTO && r.parted && t >= r.part && f.shot.ship != (o.follow == FOLLOW_SHIP)) f.shot = {CAM_CHASE, o.follow == FOLLOW_SHIP, f.shot.rate};
    compose(r, t, f.shot.ship, s);
    start_at_ship(s);
    f.cam = o.cam == CAM_FREE ? from_ground(o.free_cam, s) : f.shot.cam == CAM_TOUR && s.on_ship && !s.homing ? tour_camera(r.up.cfg, s, r, t) : launch_camera(f.shot.cam, r.up.cfg, s, t);
    if (o.cam != CAM_FREE) f.cam = thrown(f.cam, s);
    return f;
}

// Through black where time is skipped: cut hard, the Earth would jump under a ship that stays put.
// rate: seconds of flight per second of watching.
static void fade_at_cuts(Renderer& ren, const MissionRecording& r, float t, float rate, int w, int h) {
    float dark = 0;
    auto near_to = [&](float from, float to) { dark = maxf(dark, 1 - (t <= from ? from - t : t >= to ? t - to : 0.0f) / maxf(0.4f * rate, 1e-3f)); };
    for (const Cut& c : r.cuts) near_to(c.from, c.to);
    if (!r.home.empty()) near_to(r.home.front().clock, r.home.front().clock);
    if (dark <= 0) return;
    ren.bar(0, 0, (float)w, (float)h, v3(0, 0, 0), dark);
    ren.flush_overlay();
}

// For a few seconds after time was skipped: what this is, and how much later.
// Big across the picture for a few seconds after a jump in time: where we are now, and how much later it is.
static void draw_title(Renderer& ren, const std::string& what, float gone, const std::string& clock, float age, int w, int h) {
    const float show = minf(ease(age, 0.1f, 0.6f), 1 - ease(age, 3.2f, 3.9f));
    if (show <= 0) return;
    const float later = roundf(gone / 60);
    const std::string when = (gone < 1 ? "" : gone < 50 ? fmt("%.0f seconds later   ", gone) : later < 1.5f ? "A minute later   " : later < 90 ? fmt("%.0f minutes later   ", later) : fmt("%.0f hours later   ", roundf(gone / 3600))) + clock;
    const float big = 0.075f * h, small = 0.036f * h, y = 0.15f * h;
    ren.title(0.5f * (w - ren.title_w(what, big)), y, what, kWhite, big, show);
    ren.title(0.5f * (w - ren.title_w(when, small)), y + 1.1f * big, when, kAmber, small, show);
    ren.flush_overlay();
}

static void title_after_cut(Renderer& ren, const MissionRecording& r, float t, float rate, int w, int h) {
    const char* what = nullptr;
    float at = 0, gone = 0;
    for (const Cut& c : r.cuts) if (t >= c.to) { what = c.title; at = c.to; gone = c.to - c.from; }
    if (r.is_home(t)) { what = "The ship comes home"; at = r.home.front().clock; gone = r.skipped; }
    if (!what) return;
    draw_title(ren, what, gone, clock_text(r.shown(t)), (t - at) / maxf(rate, 1.0f), w, h);
}

static int export_video(const LaunchView& o, const MissionRecording& rec, Renderer& ren) {
    VideoWriter video;
    std::string err = video.open(o.video, o.w, o.h, o.fps);
    if (!err.empty()) return fail(err);
    SteelMap steel;
    Scene s;
    std::vector<unsigned char> px;
    const float step = 1.0f / o.fps;
    float t = maxf(rec.unshown(o.time), rec.begin()), lingered = 0;  // two seconds on the end
    int frames = 0;
    while (lingered < 2) {
        const Frame f = frame_at(rec, o, t, s);
        steel.seek(rec, t);
        ren.draw(s.view, steel, f.cam, frames * step, o.w, o.h);
        fade_at_cuts(ren, rec, t, o.speed * f.shot.rate, o.w, o.h);
        if (o.overlay) { draw_launch_hud(ren, rec, s, t, {f.shot.cam, o.speed * f.shot.rate, false, "", ""}, o.w, o.h); ren.flush_overlay(); }
        title_after_cut(ren, rec, t, o.speed * f.shot.rate, o.w, o.h);
        ren.read_pixels(px);
        if (!video.frame(px.data())) { video.close(); return fail("ffmpeg stopped early"); }
        ++frames;
        if (t >= rec.end()) lingered += step;
        t = minf(rec.past_cut(t + step * o.speed * f.shot.rate), rec.end());
    }
    err = video.close();
    if (!err.empty()) return fail(err);
    std::printf("%s: %s, %d frames\n", o.video, rec.parted ? (std::string("booster ") + outcome_name(rec.landing) + (rec.home.empty() ? "" : std::string(", ship ") + outcome_name(rec.ship_landing))).c_str() : launch_outcome_name(rec.up.frames.back().outcome), frames);
    return 0;
}

// ---- The short film ----

// The best of the flight in under two minutes: each shot is a stretch of the flight, a camera
// and how fast time runs.
enum FilmCamera { FC_DIRECTOR, FC_PAD, FC_FINS, FC_ENGINES, FC_ARMS, FC_TOUR, FC_PAIR, FC_SHIP_ARMS, FC_AROUND };
struct FilmShot {
    float from, seconds, rate;      // s from T-0; s of film; s of flight per s of film
    FilmCamera cam; int mode;       // mode: for the director's own cameras
    bool ship;
    const char* title;              // starts a chapter: named in the corner, and faded in
    float panels = 0;               // s of film that the telemetry is up for, from its start
    float to() const { return from + seconds * rate; }
};

constexpr float kPanelScale = 1.2f;  // larger than in the window: films are watched on phones
constexpr float kBetweenCatches = 43.38f;  // s of film: the music's first and second chorus

static std::vector<FilmShot> film_shots(const MissionRecording& r) {
    std::vector<FilmShot> f;
    auto add = [&](float from, float seconds, float rate, FilmCamera cam, int mode, bool ship, const char* title = nullptr) { f.push_back({from, seconds, rate, cam, mode, ship, title}); };
    const OrbitConfig& o = r.up.cfg.orbit;
    const float part = r.part, boost = event_at(r, "Boostback burn", part + 20);
    float caught = r.landed();  // when its pins touch the rails
    for (const BoosterFrame& b : r.back) if (b.e.touched) { caught = b.clock; break; }
    float lit = caught - 20, low = caught - 10, close = caught - 5;  // landing engines; 700 m and 25 m above the arms
    bool burned = false;
    for (size_t i = r.back.size(); i-- > 0 && r.back[i].clock > caught - 30;) {
        const EnvState& e = r.back[i].e;
        const float above = e.pos.z - r.back.back().e.pos.z;
        if (above < 25) close = r.back[i].clock;
        if (above < 700) low = r.back[i].clock;
        int burning = 0;
        for (int k = 0; k < kEngines; ++k) burning += e.f.level[k] > 0.3f;
        if (burning >= 3) { lit = r.back[i].clock; burned = true; }
        else if (burned && !burning) break;  // it may have tried them for a moment before
    }
    add(-3.2f, 5.0f, 1, FC_PAD, 0, false, "Liftoff");
    add(2.2f, 6.5f, 1, FC_DIRECTOR, CAM_TOWER, false);
    add(52, 3.5f, 1, FC_DIRECTOR, CAM_CHASE, false);
    for (FilmShot& s : f) s.panels = s.seconds;  // the engines on show for the launch and both landings
    add(part - 1.8f, 5.4f, 1, FC_DIRECTOR, CAM_SPLIT, false, "Stage separation");
    add(part + 4, 4.0f, 2, FC_DIRECTOR, CAM_FLIP, false);
    add(boost + 4, 2.8f, 2, FC_DIRECTOR, CAM_CHASE, false);
    const size_t landing = f.size();
    add(lit - 12, 4.2f, 1.5f, FC_FINS, 0, false, "Booster catch");
    add(lit - 1.5f, 4.2f, 0.7f, FC_ENGINES, 0, false);
    add(lit + 1.4f, maxf(low - lit - 1.4f, 1.5f), 1, FC_DIRECTOR, CAM_GROUND, false);
    add(low, close - low, 1, FC_DIRECTOR, CAM_TOWER, false);
    add(close, (caught - close) / 0.8f + 3.6f, 0.8f, FC_ARMS, 0, false);
    for (size_t i = landing; i < f.size(); ++i) f[i].panels = f[i].seconds;
    if (r.home.empty()) return f;

    const float air = r.home.front().clock, belly = event_at(r, "Belly flop", r.end()), flip = event_at(r, "Ship flips upright", r.end()), home = event_at(r, "Ship caught", r.end());
    float level = flip - 15, fire = flip + 3, over = home - 4;  // last level fall; landing engines; its base 30 m above where it ends
    for (const HomeFrame& h : r.home) if (h.clock > belly + 20 && h.clock < flip - 8 && fabsf(rotate(h.e.q, v3(0, 0, 1)).z) < 0.06f) level = h.clock;
    for (const HomeFrame& h : r.home) if (h.clock >= flip && h.e.f.level[0] + h.e.f.level[1] + h.e.f.level[2] > 0.3f) { fire = h.clock; break; }
    for (const HomeFrame& h : r.home) if (h.e.pos.z - r.home.back().e.pos.z < 30) { over = h.clock; break; }
    const size_t first = f.size();
    add(o.first + 1, 5.0f, 2.4f, FC_TOUR, 0, true, "Starlink deploy");
    add(o.first + o.every + 1, 4.5f, 2.6f, FC_TOUR, 0, true);
    add(o.first + 2 * o.every + 6, 4.5f, 3, FC_TOUR, 0, true);
    add(air + 0.22f * (belly - air), 4.2f, 5, FC_DIRECTOR, CAM_CHASE, true, "Ship catch");
    add(level - 3, 3.6f, 1.5f, FC_DIRECTOR, CAM_CHASE, true);
    const size_t flipping = f.size();
    add(fire - 2.2f, 5.0f, 1, FC_DIRECTOR, CAM_FLIP, true);
    add(fire + 2.8f, (over - fire - 2.8f) / 0.7f, 0.7f, FC_PAIR, 0, true);
    add(over, (home - over) / 0.8f, 0.8f, FC_SHIP_ARMS, 0, true);
    float between = 3.6f;
    for (size_t i = first; i < f.size(); ++i) between += f[i].seconds;
    f[first].seconds += 0.5f * (kBetweenCatches - between);  // the satellites take up the slack
    f[first + 2].seconds += 0.5f * (kBetweenCatches - between);
    for (size_t i = flipping; i < f.size(); ++i) f[i].panels = f[i].seconds;
    add(home, 16.5f, 1, FC_AROUND, 0, true);
    f.back().panels = 4;
    return f;
}

static Camera film_camera(const FilmShot& f, const MissionRecording& r, const Scene& s, float t) {
    const LaunchConfig& c = r.up.cfg;
    const WorldConfig& w = c.sim.world;
    const float u = clampf((t - f.from) / (f.seconds * f.rate), 0.0f, 1.0f), e = u * u * (3 - 2 * u);
    const EnvState& b = s.hull;
    const V3 one = c.site.tower1(), between = one * 0.5f;
    auto circle = [](V3 about, float deg, float away, float up) { return about + v3(cosf(deg * kDeg) * away, sinf(deg * kDeg) * away, up); };
    Camera cam;
    auto set = [&](V3 pos, V3 look, float fov) { cam.pos = pos; cam.pos.z = maxf(cam.pos.z, 3); cam.fov_y = fov * kDeg; cam.look_at(look); return cam; };
    switch (f.cam) {
    case FC_PAD: {  // low, beside the mount
        const V3 pad = v3(w.mount_x, w.mount_y, w.mount_height);
        return set(circle(pad, -62 + 6 * u, 150 + 12 * u, -8), v3(pad.x, pad.y, 62), 52);
    }
    case FC_FINS: {
        const V3 hub = b.pos + rotate(b.q, v3(0, 0, c.sim.vehicle.fin_z));
        return set(circle(hub, -80 + 22 * u, 23, 4.5f), hub - v3(0, 0, 2), 46);
    }
    case FC_ENGINES: {
        const V3 base = b.pos + rotate(b.q, v3(0, 0, 4));
        return set(circle(base, -50 + 25 * u, 46, -15), base - v3(0, 0, 3), 47);
    }
    case FC_ARMS: return set(circle(v3(w.catch_x, 0, w.rail_z), -58 + 26 * u, 112, 6), v3(w.catch_x - 4, 0, w.rail_z - 22), 48);
    case FC_PAIR:  // both towers: one full, one waiting
        return set(circle(between, -74 + 5 * u, 400 - 25 * u, 26), between + v3(0, 0, 105), 62);
    case FC_SHIP_ARMS:  // past the ship to the booster on the other tower
        return set(circle(one, -22 + 5 * u, 165, 138), one + v3(-30, 8, 100), 50);
    case FC_AROUND:  // on from there: out, up and round over the sea until both stand side by side
        return set(circle(one * (1 - 0.5f * e), -17 - 100 * e, 165 + 260 * e, 138 + 50 * e), one * (1 - 0.5f * e) + v3(-30 * (1 - e), 8 * (1 - e), 100 - 25 * e), 50 + 4 * e);
    case FC_TOUR: return tour_camera(c, s, r, t);
    default: return launch_camera(f.mode, c, s, t);
    }
}

static int export_film(const LaunchView& o, const MissionRecording& rec, Renderer& ren) {
    const std::vector<FilmShot> shots = film_shots(rec);
    VideoWriter video;
    std::string err = video.open(o.video, o.w, o.h, o.fps);
    if (!err.empty()) return fail(err);
    SteelMap steel;
    Scene s;
    std::vector<unsigned char> px;
    float start = 0, chapter = 0;  // s of film
    const char* title = nullptr;
    int frames = 0;
    for (size_t i = 0; i < shots.size(); ++i) {
        const FilmShot& f = shots[i];
        if (f.title) { title = f.title; chapter = start; }
        std::printf("%6.2f s  T%+8.1f  %.1f s at %.1fx  %s\n", start, rec.shown(f.from), f.seconds, f.rate, f.title ? f.title : "");
        const float end = start + f.seconds;
        const bool last = i + 1 == shots.size(), closing = last || shots[i + 1].title;
        for (float now; (now = (float)frames / o.fps) < end; ++frames) {
            const float t = minf(f.from + (now - start) * f.rate, rec.end());
            compose(rec, t, f.ship, s);
            start_at_ship(s);
            steel.seek(rec, t);
            ren.draw(s.view, steel, film_camera(f, rec, s, t), now, o.w, o.h);
            if (o.overlay && now - start < f.panels) {
                const bool before = i && shots[i - 1].panels >= shots[i - 1].seconds, after = !last && shots[i + 1].panels > 0;
                const float in = before || f.title ? 1.0f : ease(now - start, 0, 0.5f), out = after || (closing && !last) ? 1.0f : 1 - ease(now - start, f.panels - 0.6f, f.panels);
                draw_launch_hud(ren, rec, s, t, {-1, f.rate, false, "", ""}, (int)(o.w / kPanelScale), (int)(o.h / kPanelScale));
                ren.flush_overlay(kPanelScale, minf(in, out));
            }
            const float age = now - chapter, show = minf(ease(age, 0.3f, 0.8f), 1 - ease(age, 3.2f, 3.8f));
            if (o.overlay && show > 0) {
                const float big = 0.062f * o.h;
                ren.title(0.05f * o.w, 0.84f * o.h, title, kWhite, big, show);
                if (f.panels <= 0) ren.title(0.05f * o.w, 0.84f * o.h + 1.1f * big, clock_text(rec.shown(t)), kAmber, 0.5f * big, show);
            }
            const float dark = maxf(f.title ? 1 - ease(now - start, 0, 0.25f) : 0.0f, closing ? ease(now, end - (last ? 1.5f : 0.25f), end) : 0.0f);
            if (dark > 0) ren.bar(0, 0, (float)o.w, (float)o.h, v3(0, 0, 0), dark);
            ren.flush_overlay();
            ren.read_pixels(px);
            if (!video.frame(px.data())) { video.close(); return fail("ffmpeg stopped early"); }
        }
        start = end;
    }
    err = video.close();
    if (!err.empty()) return fail(err);
    std::printf("%s: booster %s, ship %s, %.1f s\n", o.video, outcome_name(rec.landing), outcome_name(rec.ship_landing), start);
    return 0;
}

static void run_window(const LaunchConfig& cfg, const LaunchView& o, std::vector<MissionRecording>& recs) {
    Window win;
    win.create(o.w, o.h, true);
    Renderer ren;
    ren.init(cfg.sim);
    LaunchView view = o;  // the camera and whom it follows change with the keys
    int cur = o.pick;
    float t = o.time, speed = o.speed, notice_left = 0, shown_for = 0;
    float yaw = 0, pitch = 0;
    Camera& free_cam = view.free_cam;
    auto aim_from = [&] { yaw = atan2f(free_cam.fwd.y, free_cam.fwd.x); pitch = asinf(clampf(free_cam.fwd.z, -1, 1)); };
    aim_from();
    std::vector<int> broken(recs.size(), cfg.sabotage);  // which of them have had their engines broken with X
    bool paused = false, swung = false;  // swung: the orbit camera has been placed
    Orbit orbit;
    SteelMap steel;
    Scene s;
    std::string notice, skip_to;  // skip_to: the title after a jump by key
    float skip_gone = 0, skip_age = 99;
    auto say = [&](const std::string& m) { notice = m; notice_left = 5; std::puts(m.c_str()); };
    auto last = std::chrono::steady_clock::now();
    while (win.open) {
        win.poll();
        auto now = std::chrono::steady_clock::now();
        const float dt = minf(std::chrono::duration<float>(now - last).count(), 0.1f);
        last = now;
        shown_for += dt;
        const bool* hit = win.pressed;
        if (hit[VK_ESCAPE]) break;
        const int before = cur;
        if (hit['N']) cur = (cur + 1) % (int)recs.size();
        if (hit['P']) cur = (cur + (int)recs.size() - 1) % (int)recs.size();
        if (hit['X'] && recs[cur].parted) {  // for fun: the same flight, but what is being watched loses its engines
            LaunchConfig bad = cfg;
            bad.sabotage = broken[cur] ? 0 : s.on_ship ? 2 : 1;
            broken[cur] = bad.sabotage;
            recs[cur] = fly_mission(bad, cur, o.seed, o.lander, o.ship_lander);
            steel = SteelMap();
            say(bad.sabotage == 0 ? "Engines mended" : bad.sabotage == 1 ? "The booster's engines will fail" : "The ship's engines will fail");
            const MissionRecording& now_ = recs[cur];
            const float at = event_at(now_, bad.sabotage == 2 || (bad.sabotage == 0 && s.on_ship) ? "Ship flips upright" : now_.agent ? "Trained agent takes over" : "Landing pilot takes over", now_.begin());
            t = at - 4;
        }
        const MissionRecording& rec = recs[cur];
        if (hit['R'] || cur != before) t = rec.begin();
        if (hit[VK_SPACE]) paused = !paused;
        if (hit[VK_OEM_4]) speed = maxf(speed * 0.5f, 0.125f);
        if (hit[VK_OEM_6]) speed = minf(speed * 2.0f, 32.0f);
        if (hit[VK_TAB]) {  // on to the next thing that happens
            for (const FlightEvent& e : rec.events) if (e.clock - 3 > t + 0.5f) {
                skip_gone = rec.shown(e.clock - 3) - rec.shown(t);
                t = e.clock - 3;
                skip_to = e.name;
                skip_age = 0;
                break;
            }
        }
        if (hit['V'] && rec.parted && t >= rec.part) {
            view.follow = s.on_ship ? FOLLOW_BOOSTER : FOLLOW_SHIP;
            say(view.follow == FOLLOW_SHIP ? "Following the ship" : "Following the booster");
        }
        for (int k = 0; k < CAM_COUNT; ++k) if (hit['1' + k]) {
            if (k == CAM_FREE && view.cam != CAM_FREE) {  // start from the current view
                free_cam = view.cam == CAM_ORBIT ? orbit.view(hull_of(cfg, s), s.hull, -s.view.origin.z) : frame_at(rec, view, t, s).cam;
                free_cam.pos = free_cam.pos + s.view.origin;
                aim_from();
            }
            if (k == CAM_ORBIT) swung = false;
            if (k == CAM_AUTO) view.follow = FOLLOW_AUTO;
            view.cam = k;
        }
        Frame f = frame_at(rec, view, t, s);
        const float scrub = (win.down[VK_RIGHT] ? 10.0f : 0.0f) - (win.down[VK_LEFT] ? 10.0f : 0.0f);
        const bool fast = win.down[VK_SHIFT] && view.cam != CAM_FREE;
        if (scrub != 0) t += scrub * (fast ? 10 : 1) * dt;
        else if (!paused) t += dt * speed * f.shot.rate;
        t = clampf(rec.past_cut(t, scrub < 0), rec.begin(), rec.end());
        f = frame_at(rec, view, t, s);

        if (view.cam != CAM_FREE && (win.mouse_dx != 0 || win.mouse_dy != 0 || win.wheel != 0)) {  // swing around it
            if (view.cam != CAM_ORBIT) {
                orbit.take_over(f.cam, hull_of(cfg, s), s.hull);
                if (view.follow == FOLLOW_AUTO && !s.joined) view.follow = s.on_ship ? FOLLOW_SHIP : FOLLOW_BOOSTER;
                swung = true;
            }
            view.cam = f.shot.cam = CAM_ORBIT;
            orbit.drag(win.mouse_dx, win.mouse_dy, win.wheel);
        }
        if (view.cam == CAM_ORBIT) {
            if (!swung) { orbit = start_orbit(s); swung = true; }
            f.cam = thrown(orbit.view(hull_of(cfg, s), s.hull, -s.view.origin.z), s);
        }
        if (view.cam == CAM_FREE) {
            yaw -= win.mouse_dx * 0.003f;
            pitch = clampf(pitch - win.mouse_dy * 0.003f, -1.55f, 1.55f);
            const V3 fwd = v3(cosf(pitch) * cosf(yaw), cosf(pitch) * sinf(yaw), sinf(pitch));
            free_cam.look_at(free_cam.pos + fwd);
            const float v = (win.down[VK_SHIFT] ? 400.0f : 60.0f) * dt;
            auto axis = [&](int a, int b) { return (win.down[a] ? v : 0.0f) - (win.down[b] ? v : 0.0f); };
            free_cam.pos = free_cam.pos + fwd * axis('W', 'S') + free_cam.right() * axis('D', 'A') + v3(0, 0, axis('E', 'Q'));
            free_cam.pos.z = maxf(free_cam.pos.z, 1.5f);
            f.cam = from_ground(free_cam, s);
        }

        if (win.width < 8 || win.height < 8) { Sleep(20); continue; }  // minimised
        // The same launch comes out of the same options, so there is nothing to save first.
        if (hit[VK_F3]) say(start_capture("launch", " --cam auto --time -10 --attempt " + std::to_string(cur + 1) + (broken[cur] == 1 ? " --crash booster" : broken[cur] == 2 ? " --crash ship" : "")));
        steel.seek(rec, t);
        ren.draw(s.view, steel, f.cam, shown_for, win.width, win.height);
        if (!paused && scrub == 0) fade_at_cuts(ren, rec, t, speed * f.shot.rate, win.width, win.height);
        if (o.overlay) {
            notice_left -= dt;
            draw_launch_hud(ren, rec, s, t, {f.shot.cam, speed * f.shot.rate, paused,
                "N/P launch  R restart  Space pause  Tab skip ahead  V ship/booster  X crash it  Left/Right scrub  [ ] speed  1-8 camera  Drag look  F2 image  F3 video  Esc",
                notice_left > 0 ? notice : ""}, win.width, win.height);
            ren.flush_overlay();
        }
        if (cur != before || hit['R'] || hit['X'] || scrub != 0) skip_age = 99;
        if (skip_age < 3.9f) draw_title(ren, skip_to, skip_gone, clock_text(rec.shown(t)), skip_age += dt, win.width, win.height);
        else title_after_cut(ren, rec, t, speed * f.shot.rate, win.width, win.height);
        if (hit[VK_F2]) say(save_shot(ren));
        ren.present(win.width, win.height);
        win.swap();
    }
}

int run_launch(const LaunchConfig& cfg, const LaunchView& o) {
    if (!o.shot && !o.video) {
        std::vector<MissionRecording> recs = fly_missions(cfg, kLaunches, o.seed, o.lander, o.ship_lander);
        run_window(cfg, o, recs);
        return 0;
    }
    const MissionRecording rec = fly_mission(cfg, o.pick, o.seed, o.lander, o.ship_lander);
    Window win;
    win.create(o.w, o.h, false);
    Renderer ren;
    ren.init(cfg.sim);
    if (o.shot) {
        Scene s;
        const float t = clampf(rec.unshown(o.time), rec.begin(), rec.end());
        const Frame f = frame_at(rec, o, t, s);
        SteelMap steel;
        steel.seek(rec, t);
        ren.draw(s.view, steel, f.cam, t - rec.begin(), o.w, o.h);
        if (o.overlay) { draw_launch_hud(ren, rec, s, t, {f.shot.cam, f.shot.rate, false, "", ""}, o.w, o.h); ren.flush_overlay(); }
        title_after_cut(ren, rec, t, f.shot.rate, o.w, o.h);
        if (!ren.save_png(o.shot)) return fail(std::string("could not write ") + o.shot);
        std::printf("%s: %s\n", o.shot, clock_text(rec.shown(t)).c_str());
        if (!o.video) return 0;
    }
    return o.film && rec.parted ? export_film(o, rec, ren) : export_video(o, rec, ren);
}
