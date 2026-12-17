#include "render/renderer.h"
#include "render/image.h"
#include "render/models.h"
#include "render/png.h"
#include "render/shaders.h"
#include "sim/catch.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>

static const int kShadowSize = 4096;
static const V3 kHomeSun = normalize(v3(0.394f, -0.543f, 0.7415f));  // as high as in the sky photo

struct Mat4 { float m[16] = {}; };  // column major
static Mat4 mul(const Mat4& a, const Mat4& b) {
    Mat4 r;
    for (int c = 0; c < 4; ++c) for (int i = 0; i < 4; ++i) for (int k = 0; k < 4; ++k)
        r.m[c * 4 + i] += a.m[k * 4 + i] * b.m[c * 4 + k];
    return r;
}
static Mat4 from_rows(V3 a, V3 b, V3 c, V3 t) {  // rotation given by rows, then translation
    Mat4 r;
    V3 v[3] = {a, b, c};
    float tt[3] = {t.x, t.y, t.z};
    for (int i = 0; i < 3; ++i) { r.m[i] = v[i].x; r.m[4 + i] = v[i].y; r.m[8 + i] = v[i].z; r.m[12 + i] = tt[i]; }
    r.m[15] = 1;
    return r;
}

static GLint loc(GLuint p, const char* n) { return glGetUniformLocation(p, n); }
static void set3(GLuint p, const char* n, V3 v) { glUniform3f(loc(p, n), v.x, v.y, v.z); }

void Camera::look_at(V3 target, V3 hint) {
    fwd = normalize(target - pos);
    up = normalize(cross(cross(fwd, hint), fwd));
}

// Disc centred under the camera, rings spaced geometrically out to 2400 km.
static MeshBuilder ground_disc() {
    MeshBuilder b;
    const int rings = 130, seg = 200;
    const V3 up = v3(0, 0, 1), white = v3(1, 1, 1);
    b.verts.push_back({v3(0, 0, 0), up, white, 0, 1});
    for (int r = 0; r < rings; ++r) {
        float rad = 2.0f * powf(1200000.0f, (float)r / (rings - 1));
        for (int s = 0; s < seg; ++s) {
            float a = 2 * kPi * s / seg;
            b.verts.push_back({v3(rad * cosf(a), rad * sinf(a), 0), up, white, 0, 1});
        }
    }
    for (unsigned s = 0; s < seg; ++s) {
        unsigned t = (s + 1) % seg;
        for (unsigned k : {0u, 1 + s, 1 + t}) b.idx.push_back(k);
        for (unsigned r = 0; r + 1 < rings; ++r) {
            unsigned i = 1 + r * seg, j = i + seg;
            for (unsigned k : {i + s, j + s, j + t, i + s, j + t, i + t}) b.idx.push_back(k);
        }
    }
    return b;
}

static GLuint photo_texture(const Image& im, GLint wrap) {
    GLuint t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_SRGB8, im.w, im.h, 0, GL_RGB, GL_UNSIGNED_BYTE, im.rgb.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, wrap);
    glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY, 16.0f);
    return t;
}

// Repeatable random number in 0..1.
static float rnd(unsigned& s) {
    s = s * 1664525u + 1013904223u;
    return (s >> 8) / 16777216.0f;
}

// Grass and shrubs, standing where the aerial photo is dark or green.
static MeshBuilder plant_cover(const Image& im) {
    MeshBuilder b;
    unsigned s = 7;
    const float size = 600;
    for (int k = 0; k < 90000; ++k) {
        float x = (rnd(s) - 0.5f) * size, y = (rnd(s) - 0.5f) * size;
        if ((x > -30 && x < 175 && y > -62 && y < 52) || (y > 40 && y < 150 && x > -145 && x < 150)) continue;  // pad and tank farm
        const unsigned char* p = &im.rgb[((size_t)((0.5f - y / size) * (im.h - 1)) * im.w + (size_t)((0.5f + x / size) * (im.w - 1))) * 3];
        float r = p[0] / 255.0f, g = p[1] / 255.0f, l = p[2] / 255.0f, lum = 0.3f * r + 0.6f * g + 0.1f * l;
        if (lum > 0.60f || l > g) continue;  // sand, road, water
        if (rnd(s) > (0.66f - lum) * 4) continue;
        const float tall = (0.30f + 0.8f * rnd(s) * rnd(s)) * (g > r ? 1.4f : 1.0f), wide = tall * (0.7f + 0.9f * rnd(s));
        const V3 color = v3(powf(r, 2.6f), powf(g, 2.5f), powf(l, 2.8f)) * (0.65f + 0.5f * rnd(s));
        const int blades = 24;
        for (int i = 0; i < blades; ++i) {
            float a = 2 * kPi * (i + rnd(s)) / blades, lean = wide * (0.25f + 0.75f * rnd(s)), h = tall * (0.6f + 0.5f * rnd(s));
            V3 d = v3(cosf(a), sinf(a), 0), t = v3(-d.y, d.x, 0) * (0.008f + 0.022f * tall), o = v3(x, y, -0.03f) + d * (0.45f * wide * rnd(s));
            V3 n = normalize(d * 0.45f + v3(0, 0, 1)), mid = o + d * (0.35f * lean) + v3(0, 0, 0.6f * h);
            unsigned at = (unsigned)b.verts.size();
            b.verts.push_back({o - t * 0.6f, n, color * 0.45f, 0, 1});
            b.verts.push_back({o + t * 0.6f, n, color * 0.45f, 0, 1});
            b.verts.push_back({mid + t, n, color, 0, 1});
            b.verts.push_back({mid - t, n, color, 0, 1});
            b.verts.push_back({o + d * lean + v3(0, 0, h), n, color * 1.35f, 0, 1});
            for (unsigned j : {0u, 1u, 2u, 0u, 2u, 3u, 3u, 2u, 4u}) b.idx.push_back(at + j);
        }
    }
    return b;
}

void Renderer::load_photos() {
    const char* names[6] = {"ground_near.jpg", "ground_mid.jpg", "ground_far.jpg", "detail_gravel.jpg", "detail_grass.jpg", "detail_concrete.jpg"};
    for (int i = 0; i < 6; ++i) {
        Image im = load_jpg(names[i]);
        photo_[i] = photo_texture(im, i < 2 ? GL_CLAMP_TO_EDGE : i == 2 ? GL_MIRRORED_REPEAT : GL_REPEAT);
        if (i == 0) plants_ = upload(plant_cover(im));
    }
    const char* space[4] = {"earth_site.jpg", "earth_gulf.jpg", "earth_globe.jpg", "earth_clouds.jpg"};
    for (int i = 0; i < 4; ++i) earth_[i] = photo_texture(load_jpg(space[i]), i < 2 ? GL_CLAMP_TO_EDGE : GL_REPEAT);
    // The sky photo lights everything, so its sun is cut down to a bright spot (the
    // sun proper is a separate light) and the ground half is filled with what the
    // land reflects.
    HdrImage sky = load_hdr("sky.hdr");
    size_t sun = 0;
    for (size_t i = 0; i < sky.rgb.size() / 3; ++i) if (sky.rgb[i * 3] > sky.rgb[sun * 3]) sun = i;
    env_turn_ = (sun % sky.w + 0.5f) / sky.w + atan2f(kHomeSun.y, kHomeSun.x) / (2 * kPi);
    const float ground[3] = {0.46f, 0.43f, 0.37f};
    const size_t horizon = (size_t)sky.w * (sky.h / 2) * 3;
    for (size_t i = 0; i < sky.rgb.size(); ++i) sky.rgb[i] = i >= horizon ? ground[i % 3] : minf(sky.rgb[i] * 0.88f, 14.0f);
    glGenTextures(1, &env_tex_);
    glBindTexture(GL_TEXTURE_2D, env_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB16F, sky.w, sky.h, 0, GL_RGB, GL_FLOAT, sky.rgb.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

// The arm with the ship's lines reaches from the tower's corner to the back of the ship,
// just under its flaps.
struct LineArm { V3 hinge; float length, reach, away; };  // bearings when connected and when swung clear
static LineArm line_arm(const WorldConfig& w) {
    LineArm a;
    a.hinge = v3(w.tower_half_width - 0.6f, -w.tower_half_width + 0.6f, w.mount_height + 69.4f);
    const V3 d = v3(w.mount_x - a.hinge.x, w.mount_y - a.hinge.y, 0);
    a.length = length(d) - w.booster_radius - 0.05f;
    a.reach = atan2f(d.y, d.x);
    a.away = a.reach - 78 * kDeg;
    return a;
}

void Renderer::init(const SimConfig& c) {
    launch_.sim = cfg_ = c;
    const WorldConfig& w = world_ = c.world;
    scene_prog_  = build_program("scene", kSceneVS, kSceneFS);
    ground_prog_ = build_program("ground", kSceneVS, kGroundFS);
    sky_prog_    = build_program("sky", kFullVS, kSkyFS);
    shadow_prog_ = build_program("shadow", kShadowVS, kShadowFS);
    post_prog_   = build_program("post", kFullVS, kPostFS);
    text_prog_   = build_program("text", kTextVS, kTextFS);
    plume_prog_  = build_program("plume", kFullVS, kPlumeFS);
    ao_prog_     = build_program("ao", kFullVS, kAoFS);
    beam_prog_   = build_program("beam", kFullVS, kBeamFS);
    blast_prog_  = build_program("blast", kFullVS, kBlastFS);
    ao_apply_prog_ = build_program("ao apply", kFullVS, kAoApplyFS);

    MeshBuilder a, b, c2, d, f;
    build_site(a, w);     site_ = upload(a);
    build_carriage(b, w); carriage_ = upload(b);
    build_arm(c2, w);     arm_ = upload(c2);
    build_booster(d, w);  booster_ = upload(d);
    build_fin(f, w);      fin_ = upload(f);
    MeshBuilder twin, around, plate, rib;
    build_surroundings(around);                   around_ = upload(around);
    build_site(twin, second_tower(launch_));                          twin_ = upload(twin);
    build_scrap(plate, w, false);                 scrap_[0] = upload(plate);
    build_scrap(rib, w, true);                    scrap_[1] = upload(rib);
    MeshBuilder la, ring, skin, bits, aft, fwd;
    build_line_arm(la, line_arm(w).length);        line_arm_ = upload(la);
    build_ring(ring, w, launch_.stack);           ring_ = upload(ring);
    build_ship_skin(skin, w, launch_.ship);       ship_skin_ = upload(skin);
    build_ship_parts(bits, second_tower(launch_), launch_.ship);      ship_parts_ = upload(bits);
    build_flap(aft, true);                        aft_flap_ = upload(aft);
    build_flap(fwd, false);                       fwd_flap_ = upload(fwd);
    MeshBuilder bay, door, sat;
    build_bay(bay, launch_.ship, launch_.orbit);  bay_ = upload(bay);
    build_door(door, w, launch_.orbit);           door_ = upload(door);
    build_satellite(sat, launch_.orbit);          satellite_ = upload(sat);
    ground_ = upload(ground_disc());
    glGenVertexArrays(1, &empty_vao_);

    glGenTextures(2, shadow_tex_);
    for (GLuint tex : shadow_tex_) {
        glBindTexture(GL_TEXTURE_2D, tex);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, kShadowSize, kShadowSize, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
    }
    glGenFramebuffers(1, &shadow_fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, shadow_fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadow_tex_[0], 0);
    glDrawBuffer(GL_NONE);

    glEnable(GL_MULTISAMPLE);
    glClipControl(GL_LOWER_LEFT, GL_ZERO_TO_ONE);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    load_photos();
    init_font();
}

static GLuint color_target(GLuint* fbo, GLenum fmt, int w, int h) {
    GLuint t;
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glTexImage2D(GL_TEXTURE_2D, 0, fmt, w, h, 0, GL_RGBA, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glGenFramebuffers(1, fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, *fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t, 0);
    return t;
}

void Renderer::resize(int w, int h) {
    if (w == w_ && h == h_) return;
    if (w_) {
        GLuint f[] = {ms_fbo_, hdr_fbo_, out_fbo_, depth_fbo_, ao_fbo_}, r[] = {ms_color_, ms_depth_}, t[] = {hdr_tex_, out_tex_, depth_tex_, ao_tex_};
        glDeleteFramebuffers(5, f); glDeleteRenderbuffers(2, r); glDeleteTextures(4, t);
    }
    w_ = w; h_ = h;
    hdr_tex_ = color_target(&hdr_fbo_, GL_RGBA16F, w, h);
    glBindTexture(GL_TEXTURE_2D, hdr_tex_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_NEAREST);  // the small copies feed the glow
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenerateMipmap(GL_TEXTURE_2D);
    out_tex_ = color_target(&out_fbo_, GL_RGBA8, w, h);
    ao_tex_ = color_target(&ao_fbo_, GL_R8, w, h);
    glGenTextures(1, &depth_tex_);
    glBindTexture(GL_TEXTURE_2D, depth_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, w, h, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glGenFramebuffers(1, &depth_fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, depth_fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth_tex_, 0);
    glDrawBuffer(GL_NONE);
    glGenFramebuffers(1, &ms_fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, ms_fbo_);
    glGenRenderbuffers(1, &ms_color_);
    glBindRenderbuffer(GL_RENDERBUFFER, ms_color_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 8, GL_RGBA16F, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, ms_color_);
    glGenRenderbuffers(1, &ms_depth_);
    glBindRenderbuffer(GL_RENDERBUFFER, ms_depth_);
    glRenderbufferStorageMultisample(GL_RENDERBUFFER, 8, GL_DEPTH_COMPONENT32F, w, h);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, ms_depth_);
    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
        std::fprintf(stderr, "Framebuffer setup failed\n");
        std::exit(1);
    }
}

void Renderer::draw_parts(GLuint prog, const std::vector<Part>& parts, V3 origin) {
    GLint model = loc(prog, "uModel"), steel = loc(prog, "uSteel");
    for (const Part& p : parts) {
        Mat4 m;
        V3 c[4] = {p.x, p.y, p.z, p.pos - origin};
        for (int i = 0; i < 4; ++i) { m.m[i * 4] = c[i].x; m.m[i * 4 + 1] = c[i].y; m.m[i * 4 + 2] = c[i].z; }
        m.m[15] = 1;
        glUniformMatrix4fv(model, 1, GL_FALSE, m.m);
        glUniform1i(steel, p.steel);
        glBindVertexArray(p.mesh->vao);
        glDrawElements(GL_TRIANGLES, p.mesh->count, GL_UNSIGNED_INT, nullptr);
    }
}

// Two floats per texel: temperature now and hottest so far.
static void upload_heat(GLuint& tex, int unit, int w, int h, const std::vector<float>& data, GLint wrap) {
    glActiveTexture(GL_TEXTURE0 + unit);
    if (!tex) glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, wrap);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, w, h, 0, GL_RG, GL_FLOAT, data.data());
    glActiveTexture(GL_TEXTURE0);
}

void Renderer::add_ship(std::vector<Part>& parts, const ShipView& s) const {
    const Quat q = s.q;
    const V3 X = rotate(q, v3(1, 0, 0)), Y = rotate(q, v3(0, 1, 0)), Z = rotate(q, v3(0, 0, 1));
    const ShipConfig& u = launch_.ship;
    const OrbitConfig& o = launch_.orbit;
    parts.push_back({&ship_skin_, s.pos, X, Y, Z, 6});
    parts.push_back({&ship_parts_, s.pos, X, Y, Z, 9});
    for (int i = 0; i < 4; ++i) {
        const bool aft = i < 2;
        const V3 out = flap_span(u, i, 0), span = flap_span(u, i, s.flap[i]);
        const V3 at = out * (world_.booster_radius + 0.05f) + v3(0, 0, aft ? u.aft_flap_z : u.fwd_flap_z);
        parts.push_back({aft ? &aft_flap_ : &fwd_flap_, s.pos + rotate(q, at), rotate(q, span), rotate(q, cross(v3(0, 0, 1), span)), Z, i & 1 ? 8 : 7});
    }
    if (s.door <= 0 || !s.cargo) return;
    parts.push_back({&bay_, s.pos, X, Y, Z, 10});
    // The door swings in and up on its top edge.
    const float a = -100 * kDeg * s.door, ca = cosf(a), sa = sinf(a);
    const V3 hinge = v3(-world_.booster_radius * cosf(o.slot_half), 0, o.slot_z + 0.5f * o.slot_height);
    parts.push_back({&door_, s.pos + rotate(q, hinge), rotate(q, v3(ca, 0, -sa)), Y, rotate(q, v3(sa, 0, ca)), 0});
    for (int i = 0; i < kSats; ++i)
        parts.push_back({&satellite_, s.pos + s.sat[i], rotate(s.sat_q[i], v3(1, 0, 0)), rotate(s.sat_q[i], v3(0, 1, 0)), rotate(s.sat_q[i], v3(0, 0, 1)),
                         length(s.sat[i] - rotate(q, sat_in_bay(o, i, s.feed, 0))) < 2.5f ? 10 : 0});
}

// The exhaust of the ship's engines. In thin air the wide nozzles make a wide jet.
static Plume ship_plume(const SimConfig& c, const ShipView& s, float& burning) {
    float r2 = 0;
    V3 mid = v3(0, 0, 0);
    burning = 0;
    for (int i = 0; i < kShipEngines; ++i) {
        const V3 at = ship_engine_pos(i);
        burning += s.level[i];
        mid = mid + v3(at.x, at.y, 0) * s.level[i];
        r2 += s.level[i] * (at.x * at.x + at.y * at.y);
    }
    const float k = burning > 0 ? 1 / burning : 0.0f;
    Plume p;
    p.diam = 1.35f * c.heat.nozzle_diam * sqrtf(burning);
    p.spread = sqrtf(r2 * k);
    p.from = s.pos + rotate(s.q, mid * k + v3(0, 0, 0.3f));
    p.dir = rotate(s.q, v3(0, 0, -1));
    return p;
}

void Renderer::draw(const EnvState& e, const SteelMap& steel, const Camera& cam, float time, int w, int h, float wrecked) {
    FlightView f;
    f.booster = &e;
    if (wrecked >= 0) {
        const V3 at = e.pos + rotate(e.q, v3(0, 0, 0.2f * world_.booster_length));
        f.blasts.push_back({wrecked, at, 1, at.z < 170});
        f.show_booster = false;
    }
    f.look = e.pos + rotate(e.q, v3(0, 0, 0.5f * world_.booster_length));
    draw(f, steel, cam, time, w, h);
}

void Renderer::draw(const FlightView& view, const SteelMap& steel, const Camera& still, float time, int w, int h) {
    resize(w, h);
    // The ground shakes once the bang gets here.
    Camera cam = still;
    for (const Explosion& x : view.blasts) {
        const float d = length(x.at - still.pos), since = x.age - d / 340;
        if (since <= 0) continue;
        const float k = 0.020f * x.size * expf(-1.1f * since) * minf(1.0f, 250 / maxf(d, 1.0f));
        cam.fwd = normalize(cam.fwd + still.right() * (k * sinf(41 * since)) + still.up * (k * sinf(53 * since + 1)));
        cam.up = normalize(cross(still.right(), cam.fwd));
    }
    const EnvState& e = *view.booster;
    const StackState* stack = view.joined;
    const V3 X = v3(1, 0, 0), Y = v3(0, 1, 0), Z = v3(0, 0, 1), O = view.origin;
    const bool high_up = length(O) > 0;
    const SiteConfig& map = launch_.site;
    sun_ = rotate(conj(view.place), kHomeSun);

    // ---- Exhausts.
    std::vector<Exhaust> jets;
    float burn[kEngines + kOuterEngines] = {}, ship_burn[kShipEngines] = {};
    const float thin = powf(1 - atmosphere(maxf(e.pos.z + O.z, 0)).pressure / 101326.0f, 6);
    if (view.show_booster) {
        Exhaust x;
        x.plume = stack ? stack_plume(launch_, *stack) : plume_of(cfg_, e);
        x.burning = stack ? stack_burning(*stack) : burning(e);
        x.thin = stack || view.ship ? thin : 0;
        x.across = rotate(e.q, X);
        x.aside = rotate(e.q, Y);
        const V3 shift = e.pos - x.plume.from;  // the jets are placed from the middle of those burning
        for (int i = 0; i < kEngines + (stack ? kOuterEngines : 0); ++i) {
            const float l = burn[i] = i < kEngines ? e.f.level[i] : stack->outer[i - kEngines];
            const V3 at = i < kEngines ? engine_pos(cfg_.vehicle, i) : outer_pos(cfg_.vehicle, i - kEngines);
            x.top = maxf(x.top, l);
            if (l > 0.01f) x.jets.push_back(v3(at.x + dot(shift, x.across), at.y + dot(shift, x.aside), minf(1.0f, l * 1.5f)));
        }
        jets.push_back(x);
    }
    if (view.ship) {
        const ShipView& s = *view.ship;
        Exhaust x;
        x.plume = ship_plume(cfg_, s, x.burning);
        x.thin = powf(1 - atmosphere(maxf(s.pos.z + O.z, 0)).pressure / 101326.0f, 6);
        x.across = rotate(s.q, X);
        x.aside = rotate(s.q, Y);
        const V3 shift = s.pos - x.plume.from;
        for (int i = 0; i < kShipEngines; ++i) {
            const V3 at = ship_engine_pos(i);
            ship_burn[i] = s.level[i];
            x.top = maxf(x.top, s.level[i]);
            if (s.level[i] > 0.01f) x.jets.push_back(v3(at.x + dot(shift, x.across), at.y + dot(shift, x.aside), minf(1.0f, s.level[i] * 1.5f)));
        }
        if (x.burning > 0.01f) jets.push_back(x);
    }
    const Exhaust none = {};
    const Exhaust* brightest = &none;
    for (const Exhaust& x : jets) if (x.burning > brightest->burning) brightest = &x;

    // ---- Parts.
    std::vector<Part> parts;
    if (view.home) {
        const V3 other = view.twin ? map.tower1() : v3(0, 0, 0), E = view.twin ? map.east() : X, N = view.twin ? map.north() : Y;
        parts = {{&site_, v3(0, 0, 0), X, Y, Z, 1}, {&carriage_, v3(0, 0, e.carriage_z), X, Y, Z, 1}, {&plants_, other, E, N, Z}, {&around_, other, E, N, Z, 1}};
        for (float s : {-1.0f, 1.0f})
            parts.push_back({&arm_, v3(world_.hinge_x, s * world_.hinge_y, e.carriage_z),
                             arm_dir(s, e.arm_angle), arm_out(s, e.arm_angle), Z, s > 0 ? 2 : 3});
        if (view.twin) {
            const V3 rail = other + v3(0, 0, view.twin_rail);
            parts.push_back({&twin_, other, X, Y, Z, 1});
            parts.push_back({&carriage_, rail, X, Y, Z, 1});
            for (float s : {-1.0f, 1.0f})
                parts.push_back({&arm_, rail + v3(world_.hinge_x, s * world_.hinge_y, 0), arm_dir(s, view.twin_arm), arm_out(s, view.twin_arm), Z, 1});
        }
        const LineArm line = line_arm(world_);
        const float turn = line.reach + (line.away - line.reach) * view.swing;
        parts.push_back({&line_arm_, line.hinge, v3(cosf(turn), sinf(turn), 0), v3(-sinf(turn), cosf(turn), 0), Z, 1});
        for (Part& p : parts) p.pos = p.pos - O;
    }
    if (view.show_booster) {
        parts.push_back({&booster_, e.pos, rotate(e.q, X), rotate(e.q, Y), rotate(e.q, Z), 4});
        for (int i = 0; i < 4; ++i) {
            float cd = cosf(e.f.fin[i]), sd = sinf(e.f.fin[i]);
            V3 r = fin_dir(i), t = v3(-r.y, r.x, 0);
            parts.push_back({&fin_, e.pos + rotate(e.q, v3(0, 0, cfg_.vehicle.fin_z)), rotate(e.q, r),
                             rotate(e.q, t * cd + Z * sd), rotate(e.q, Z * cd - t * sd), 5});
        }
    }
    if (view.ring) {
        const bool on = view.ring == 1;
        const Quat q = on ? e.q : view.ring_q;
        parts.push_back({&ring_, on ? e.pos : view.ring_pos, rotate(q, X), rotate(q, Y), rotate(q, Z), 11});
    }
    if (view.ship) add_ship(parts, *view.ship);
    if (!high_up) for (const Explosion& x : view.blasts) add_debris(parts, x);

    // Shadow maps: one box around the pad, and a smaller, sharper one that follows the booster.
    V3 f = sun_ * -1.0f, r = normalize(cross(f, fabsf(f.z) > 0.99f ? Y : Z)), u = cross(r, f);
    auto seen_by_sun = [&](V3 c, float half, float depth) {  // seen from the camera
        c = c - cam.pos;
        return from_rows(r * (1 / half), u * (1 / half), f * (0.5f / depth),
                         v3(-dot(r, c) / half, -dot(u, c) / half, 0.5f - dot(f, c) * 0.5f / depth));
    };
    const Mat4 sm[2] = {seen_by_sun((view.twin ? map.tower1() * 0.5f + v3(10, 10, 55) : v3(15, 25, 55)) - O, view.twin ? 290.0f : 190.0f, view.twin ? 620.0f : 420.0f),
                        seen_by_sun(view.look, view.reach, 2 * view.reach)};
    glBindFramebuffer(GL_FRAMEBUFFER, shadow_fbo_);
    glViewport(0, 0, kShadowSize, kShadowSize);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glClearDepth(1);
    glUseProgram(shadow_prog_);
    for (int i = 0; i < 2; ++i) {
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadow_tex_[i], 0);
        glClear(GL_DEPTH_BUFFER_BIT);
        glUniformMatrix4fv(loc(shadow_prog_, "uViewProj"), 1, GL_FALSE, sm[i].m);
        draw_parts(shadow_prog_, parts, cam.pos);
    }

    // Main pass: reversed infinite depth, so 0.3 m and 1000 km coexist.
    float th = tanf(cam.fov_y / 2), tw = th * w / h;
    V3 right = cam.right();
    Mat4 proj;
    proj.m[0] = 1 / tw; proj.m[5] = 1 / th; proj.m[11] = -1; proj.m[14] = 0.3f;
    Mat4 vp = mul(proj, from_rows(right, cam.up, cam.fwd * -1.0f, v3(0, 0, 0)));

    glBindFramebuffer(GL_FRAMEBUFFER, ms_fbo_);
    glViewport(0, 0, w, h);
    glClearDepth(0);
    glClear(GL_DEPTH_BUFFER_BIT);
    glDepthFunc(GL_GREATER);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, shadow_tex_[0]);
    glActiveTexture(GL_TEXTURE0 + 12);
    glBindTexture(GL_TEXTURE_2D, shadow_tex_[1]);
    glActiveTexture(GL_TEXTURE0 + 4);
    glBindTexture(GL_TEXTURE_2D, env_tex_);
    for (int i = 0; i < 6; ++i) { glActiveTexture(GL_TEXTURE0 + 5 + i); glBindTexture(GL_TEXTURE_2D, photo_[i]); }
    for (int i = 0; i < 4; ++i) { glActiveTexture(GL_TEXTURE0 + 13 + i); glBindTexture(GL_TEXTURE_2D, earth_[i]); }
    glActiveTexture(GL_TEXTURE0);

    // Light thrown by the exhaust, centred a little way down the plume.
    const Exhaust& x = *brightest;
    V3 flame = x.burning > 0 ? x.plume.from + x.plume.dir * (6 * x.plume.diam) : v3(0, 0, 0);
    flame.z = maxf(flame.z, 2.0f - O.z);
    float glow = 260.0f * x.burning * (1 - 0.8f * x.thin);
    if (!high_up) for (const Explosion& b : view.blasts) {
        const float g = 90000 * b.size * b.size * (expf(-b.age * 4) + 0.35f * expf(-b.age * 0.45f)) * minf(1.0f, 0.2f + b.age * 8);
        if (g > glow) { glow = g; flame = b.at + v3(0, 0, b.grounded ? 30 + 15 * minf(b.age, 8.0f) : 0); }
    }
    const float high = clampf((cam.pos.z + O.z - 25000) / 45000, 0.0f, 1.0f);
    const float turn = view.home && view.twin ? map.turn : 0.0f;
    const V3 shift = view.twin ? map.pad1 * -1.0f : v3(0, 0, 0);
    auto common = [&](GLuint p) {
        glUseProgram(p);
        set3(p, "uFlame", flame - cam.pos);
        glUniform2f(loc(p, "uSiteTurn"), cosf(turn), sinf(turn));
        glUniform2f(loc(p, "uSiteShift"), shift.x, shift.y);
        glUniform1f(loc(p, "uGlow"), glow);
        set3(p, "uCam", cam.pos + O);
        set3(p, "uSun", sun_);
        glUniform1f(loc(p, "uHigh"), high);
        glUniform1f(loc(p, "uTime"), time);
        glUniform1i(loc(p, "uShadowMap"), 1);
        glUniform1i(loc(p, "uShadowMapNear"), 12);
        glUniformMatrix4fv(loc(p, "uShadowNear"), 1, GL_FALSE, sm[1].m);
        glUniform1i(loc(p, "uEnv"), 4);
        glUniform1f(loc(p, "uEnvTurn"), env_turn_ + turn / (2 * kPi));
        glUniformMatrix4fv(loc(p, "uShadow"), 1, GL_FALSE, sm[0].m);
        glUniformMatrix4fv(loc(p, "uViewProj"), 1, GL_FALSE, vp.m);
    };
    common(sky_prog_);
    set3(sky_prog_, "uFwd", cam.fwd); set3(sky_prog_, "uRight", right); set3(sky_prog_, "uUp", cam.up);
    glUniform2f(loc(sky_prog_, "uTan"), tw, th);
    glDisable(GL_DEPTH_TEST);
    glBindVertexArray(empty_vao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glEnable(GL_DEPTH_TEST);

    common(scene_prog_);
    upload_heat(tower_heat_, 2, SteelMap::kAround, SteelMap::kUp, steel.tower(), GL_REPEAT);
    upload_heat(arm_heat_, 3, SteelMap::kAlong, 4, steel.arms(), GL_CLAMP_TO_EDGE);
    glUniform1i(loc(scene_prog_, "uTowerHeat"), 2);
    glUniform1i(loc(scene_prog_, "uArmHeat"), 3);
    glUniform1i(loc(scene_prog_, "uMid"), 6);
    glUniform1i(loc(scene_prog_, "uFar"), 7);
    // Frost on the cold tanks, up to the level of what is in them.
    glUniform1fv(loc(scene_prog_, "uBurn"), kEngines + kOuterEngines, burn);
    glUniform1fv(loc(scene_prog_, "uShipBurn"), kShipEngines, ship_burn);
    glUniform1f(loc(scene_prog_, "uDoor"), view.ship && view.ship->cargo ? view.ship->door : 0.0f);
    const V3 flow = view.ship ? view.ship->flow : Z;
    glUniform1f(loc(scene_prog_, "uTint"), view.ship ? view.ship->tint : 0.0f);
    glUniform4f(loc(scene_prog_, "uEntry"), flow.x, flow.y, flow.z, view.ship ? view.ship->glow : 0.0f);
    const Levels full = booster_levels(launch_, stack ? e.f.prop : 0.0f);
    const StackConfig& k = launch_.stack;
    const ShipConfig& ship = launch_.ship;
    const float area = kPi * k.tank_radius * k.tank_radius, on = view.ship ? view.ship->prop / (ship.lox + ship.ch4) : 0.0f;
    glUniform4f(loc(scene_prog_, "uFrostBooster"), k.lox_z, full.lox, k.ch4_z, full.ch4);
    glUniform4f(loc(scene_prog_, "uFrostShip"), ship.lox_z, ship.lox_z + on * ship.lox / (k.lox_density * area), ship.ch4_z, ship.ch4_z + on * ship.ch4 / (k.ch4_density * area));
    glUniform1f(loc(scene_prog_, "uWorn"), view.worn);
    set3(scene_prog_, "uSize", v3(world_.tower_height, world_.arm_length, world_.arm_depth));
    draw_parts(scene_prog_, parts, cam.pos);
    common(ground_prog_);
    const char* units[6] = {"uNear", "uMid", "uFar", "uGravel", "uGrass", "uConcrete"};
    for (int i = 0; i < 6; ++i) glUniform1i(loc(ground_prog_, units[i]), 5 + i);
    const char* space[4] = {"uSite", "uGulf", "uGlobe", "uClouds"};
    for (int i = 0; i < 4; ++i) glUniform1i(loc(ground_prog_, space[i]), 13 + i);
    const V3 px = rotate(view.place, X), py = rotate(view.place, Y), pz = rotate(view.place, Z);
    const float place[9] = {px.x, px.y, px.z, py.x, py.y, py.z, pz.x, pz.y, pz.z};
    glUniformMatrix3fv(loc(ground_prog_, "uPlace"), 1, GL_FALSE, place);
    glUniform1f(loc(ground_prog_, "uHome"), view.home ? 1.0f : 0.0f);
    float stain[8] = {world_.mount_x, world_.mount_y, world_.catch_x, 0, 1e6f, 0, 1e6f, 0};
    if (view.twin) {
        const V3 at[4] = {map.mount1, map.to_map(X * world_.catch_x), map.mount2 + shift, map.to_map(X * world_.catch_x) + shift};
        for (int i = 0; i < 4; ++i) { stain[2 * i] = at[i].x; stain[2 * i + 1] = at[i].y; }
    }
    glUniform2fv(loc(ground_prog_, "uStain"), 4, stain);
    glUniform1f(loc(ground_prog_, "uPad2"), view.twin && view.home ? 1.0f : 0.0f);
    float burnt[8] = {};
    for (size_t i = 0; i < view.blasts.size() && i < 2; ++i) if (view.blasts[i].grounded) {
        const Explosion& b = view.blasts[i];
        const float v[4] = {b.at.x + O.x, b.at.y + O.y, 75 * b.size, 0.92f * minf(1.0f, b.age)};
        for (int k = 0; k < 4; ++k) burnt[i * 4 + k] = v[k];
    }
    glUniform4fv(loc(ground_prog_, "uScorch"), 2, burnt);
    draw_parts(ground_prog_, {{&ground_, v3(cam.pos.x, cam.pos.y, -O.z), X, Y, Z}}, cam.pos);

    glBindFramebuffer(GL_READ_FRAMEBUFFER, ms_fbo_);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, hdr_fbo_);
    glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, depth_fbo_);
    glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    glDisable(GL_DEPTH_TEST);
    ambient_occlusion(tw, th);
    draw_plumes(e, jets, steel, view.home && view.steam && !high_up, cam, O.z, time, tw, th);
    draw_blasts(view, e, cam, time, tw, th);

    glBindTexture(GL_TEXTURE_2D, hdr_tex_);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindFramebuffer(GL_FRAMEBUFFER, out_fbo_);
    glUseProgram(post_prog_);
    glUniform1i(loc(post_prog_, "uTex"), 0);
    glUniform1f(loc(post_prog_, "uTime"), time);
    glBindTexture(GL_TEXTURE_2D, hdr_tex_);
    glBindVertexArray(empty_vao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void Renderer::beam(V3 foot, const Camera& cam) {
    const GLuint g = beam_prog_;
    const float th = tanf(cam.fov_y / 2);
    glBindFramebuffer(GL_FRAMEBUFFER, out_fbo_);
    glUseProgram(g);
    set3(g, "uFwd", cam.fwd); set3(g, "uRight", cam.right()); set3(g, "uUp", cam.up); set3(g, "uFoot", foot - cam.pos);
    glUniform2f(loc(g, "uTan"), th * w_ / h_, th);
    glUniform1i(loc(g, "uDepth"), 0);
    glBindTexture(GL_TEXTURE_2D, depth_tex_);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glBindVertexArray(empty_vao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDisable(GL_BLEND);
}

void Renderer::ambient_occlusion(float tan_x, float tan_y) {
    glBindVertexArray(empty_vao_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, depth_tex_);
    glBindFramebuffer(GL_FRAMEBUFFER, ao_fbo_);
    glUseProgram(ao_prog_);
    glUniform1i(loc(ao_prog_, "uDepth"), 0);
    glUniform2f(loc(ao_prog_, "uTan"), tan_x, tan_y);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindFramebuffer(GL_FRAMEBUFFER, hdr_fbo_);
    glUseProgram(ao_apply_prog_);
    glUniform1i(loc(ao_apply_prog_, "uDepth"), 0);
    glUniform1i(loc(ao_apply_prog_, "uAo"), 11);
    glActiveTexture(GL_TEXTURE0 + 11);
    glBindTexture(GL_TEXTURE_2D, ao_tex_);
    glActiveTexture(GL_TEXTURE0);
    glEnable(GL_BLEND);
    glBlendFunc(GL_DST_COLOR, GL_ZERO);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDisable(GL_BLEND);
}

// Flames and steam are ray-marched over the finished scene, the farther ones first.
void Renderer::draw_plumes(const EnvState& e, const std::vector<Exhaust>& all, const SteelMap& steel, bool home, const Camera& cam, float up, float time, float tan_x, float tan_y) {
    const SteelMap::Steam& cloud = steel.steam();
    const bool steam = home && cloud.amount > 0.01f;
    std::vector<const Exhaust*> flames;
    for (const Exhaust& x : all) if (x.plume.diam >= 0.05f) flames.push_back(&x);
    if (flames.empty() && !steam) return;
    std::sort(flames.begin(), flames.end(), [&](const Exhaust* a, const Exhaust* b) { return length(a->plume.from - cam.pos) > length(b->plume.from - cam.pos); });
    const GLuint g = plume_prog_;
    glBindFramebuffer(GL_FRAMEBUFFER, hdr_fbo_);
    glUseProgram(g);
    set3(g, "uSun", sun_);
    set3(g, "uFwd", cam.fwd); set3(g, "uRight", cam.right()); set3(g, "uUp", cam.up);
    glUniform2f(loc(g, "uTan"), tan_x, tan_y);
    glUniform1i(loc(g, "uDepth"), 0);
    glUniform1i(loc(g, "uEnv"), 4);
    glUniform1f(loc(g, "uEnvTurn"), env_turn_);
    glUniform1f(loc(g, "uTime"), time);
    set3(g, "uCloud", cloud.pos - cam.pos);
    set3(g, "uCloudSize", v3(cloud.radius, 16 + 0.24f * cloud.radius, steam ? minf(1.0f, 1.6f * cloud.amount) : 0.0f));
    glUniform2f(loc(g, "uDrift"), 0.12f * e.f.wind[0], 0.12f * e.f.wind[1]);
    glBindTexture(GL_TEXTURE_2D, depth_tex_);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glBindVertexArray(empty_vao_);
    auto set_flame = [&](const Exhaust& x) {
        const Plume& p = x.plume;
        set3(g, "uFrom", p.from - cam.pos); set3(g, "uDir", p.dir);
        glUniform1f(loc(g, "uDiam"), p.diam);
        glUniform1f(loc(g, "uWidth"), 0.5f + 1.25f * p.spread);
        glUniform1f(loc(g, "uPower"), minf(1.0f, x.top / 0.4f));
        glUniform1f(loc(g, "uThin"), x.thin);
        glUniform1f(loc(g, "uDown"), (p.from.z + up) / maxf(-p.dir.z, 0.2f));
        set3(g, "uAcross", x.across); set3(g, "uAside", x.aside);
        glUniform1i(loc(g, "uJetCount"), (GLint)x.jets.size());
        if (!x.jets.empty()) glUniform3fv(loc(g, "uJets"), (GLsizei)x.jets.size(), &x.jets[0].x);
    };
    auto fill = [&](int part) {
        glUniform1i(loc(g, "uPart"), part);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    };
    if (flames.empty()) {  // the steam still asks for one, to be lit by
        Exhaust dark;
        dark.plume = {cam.pos, v3(0, 0, -1), 0, 0};
        dark.across = v3(1, 0, 0); dark.aside = v3(0, 1, 0);
        set_flame(dark);
        fill(1);
    }
    for (const Exhaust* x : flames) {
        set_flame(*x);
        if (x == flames.back() && steam) fill(1);
        fill(0);
    }
    glDisable(GL_BLEND);
}

// Torn steel thrown out of an explosion, tumbling down to the ground.
void Renderer::add_debris(std::vector<Part>& parts, const Explosion& x) const {
    unsigned s = 91;
    for (int i = 0; i < 70; ++i) {
        const float a = 2 * kPi * rnd(s), lift = 0.12f + 1.1f * rnd(s), fast = (30 + 75 * rnd(s) * rnd(s)) * sqrtf(x.size), drag = 0.10f + 0.25f * rnd(s), spin = 1 + 6 * rnd(s);
        const V3 axis = normalize(v3(rnd(s) - 0.5f, rnd(s) - 0.5f, rnd(s) - 0.4f)), from = v3(6 * rnd(s) - 3, 6 * rnd(s) - 3, 10 * rnd(s));
        const float big = (0.5f + 1.3f * rnd(s) * rnd(s)) * sqrtf(x.size);
        const V3 v0 = v3(cosf(a), sinf(a), lift) * fast;
        auto at = [&](float t) { const float k = (1 - expf(-drag * t)) / drag; return x.at + from + v0 * k - v3(0, 0, 9.8f * (t - k) / drag); };
        float t = x.age;
        if (at(t).z < 0.4f) {  // lies where it fell
            float lo = 0, hi = t;
            for (int k = 0; k < 24; ++k) { const float m = 0.5f * (lo + hi); (at(m).z < 0.4f ? hi : lo) = m; }
            t = lo;
        }
        const Quat q = axis_angle(axis, spin * t + 6 * rnd(s));
        parts.push_back({&scrap_[i % 3 == 0], at(t), rotate(q, v3(big, 0, 0)), rotate(q, v3(0, big, 0)), rotate(q, v3(0, 0, big)), 0});
    }
}

void Renderer::draw_blasts(const FlightView& f, const EnvState& e, const Camera& cam, float time, float tan_x, float tan_y) {
    const bool hot = f.ship && f.ship->glow > 0.01f;
    if (f.blasts.empty() && !hot) return;
    const GLuint g = blast_prog_;
    glBindFramebuffer(GL_FRAMEBUFFER, hdr_fbo_);
    glUseProgram(g);
    set3(g, "uSun", sun_);
    set3(g, "uFwd", cam.fwd); set3(g, "uRight", cam.right()); set3(g, "uUp", cam.up);
    glUniform2f(loc(g, "uTan"), tan_x, tan_y);
    glUniform1i(loc(g, "uDepth"), 0);
    glUniform1i(loc(g, "uEnv"), 4);
    glUniform1f(loc(g, "uEnvTurn"), env_turn_);
    glUniform1f(loc(g, "uTime"), fmodf(time, 60.0f));
    glUniform2f(loc(g, "uDrift"), 0.7f * e.f.wind[0], 0.7f * e.f.wind[1]);
    glBindTexture(GL_TEXTURE_2D, depth_tex_);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glBindVertexArray(empty_vao_);
    if (hot) {
        const ShipView& s = *f.ship;
        glUniform1i(loc(g, "uPart"), 1);
        set3(g, "uTail", s.pos - cam.pos); set3(g, "uNose", s.pos + rotate(s.q, v3(0, 0, launch_.ship.length)) - cam.pos);
        set3(g, "uFlow", s.flow);
        glUniform1f(loc(g, "uHeat"), s.glow);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }
    glUniform1i(loc(g, "uPart"), 0);
    for (const Explosion& x : f.blasts) {
        set3(g, "uAt", v3(x.at.x, x.at.y, x.grounded ? 0.0f : x.at.z) - cam.pos);
        glUniform1f(loc(g, "uAge"), x.age);
        glUniform1f(loc(g, "uSize"), x.size);
        glUniform1f(loc(g, "uGrounded"), x.grounded ? 1.0f : 0.0f);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }
    glDisable(GL_BLEND);
}

// Rasterises printable ASCII with GDI into a 16 x 6 cell atlas. Cells are as wide as the
// average letter, or with `wide` square, and it gets the width of each letter.
static std::vector<unsigned char> letters(HFONT font, int& cw, int& ch_, int* wide) {
    HDC dc = CreateCompatibleDC(nullptr);
    SelectObject(dc, font);
    TEXTMETRICA tm;
    GetTextMetricsA(dc, &tm);
    cw = wide ? tm.tmHeight : tm.tmAveCharWidth; ch_ = tm.tmHeight;
    if (wide) GetCharWidth32A(dc, 32, 126, wide);
    const int W = cw * 16, H = ch_ * 6;
    BITMAPINFO bi = {};
    bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bi.bmiHeader.biWidth = W;
    bi.bmiHeader.biHeight = -H;
    bi.bmiHeader.biPlanes = 1;
    bi.bmiHeader.biBitCount = 32;
    unsigned char* px = nullptr;
    HBITMAP bmp = CreateDIBSection(dc, &bi, DIB_RGB_COLORS, reinterpret_cast<void**>(&px), nullptr, 0);
    SelectObject(dc, bmp);
    SetBkColor(dc, 0);
    SetTextColor(dc, RGB(255, 255, 255));
    for (int i = 0; i < 95; ++i) { char ch = char(32 + i); TextOutA(dc, i % 16 * cw, i / 16 * ch_, &ch, 1); }
    GdiFlush();
    std::vector<unsigned char> a((size_t)W * H);
    for (size_t i = 0; i < a.size(); ++i) a[i] = px[i * 4];
    DeleteDC(dc); DeleteObject(bmp); DeleteObject(font);
    return a;
}

void Renderer::init_font() {
    std::vector<unsigned char> a = letters(CreateFontA(-17, 0, 0, 0, FW_NORMAL, 0, 0, 0, ANSI_CHARSET, 0, 0, ANTIALIASED_QUALITY, FIXED_PITCH, "Consolas"), cell_w_, cell_h_, nullptr);
    const int W = cell_w_ * 16, H = cell_h_ * 6;
    // The last cell, which no letter uses, is a round dot.
    for (int y = 0; y < cell_h_; ++y) for (int x = 0; x < cell_w_; ++x) {
        const float dx = (x + 0.5f) / cell_w_ * 2 - 1, dy = (y + 0.5f) / cell_h_ * 2 - 1;
        a[(size_t)(5 * cell_h_ + y) * W + 15 * cell_w_ + x] = (unsigned char)(255 * clampf((0.86f - sqrtf(dx * dx + dy * dy)) * 6, 0.0f, 1.0f));
    }
    glGenTextures(1, &font_tex_);
    glBindTexture(GL_TEXTURE_2D, font_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, W, H, 0, GL_RED, GL_UNSIGNED_BYTE, a.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    int square = 0;
    a = letters(CreateFontA(-80, 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, ANSI_CHARSET, 0, 0, ANTIALIASED_QUALITY, VARIABLE_PITCH, "Bahnschrift"), square, title_cell_, title_wide_);
    glGenTextures(1, &title_tex_);
    glBindTexture(GL_TEXTURE_2D, title_tex_);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, square * 16, title_cell_ * 6, 0, GL_RED, GL_UNSIGNED_BYTE, a.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

    glGenVertexArrays(1, &text_vao_);
    glBindVertexArray(text_vao_);
    glGenBuffers(1, &text_vbo_);
    glBindBuffer(GL_ARRAY_BUFFER, text_vbo_);
    for (int i = 0; i < 2; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, 4, GL_FLOAT, GL_FALSE, 32, reinterpret_cast<void*>((size_t)i * 16));
    }
}

void Renderer::glyph_quad(float x, float y, float w, float h, int cell, V3 c, float a) {
    float u0 = -1, v0 = -1, u1 = -1, v1 = -1;
    if (cell >= 0) {
        u0 = (cell % 16) / 16.0f; v0 = (cell / 16) / 6.0f;
        u1 = u0 + 1 / 16.0f; v1 = v0 + 1 / 6.0f;
    }
    const float q[6][4] = {{x, y, u0, v0}, {x + w, y, u1, v0}, {x + w, y + h, u1, v1},
                           {x, y, u0, v0}, {x + w, y + h, u1, v1}, {x, y + h, u0, v1}};
    for (auto& p : q) text_verts_.insert(text_verts_.end(), {p[0], p[1], p[2], p[3], c.x, c.y, c.z, a});
}
void Renderer::text(float x, float y, const std::string& s, V3 color, float scale) {
    x = floorf(x); y = floorf(y);  // keep glyphs on whole pixels
    for (char ch : s) {
        if (ch > 32 && ch < 127) glyph_quad(x, y, char_w() * scale, char_h() * scale, ch - 32, color, 1);
        x += char_w() * scale;
    }
}
float Renderer::title_w(const std::string& s, float height) const {
    float w = 0;
    for (char ch : s) if (ch >= 32 && ch < 127) w += title_wide_[ch - 32];
    return w * height / title_cell_;
}
void Renderer::title(float x, float y, const std::string& s, V3 color, float height, float alpha) {
    const float k = height / title_cell_;
    for (int shade = 1; shade >= 0; --shade) {  // its shadow first
        const V3 c = shade ? v3(0, 0, 0) : color;
        const float by = shade * maxf(1.5f, 0.045f * height), a = shade ? 0.65f * alpha : alpha;
        float at = x + by;
        for (char ch : s) {
            if (ch < 32 || ch > 126) continue;
            const int cell = ch - 32;
            const float w = (float)title_wide_[cell], u0 = (cell % 16) / 16.0f, trim = 0.02f,  // or the letters in the next row show through
                        v0 = (cell / 16 + trim) / 6.0f, u1 = u0 + w / (16 * title_cell_), v1 = (cell / 16 + 1 - trim) / 6.0f;
            const float x0 = at, x1 = at + w * k, y0 = y + by + trim * height, y1 = y + by + (1 - trim) * height;
            const float q[6][4] = {{x0, y0, u0, v0}, {x1, y0, u1, v0}, {x1, y1, u1, v1}, {x0, y0, u0, v0}, {x1, y1, u1, v1}, {x0, y1, u0, v1}};
            for (auto& p : q) title_verts_.insert(title_verts_.end(), {p[0], p[1], p[2], p[3], c.x, c.y, c.z, a});
            at = x1;
        }
    }
}
void Renderer::panel(float x, float y, float w, float h, float alpha) {
    glyph_quad(x, y, w, h, -1, v3(0.02f, 0.03f, 0.05f), alpha);
}
void Renderer::bar(float x, float y, float w, float h, V3 color, float alpha) { glyph_quad(x, y, w, h, -1, color, alpha); }
void Renderer::disc(float x, float y, float r, V3 color, float alpha) { glyph_quad(x - r, y - r, 2 * r, 2 * r, 95, color, alpha); }
void Renderer::lamp(float x, float y, float r, float level, bool dead) {
    const float on = clampf(level / 0.4f, 0.0f, 1.0f), hard = clampf((level - 0.4f) / 0.6f, 0.0f, 1.0f);
    disc(x, y, r * 1.12f, v3(0.34f, 0.38f, 0.43f), 1);                 // rim
    disc(x, y, r * 0.86f, v3(0.05f, 0.06f, 0.08f), 1);                 // unlit
    if (dead) { disc(x, y, r, v3(0.85f, 0.16f, 0.12f), 1); return; }
    if (on <= 0.01f) return;
    const V3 hot = v3(1.0f, 0.50f, 0.10f) * (1 - hard) + v3(1.0f, 0.93f, 0.74f) * hard;
    disc(x, y, r * 2.1f, v3(1.0f, 0.55f, 0.15f), 0.30f * on);          // glow
    disc(x, y, r * 1.12f, hot, on);
}
void Renderer::flush_overlay(float scale, float alpha) {
    if (alpha < 1) for (std::vector<float>* v : {&text_verts_, &title_verts_}) for (size_t i = 7; i < v->size(); i += 8) (*v)[i] *= alpha;
    glBindFramebuffer(GL_FRAMEBUFFER, out_fbo_);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(text_prog_);
    glUniform2f(loc(text_prog_, "uSize"), w_ / scale, h_ / scale);
    glUniform1i(loc(text_prog_, "uTex"), 0);
    glBindVertexArray(text_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, text_vbo_);
    for (std::vector<float>* v : {&text_verts_, &title_verts_}) {
        if (v->empty()) continue;
        glBindTexture(GL_TEXTURE_2D, v == &text_verts_ ? font_tex_ : title_tex_);
        glBufferData(GL_ARRAY_BUFFER, v->size() * 4, v->data(), GL_STREAM_DRAW);
        glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(v->size() / 8));
        v->clear();
    }
    glDisable(GL_BLEND);
}

void Renderer::present(int ww, int wh) {
    glBindFramebuffer(GL_READ_FRAMEBUFFER, out_fbo_);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
    glBlitFramebuffer(0, 0, w_, h_, 0, 0, ww, wh, GL_COLOR_BUFFER_BIT, GL_LINEAR);
}

void Renderer::read_pixels(std::vector<unsigned char>& px) {
    px.resize((size_t)w_ * h_ * 3);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, out_fbo_);
    glReadPixels(0, 0, w_, h_, GL_RGB, GL_UNSIGNED_BYTE, px.data());
}

bool Renderer::save_png(const char* path) {
    std::vector<unsigned char> px, out((size_t)w_ * h_ * 3);
    read_pixels(px);
    size_t row = (size_t)w_ * 3;
    for (int y = 0; y < h_; ++y) std::copy_n(&px[(h_ - 1 - y) * row], row, &out[y * row]);
    return write_png(path, w_, h_, out.data());
}
