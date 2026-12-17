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
static const V3 kSun = normalize(v3(0.394f, -0.543f, 0.7415f));  // as high as in the sky photo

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

// Disc centred under the camera, rings spaced geometrically out to 1500 km.
static MeshBuilder ground_disc() {
    MeshBuilder b;
    const int rings = 120, seg = 160;
    const V3 up = v3(0, 0, 1), white = v3(1, 1, 1);
    b.verts.push_back({v3(0, 0, 0), up, white, 0, 1});
    for (int r = 0; r < rings; ++r) {
        float rad = 2.0f * powf(750000.0f, (float)r / (rings - 1));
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
    // The sky photo lights everything, so its sun is cut down to a bright spot (the
    // sun proper is a separate light) and the ground half is filled with what the
    // land reflects.
    HdrImage sky = load_hdr("sky.hdr");
    size_t sun = 0;
    for (size_t i = 0; i < sky.rgb.size() / 3; ++i) if (sky.rgb[i * 3] > sky.rgb[sun * 3]) sun = i;
    env_turn_ = (sun % sky.w + 0.5f) / sky.w + atan2f(kSun.y, kSun.x) / (2 * kPi);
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

void Renderer::init(const SimConfig& c) {
    cfg_ = c;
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
    ao_apply_prog_ = build_program("ao apply", kFullVS, kAoApplyFS);

    MeshBuilder a, b, c2, d, f;
    build_site(a, w);     site_ = upload(a);
    build_carriage(b, w); carriage_ = upload(b);
    build_arm(c2, w);     arm_ = upload(c2);
    build_booster(d, w);  booster_ = upload(d);
    build_fin(f, w);      fin_ = upload(f);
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

void Renderer::draw(const EnvState& e, const SteelMap& steel, const Camera& cam, float time, int w, int h) {
    resize(w, h);
    const V3 X = v3(1, 0, 0), Y = v3(0, 1, 0), Z = v3(0, 0, 1);
    std::vector<Part> parts = {
        {&site_, v3(0, 0, 0), X, Y, Z, 1},
        {&carriage_, v3(0, 0, e.carriage_z), X, Y, Z, 1},
        {&booster_, e.pos, rotate(e.q, X), rotate(e.q, Y), rotate(e.q, Z), 4},
        {&plants_, v3(0, 0, 0), X, Y, Z},
    };
    for (float s : {-1.0f, 1.0f})
        parts.push_back({&arm_, v3(world_.hinge_x, s * world_.hinge_y, e.carriage_z),
                         arm_dir(s, e.arm_angle), arm_out(s, e.arm_angle), Z, s > 0 ? 2 : 3});
    for (int i = 0; i < 4; ++i) {
        float cd = cosf(e.f.fin[i]), sd = sinf(e.f.fin[i]);
        V3 r = fin_dir(i), t = v3(-r.y, r.x, 0);
        parts.push_back({&fin_, e.pos + rotate(e.q, v3(0, 0, cfg_.vehicle.fin_z)), rotate(e.q, r),
                         rotate(e.q, t * cd + Z * sd), rotate(e.q, Z * cd - t * sd), 5});
    }

    // Shadow maps: one box around the pad, and a smaller, sharper one that follows the booster.
    V3 f = kSun * -1.0f, r = normalize(cross(f, Z)), u = cross(r, f);
    auto seen_by_sun = [&](V3 c, float half, float depth) {
        return from_rows(r * (1 / half), u * (1 / half), f * (0.5f / depth),
                         v3(-dot(r, c) / half, -dot(u, c) / half, 0.5f - dot(f, c) * 0.5f / depth));
    };
    const Mat4 sm[2] = {seen_by_sun(v3(15, 25, 55), 190, 420),
                        seen_by_sun(e.pos + rotate(e.q, v3(0, 0, 0.5f * world_.booster_length)), 45, 90)};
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
        draw_parts(shadow_prog_, parts, v3(0, 0, 0));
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
    glActiveTexture(GL_TEXTURE0);

    // Light thrown by the exhaust, centred a little way down the plume.
    Plume plume = plume_of(cfg_, e);
    V3 flame = plume.from + plume.dir * (6 * plume.diam);
    flame.z = maxf(flame.z, 2.0f);
    auto common = [&](GLuint p) {
        glUseProgram(p);
        set3(p, "uFlame", flame);
        glUniform1f(loc(p, "uGlow"), 260.0f * burning(e));
        set3(p, "uCam", cam.pos);
        set3(p, "uSun", kSun);
        glUniform1f(loc(p, "uTime"), time);
        glUniform1i(loc(p, "uShadowMap"), 1);
        glUniform1i(loc(p, "uShadowMapNear"), 12);
        glUniformMatrix4fv(loc(p, "uShadowNear"), 1, GL_FALSE, sm[1].m);
        glUniform1i(loc(p, "uEnv"), 4);
        glUniform1f(loc(p, "uEnvTurn"), env_turn_);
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
    set3(scene_prog_, "uSize", v3(world_.tower_height, world_.arm_length, world_.arm_depth));
    draw_parts(scene_prog_, parts, cam.pos);
    common(ground_prog_);
    const char* units[6] = {"uNear", "uMid", "uFar", "uGravel", "uGrass", "uConcrete"};
    for (int i = 0; i < 6; ++i) glUniform1i(loc(ground_prog_, units[i]), 5 + i);
    glUniform2f(loc(ground_prog_, "uMount"), world_.mount_x, world_.mount_y);
    glUniform2f(loc(ground_prog_, "uCatch"), world_.catch_x, 0);
    draw_parts(ground_prog_, {{&ground_, v3(cam.pos.x, cam.pos.y, 0), X, Y, Z}}, cam.pos);

    glBindFramebuffer(GL_READ_FRAMEBUFFER, ms_fbo_);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, hdr_fbo_);
    glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, depth_fbo_);
    glBlitFramebuffer(0, 0, w, h, 0, 0, w, h, GL_DEPTH_BUFFER_BIT, GL_NEAREST);
    glDisable(GL_DEPTH_TEST);
    ambient_occlusion(tw, th);
    draw_plume(e, steel, cam, time, tw, th);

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

// Flame and steam are ray-marched over the finished scene, the farther one first.
void Renderer::draw_plume(const EnvState& e, const SteelMap& steel, const Camera& cam, float time, float tan_x, float tan_y) {
    const Plume p = plume_of(cfg_, e);
    const SteelMap::Steam& cloud = steel.steam();
    const bool flame = p.diam >= 0.05f, steam = cloud.amount > 0.01f;
    if (!flame && !steam) return;
    const GLuint g = plume_prog_;
    glBindFramebuffer(GL_FRAMEBUFFER, hdr_fbo_);
    glUseProgram(g);
    set3(g, "uFrom", p.from - cam.pos); set3(g, "uDir", p.dir); set3(g, "uSun", kSun);
    set3(g, "uFwd", cam.fwd); set3(g, "uRight", cam.right()); set3(g, "uUp", cam.up);
    glUniform2f(loc(g, "uTan"), tan_x, tan_y);
    glUniform1i(loc(g, "uDepth"), 0);
    glUniform1i(loc(g, "uEnv"), 4);
    glUniform1f(loc(g, "uEnvTurn"), env_turn_);
    glUniform1f(loc(g, "uTime"), time);
    glUniform1f(loc(g, "uDiam"), p.diam);
    glUniform1f(loc(g, "uWidth"), 0.5f + 1.25f * p.spread);
    float top = 0;
    for (float L : e.f.level) top = maxf(top, L);
    glUniform1f(loc(g, "uPower"), minf(1.0f, top / 0.4f));
    glUniform1f(loc(g, "uDown"), p.from.z / maxf(-p.dir.z, 0.2f));
    set3(g, "uCloud", cloud.pos - cam.pos);
    set3(g, "uCloudSize", v3(cloud.radius, 16 + 0.24f * cloud.radius, minf(1.0f, 1.6f * cloud.amount)));
    glUniform2f(loc(g, "uDrift"), 0.12f * e.f.wind[0], 0.12f * e.f.wind[1]);
    glBindTexture(GL_TEXTURE_2D, depth_tex_);
    glEnable(GL_BLEND);
    glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
    glBindVertexArray(empty_vao_);
    const bool above = cam.pos.z > 0.5f * p.from.z;  // looking down on the cloud, the flame is in front
    for (int part : {above ? 1 : 0, above ? 0 : 1}) {
        if (part == 0 ? !flame : !steam) continue;
        glUniform1i(loc(g, "uPart"), part);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }
    glDisable(GL_BLEND);
}

// Rasterises printable ASCII with GDI into a 16 x 6 cell atlas.
void Renderer::init_font() {
    HDC dc = CreateCompatibleDC(nullptr);
    HFONT font = CreateFontA(-17, 0, 0, 0, FW_NORMAL, 0, 0, 0, ANSI_CHARSET, 0, 0, ANTIALIASED_QUALITY, FIXED_PITCH, "Consolas");
    SelectObject(dc, font);
    TEXTMETRICA tm;
    GetTextMetricsA(dc, &tm);
    cell_w_ = tm.tmAveCharWidth; cell_h_ = tm.tmHeight;
    int W = cell_w_ * 16, H = cell_h_ * 6;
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
    for (int i = 0; i < 95; ++i) { char ch = char(32 + i); TextOutA(dc, i % 16 * cell_w_, i / 16 * cell_h_, &ch, 1); }
    GdiFlush();
    std::vector<unsigned char> a((size_t)W * H);
    for (size_t i = 0; i < a.size(); ++i) a[i] = px[i * 4];
    glGenTextures(1, &font_tex_);
    glBindTexture(GL_TEXTURE_2D, font_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, W, H, 0, GL_RED, GL_UNSIGNED_BYTE, a.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    DeleteDC(dc); DeleteObject(bmp); DeleteObject(font);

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
void Renderer::panel(float x, float y, float w, float h, float alpha) {
    glyph_quad(x, y, w, h, -1, v3(0.02f, 0.03f, 0.05f), alpha);
}
void Renderer::bar(float x, float y, float w, float h, V3 color, float alpha) { glyph_quad(x, y, w, h, -1, color, alpha); }
void Renderer::flush_overlay() {
    glBindFramebuffer(GL_FRAMEBUFFER, out_fbo_);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glUseProgram(text_prog_);
    glUniform2f(loc(text_prog_, "uSize"), (float)w_, (float)h_);
    glUniform1i(loc(text_prog_, "uTex"), 0);
    glBindTexture(GL_TEXTURE_2D, font_tex_);
    glBindVertexArray(text_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, text_vbo_);
    glBufferData(GL_ARRAY_BUFFER, text_verts_.size() * 4, text_verts_.data(), GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, (GLsizei)(text_verts_.size() / 8));
    glDisable(GL_BLEND);
    text_verts_.clear();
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
