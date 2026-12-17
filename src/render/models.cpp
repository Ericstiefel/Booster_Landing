#include "render/models.h"
#include <initializer_list>

static const Material kTruss   = {{0.115f, 0.118f, 0.125f}, 0.25f, 0.55f};
static const Material kDark    = {{0.06f, 0.06f, 0.07f}, 0.4f, 0.5f};
static const Material kConcrete= {{0.46f, 0.45f, 0.43f}, 0.0f, 0.9f};
static const Material kWhite   = {{0.66f, 0.66f, 0.64f}, 0.0f, 0.45f};
static const Material kSteel   = {{0.63f, 0.63f, 0.64f}, 1.0f, 0.27f};
static const Material kRail    = {{0.30f, 0.29f, 0.27f}, 0.5f, 0.5f};
static const Material kRed     = {{0.26f, 0.06f, 0.05f}, 0.0f, 0.5f};

// Posts and two rails between two points.
static void railing(MeshBuilder& b, V3 p, V3 q) {
    const int n = (int)(length(q - p) / 1.6f) + 1;
    for (int i = 0; i <= n; ++i) {
        V3 a = p + (q - p) * ((float)i / n);
        b.beam(a, a + v3(0, 0, 1.1f), 0.06f, kTruss);
    }
    for (float z : {0.55f, 1.1f}) b.beam(p + v3(0, 0, z), q + v3(0, 0, z), 0.05f, kTruss);
}

// Same around a circle.
static void railing(MeshBuilder& b, V3 c, float r) {
    const int n = 14;
    for (int i = 0; i < n; ++i) {
        float a = 2 * kPi * i / n, d = 2 * kPi * (i + 1) / n;
        railing(b, c + v3(cosf(a), sinf(a), 0) * r, c + v3(cosf(d), sinf(d), 0) * r);
    }
}

static void build_tower(MeshBuilder& b, const WorldConfig& w) {
    const float h = w.tower_half_width - 0.6f, H = w.tower_height - 2;
    const int bays = 9;  // the real tower is nine stacked sections
    const V3 c[4] = {{-h, -h, 0}, {h, -h, 0}, {h, h, 0}, {-h, h, 0}};
    for (int i = 0; i < 4; ++i) b.beam(c[i], c[i] + v3(0, 0, H), 1.2f, kTruss);
    for (int k = 0; k < bays; ++k) {
        float z0 = H * k / bays, z1 = H * (k + 1) / bays, zm = 0.5f * (z0 + z1);
        for (int i = 0; i < 4; ++i) {
            V3 p = c[i], q = c[(i + 1) % 4];
            b.beam(p + v3(0, 0, z1), q + v3(0, 0, z1), 0.8f, kTruss);
            V3 mid = (p + q) * 0.5f + v3(0, 0, zm);
            b.beam(p + v3(0, 0, z0), mid, 0.5f, kTruss);
            b.beam(q + v3(0, 0, z0), mid, 0.5f, kTruss);
            b.beam(p + v3(0, 0, z1), mid, 0.5f, kTruss);
            b.beam(q + v3(0, 0, z1), mid, 0.5f, kTruss);
        }
        b.box(v3(-1, 0, z1), v3(h - 1, h, 0.1f), kDark);      // floor
        // Light bracing inside each panel, railings, stairs and lamps.
        for (int i = 0; i < 4; ++i) {
            V3 p = c[i], q = c[(i + 1) % 4], a = p * 0.75f + q * 0.25f, e = p * 0.25f + q * 0.75f;
            b.beam(p + v3(0, 0, zm), q + v3(0, 0, zm), 0.28f, kTruss);
            for (float t : {0.25f, 0.75f}) {
                float zz = z0 + (z1 - z0) * t;
                b.beam(p + v3(0, 0, zz), a + v3(0, 0, zz), 0.18f, kTruss);
                b.beam(q + v3(0, 0, zz), e + v3(0, 0, zz), 0.18f, kTruss);
                b.beam(p + v3(0, 0, zm), a + v3(0, 0, zz), 0.16f, kTruss);
                b.beam(q + v3(0, 0, zm), e + v3(0, 0, zz), 0.16f, kTruss);
            }
            railing(b, v3(p.x * 0.93f, p.y * 0.93f, z1), v3(q.x * 0.93f, q.y * 0.93f, z1));
        }
        const int steps = 22;
        for (int i = 0; i < steps; ++i) {
            bool back = i >= steps / 2;
            float t = (float)(i % (steps / 2)) / (steps / 2), x = back ? 3.2f - 6.4f * t : -3.2f + 6.4f * t;
            b.box(v3(x, back ? 4.3f : 3.1f, z0 + (z1 - z0) * (i + 0.5f) / steps), v3(0.32f, 0.55f, 0.04f), kDark);
        }
        for (float s : {-1.0f, 1.0f}) b.box(v3(h - 0.6f, s * 3.5f, z1 - 0.8f), v3(0.15f, 0.35f, 0.12f), kWhite);
    }
    b.box(v3(-3, 0, H / 2), v3(1.6f, 1.8f, H / 2), kDark);      // lift shaft
    b.box(v3(0, 0, H + 1), v3(w.tower_half_width, w.tower_half_width, 1), kTruss);
    b.beam(v3(-2, 0, H + 2), v3(-2, 0, H + 15), 0.35f, kTruss);  // lightning mast
    for (float y : {-3.0f, 3.0f}) b.beam(v3(h + 0.9f, y, 4), v3(h + 0.9f, y, H), 0.4f, kDark);  // carriage rails
    b.box(v3(0, 0, 1), v3(9, 9, 1), kConcrete);
    // Propellant and water lines, a cable tray, the hoist and its cables.
    for (int i = 0; i < 5; ++i) {
        float y = -3.6f + 0.75f * i, r = i < 2 ? 0.28f : 0.16f;
        b.tube(v3(-h - 0.9f, y, 1), v3(-h - 0.9f, y, i < 2 ? H - 30 : H - 6), r, r, 12, true, i == 1 ? kWhite : kSteel);
        for (float z = 5; z < H - 30; z += 6) b.box(v3(-h - 0.75f, y, z), v3(0.25f, 0.35f, 0.08f), kTruss);
    }
    b.box(v3(-h - 0.75f, 2.2f, H / 2), v3(0.15f, 0.6f, H / 2 - 2), kDark);
    for (float y : {-1.2f, -0.6f, 0.6f, 1.2f}) b.beam(v3(h + 1.0f, y, w.rail_z), v3(h + 1.0f, y, H + 1), 0.09f, kDark);
    b.box(v3(1.5f, 0, H + 3.2f), v3(2.6f, 2.2f, 1.3f), kTruss);
    for (float s : {-0.9f, 0.9f}) b.tube(v3(h + 0.4f, s - 0.3f, H + 2.6f), v3(h + 0.4f, s + 0.3f, H + 2.6f), 1.1f, 1.1f, 28, true, kDark);
    for (int i = 0; i < 4; ++i) railing(b, c[i] + v3(0, 0, H + 2), c[(i + 1) % 4] + v3(0, 0, H + 2));
    // Ship quick-disconnect arm, swung away from the catch area.
    b.beam(v3(-h, h, 86), v3(-h - 4, h + 15, 86), 1.6f, kTruss);
    b.beam(v3(-h, h, 91), v3(-h - 4, h + 15, 87), 0.6f, kTruss);
}

static void build_mount(MeshBuilder& b, const WorldConfig& w) {
    V3 o = v3(w.mount_x, w.mount_y, 0);
    const float H = w.mount_height;
    for (int i = 0; i < 6; ++i) {
        float a = kPi / 3 * i + 0.3f;
        V3 r = v3(cosf(a), sinf(a), 0);
        b.tube(o + r * 8.2f, o + r * 8.2f + v3(0, 0, H - 4), 1.0f, 1.0f, 16, false, kConcrete);
    }
    // Ring table: outer wall, inner wall, top and bottom.
    const int n = 32;
    const float ro = 9.3f, ri = 5.2f, zb = H - 4.5f;
    for (int i = 0; i < n; ++i) {
        float a = 2 * kPi * i / n, c = 2 * kPi * (i + 1) / n, m = 0.5f * (a + c);
        V3 p = v3(cosf(a), sinf(a), 0), q = v3(cosf(c), sinf(c), 0), r = v3(cosf(m), sinf(m), 0);
        V3 t = v3(0, 0, H), u = v3(0, 0, zb);
        b.quad(o + p * ro + u, o + q * ro + u, o + q * ro + t, o + p * ro + t, r, kTruss);
        b.quad(o + q * ri + u, o + p * ri + u, o + p * ri + t, o + q * ri + t, r * -1.0f, kDark);
        b.quad(o + p * ri + t, o + p * ro + t, o + q * ro + t, o + q * ri + t, v3(0, 0, 1), kTruss);
        b.quad(o + p * ri + u, o + q * ri + u, o + q * ro + u, o + p * ro + u, v3(0, 0, -1), kDark);
        if (i % 2 == 0) b.box(o + r * 5.4f + t, v3(0.5f, 0.4f, 0.5f), r, cross(v3(0, 0, 1), r), v3(0, 0, 1), kRed);  // hold-down clamps
    }
}

// Placed where the aerial photo shows them.
static void build_surroundings(MeshBuilder& b) {
    // Vertical propellant tanks, two rows of four, with ladders and pipes.
    for (int i = 0; i < 8; ++i) {
        const int k = i % 4, row = i / 4;
        const V3 p = v3(54.0f - 4 * row + 13.3f * k, 113.0f - 13 * row - 3 * k, 0);
        const float h = 30, r = 5.7f, course = (h - 1.2f) / 10;
        b.tube(p, p + v3(0, 0, 1.2f), r + 0.7f, r + 0.7f, 40, true, kConcrete);
        for (int j = 0; j < 10; ++j) {
            Material m = kWhite;
            m.color = m.color * (0.94f + 0.02f * ((j * 5 + i * 3) % 4));
            float z = 1.2f + course * j;
            b.tube(p + v3(0, 0, z), p + v3(0, 0, z + course - 0.06f), r, r, 56, false, m);
            b.tube(p + v3(0, 0, z + course - 0.06f), p + v3(0, 0, z + course), r - 0.02f, r - 0.02f, 56, false, kTruss);
        }
        b.dome(p + v3(0, 0, h), r, 2.0f, 48, kWhite);
        railing(b, p + v3(0, 0, h + 0.3f), r - 1.2f);
        b.tube(p + v3(r + 0.35f, 0, 0.5f), p + v3(r + 0.35f, 0, h + 0.5f), 0.18f, 0.18f, 10, true, kSteel);
        b.tube(p + v3(r + 0.35f, 0.7f, 0.5f), p + v3(r + 0.35f, 0.7f, h - 4), 0.12f, 0.12f, 10, true, kSteel);
        for (float s : {-0.3f, 0.3f}) b.beam(p + v3(s, -r - 0.35f, 1), p + v3(s, -r - 0.35f, h), 0.07f, kTruss);
        for (float z = 1; z < h; z += 0.6f) b.beam(p + v3(-0.3f, -r - 0.35f, z), p + v3(0.3f, -r - 0.35f, z), 0.05f, kTruss);
    }
    // Horizontal tanks on saddles.
    auto lying = [&](V3 a, V3 c, float r) {
        V3 d = normalize(c - a), side = cross(v3(0, 0, 1), d);
        b.tube(a, c, r, r, 40, false, kWhite);
        b.tube(a, a - d * (0.5f * r), r, 0.35f * r, 40, true, kWhite);
        b.tube(c, c + d * (0.5f * r), r, 0.35f * r, 40, true, kWhite);
        const float leg = 0.5f * (a.z - 0.6f * r);
        for (float t = 0.08f; t < 1; t += 0.21f) {
            V3 p = a + (c - a) * t;
            b.box(v3(p.x, p.y, leg), v3(0.35f, 0.8f * r, leg), d, side, v3(0, 0, 1), kConcrete);
        }
    };
    for (int i = 0; i < 5; ++i) lying(v3(-25.0f + 6.5f * i, 83.0f - 0.8f * i, 3.2f), v3(-17.0f + 6.5f * i, 125.0f - 0.8f * i, 3.2f), 2.1f);
    for (int i = 0; i < 2; ++i) lying(v3(10.0f + 9 * i, 80.0f - 1.5f * i, 4.6f), v3(18.0f + 9 * i, 124.0f - 1.5f * i, 4.6f), 3.5f);
    for (int i = 0; i < 2; ++i) lying(v3(24, 79.0f - 5.5f * i, 3), v3(48, 73.0f - 5.5f * i, 3), 2.0f);
    // Wall between the farm and the pad, a shed, and a pipe rack to the mount.
    for (int i = 0; i < 12; ++i) b.box(v3(12.0f + 6.6f * i, 62.0f - 1.5f * i, 2.6f), v3(3.25f, 0.5f, 2.6f), kConcrete);
    b.box(v3(140, 88, 2.4f), v3(5, 16, 2.4f), kWhite);
    b.box(v3(140, 88, 4.9f), v3(5.3f, 16.3f, 0.15f), kTruss);
    for (int i = 0; i < 4; ++i) {
        const float s = 0.55f * i;
        const Material& m = i % 2 ? kSteel : kWhite;
        b.tube(v3(-20 - s, 80, 3.2f), v3(-20 - s, -24 - s, 3.2f), 0.2f, 0.2f, 12, false, m);
        b.tube(v3(-20 - s, -24 - s, 3.2f), v3(6, -24 - s, 3.2f), 0.2f, 0.2f, 12, false, m);
    }
    for (float y = 78; y > -26; y -= 8) {
        for (float x : {-22.4f, -19.2f}) b.beam(v3(x, y, 0), v3(x, y, 4), 0.25f, kTruss);
        for (float z : {2.9f, 4.0f}) b.beam(v3(-22.4f, y, z), v3(-19.2f, y, z), 0.25f, kTruss);
    }
    // Water tanks for the deluge.
    for (int i = 0; i < 5; ++i) {
        V3 p = v3(-58.0f + 7 * i, 48.0f - 0.5f * i, 0);
        b.tube(p, p + v3(0, 0, 0.6f), 2.8f, 2.8f, 32, true, kConcrete);
        b.tube(p, p + v3(0, 0, 19), 2.3f, 2.3f, 40, false, kSteel);
        b.dome(p + v3(0, 0, 19), 2.3f, 0.9f, 40, kSteel);
    }
    // Containers and pickups, which give the pad its scale.
    const Material paint[4] = {{{0.30f, 0.08f, 0.05f}, 0.1f, 0.6f}, {{0.06f, 0.13f, 0.24f}, 0.1f, 0.6f},
                               {{0.45f, 0.45f, 0.43f}, 0.1f, 0.6f}, {{0.42f, 0.26f, 0.05f}, 0.1f, 0.6f}};
    for (int i = 0; i < 14; ++i) {
        const float a = 0.2f * ((i * 7) % 5) - 0.4f;
        const V3 p = i < 8 ? v3(-95.0f + 9.5f * i, 118.0f - 2.2f * i + 3 * (i % 3), 1.3f) : v3(-75.0f + 11 * (i - 8), 24.0f + 4 * (i % 2), 1.3f);
        const V3 x = v3(cosf(a), sinf(a), 0), y = v3(-x.y, x.x, 0), z = v3(0, 0, 1);
        const Material& m = paint[(i * 5) % 4];
        b.box(p, v3(3.05f, 1.22f, 1.3f), x, y, z, m);
        for (float k = -2.8f; k < 2.9f; k += 0.4f)
            for (float s : {-1.24f, 1.24f}) b.box(p + x * k + y * s, v3(0.08f, 0.04f, 1.2f), x, y, z, m);
    }
    for (int i = 0; i < 12; ++i) {
        const V3 p = v3(-60.0f + 6.3f * i, 138.0f - 1.5f * i, 0);
        b.box(p + v3(0, 0, 0.75f), v3(0.95f, 2.7f, 0.35f), i % 3 ? kWhite : kDark);
        b.box(p + v3(0, 0.4f, 1.4f), v3(0.85f, 1.1f, 0.35f), kDark);
        for (float s : {-1.7f, 1.7f}) b.tube(p + v3(-1, s, 0.4f), p + v3(1, s, 0.4f), 0.4f, 0.4f, 14, true, kDark);
    }
    // Light masts around the pad.
    for (V3 p : {v3(92, 52, 0), v3(72, -58, 0), v3(-70, 62, 0), v3(-34, -44, 0)}) {
        b.tube(p, p + v3(0, 0, 38), 0.45f, 0.2f, 12, false, kTruss);
        for (float z : {35.5f, 37.5f}) {
            b.beam(p + v3(-1.8f, 0, z), p + v3(1.8f, 0, z), 0.15f, kTruss);
            for (float x : {-1.5f, -0.5f, 0.5f, 1.5f}) b.box(p + v3(x, 0, z + 0.45f), v3(0.35f, 0.25f, 0.3f), kWhite);
        }
    }
}

void build_site(MeshBuilder& b, const WorldConfig& w) {
    build_tower(b, w);
    build_mount(b, w);
    build_surroundings(b);
}

void build_carriage(MeshBuilder& b, const WorldConfig& w) {
    const float f = w.tower_half_width + 0.9f, d = w.arm_depth;
    for (float z : {-0.6f, -d + 0.6f, 5.0f}) {
        b.beam(v3(f, -7.2f, z), v3(f, 7.2f, z), 1.0f, kTruss);
        for (float s : {-1.0f, 1.0f}) b.beam(v3(f, 7.2f * s, z), v3(-f + 2, 7.2f * s, z), 0.7f, kTruss);
    }
    for (float s : {-1.0f, 1.0f}) {
        b.beam(v3(f, 7.2f * s, -d), v3(f, 7.2f * s, 5.5f), 1.0f, kTruss);
        b.beam(v3(f, 7.2f * s, 5), v3(f, 0, -0.6f), 0.5f, kTruss);
        b.tube(v3(w.hinge_x, w.hinge_y * s, -d - 0.5f), v3(w.hinge_x, w.hinge_y * s, 0.4f), 0.9f, 0.9f, 20, true, kDark);
    }
}

void build_arm(MeshBuilder& b, const WorldConfig& w) {
    const float L = w.arm_length, d = w.arm_depth, hw = w.arm_half_width;
    const int bays = 9;
    for (float s : {-1.0f, 1.0f}) {
        float y = s * (hw - 0.25f);
        b.beam(v3(0, y, -0.55f), v3(L, y, -0.55f), 0.5f, kTruss);
        b.beam(v3(0, y, -d + 0.25f), v3(L * 0.85f, y, -d + 0.25f), 0.5f, kTruss);
        b.beam(v3(L * 0.85f, y, -d + 0.25f), v3(L, y, -0.55f), 0.5f, kTruss);
        for (int i = 0; i < bays; ++i) {
            float x0 = L * 0.85f * i / bays, x1 = L * 0.85f * (i + 1) / bays;
            b.beam(v3(x0, y, -0.55f), v3(x0, y, -d + 0.25f), 0.3f, kTruss);
            if (i % 2) b.beam(v3(x0, y, -0.55f), v3(x1, y, -d + 0.25f), 0.28f, kTruss);
            else       b.beam(v3(x0, y, -d + 0.25f), v3(x1, y, -0.55f), 0.28f, kTruss);
            float xm = 0.5f * (x0 + x1);
            b.beam(v3(xm, y, -0.5f * d), v3(xm, y, -0.55f), 0.14f, kTruss);
            b.beam(v3(x0, y, -0.5f * d), v3(x1, y, -0.5f * d), 0.14f, kTruss);
            if (s > 0) {  // between the two sides
                for (float z : {-0.55f, -d + 0.25f}) b.beam(v3(x0, -hw + 0.25f, z), v3(x1, hw - 0.25f, z), 0.16f, kTruss);
                b.beam(v3(x0, -hw + 0.25f, -0.55f), v3(x0, hw - 0.25f, -d + 0.25f), 0.16f, kTruss);
            }
        }
    }
    b.box(v3(L / 2, 0, -0.15f), v3(L / 2, hw, 0.15f), kRail);  // catch rail; its top is z = 0
    for (float x = 1; x < L; x += 1.5f)
        for (float s : {-1.0f, 1.0f}) b.box(v3(x, s * (hw + 0.04f), -0.2f), v3(0.10f, 0.05f, 0.28f), kDark);
    b.box(v3(L * 0.43f, 0, -d - 0.05f), v3(L * 0.42f, 0.5f, 0.05f), kDark);  // walkway
    for (float y : {-0.3f, 0.0f, 0.3f}) b.tube(v3(0.5f, y, -d + 0.7f), v3(L * 0.8f, y, -d + 0.7f), 0.07f, 0.07f, 8, false, kDark);  // hoses
}

void build_booster(MeshBuilder& b, const WorldConfig& w) {
    const float R = w.booster_radius, L = w.booster_length;
    // Stacked steel rings with slight tonal variation, like the real weld bands.
    const int rings = 37;
    const float z0 = 1.5f, z1 = L;
    for (int i = 0; i < rings; ++i) {
        float a = z0 + (z1 - z0) * i / rings, c = z0 + (z1 - z0) * (i + 1) / rings;
        float shade = 0.93f + 0.07f * ((i * 7) % 5) / 4.0f;
        Material m = kSteel;
        m.color = m.color * shade;
        m.rough = 0.17f + 0.025f * ((i * 3) % 4);
        b.tube(v3(0, 0, a + 0.04f), v3(0, 0, c), R, R, 72, false, m);
        b.tube(v3(0, 0, a), v3(0, 0, a + 0.04f), R, R, 72, false, kDark);
    }
    // Forward dome, sunk inside the top ring and bare once the hot-staging ring has been dropped.
    const Material domed = {{0.60f, 0.60f, 0.61f}, 1.0f, 0.24f}, inside = {{0.40f, 0.40f, 0.41f}, 1.0f, 0.38f};
    const float ri = R - 0.10f, sunk = L - 2.6f, rise = 2.3f;
    b.tube(v3(0, 0, sunk), v3(0, 0, L), ri, ri, 72, false, inside);
    for (int i = 0; i < 96; ++i) {  // the rim
        float a = 2 * kPi * i / 96, c = 2 * kPi * (i + 1) / 96;
        V3 p = v3(cosf(a), sinf(a), 0), q = v3(cosf(c), sinf(c), 0), up = v3(0, 0, L);
        b.quad(p * ri + up, p * (R + 0.05f) + up, q * (R + 0.05f) + up, q * ri + up, v3(0, 0, 1), kSteel);
    }
    b.tube(v3(0, 0, L - 0.18f), v3(0, 0, L), R + 0.05f, R + 0.05f, 72, false, kSteel);
    b.dome(v3(0, 0, sunk), ri, rise, 72, domed);
    for (int i = 0; i < 48; ++i) {  // stringers round the inside of the ring
        float a = 2 * kPi * i / 48;
        V3 d = v3(cosf(a), sinf(a), 0), t = v3(-sinf(a), cosf(a), 0);
        b.box(d * (ri - 0.09f) + v3(0, 0, L - 1.0f), v3(0.09f, 0.035f, 0.98f), d, t, v3(0, 0, 1), inside);
    }
    for (int i = 0; i < 12; ++i) {  // gores: the dome is welded from wedges
        float a = 2 * kPi * (i + 0.5f) / 12;
        V3 last = v3(0, 0, 0);
        for (int k = 0; k <= 10; ++k) {
            float s = kPi / 2 * (0.02f + 0.80f * k / 10);
            V3 p = v3(cosf(a) * ri * cosf(s), sinf(a) * ri * cosf(s), sunk + rise * sinf(s));
            if (k) b.beam(last, p, 0.045f, inside);
            last = p;
        }
    }
    b.tube(v3(0, 0, sunk + rise - 0.15f), v3(0, 0, sunk + rise + 0.12f), 1.25f, 1.15f, 48, true, inside);  // the hatch
    b.tube(v3(0, 0, sunk + rise + 0.10f), v3(0, 0, sunk + rise + 0.20f), 0.85f, 0.80f, 48, true, domed);
    for (int i = 0; i < 24; ++i) {
        float a = 2 * kPi * i / 24;
        V3 p = v3(cosf(a), sinf(a), 0) * 1.0f + v3(0, 0, sunk + rise + 0.10f);
        b.tube(p, p + v3(0, 0, 0.07f), 0.035f, 0.035f, 8, true, kSteel);
    }
    for (float a : {0.7f, 2.4f, 4.1f}) {  // vents and an antenna
        V3 p = v3(cosf(a) * 2.5f, sinf(a) * 2.5f, sunk + rise * 0.80f);
        b.tube(p, p + v3(0, 0, 0.55f), 0.22f, 0.22f, 20, true, inside);
        b.tube(p + v3(0, 0, 0.55f), p + v3(0, 0, 0.63f), 0.30f, 0.30f, 20, true, domed);
    }
    // Engine bay and 33 engines: 3 + 10 + 20.
    b.tube(v3(0, 0, 0.6f), v3(0, 0, z0), R, R, 72, true, kDark);
    const int count[3] = {3, 10, 20};
    const float radius[3] = {0.95f, 2.45f, 3.85f};
    for (int k = 0; k < 3; ++k)
        for (int i = 0; i < count[k]; ++i) {
            float a = 2 * kPi * i / count[k];
            V3 p = v3(cosf(a), sinf(a), 0) * radius[k];
            Material noz = {{0.30f, 0.26f, 0.24f}, 1.0f, 0.4f};
            b.tube(p, p + v3(0, 0, 1.2f), 0.56f, 0.25f, 20, false, noz);
        }
    // Chines over the lower half.
    for (int i = 0; i < 4; ++i) {
        float a = kPi / 4 + kPi / 2 * i;
        V3 r = v3(cosf(a), sinf(a), 0) * (R + 0.02f), z = v3(0, 0, 1);
        b.tube(r + z * 1.9f, r + z * 2.6f, 0.60f, 0.88f, 40, true, kSteel);
        for (int k = 0; k < 6; ++k) {
            b.tube(r + z * (2.6f + 3.7f * k), r + z * (6.26f + 3.7f * k), 0.88f, 0.88f, 40, false, kSteel);
            b.tube(r + z * (6.26f + 3.7f * k), r + z * (6.30f + 3.7f * k), 0.89f, 0.89f, 40, false, kDark);
        }
        // Its nose narrows back into the wall.
        const float w0[6] = {0.88f, 0.83f, 0.72f, 0.55f, 0.32f, 0.05f};
        for (int k = 0; k < 5; ++k) b.tube(r + z * (24.8f + k), r + z * (25.8f + k), w0[k], w0[k + 1], 40, false, kSteel);
    }
    // Cable ducts up the wall, between the fins.
    for (float a : {0.22f, kPi + 0.22f}) {
        V3 r = v3(cosf(a), sinf(a), 0), t = v3(-sinf(a), cosf(a), 0);
        b.box(r * (R + 0.08f) + v3(0, 0, 47), v3(0.12f, 0.22f, 18), r, t, v3(0, 0, 1), kSteel);
        for (float z = 30; z < 65; z += 1.83f) b.box(r * (R + 0.10f) + v3(0, 0, z), v3(0.13f, 0.30f, 0.05f), r, t, v3(0, 0, 1), inside);
    }
    // Catch pins, at +y and -y.
    for (float s : {-1.0f, 1.0f}) {
        b.tube(v3(0, s * (R - 0.2f), w.pin_z + 0.35f), v3(0, s * (w.pin_r + 0.3f), w.pin_z + 0.35f), 0.35f, 0.35f, 20, true, kSteel);
        b.box(v3(0, s * (R + 0.15f), w.pin_z + 1.0f), v3(0.8f, 0.3f, 1.2f), kSteel);
    }
}

// One grid fin: its arm runs along +x and it turns about that axis. Bare welded
// steel: a deep frame, with thin walls crossing inside it.
void build_fin(MeshBuilder& b, const WorldConfig& w) {
    const V3 x = v3(1, 0, 0), y = v3(0, 1, 0), z = v3(0, 0, 1);
    const Material frame = {{0.50f, 0.49f, 0.48f}, 1.0f, 0.30f}, wall = {{0.42f, 0.41f, 0.40f}, 1.0f, 0.36f}, joint = {{0.34f, 0.34f, 0.35f}, 1.0f, 0.34f};
    const float R = w.booster_radius, in = R + 0.9f, len = 5.0f, wid = 2.6f, deep = 0.45f;
    // Hinge: a fairing on the body, the shaft, and arms that spread to the corners of the frame.
    b.tube(x * (R - 0.4f), x * (R + 0.35f), 0.78f, 0.62f, 32, true, frame);
    b.tube(x * (R + 0.2f), x * in, 0.42f, 0.42f, 32, true, joint);
    b.tube(x * (R + 0.45f), x * (R + 0.60f), 0.52f, 0.52f, 32, true, frame);
    for (float s : {-1.0f, 1.0f}) b.beam(x * (R + 0.6f) + y * (0.2f * s), x * (in + 0.05f) + y * (wid * 0.42f * s), 0.24f, joint);
    const int nu = 10, nv = 5;
    for (int k = 0; k <= nv; ++k) {
        bool rim = k == 0 || k == nv;
        b.box(x * (in + len / 2) + y * (wid * ((float)k / nv - 0.5f)), v3(len / 2, rim ? 0.055f : 0.022f, rim ? deep : deep - 0.03f), x, y, z, rim ? frame : wall);
    }
    for (int k = 0; k <= nu; ++k) {
        bool rim = k == 0 || k == nu;
        b.box(x * (in + len * k / nu), v3(rim ? 0.055f : 0.022f, wid / 2 + (rim ? 0.055f : 0), rim ? deep + 0.005f : deep - 0.035f), x, y, z, rim ? frame : wall);
    }
}
