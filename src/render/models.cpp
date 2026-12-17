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
}

// Arm that holds the ship's propellant and power lines, and swings away at liftoff.
// Origin at its hinge on the tower, level with the walkway, along +x.
void build_line_arm(MeshBuilder& b, float L) {
    const int bays = 5;
    for (float s : {-1.0f, 1.0f}) {
        for (float z : {0.0f, 2.2f}) b.beam(v3(0, 1.1f * s, z), v3(L - 0.8f, 1.1f * s, z), 0.32f, kTruss);
        for (int i = 0; i < bays; ++i) {
            const float a = (L - 0.8f) * i / bays, c = (L - 0.8f) * (i + 1) / bays;
            b.beam(v3(a, 1.1f * s, i % 2 ? 2.2f : 0.0f), v3(c, 1.1f * s, i % 2 ? 0.0f : 2.2f), 0.2f, kTruss);
            b.beam(v3(c, 1.1f * s, 0), v3(c, 1.1f * s, 2.2f), 0.2f, kTruss);
            b.beam(v3(a, -1.1f * s, 0), v3(c, 1.1f * s, 0), 0.14f, kTruss);
        }
        b.tube(v3(0, 1.0f * s, -5), v3(0, 1.0f * s, 4), 0.35f, 0.35f, 16, true, kDark);
    }
    b.box(v3(0.5f * L - 0.4f, 0, 0.18f), v3(0.5f * L - 0.4f, 0.9f, 0.04f), kDark);
    b.beam(v3(0, 0, 7), v3(0.7f * L, 0, 2.2f), 0.25f, kTruss);
    for (float y : {-0.5f, 0.0f, 0.5f}) b.tube(v3(0, y, 1.5f), v3(L - 0.6f, y, 1.5f), 0.17f, 0.17f, 12, false, y == 0 ? kWhite : kSteel);
    b.box(v3(L - 0.45f, 0, 1.5f), v3(0.45f, 1.0f, 1.3f), kTruss);  // the plate that meets the ship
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
        if (i % 2 == 0) b.box(o + r * 5.25f + t, v3(0.65f, 0.4f, 0.5f), r, cross(v3(0, 0, 1), r), v3(0, 0, 1), kRed);  // hold-down clamps
    }
}

// Placed where the aerial photo shows them.
void build_surroundings(MeshBuilder& b) {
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
}

void build_scrap(MeshBuilder& b, const WorldConfig& w, bool rib) {
    if (rib) {
        b.beam(v3(-1.6f, 0, 0), v3(1.4f, 0.3f, 0.2f), 0.22f, kDark);
        b.beam(v3(0.2f, 0, 0), v3(0.5f, 1.3f, -0.3f), 0.16f, kDark);
        return;
    }
    const float R = w.booster_radius * 0.5f;
    const int n = 7;
    for (int i = 0; i < n; ++i) {  // a curved sheet with ragged edges, seen from both sides
        const float a0 = -0.45f + 0.9f * i / n, a1 = a0 + 0.9f / n;
        auto at = [&](float a, float y) { return v3(R * sinf(a), y, R * (cosf(a) - 0.95f)); };
        const float h0 = 0.7f + 0.5f * sinf(i * 2.7f), h1 = 0.7f + 0.5f * sinf((i + 1) * 2.7f), l0 = -0.8f - 0.35f * sinf(i * 4.1f), l1 = -0.8f - 0.35f * sinf((i + 1) * 4.1f);
        const V3 m = v3(sinf(0.5f * (a0 + a1)), 0, cosf(0.5f * (a0 + a1)));
        b.quad(at(a0, l0), at(a1, l1), at(a1, h1), at(a0, h0), m, {{0.20f, 0.18f, 0.16f}, 0.6f, 0.6f});
        b.quad(at(a0, h0), at(a1, h1), at(a1, l1), at(a0, l0), m * -1.0f, kDark);
    }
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

// Steel ring on top of the booster for launch. The ship's engines light inside it while the
// two are still together, so it is mostly gaps. Origin at the booster's base.
void build_ring(MeshBuilder& b, const WorldConfig& w, const StackConfig& k) {
    const float R = w.booster_radius, z0 = w.booster_length, z1 = z0 + k.ring_length;
    const Material inside = {{0.16f, 0.16f, 0.17f}, 0.8f, 0.5f};
    b.tube(v3(0, 0, z0), v3(0, 0, z0 + 0.32f), R + 0.03f, R + 0.03f, 96, false, kSteel);
    b.tube(v3(0, 0, z1 - 0.32f), v3(0, 0, z1), R + 0.03f, R + 0.03f, 96, false, kSteel);
    b.tube(v3(0, 0, z0 + 0.1f), v3(0, 0, z1 - 0.1f), R - 0.55f, R - 0.55f, 64, false, inside);
    const int posts = 40;
    for (int i = 0; i < posts; ++i) {
        const float a = 2 * kPi * i / posts, c = 2 * kPi * (i + 1) / posts;
        const V3 r = v3(cosf(a), sinf(a), 0), t = v3(-r.y, r.x, 0), q = v3(cosf(c), sinf(c), 0);
        b.box(r * (R - 0.10f) + v3(0, 0, 0.5f * (z0 + z1)), v3(0.13f, 0.10f, 0.5f * (z1 - z0) - 0.3f), r, t, v3(0, 0, 1), kSteel);
        b.beam(r * (R - 0.12f) + v3(0, 0, z0 + 0.3f), q * (R - 0.12f) + v3(0, 0, z1 - 0.3f), 0.07f, kSteel);
    }
}

// Radius of the nose x metres below its tip: an ogive with the point rounded off.
static float nose_radius(const ShipConfig& s, float R, float x) {
    const float L = s.nose_length, t = clampf(1 - x / L, 0.0f, 1.0f), rho = (R * R + L * L) / (2 * R);
    const float ogive = sqrtf(rho * rho - t * t * L * L) - (rho - R), ellipse = R * sqrtf(1 - t * t);
    return 0.55f * ogive + 0.45f * ellipse;
}
float ship_radius(const ShipConfig& s, float R, float z) {
    const float x = s.length - z;
    return x >= s.nose_length ? R : nose_radius(s, R, maxf(x, 0.0f));
}

// The outer skin, one smooth surface; the shader draws its sheets and heat shield tiles.
void build_ship_skin(MeshBuilder& b, const WorldConfig& w, const ShipConfig& s) {
    const int seg = 128, wall = 20, nose = 64;
    const float R = w.booster_radius, z1 = s.length - s.nose_length;
    std::vector<float> zs;
    for (int i = 0; i < wall; ++i) zs.push_back(z1 * i / wall);
    for (int i = 0; i <= nose; ++i) { float t = 1 - (float)i / nose; zs.push_back(s.length - s.nose_length * t * t); }  // finer toward the tip
    for (float z : zs) {
        const float r = maxf(ship_radius(s, R, z), 0.002f), d = 0.01f;
        const float slope = z + d > s.length ? -20.0f : (ship_radius(s, R, z + d) - ship_radius(s, R, z - d)) / (2 * d);
        for (int i = 0; i <= seg; ++i) {
            const float a = 2 * kPi * i / seg;
            const V3 n = normalize(v3(cosf(a), sinf(a), -slope));
            b.verts.push_back({v3(r * cosf(a), r * sinf(a), z), n, kSteel.color, kSteel.metal, 0.20f});
        }
    }
    for (unsigned j = 0; j + 1 < zs.size(); ++j)
        for (unsigned i = 0; i < seg; ++i) {
            const unsigned k = j * (seg + 1) + i, up = k + seg + 1;
            for (unsigned q : {k, k + 1, up + 1, k, up + 1, up}) b.idx.push_back(q);
        }
}

// Everything else fixed to the ship: engines, flap hinges, doors, pipes.
void build_ship_parts(MeshBuilder& b, const WorldConfig& w, const ShipConfig& s) {
    const float R = w.booster_radius;
    const Material inside = {{0.20f, 0.20f, 0.21f}, 0.8f, 0.5f}, bell = {{0.30f, 0.26f, 0.24f}, 1.0f, 0.4f};
    // Skirt and engines: three for the air in the middle, three with wide bells for vacuum.
    b.tube(v3(0, 0, 0), v3(0, 0, 3.2f), R - 0.06f, R - 0.06f, 64, false, inside);
    b.tube(v3(0, 0, 3.2f), v3(0, 0, 3.25f), R - 0.06f, R - 0.06f, 64, true, kDark);
    auto engine = [&](float bearing, float out, float exit, float z0) {
        const V3 p = v3(cosf(bearing), sinf(bearing), 0) * out;
        const int n = 8;
        for (int i = 0; i < n; ++i) {  // bell: opens fast at the throat, then straightens
            auto r = [&](float t) { return 0.14f + (exit - 0.14f) * sqrtf(1 - t); };
            const float a = (float)i / n, c = (float)(i + 1) / n, h = 2.3f - z0;
            b.tube(p + v3(0, 0, z0 + h * a), p + v3(0, 0, z0 + h * c), r(a), r(c), 40, false, bell);
        }
        b.tube(p + v3(0, 0, 2.3f), p + v3(0, 0, 3.2f), 0.34f, 0.40f, 20, false, inside);
    };
    for (int i = 0; i < 3; ++i) {
        engine(2 * kPi * i / 3, 0.95f, 0.62f, 0.55f);
        engine(2 * kPi * i / 3 + kPi / 3, 2.85f, 1.15f, 0.15f);
    }
    // Fairings over the flap hinges. The forward ones follow the nose as it narrows.
    for (int i = 0; i < 4; ++i) {
        const bool aft = i < 2;
        const V3 out = flap_span(s, i, 0);
        const float mid = aft ? s.aft_flap_z : s.fwd_flap_z, half = aft ? 6.3f : 4.3f, r = aft ? 0.42f : 0.30f;
        const int n = 12;
        for (int k = 0; k < n; ++k) {
            const float a = mid - half + 2 * half * k / n, c = mid - half + 2 * half * (k + 1) / n;
            const V3 p = out * ship_radius(s, R, a) + v3(0, 0, a), q = out * ship_radius(s, R, c) + v3(0, 0, c);
            b.tube(p, q, k == 0 ? 0.6f * r : r, k == n - 1 ? 0.3f * r : r, 20, k == 0 || k == n - 1, kSteel);
        }
    }
    // What the tower holds it by: a stout fitting on each side right under the forward flaps,
    // with a pin that comes to rest on the arm's rail.
    for (float s2 : {-1.0f, 1.0f}) {
        const V3 x = v3(1, 0, 0), o = v3(0, s2, 0), u = v3(0, 0, 1);
        const float pz = w.pin_z;
        b.box(o * (R + 0.05f) + u * (pz + 1.1f), v3(0.95f, 0.16f, 1.45f), x, o, u, kSteel);        // plate on the wall
        b.box(o * (R + 0.55f) + u * (pz + 0.95f), v3(0.42f, 0.55f, 0.36f), x, o, u, kDark);       // the bracket
        for (float k : {-0.62f, 0.62f}) {                                                          // its two cheeks
            b.box(o * (R + 0.45f) + x * k + u * (pz + 0.80f), v3(0.10f, 0.45f, 0.75f), x, o, u, kSteel);
            b.beam(o * (R + 0.1f) + x * k + u * (pz + 2.35f), o * (R + 1.15f) + x * k + u * (pz + 1.1f), 0.22f, kSteel);
        }
        b.tube(o * (R - 0.1f) + u * (pz + 0.35f), o * (w.pin_r + 0.55f) + u * (pz + 0.35f), 0.35f, 0.35f, 24, true, kSteel);
        b.tube(o * (w.pin_r + 0.55f) + u * (pz + 0.35f), o * (w.pin_r + 0.65f) + u * (pz + 0.35f), 0.46f, 0.46f, 24, true, kDark);
    }
    // On the bare side: the slot the satellites leave through, its frame, pipes and the plate
    // for the tower's lines.
    const V3 back = v3(-1, 0, 0), y = v3(0, 1, 0), z = v3(0, 0, 1);
    const int n = 16;
    for (int i = 0; i < n; ++i) {
        const float a = kPi + 0.80f * (2.0f * (i + 0.5f) / n - 1), half = 0.80f * R / n;
        const V3 r = v3(cosf(a), sinf(a), 0), t = v3(-r.y, r.x, 0);
        for (float e : {-0.5f, 0.5f}) b.box(r * (R + 0.02f) + z * (35.2f + e), v3(0.04f, half, 0.06f), r, t, z, kSteel);
    }
    for (float a : {kPi - 0.55f, kPi + 0.55f}) {
        const V3 r = v3(cosf(a), sinf(a), 0), t = v3(-r.y, r.x, 0);
        b.box(r * (R + 0.07f) + z * 17.5f, v3(0.10f, 0.20f, 14.5f), r, t, z, kSteel);
        for (float h = 4; h < 32; h += 1.83f) b.box(r * (R + 0.09f) + z * h, v3(0.11f, 0.27f, 0.05f), r, t, z, inside);
    }
    b.box(back * (R + 0.05f) + z * 2.2f, v3(0.12f, 0.9f, 1.0f), v3(1, 0, 0), y, z, inside);
    for (float s2 : {-0.45f, 0.45f}) b.tube(back * (R + 0.05f) + y * s2 + z * 2.2f, back * (R + 0.24f) + y * s2 + z * 2.2f, 0.24f, 0.24f, 20, true, kDark);
    for (float h : {9.0f, 20.0f, 31.5f}) b.tube(back * R + y * 1.6f + z * h, back * (R + 0.3f) + y * 1.6f + z * h, 0.14f, 0.14f, 16, true, inside);
}

// What shows through the open slot: bare walls, the dispenser's rails and the track that
// pushes the satellites out.
void build_bay(MeshBuilder& b, const ShipConfig& s, const OrbitConfig& o) {
    const Material wall = {{0.30f, 0.30f, 0.31f}, 0.4f, 0.5f}, frame = {{0.42f, 0.42f, 0.43f}, 0.5f, 0.4f}, dark = {{0.10f, 0.10f, 0.11f}, 0.2f, 0.6f};
    const float R = 4.32f, lo = o.slot_z - 1.3f, hi = s.length - s.nose_length + 1.0f;
    const V3 x = v3(1, 0, 0), y = v3(0, 1, 0), z = v3(0, 0, 1);
    for (float h = lo; h < hi; h += 0.42f) b.tube(z * h, z * minf(h + 0.42f, hi), R, R, 96, false, wall);
    b.tube(z * (lo - 0.05f), z * lo, R, R, 64, true, dark);
    b.tube(z * hi, z * (hi + 0.05f), R, R, 64, true, dark);
    for (int i = 0; i < 24; ++i) {  // stringers, clear of the slot
        const float a = 2 * kPi * (i + 0.5f) / 24;
        if (fabsf(a - kPi) < o.slot_half + 0.1f) continue;
        const V3 r = v3(cosf(a), sinf(a), 0);
        b.box(r * (R - 0.06f) + z * (0.5f * (lo + hi)), v3(0.06f, 0.04f, 0.5f * (hi - lo)), r, v3(-r.y, r.x, 0), z, frame);
    }
    const float deck = o.slot_z - 0.5f * o.sat.z - 0.10f, in = 0.9f;
    for (float side : {-1.0f, 1.0f}) {
        b.box(v3(-1.0f, side * 1.9f, deck - 0.06f), v3(2.9f, 0.16f, 0.06f), frame);   // the track it slides along
        b.box(v3(-0.6f, side * 1.9f, deck - 0.60f), v3(0.12f, 0.12f, 0.5f), frame);
        for (float along : {in - 1.2f, in + 1.2f})  // the rails that hold the stack
            b.box(v3(along, side * (0.5f * o.sat.y + 0.14f), 0.5f * (deck + hi - 0.6f)), v3(0.07f, 0.06f, 0.5f * (hi - 0.6f - deck)), frame);
    }
    b.box(v3(in, 0, hi - 0.7f), v3(1.4f, 0.5f * o.sat.y + 0.2f, 0.08f), frame);
    (void)x; (void)y;
}

void build_door(MeshBuilder& b, const WorldConfig& w, const OrbitConfig& o) {
    const float R = w.booster_radius, hinge = -R * cosf(o.slot_half);
    const int n = 20;
    for (int i = 0; i < n; ++i) {
        const float a = kPi + o.slot_half * (2.0f * (i + 0.5f) / n - 1), half = o.slot_half * R / n;
        const V3 r = v3(cosf(a), sinf(a), 0), t = v3(-r.y, r.x, 0);
        b.box(v3(r.x * (R - 0.05f) - hinge, r.y * (R - 0.05f), -0.5f * o.slot_height), v3(0.03f, half, 0.5f * o.slot_height), r, t, v3(0, 0, 1), kSteel);
    }
}

// A flat-packed satellite: antennas underneath, the solar wing folded on top.
void build_satellite(MeshBuilder& b, const OrbitConfig& o) {
    const float hx = 0.5f * o.sat.x, hy = 0.5f * o.sat.y, hz = 0.5f * o.sat.z;
    const Material body = {{0.34f, 0.35f, 0.37f}, 0.7f, 0.35f}, white = {{0.72f, 0.73f, 0.74f}, 0.0f, 0.5f};
    const Material cell = {{0.020f, 0.035f, 0.100f}, 0.3f, 0.22f}, line = {{0.45f, 0.46f, 0.48f}, 0.6f, 0.35f}, foil = {{0.55f, 0.42f, 0.22f}, 0.9f, 0.35f};
    b.box(v3(0, 0, 0), v3(hx, hy, 0.6f * hz), body);
    for (int i = 0; i < 4; ++i) b.box(v3(0, hy * (-0.72f + 0.48f * i), -0.66f * hz), v3(0.80f * hx, 0.20f * hy, 0.10f * hz), white);
    for (int j = 0; j < 12; ++j) for (int i = 0; i < 6; ++i)  // cells
        b.box(v3(hx * (-0.80f + 0.32f * i), hy * (-0.88f + 0.16f * j), 0.74f * hz), v3(0.150f * hx, 0.074f * hy, 0.16f * hz), cell);
    b.box(v3(0, 0, 0.66f * hz), v3(0.98f * hx, 0.98f * hy, 0.10f * hz), line);
    for (float s : {-1.0f, 1.0f}) {
        b.box(v3(s * 0.97f * hx, 0, 0), v3(0.03f * hx, hy, 0.95f * hz), line);
        b.box(v3(0, s * 0.985f * hy, 0), v3(hx, 0.015f * hy, 0.95f * hz), foil);
        for (float t : {-0.6f, 0.6f}) b.tube(v3(s * hx, t * hy, 0), v3(s * (hx + 0.07f), t * hy, 0), 0.09f, 0.07f, 16, true, line);
    }
}

// One flap: hinge along z at the origin, reaching out along +x, about 0.4 m thick.
void build_flap(MeshBuilder& b, bool aft) {
    // Outline, counter-clockwise from the foot of the hinge. The upper edge is swept back.
    const V3 big[6] = {{0, 0, -6.0f}, {3.7f, 0, -6.0f}, {4.2f, 0, -5.3f}, {4.2f, 0, -0.6f}, {3.8f, 0, 0.5f}, {0, 0, 6.2f}};
    const V3 small_[6] = {{-0.1f, 0, -4.0f}, {2.9f, 0, -4.0f}, {3.3f, 0, -3.5f}, {3.3f, 0, -0.9f}, {3.0f, 0, -0.2f}, {-1.0f, 0, 4.1f}};
    const V3* p = aft ? big : small_;
    const int n = 6;
    const V3 half = v3(0, aft ? 0.21f : 0.16f, 0), y = v3(0, 1, 0);
    const float thin = 0.55f;  // the outer edge is slimmer than the root
    auto at = [&](int i, float side) { return p[i] + half * (side * (p[i].x > 1 ? thin : 1.0f)); };
    for (float side : {-1.0f, 1.0f}) {
        const unsigned k = (unsigned)b.verts.size();
        for (int i = 0; i < n; ++i) b.verts.push_back({at(i, side), y * side, kSteel.color, kSteel.metal, 0.26f});
        for (unsigned i = 1; i + 1 < (unsigned)n; ++i) for (unsigned q : {0u, i, i + 1}) b.idx.push_back(k + q);
    }
    for (int i = 0; i < n; ++i) {
        const int j = (i + 1) % n;
        const V3 d = p[j] - p[i];
        b.quad(at(i, -1), at(j, -1), at(j, 1), at(i, 1), normalize(v3(-d.z, 0, d.x)) * -1.0f, kDark);
    }
}
