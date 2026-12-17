// GLSL sources. World space is metres, z up. Geometry is drawn relative to the
// camera so float precision holds up at 100 km.
#pragma once

#define GLSL_VERSION "#version 460 core\n"

// Earth curvature is visual only: points sink by d^2 / 2R with distance d.
static const char* kSceneVS = GLSL_VERSION R"(
layout(location=0) in vec3 aPos; layout(location=1) in vec3 aNrm;
layout(location=2) in vec3 aCol; layout(location=3) in vec2 aMat;
uniform mat4 uViewProj, uModel;
out vec3 vRel, vNrm, vCol, vLocal; out vec2 vMat;
void main() {
    vLocal = aPos;
    vec3 p = (uModel * vec4(aPos, 1)).xyz;
    vRel = p; vNrm = mat3(uModel) * aNrm; vCol = aCol; vMat = aMat;
    p.z -= dot(p.xy, p.xy) / (2.0 * 6371000.0);
    gl_Position = uViewProj * vec4(p, 1);
})";

static const char* kShadowVS = GLSL_VERSION R"(
layout(location=0) in vec3 aPos;
uniform mat4 uViewProj, uModel;
void main() { gl_Position = uViewProj * uModel * vec4(aPos, 1); })";
static const char* kShadowFS = GLSL_VERSION "void main() {}";

// The photographed sky: its upper half is sky, its lower half the average ground.
#define GLSL_SKY R"(
uniform sampler2D uEnv; uniform float uEnvTurn;
uniform float uHigh;  // 0 low down, 1 above the air: what lights things there is the Earth below and a black sky
const vec3 SUN = vec3(1.0, 0.93, 0.82) * 4.6;
const float R = 6371000.0;
vec3 env(vec3 d, float lod) {
    vec3 c = textureLod(uEnv, vec2(uEnvTurn - atan(d.y, d.x) / 6.2831853, acos(clamp(d.z, -1.0, 1.0)) / 3.14159265), lod).rgb;
    c *= mix(vec3(1), vec3(1.07, 1.16, 1.12), smoothstep(0.35, 0.02, abs(d.z)));  // coastal haze is whiter than the photo's
    if (uHigh <= 0.0) return c;
    float soft = 0.02 + 0.07 * lod;  // the limb lies a little below level
    return mix(c, mix(vec3(0.004, 0.006, 0.012), vec3(0.20, 0.32, 0.46), smoothstep(-0.18 + soft, -0.20 - soft, d.z)), uHigh);
}
)"

#define GLSL_COMMON GLSL_VERSION GLSL_SKY R"(
uniform vec3 uCam, uSun; uniform float uTime;
// Where a point stands on the photos (x east, y north, from Pad 1's tower). uSiteTurn: cosine and
// sine of how far south of east the x axis points; uSiteShift: where its origin is.
uniform vec2 uSiteTurn, uSiteShift;
vec2 on_map(vec2 p) { return vec2(p.x * uSiteTurn.x + p.y * uSiteTurn.y, p.y * uSiteTurn.x - p.x * uSiteTurn.y) + uSiteShift; }
// Shadows and firelight are worked out from the camera, as numbers the size of an orbit's
// height are too coarse for them.
uniform mat4 uShadow, uShadowNear; uniform sampler2DShadow uShadowMap, uShadowMapNear;  // the launch site; the booster, wherever it is
uniform vec3 uFlame; uniform float uGlow;  // exhaust light

float hash(vec2 p) { p = fract(p * vec2(0.1031, 0.1030)); p += dot(p, p.yx + 33.33); return fract((p.x + p.y) * p.x); }
float noise(vec2 p) {
    vec2 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash(i), hash(i + vec2(1,0)), f.x), mix(hash(i + vec2(0,1)), hash(i + vec2(1,1)), f.x), f.y);
}
float fbm(vec2 p) {
    float s = 0.0, a = 0.5;
    for (int i = 0; i < 5; ++i) { s += a * noise(p); p = mat2(1.6, 1.2, -1.2, 1.6) * p + 17.3; a *= 0.5; }
    return s / 0.97;
}
// The photo up to airliner heights, then black with a thin blue limb.
vec3 sky(vec3 d, float alt, float lod) {
    vec3 photo = env(normalize(vec3(d.xy, max(d.z, 0.006 + 0.004 * lod * lod))), lod);
    alt = max(alt, 0.0);
    if (alt < 8000.0) return photo;
    float air = exp(-alt / 9000.0), e = max(d.z + sqrt(2.0 * alt / R), 0.0), band = exp(-e * mix(16.0 + 34.0 * smoothstep(60000.0, 150000.0, alt), 5.0, air));
    vec3 high = mix(vec3(0.09, 0.23, 0.58) * air, mix(vec3(0.30, 0.52, 0.95), vec3(0.66, 0.77, 0.90), air), band);
    return mix(photo, high, smoothstep(8000.0, 15000.0, alt));
}
// Haze between the camera and a point, denser near the ground.
vec3 haze(vec3 c, vec3 rel) {
    const float H = 1600.0;
    float d = length(rel), a = max(uCam.z, 0.0), b = max(uCam.z + rel.z, 0.0);
    float dens = abs(a - b) < 1.0 ? exp(-a / H) : H * abs(exp(-a / H) - exp(-b / H)) / abs(a - b);
    vec3 f = 1.0 - exp(-d * dens / vec3(17000.0, 14500.0, 11500.0));  // blue scatters first
    return mix(c, sky(normalize(vec3(rel.xy / d, 0.03)), min(a, 20000.0), 5.0), f);
}
// One broken pixel would spread through the glow, so none may leave a shader.
vec4 finish(vec3 c, vec3 rel) {
    return vec4(any(isnan(c)) || any(isinf(c)) ? env(normalize(vec3(rel.xy, 1.0)), 6.0) : clamp(c, 0.0, 200.0), 1);
}
float lit(mat4 to, sampler2DShadow map, vec3 world) {
    vec3 s = (to * vec4(world, 1)).xyz;
    s.xy = s.xy * 0.5 + 0.5;
    if (any(lessThan(s.xy, vec2(0.002))) || any(greaterThan(s.xy, vec2(0.998))) || s.z > 1.0 || s.z < 0.0) return 1.0;
    float t = 0.0;
    for (int x = -1; x <= 1; ++x) for (int y = -1; y <= 1; ++y)
        t += texture(map, vec3(s.xy + vec2(x, y) / 4096.0, s.z - 0.0004));
    return t / 9.0;
}
float shadow(vec3 world, vec3 n) {
    return min(lit(uShadow, uShadowMap, world + n * 0.25), lit(uShadowNear, uShadowMapNear, world + n * 0.06));
}
vec3 firelight(vec3 base, vec3 n, vec3 world) {
    vec3 d = uFlame - world;
    float r2 = dot(d, d) + 30.0;
    return base * vec3(1.0, 0.62, 0.34) * uGlow * (0.25 + 0.75 * max(dot(n, d) / sqrt(r2), 0.0)) / r2;
}
// Steel starts to glow dull red at about 500 C.
vec3 hot(float t) { float k = smoothstep(380.0, 900.0, t); return vec3(5.0, 0.9, 0.12) * k * k * 6.0; }
vec3 shade(vec3 base, float metal, float rough, vec3 n, vec3 v, float sh, vec3 seen) {  // seen: what a mirror here would show
    vec3 h = normalize(v + uSun);
    float nl = max(dot(n, uSun), 0.0), nv = clamp(dot(n, v), 0.02, 1.0), nh = clamp(dot(n, h), 0.0, 1.0);
    float a = rough * rough, a2 = a * a;
    float q = nh * nh * (a2 - 1.0) + 1.0, D = a2 / (3.14159 * q * q);
    float k = (rough + 1.0) * (rough + 1.0) / 8.0;
    float G = 1.0 / ((nl * (1.0 - k) + k) * (nv * (1.0 - k) + k) * 4.0);
    vec3 F0 = mix(vec3(0.04), base, metal);
    vec3 F = F0 + (1.0 - F0) * pow(1.0 - clamp(dot(h, v), 0.0, 1.0), 5.0);
    vec3 diff = base * (1.0 - metal);
    vec3 col = (diff / 3.14159 + F * D * G) * SUN * nl * sh;
    // Light from the rest of the sky and the ground, off the photo: blurred for
    // matt surfaces, sharper the smoother the metal.
    vec3 amb = 0.5 * (env(n, 8.0) + env(normalize(n + vec3(0, 0, 0.6)), 9.0));
    vec3 Fa = F0 + (max(vec3(1.0 - rough), F0) - F0) * pow(1.0 - nv, 5.0);
    return col + diff * amb + seen * Fa * mix(1.0, 0.6, rough) * mix(0.7, 1.0, sh);
}
)"

static const char* kSceneFS = GLSL_COMMON R"(
in vec3 vRel, vNrm, vCol, vLocal; in vec2 vMat; out vec4 oCol;
uniform int uSteel;                        // 0 = plain, 1 = tower, 2 = north arm, 3 = south arm, 4 = booster, 5 = its fins,
                                           // 6 = the ship's skin, 7 and 8 = its flaps (tiles on -y, +y), 9 = other rocket parts
uniform vec4 uFrostBooster, uFrostShip;    // bottom and top of the oxygen, then of the methane
uniform float uWorn;                       // how sooty the booster is
uniform float uBurn[33], uShipBurn[6];     // how hard each engine burns
uniform float uDoor;                       // how far the cargo slot is open
uniform float uTint;                       // how far re-entry has coloured the ship's steel
uniform vec4 uEntry;                       // which way the ship falls, and how hot the air ahead of it is
// The engine a point near the tail belongs to: how hard it burns, and the distance to its axis.
vec2 engine_at(vec2 p) {
    float r = length(p), a = atan(p.y, p.x) / 6.2831853;
    bool ship = uSteel == 9;
    int from, n; float ring, turn = 0.0;
    if (ship) { from = r < 1.7 ? 0 : 3; n = 3; ring = r < 1.7 ? 0.95 : 2.85; turn = r < 1.7 ? 0.0 : 0.5; }
    else if (r < 1.7) { from = 0; n = 3; ring = 0.95; }
    else if (r < 3.15) { from = 3; n = 10; ring = 2.45; }
    else { from = 13; n = 20; ring = 3.85; }
    float k = mod(floor(a * float(n) - turn + 0.5), float(n)), b = (k + turn) / float(n) * 6.2831853;
    int i = from + int(k);
    return vec2(ship ? uShipBurn[i] : uBurn[i], length(p - ring * vec2(cos(b), sin(b))));
}
uniform sampler2D uTowerHeat, uArmHeat;    // temperature now, hottest so far
uniform vec3 uSize;                        // tower height, arm length, arm depth
uniform sampler2D uMid, uFar;              // aerial photos, for the ground reflected in steel
vec3 mirrored(vec3 r, vec3 w, float rough) {
    vec3 up = env(normalize(vec3(r.xy, max(r.z, 0.004))), sqrt(rough) * 8.0);
    up = mix(up, vec3(dot(up, vec3(0.3, 0.6, 0.1))), 0.6 * smoothstep(0.1, 0.7, r.z));  // the photo's sky is bluer overhead than the real one
    // In space, rolled sheet smears the bright Earth a long way up round the hull.
    vec3 orbit = mix(vec3(0.015, 0.020, 0.032), vec3(0.42, 0.51, 0.62), smoothstep(0.80, -0.60, r.z));
    if (r.z > 0.15 || uHigh >= 1.0) return mix(up, orbit, uHigh);
    float down = max(w.z, 1.0) / max(-r.z, 0.004), blur = rough * rough * down * 1.2 + down * 0.02;
    vec2 p = on_map(w.xy + r.xy * down);
    vec3 a = max(abs(p.x), abs(p.y)) < 1480.0 ? textureLod(uMid, vec2(0.5 + p.x / 3000.0, 0.5 - p.y / 3000.0), log2(1.0 + blur / 0.73)).rgb
                                             : textureLod(uFar, vec2(0.5 + p.x / 30000.0, 0.5 - p.y / 30000.0), log2(1.0 + blur / 7.3)).rgb;
    a = mix(a, vec3(dot(a, vec3(0.3, 0.6, 0.1))), 0.6);  // blurred together, the ground is greyer than its patches
    vec3 g = mix(pow(a, vec3(1.35)) * 1.05, env(normalize(vec3(r.xy, 0.03)), 5.0), 1.0 - exp(-down / 14000.0));
    return mix(mix(g, up, smoothstep(-0.02 - 0.12 * rough, 0.02 + 0.12 * rough, r.z)), orbit, uHigh);
}
float band(float z, float lo, float hi) { return hi - lo < 0.1 ? 0.0 : smoothstep(lo - 0.7, lo + 0.5, z) * smoothstep(hi + 0.5, hi - 0.7, z); }
// Damp Gulf air freezes onto the tank walls: white, matt, patchy, thinnest near the surface of the liquid.
float frost(vec4 tanks, float ang, float z) {
    float cold = max(band(z, tanks.x, tanks.y), 0.8 * band(z, tanks.z, tanks.w));
    float patchy = fbm(vec2(ang * 7.0, z * 0.22)) + 0.35 * (fbm(vec2(ang * 30.0, z * 1.3)) - 0.5);
    return cold * smoothstep(0.34, 0.95, patchy);
}
// Nearest centre of a honeycomb with cells `size` across, and the distance to the cell's edge.
vec3 honeycomb(vec2 p, float size) {
    vec2 s = vec2(1.0, 1.7320508) * size;
    vec2 a = mod(p, s) - 0.5 * s, b = mod(p - 0.5 * s, s) - 0.5 * s;
    vec2 g = dot(a, a) < dot(b, b) ? a : b, q = abs(g);
    return vec3(p - g, 0.5 * size - max(q.x, dot(q, vec2(0.5, 0.8660254))));
}
void main() {
    vec3 v = normalize(-vRel), n = normalize(vNrm), w = vRel + uCam, base = vCol;
    bool inner = dot(n, v) < 0.0;  // the inside of a thin wall
    if (inner) n = -n;
    if ((uSteel == 6 || uSteel == 10) && uDoor > 0.0 && vLocal.x < -3.0 && length(vLocal.xy) > 4.2 &&
        abs(vLocal.y) < 4.5 * sin(0.80) && vLocal.z > 35.62 - 0.84 * min(uDoor * 1.2, 1.0) && vLocal.z < 35.62) discard;
    float metal = vMat.x, rough = vMat.y, px = length(fwidth(vRel));
    vec3 grain = vec3(0);  // direction the sheet was rolled in, if it shows
    vec3 q = uSteel > 1 ? vLocal : w;
    // Heat shield: black hexagonal tiles over the side that meets the air on the way back.
    bool tiled = false;
    vec3 cell = vec3(0);
    if (uSteel == 6) {
        float ang = atan(vLocal.y, vLocal.x);
        cell = honeycomb(vec2(ang * 4.5, vLocal.z), 0.30);
        // As on the ship caught on Flight 15: half of the hull, reaching round behind the
        // forward flaps, and the whole tip of the nose.
        float lee = -0.04 - 0.42 * smoothstep(37.0, 40.5, cell.y);
        tiled = (cos(px > 0.25 ? ang : cell.x / 4.5) > lee || cell.y > 47.6) && vLocal.z > 0.4;
    } else if (uSteel == 7 || uSteel == 8) {
        cell = honeycomb(vLocal.xz, 0.30);
        tiled = (uSteel == 7 ? -vLocal.y : vLocal.y) > 0.02;
    }
    if (tiled) {
        float fine = 1.0 - smoothstep(0.02, 0.14, px), each = hash(cell.xy * 17.31 + 5.0);
        base = vec3(0.030, 0.030, 0.033) * (0.70 + 0.7 * mix(0.5, each, 1.0 - smoothstep(0.1, 0.5, px)));
        base *= 0.85 + 0.35 * fbm(vec2(cell.x * 0.35, cell.y * 0.12));
        base = mix(base, vec3(0.16), step(0.9975, each) * (1.0 - smoothstep(0.1, 0.5, px)));  // a few replaced ones, still pale
        base = mix(base, vec3(0.004), fine * smoothstep(0.014, 0.004, cell.z));
        metal = 0.0;
        rough = 0.40 + 0.20 * each;  // glazed: they catch the sun
        n = normalize(n + fine * 0.035 * (vec3(hash(cell.xy), hash(cell.xy + 3.0), hash(cell.xy + 7.0)) - 0.5));
    } else if ((uSteel == 4 && abs(length(vLocal.xy) - 4.5) < 0.06 && vLocal.z > 1.5 && vLocal.z < 68.99) || uSteel == 6) {
        // Stainless rings: each a slightly different sheet, rippled by the welding,
        // sooty and heat-stained toward the engines.
        float ang = atan(vLocal.y, vLocal.x), z = vLocal.z, ring = floor(z / 1.83);
        float fine = 1.0 - smoothstep(0.05, 0.6, px);
        vec3 t = normalize(cross(vec3(0, 0, 1), n) + vec3(1e-4, 0, 0));
        float bend = noise(vec2(ang * 7.0 + ring * 13.7, z * 1.1)) - 0.5, kink = noise(vec2(ang * 40.0, ring * 7.0)) - 0.5;
        float lip = fract(z / 1.83);
        lip = smoothstep(0.12, 0.0, lip) - smoothstep(0.88, 1.0, lip);
        n = normalize(n + t * (0.05 * bend + 0.018 * kink * fine) + vec3(0, 0, 1) * (0.05 * (noise(vec2(z * 1.3 + 31.0, ang * 5.0)) - 0.5) + 0.05 * lip * fine));
        base *= 0.90 + 0.14 * hash(vec2(ring, 3.0));
        rough += 0.10 * (hash(vec2(ring, 9.0)) - 0.5) + 0.10 * (fbm(vec2(ang * 5.0, z * 0.35)) - 0.5);
        float seam = abs(fract(ang / 6.2831853 + hash(vec2(ring, 5.0))) - 0.5) * 28.3;
        base *= 1.0 - 0.35 * fine * smoothstep(0.05, 0.01, seam);
        float dirt = smoothstep(26.0, 1.0, z + 22.0 * (fbm(vec2(ang * 16.0, z * 0.09)) - 0.5)) * (uSteel == 6 ? 0.0 : uWorn);
        base = mix(base, base * vec3(0.80, 0.62, 0.44), smoothstep(0.0, 0.7, dirt) * 0.45);
        base = mix(base, vec3(0.055, 0.050, 0.046), dirt * dirt * 0.80);
        base *= 1.0 - 0.22 * smoothstep(0.45, 0.75, fbm(vec2(ang * 9.0, z * 0.05 + 4.0)));
        metal = mix(metal, 0.25, dirt * dirt * 0.8);
        rough = clamp(mix(rough, 0.75, dirt * 0.8), 0.12, 1.0);
        grain = normalize(cross(vNrm, cross(t, vNrm)));
        if (uSteel == 6 && uTint > 0.0) {  // the colours that the heat of re-entry leaves on steel
            float film = fbm(vec2(ang * 1.3, z * 0.05) + 9.0) + 0.25 * fbm(vec2(ang * 6.0, z * 0.5) + 3.0);
            vec3 gold = vec3(1.04, 0.90, 0.66), blue = vec3(0.62, 0.78, 1.00), rose = vec3(0.94, 0.76, 0.86);
            vec3 hue = mix(mix(vec3(0.95), gold, smoothstep(0.35, 0.50, film)), mix(rose, blue, smoothstep(0.62, 0.74, film)), smoothstep(0.52, 0.64, film));
            base *= mix(vec3(1.0), hue * 0.92, 0.75 * uTint);
        }
        float ice = frost(uSteel == 6 ? uFrostShip : uFrostBooster, ang, z);
        base = mix(base, vec3(0.80, 0.83, 0.86), 0.40 * ice);  // a dusting: the steel still shines through
        metal *= 1.0 - 0.35 * ice;
        rough = mix(rough, 0.55, ice);
    } else if (uSteel >= 4) {  // the booster's other metal: bare, scuffed and streaked, but never rusty
        vec3 f = abs(n);
        vec2 m = f.z > 0.7 ? q.xy : f.x > f.y ? q.yz : q.xz;
        float scuff = fbm(m * vec2(2.3, 0.8) + 11.0), fine = 1.0 - smoothstep(0.01, 0.12, px);
        float brushed = noise(m * vec2(3.0, 60.0)) - 0.5, stain = smoothstep(0.42, 0.70, fbm(m * vec2(1.1, 2.6) + 5.0));
        base *= (0.66 + 0.55 * scuff) * (1.0 + 0.22 * brushed * fine);
        base = mix(base, base * vec3(0.72, 0.58, 0.46), 0.55 * stain);  // straw and bronze, from the heat of the fall
        rough = clamp(rough + 0.35 * (scuff - 0.5) + 0.12 * stain, 0.14, 1.0);
        if (uSteel == 5 && f.y > 0.7) {  // weld beads where the walls meet the frame
            float bead = abs(fract((q.x - 5.4) / 0.5 + 0.5) - 0.5) * 0.5;
            base *= 1.0 - 0.45 * fine * smoothstep(0.035, 0.010, bead);
        }
        // Thin plate is never quite flat, so what it mirrors bends and slides.
        if (f.z < 0.98 || uSteel == 5) n = normalize(n + 0.16 * (vec3(noise(m * 1.1), noise(m * 1.1 + 9.0), noise(m * 1.1 + 21.0)) - 0.5));
    } else if (metal > 0.2 || uSteel > 0) {  // weathered paint and steel
        vec3 f = abs(n);
        vec2 m = f.z > 0.7 ? q.xy : f.x > f.y ? q.yz : q.xz;
        float grime = fbm(m * vec2(0.9, 0.25)), rust = smoothstep(0.62, 0.80, fbm(m * vec2(1.7, 0.6) + 40.0));
        base *= 0.72 + 0.5 * grime;
        base = mix(base, vec3(0.16, 0.085, 0.045), 0.35 * rust);
        rough = clamp(rough + 0.25 * (grime - 0.4), 0.2, 1.0);
    } else {
        base *= 0.86 + 0.22 * fbm(q.xy * 0.4 + q.z * vec2(0.31, 0.17));
    }

    vec2 heat = vec2(0);
    if (uSteel == 1 && max(abs(w.x), abs(w.y)) < 9.0 && w.z > 1.0)
        heat = texture(uTowerHeat, vec2(atan(w.y, w.x) / 6.2831853, w.z / uSize.x)).rg;
    else if (uSteel == 2 || uSteel == 3)
        heat = texture(uArmHeat, vec2(vLocal.x / uSize.y, (float(uSteel - 2) * 2.0 + 0.5 + clamp(-vLocal.z / uSize.z, 0.0, 1.0)) / 4.0)).rg;
    // Paint browns, then burns to black soot, in patches.
    float patchy = 0.75 + 0.5 * fbm(vec2(q.x + q.y, q.z) * 0.9);
    float brown = smoothstep(45.0, 150.0, heat.g * patchy), soot = smoothstep(140.0, 380.0, heat.g * patchy);
    base = mix(mix(base, base * vec3(0.62, 0.42, 0.28), brown), vec3(0.012, 0.011, 0.010), soot);
    metal *= 1.0 - soot;
    rough = mix(rough, 0.95, max(0.5 * brown, soot));
    vec3 c = shade(base, metal, rough, n, v, shadow(vRel, normalize(vNrm)), mirrored(reflect(-v, n), w, rough)) + firelight(max(base, vec3(0.2) * (1.0 - 0.8 * soot)), n, vRel);
    if (grain != vec3(0)) {
        // Rolled round the body, the sheet smears the sun's reflection up and down it:
        // the bright streak that bare rockets have from any height.
        vec3 h = normalize(v + uSun), across = cross(n, grain);
        float at = 0.10 + 0.5 * rough * rough, ab = 0.55, x = dot(h, grain) / at, y = dot(h, across) / ab, z = dot(h, n), k = x * x + y * y + z * z;
        c += base * metal * SUN * max(dot(n, uSun), 0.0) * shadow(vRel, normalize(vNrm)) * 0.16 / (3.14159 * at * ab * k * k * max(dot(n, v), 0.45));
    }
    if ((uSteel == 4 && vLocal.z < 1.25 && vLocal.z > -0.1) || (uSteel == 9 && vLocal.z > -0.1 && vLocal.z < 3.3 && vLocal.z < (uSteel == 9 ? 3.3 : 1.25))) {
        // Burning engines: white-hot inside the bell, dull red where it shows through the wall.
        vec2 at = engine_at(vLocal.xy);
        float r = length(vLocal.xy), open = r < 4.3 ? 1.0 : 0.0, on = smoothstep(0.02, 0.5, at.x) * (0.5 + 0.5 * at.x) * open;
        bool bell = abs(vNrm.z) < 0.9;
        if (bell) c += inner ? vec3(16.0, 9.5, 5.2) * on : vec3(0.85, 0.22, 0.05) * on;
        else c += vec3(22.0, 15.0, 9.5) * on * smoothstep(0.62, 0.30, at.y) + vec3(1.6, 0.55, 0.18) * on;
    }
    if (uEntry.w > 0.0 && uSteel >= 6 && uSteel <= 9) {  // tiles facing the hot air
        float front = max(dot(normalize(vNrm), uEntry.xyz), 0.0);
        c += vec3(2.4, 0.46, 0.06) * uEntry.w * uEntry.w * front * front * front * (0.35 + 1.3 * fbm(q.yz * vec2(0.9, 0.35))) * (0.55 + 0.45 * smoothstep(0.0, 14.0, q.z));
    }
    if (uSteel == 10) c += vCol * vec3(1.0, 0.95, 0.86) * 0.9 * (0.6 + 0.4 * n.z);  // the lamps in the cargo bay
    oCol = finish(haze(c + hot(heat.r), vRel), vRel);
})";

// Aerial photos of the real site at three scales, sharpened close up with
// photographed gravel, grass and concrete. Open water is computed, so it moves.
static const char* kGroundFS = GLSL_COMMON R"(
in vec3 vRel, vNrm, vCol; in vec2 vMat; out vec4 oCol;
uniform vec2 uStain[4];     // sooty places on the map: mounts and where things are caught
uniform float uPad2;        // 1 = Pad 2 is in use, where the photos still show the old test site
uniform vec4 uScorch[2];    // burnt ground: middle, radius, how black
uniform sampler2D uNear, uMid, uFar, uGravel, uGrass, uConcrete;
float boxd(vec2 p, vec2 lo, vec2 hi) { vec2 d = abs(p - 0.5 * (lo + hi)) - 0.5 * (hi - lo); return length(max(d, 0.0)) + min(max(d.x, d.y), 0.0); }
// Where the surf starts (y, x), traced off the photos.
float coast(float y) {
    const vec2 C[16] = vec2[16](vec2(-15000,1460), vec2(-6740,932), vec2(-4410,808), vec2(-2857,652), vec2(-1496,554), vec2(-825,508),
        vec2(-359,464), vec2(106,430), vec2(572,391), vec2(1038,345), vec2(1504,314), vec2(4131,295), vec2(7547,217), vec2(8324,31), vec2(11119,-637), vec2(15000,-1258));
    if (y <= C[0].x) return C[0].y + 0.37 * (y - C[0].x);  // on from the photos, the coast falls back both ways
    for (int i = 1; i < 16; ++i) if (y < C[i].x) return mix(C[i-1].y, C[i].y, (y - C[i-1].x) / (C[i].x - C[i-1].x));
    return C[15].y - 0.21 * (y - C[15].x);
}
// Past the photos: satellite pictures at three scales, 300 km and 2200 km across and the whole Earth.
// `up` is the direction from the Earth's centre, in the launch site's axes.
uniform sampler2D uSite, uGulf, uGlobe, uClouds;
uniform mat3 uPlace;   // from the axes things are drawn in to the launch site's
uniform float uHome;   // 1 = those are the same
const vec2 HOME = vec2(-97.1545, 25.9962);
vec2 lon_lat(vec3 up) {
    float c = cos(radians(HOME.y)), s = sin(radians(HOME.y));
    return vec2(HOME.x + degrees(atan(up.x, up.z * c - up.y * s)), degrees(asin(clamp(up.y * c + up.z * s, -1.0, 1.0))));
}
vec3 seen_from_space(vec2 ll) {
    vec2 d = ll - HOME;
    vec3 c = texture(uGlobe, vec2(ll.x / 360.0 + 0.5, 0.5 - ll.y / 180.0)).rgb;
    float g = smoothstep(9.9, 8.0, max(abs(d.x), abs(d.y))), s = smoothstep(1.48, 1.15, max(abs(d.x), abs(d.y) * 1.11));
    if (g > 0.0) c = mix(c, texture(uGulf, vec2(0.5 + d.x / 20.0, 0.5 - d.y / 20.0)).rgb, g);
    if (s > 0.0) c = mix(c, texture(uSite, vec2(0.5 + d.x / 3.0, 0.5 - d.y / 2.7)).rgb, s);
    return c;
}
vec3 photo(sampler2D t, vec2 p, float size) { return texture(t, vec2(0.5 + p.x / size, 0.5 - p.y / size)).rgb; }
// A close-up tile as a factor around 1, at two scales so the repeats do not show.
vec3 detail(sampler2D t, vec2 p, float size) {
    vec3 mean = max(textureLod(t, vec2(0.5), 11.0).rgb, 0.01);
    vec3 a = texture(t, p / size).rgb / mean, b = texture(t, mat2(0.8, 0.6, -0.6, 0.8) * p / (size * 4.7)).rgb / mean;
    return mix(vec3(dot(a * b, vec3(0.333))), a * b, 0.35);
}
void main() {
    vec2 here = vRel.xy + uCam.xy, p = uHome > 0.5 ? on_map(here) : here;
    vec3 v = normalize(-vRel);
    float px = max(length(fwidth(p)), 1e-4);           // metres per pixel
    float round_ = length(p) / R;                      // angle from the point under the origin
    vec3 up = vec3(p * (round_ > 1e-7 ? sin(round_) / (round_ * R) : 1.0 / R), cos(round_));
    if (uHome < 0.5) {  // over another part of the world: find the place as the launch site would
        up = uPlace * up;
        float s = length(up.xy);
        p = up.xy * (R * atan(s, up.z) / max(s, 1e-9));
    }
    vec2 ll = lon_lat(up);
    vec3 tn = photo(uNear, p, 600.0), tm = photo(uMid, p, 3000.0), tf = photo(uFar, p, 30000.0);
    vec3 dg = detail(uGravel, p, 3.0), dv = detail(uGrass, p, 2.6), dc = detail(uConcrete, p, 4.0);
    float far = max(abs(p.x), abs(p.y));
    vec3 a = mix(tn, mix(tm, tf, smoothstep(1300.0, 1490.0, far)), smoothstep(250.0, 298.0, far));
    float past = smoothstep(11800.0, 14600.0, far + 2600.0 * (fbm(p / 2600.0) - 0.5));
    vec3 space = past > 0.0 ? seen_from_space(ll) : vec3(0);
    a = mix(a, space, past);
    float plants = smoothstep(0.34, 0.16, dot(a, vec3(0.3, 0.6, 0.1)));
    // The photos are washed out by the air under the plane.
    vec3 c = pow(max(a - 0.015, 0.0), vec3(1.35)) * 0.66;
    c = max(mix(vec3(dot(c, vec3(0.3, 0.6, 0.1))), c, 1.15), 0.0);
    c = mix(c, space * 0.92, past);
    float close = 1.0 - smoothstep(0.04, 0.45, px);
    c *= mix(vec3(1), clamp(mix(dg, dv, plants), 0.25, 2.2), close * 0.85);
    c *= 0.88 + 0.24 * mix(0.5, fbm(p / 1.7), 1.0 - smoothstep(0.3, 3.0, px));
    if (past > 0.0) c *= 1.0 + 0.5 * past * (fbm(p / 140.0) - 0.5) * (1.0 - smoothstep(20.0, 120.0, px));  // below what the satellite sees

    float beach = p.x - coast(p.y) - 14.0 * (noise(vec2(p.y / 60.0, 1.0)) - 0.5);  // > 0 is the sea
    float sea = smoothstep(25.0, 170.0, beach);
    if (past > 0.0) sea = mix(sea, smoothstep(0.018, 0.045, space.b - space.r), past);
    vec3 n = vec3(0, 0, 1);

    // Concrete laid over the spots where the photos show tall things from above.
    float ragged = 10.0 * (fbm(p / 14.0) - 0.5) + 3.0 * (noise(p / 2.0) - 0.5);
    float lay = min(boxd(p, vec2(-20, -50), vec2(168, 42)) - 4.0,
                min(boxd(p, vec2(46, 80), vec2(134, 120)), boxd(p, vec2(-138, 74), vec2(-48, 100))));
    if (uPad2 > 0.5) lay = min(lay, boxd(here, vec2(-34, -66), vec2(66, 44)) - 4.0);
    float pad = 1.0 - smoothstep(-1.5, 1.5, lay + ragged);
    if (pad > 0.0) {
        float mid = fbm(p / 31.0), small = fbm(p / 5.0 + 7.0);
        vec3 conc = vec3(0.37, 0.36, 0.34) * (0.70 + 0.35 * mid + 0.25 * small) * mix(vec3(1), clamp(dc, 0.3, 1.8), close);
        conc *= 0.94 + 0.12 * hash(floor(p / 7.5));
        vec2 j = abs(fract(p / 7.5) - 0.5) * 7.5;
        conc *= 1.0 - 0.5 * smoothstep(3.69, 3.73, max(j.x, j.y)) * (1.0 - smoothstep(0.03, 0.4, px));
        conc = mix(conc, conc * vec3(0.55, 0.50, 0.46), smoothstep(0.52, 0.72, fbm(p / 9.0 + 3.0)) * 0.7);  // oil and damp
        float edge = smoothstep(-16.0, -2.0, lay + ragged);  // sand blown over the rim
        conc = mix(conc, vec3(0.43, 0.38, 0.30) * mix(vec3(1), dg, close), edge * smoothstep(0.35, 0.6, small + 0.3 * edge));
        for (int i = 0; i < 4; ++i) {
            float s = length(p - uStain[i]) + 14.0 * (mid - 0.5);
            conc *= (i & 1) == 0 ? 1.0 - 0.60 * (1.0 - smoothstep(8.0, 34.0, s)) : 1.0 - 0.50 * (1.0 - smoothstep(4.0, 30.0, s));
        }
        c = mix(c, conc, pad);
    }
    vec3 land = shade(c, 0.0, 0.95, n, v, shadow(vRel, n), env(vec3(0, 0, 1), 8.0)) + firelight(c, n, vRel);

    if (sea > 0.0) {
        vec2 g = vec2(0), q = p / 46.0;
        mat2 rot = mat2(0.8, 0.6, -0.6, 0.8);
        float lam = 46.0, lost = 0.0;
        for (int i = 0; i < 7; ++i) {
            float f = 1.0 - smoothstep(lam * 0.12, lam * 0.5, px), amp = 0.085;
            vec2 m = q * vec2(1.0, 0.55) + vec2(uTime * 0.17 * sqrt(46.0 / lam), uTime * 0.04);
            g += f * amp * (vec2(noise(m + vec2(0.2, 0)) - noise(m - vec2(0.2, 0)), noise(m + vec2(0, 0.2)) - noise(m - vec2(0, 0.2))) / 0.4);
            lost += (1.0 - f) * amp * amp * 0.3;  // waves too small to see still roughen the surface
            q = rot * q * 1.9; lam /= 1.9;
        }
        vec3 wn = normalize(vec3(-g, 1));
        float rough2 = 0.0009 + lost, nv = clamp(dot(wn, v), 0.0, 1.0);
        float fres = 0.02 + 0.98 * pow(1.0 - nv, 5.0) / (1.0 + 18.0 * sqrt(rough2));
        vec3 r = reflect(-v, wn);
        r.z = abs(r.z) + 0.02;
        vec3 deep = mix(vec3(0.085, 0.150, 0.135), vec3(0.022, 0.070, 0.085), smoothstep(100.0, 2600.0, beach));
        deep = mix(deep, space * 0.85, past);
        deep *= mix(0.85 + 0.3 * fbm(p / vec2(900.0, 420.0)), 1.0, smoothstep(200.0, 2000.0, px));
        vec3 water = deep * 1.5 + sky(normalize(r), uCam.z, 3.0 + 20.0 * sqrt(lost)) * fres;
        float c2 = dot(wn, normalize(v + uSun));
        c2 *= c2;
        water += SUN * 0.01 * exp((c2 - 1.0) / (c2 * rough2 * 2.0)) / (12.57 * rough2 * c2 * c2);
        land = mix(land, water, sea);
    }
    for (int i = 0; i < 2; ++i) if (uScorch[i].w > 0.0) {
        float r = length(here - uScorch[i].xy) / uScorch[i].z, streak = fbm(vec2(atan(here.y - uScorch[i].y, here.x - uScorch[i].x) * 5.0, r * 1.5)) - 0.5;
        land = mix(land, vec3(0.012, 0.011, 0.010), uScorch[i].w * smoothstep(1.0, 0.25, r + 0.7 * streak + 0.3 * (fbm(p / 9.0) - 0.5)));
    }
    // Breakers rolling in over the surf in the photo.
    if (beach > -25.0 && beach < 230.0 && px < 4.0) {
        float wob = 16.0 * fbm(p / 60.0) + 3.0 * noise(p / 7.0), w = fract((beach + wob) / 42.0 + uTime * 0.055);
        float foam = smoothstep(0.80, 0.96, w) * smoothstep(1.0, 0.985, w) * smoothstep(-25.0, 5.0, beach) * smoothstep(230.0, 90.0, beach);
        foam *= smoothstep(0.35, 0.62, fbm(p / vec2(9.0, 16.0) + uTime * 0.05));
        land = mix(land, vec3(1.25), foam * 0.45);
    }
    // Clouds over the rest of the world, as photographed on 13 October 2025, the day of
    // Flight 11. Low down the sky photo has its own.
    float over = smoothstep(16000.0, 45000.0, uCam.z) * smoothstep(0.02, 0.10, v.z + 0.04);
    if (over > 0.0) {
        float full = texture(uClouds, vec2(ll.x / 360.0 + 0.5, 0.5 - ll.y / 180.0)).r;
        float broken = mix(0.5, fbm(p / 5200.0), 1.0 - smoothstep(900.0, 5000.0, px)), puffs = mix(0.5, fbm(p / 900.0 + 9.0), 1.0 - smoothstep(150.0, 800.0, px));
        float thick = smoothstep(0.30, 0.95, full * 0.95 + 0.75 * (broken - 0.5) + 0.35 * (puffs - 0.5)) * smoothstep(0.02, 0.18, full);
        thick *= over * 0.94 * (1.0 - 0.75 * smoothstep(90000.0, 25000.0, length(p)));
        land = mix(land, vec3(0.86, 0.89, 0.94) * (SUN * 0.26 * max(uSun.z, 0.0) + 0.16) * (0.72 + 0.45 * full + 0.25 * (puffs - 0.5)), thick);
    }
    oCol = finish(haze(land, vRel), vRel);
})";

static const char* kFullVS = GLSL_VERSION R"(
out vec2 vUV;
void main() { vUV = vec2(gl_VertexID == 1 ? 2 : 0, gl_VertexID == 2 ? 2 : 0); gl_Position = vec4(vUV * 2 - 1, 0, 1); })";

static const char* kSkyFS = GLSL_COMMON R"(
in vec2 vUV; out vec4 oCol;
uniform vec3 uFwd, uRight, uUp; uniform vec2 uTan;
void main() {
    vec2 s = (vUV * 2.0 - 1.0) * uTan;
    vec3 d = normalize(uFwd + uRight * s.x + uUp * s.y);
    float alt = max(uCam.z, 0.0), lod = log2(max(length(fwidth(d)) * 4096.0 / 6.283, 1.0));
    vec3 c = sky(d, alt, lod);
    if (d.z > 0.0 && alt > 20000.0) {  // stars, above most of the air
        vec2 g = vec2(atan(d.y, d.x) * 180.0, d.z * 180.0);
        float st = step(0.9975, hash(floor(g))) * (1.0 - smoothstep(0.1, 0.4, length(fract(g) - 0.5)));
        c += st * 0.6 * smoothstep(20000.0, 60000.0, alt);
    }
    c = mix(sky(normalize(vec3(d.xy, 0.03)), alt, 5.0), c, smoothstep(-0.01, 0.07, d.z + sqrt(2.0 * alt / R)));  // into the haze
    oCol = finish(c, d);
})";

// How much nearby geometry hides the sky from each point: darkens creases and
// the ground under things. Depth is reversed, so distance = 0.3 / depth.
static const char* kAoFS = GLSL_VERSION R"(
in vec2 vUV; out float oAo; uniform sampler2D uDepth; uniform vec2 uTan;
vec3 at(vec2 uv) { float z = 0.3 / max(texture(uDepth, uv).r, 1e-9); return vec3((uv * 2.0 - 1.0) * uTan, -1.0) * z; }
void main() {
    vec2 px = 1.0 / vec2(textureSize(uDepth, 0));
    vec3 p = at(vUV);
    float dist = -p.z;
    if (dist > 1200.0) { oAo = 1.0; return; }
    vec3 l = p - at(vUV - vec2(px.x, 0)), r = at(vUV + vec2(px.x, 0)) - p, d = p - at(vUV - vec2(0, px.y)), u = at(vUV + vec2(0, px.y)) - p;
    vec3 n = normalize(cross(abs(l.z) < abs(r.z) ? l : r, abs(d.z) < abs(u.z) ? d : u));
    float turn = 6.2831853 * fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715)))), occ = 0.0;
    const float reach = 3.5; const int N = 20;
    vec2 size = min(reach / dist / uTan * 0.5, vec2(0.12));
    for (int i = 0; i < N; ++i) {
        float k = (float(i) + 0.5) / float(N), a = turn + float(i) * 2.39996;
        vec3 s = at(vUV + vec2(cos(a), sin(a)) * k * size) - p;
        float len = length(s);
        occ += max(dot(s / max(len, 1e-4), n) - 0.08, 0.0) * smoothstep(reach * 1.6, reach * 0.3, len);
    }
    oAo = clamp(1.0 - 1.9 * occ / float(N) * smoothstep(1200.0, 300.0, dist), 0.0, 1.0);
})";
static const char* kAoApplyFS = GLSL_VERSION R"(
in vec2 vUV; out vec4 oCol; uniform sampler2D uAo, uDepth;
void main() {  // average a 4 x 4 block, which cancels the sampling pattern, without crossing edges
    vec2 px = 1.0 / vec2(textureSize(uAo, 0));
    float d0 = texture(uDepth, vUV).r, s = 0.0, w = 0.0;
    for (int x = -2; x < 2; ++x) for (int y = -2; y < 2; ++y) {
        vec2 uv = vUV + (vec2(x, y) + 0.5) * px;
        float k = exp(-abs(texture(uDepth, uv).r / max(d0, 1e-9) - 1.0) * 60.0);
        s += texture(uAo, uv).r * k; w += k;
    }
    oCol = vec4(vec3(w > 0.01 ? s / w : 1.0), 1);
})";

// The flame (uPart 0) and the steam it raises (uPart 1), marched through for every
// pixel and stopped at the scene's depth.
#define GLSL_NOISE R"(
float hash(vec3 p) { p = fract(p * 0.1031); p += dot(p, p.zyx + 31.32); return fract((p.x + p.y) * p.z); }
float noise(vec3 p) {
    vec3 i = floor(p), f = fract(p); f = f * f * (3.0 - 2.0 * f);
    vec2 e = vec2(0, 1);
    return mix(mix(mix(hash(i), hash(i + e.yxx), f.x), mix(hash(i + e.xyx), hash(i + e.yyx), f.x), f.y),
               mix(mix(hash(i + e.xxy), hash(i + e.yxy), f.x), mix(hash(i + e.xyy), hash(i + e.yyy), f.x), f.y), f.z);
}
float fbm(vec3 p) { return 0.55 * noise(p) + 0.28 * noise(p * 2.1 + 5.0) + 0.17 * noise(p * 4.3 + 9.0); }
)"
static const char* kPlumeFS = GLSL_VERSION GLSL_SKY GLSL_NOISE R"(
in vec2 vUV; out vec4 oCol;
uniform vec3 uFwd, uRight, uUp, uSun; uniform vec2 uTan; uniform sampler2D uDepth;
uniform vec3 uFrom, uDir;                              // the nozzles, relative to the camera
uniform vec3 uCloud, uCloudSize; uniform vec2 uDrift;  // middle relative to the camera; radius, height, thickness
uniform vec3 uJets[33], uAcross, uAside; uniform int uJetCount;  // engines: place on the tail along those two, strength
uniform float uTime, uDiam, uWidth, uPower, uDown, uThin; uniform int uPart;  // uThin: 0 at sea level, 1 where there is no air

// Thickness of the steam at p, measured from the middle of the cloud on the ground.
float steam(vec3 p, bool fine) {
    float r = length(p.xy) / uCloudSize.x, h = p.z / uCloudSize.y;
    if (r > 1.25 || h < 0.0 || h > 1.5) return 0.0;
    float ring = (r - 0.62) / 0.60, top = (0.14 + 0.52 * smoothstep(0.02, 0.5, r)) * sqrt(max(1.0 - max(ring, 0.0) * max(ring, 0.0), 0.0));
    vec3 q = p / (6.0 + 0.13 * uCloudSize.x) - vec3(uDrift * uTime * 0.02, uTime * 0.16);  // billows grow with the cloud
    q += 0.55 * vec3(noise(q * 0.7 + 3.0), noise(q * 0.7 + 17.0), noise(q * 0.7 + 29.0));
    float n = 0.58 * noise(q) + 0.27 * noise(q * 2.3 + 7.0);
    n += fine ? 0.11 * noise(q * 5.1 + 2.0) + 0.06 * noise(q * 11.0) : 0.085;
    // Thick low down and in the middle of each billow, worn into lumps at the edges.
    float up = h / max(top, 0.02);
    return clamp(0.62 + 5.2 * (n - 0.5) - 0.95 * up * up - 0.55 * smoothstep(0.7, 1.22, r), 0.0, 0.45) * 2.2;
}
void main() {
    vec2 sc = (vUV * 2.0 - 1.0) * uTan;
    vec3 ray = normalize(uFwd + uRight * sc.x + uUp * sc.y);
    float wall = 0.3 / max(texture(uDepth, vUV).r, 1e-9) / dot(ray, uFwd);
    // Both shapes are solids of revolution: clip the ray to a cylinder, then march.
    vec3 axis = uPart == 0 ? uDir : vec3(0, 0, 1), base = uPart == 0 ? uFrom : uCloud;
    float L = uPart == 0 ? min(40.0 * uDiam, uDown) : 1.5 * uCloudSize.y;
    float wide = uPart == 0 ? uWidth * 1.4 + (0.15 + 0.55 * uThin) * L : 1.25 * uCloudSize.x;
    vec3 o = -base, d = ray - axis * dot(ray, axis), m = o - axis * dot(o, axis);
    float A = max(dot(d, d), 1e-6), B = dot(m, d), C = dot(m, m) - wide * wide, D = B * B - A * C;
    if (D <= 0.0) discard;
    D = sqrt(D);
    float t0 = (-B - D) / A, t1 = (-B + D) / A, dz = dot(ray, axis), z0 = dot(o, axis);
    if (abs(dz) < 1e-5) dz = 1e-5;
    float a = -z0 / dz, b = (L - z0) / dz;
    t0 = max(t0, min(a, b)); t1 = min(t1, max(a, b));
    t0 = max(t0, 0.1); t1 = min(t1, wall);
    if (t1 <= t0) discard;
    int N = uPart == 0 ? 56 : 96;
    float dt = (t1 - t0) / float(N), t = t0 + dt * fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    vec3 light = vec3(0); float through = 1.0;
    vec3 above = env(vec3(0, 0, 1), 8.0) * 1.1, below = vec3(0.50, 0.46, 0.40);
    float phase = 0.75 + 0.9 * pow(max(dot(ray, uSun), 0.0), 6.0);
    for (int i = 0; i < N; ++i, t += dt) {
        vec3 p = ray * t - base;
        if (uPart == 0) {
            // Methane burns clear and violet near the nozzles, white-hot in the core,
            // orange where it mixes with air.
            float x = dot(p, axis);
            vec3 q = p - axis * x;
            float s = x / (uDiam * 22.0), w = uWidth * (1.0 - 0.22 * smoothstep(0.0, 0.2, s) * (1.0 - uThin)) + (0.085 + 0.42 * uThin) * x;
            vec3 flow = q * 0.9 / uWidth + axis * (x * 0.30 / uWidth) - axis * uTime * 24.0;
            float n = fbm(flow), lick = fbm(flow * 2.3 + 11.0);
            float edge = length(q) / w * (1.0 + 0.55 * (n - 0.5) * smoothstep(0.0, 0.5, s));
            float body = exp(-edge * edge * edge * 1.9) * smoothstep(1.85, 0.10, s + 0.7 * (n - 0.5));
            float core = exp(-edge * edge * 5.0) * exp(-s * 1.5);
            float shock = 0.7 + 0.55 * pow(0.5 + 0.5 * cos(x / uDiam * 3.0), 3.0) * exp(-s * 2.2);
            vec3 c = mix(vec3(2.0, 1.15, 2.4), vec3(6.2, 2.35, 0.62), smoothstep(0.02, 0.35, s + 0.3 * (n - 0.5)));
            c = mix(c, vec3(4.0, 1.05, 0.20), smoothstep(0.7, 1.6, s + 0.5 * (lick - 0.5)));
            c = mix(c, vec3(13.0, 9.6, 7.0), core);
            float e = body * shock * (0.35 + 1.2 * n * (0.5 + lick)) * uPower / uWidth;
            // With no air to hold it together or to burn in, the jet balloons and pales.
            c = mix(c, vec3(1.5, 1.35, 1.6) + vec3(9.0, 6.5, 5.0) * core, uThin);
            e *= mix(1.0, 0.16 / (1.0 + 2.0 * s), uThin);
            if (x < 16.0) {  // close to the nozzles every engine has a jet of its own
                vec2 at = vec2(dot(p, uAcross), dot(p, uAside));
                float jet = 0.0, wide2 = 0.42 + 0.05 * x + 0.35 * uThin * x;
                for (int k = 0; k < uJetCount; ++k) { vec2 q = at - uJets[k].xy; jet += uJets[k].z * exp(-dot(q, q) / (wide2 * wide2)); }
                float near = exp(-x * x / 40.0), own = min(jet, 1.3);
                e = mix(e, (0.10 * body + 0.95 * own) * (0.55 + 0.45 * cos(x * 2.6) * exp(-x * 0.16)) * uPower * 0.55, near);
                c = mix(c, mix(vec3(2.4, 1.5, 2.6), vec3(14.0, 10.5, 7.6), smoothstep(0.25, 0.95, own)), near);
            }
            light += through * c * e * dt;
            through *= exp(-e * dt * 0.42);
        } else {
            float rho = steam(p, true) * uCloudSize.z * 0.085;
            if (rho <= 0.0) continue;
            // Sunlight that gets this deep, and the glow of the flame inside.
            float block = 0.0;
            for (int k = 1; k <= 4; ++k) block += steam(p + uSun * (float(k * k) * 2.6), false) * float(2 * k - 1) * 2.6;
            block *= uCloudSize.z * 0.085;
            float sun = 0.80 * exp(-block * 2.4) + 0.20 * exp(-block * 0.25);  // light also leaks around inside
            vec3 c = vec3(0.93, 0.91, 0.88) * (SUN * 0.36 * sun * phase + mix(below, above, clamp(0.15 + p.z / uCloudSize.y, 0.0, 1.0)) * 0.36);
            vec3 f = uFrom + uDir * clamp(dot(p + base - uFrom, uDir), 0.0, min(uDown, 34.0 * uDiam)) - (p + base);
            c += vec3(2.6, 1.05, 0.32) * uPower * uDiam * uDiam * 22.0 / (dot(f, f) + 60.0);
            float gone = 1.0 - exp(-rho * dt);
            light += through * gone * c;
            through *= 1.0 - gone;
        }
        if (through < 0.01) break;
    }
    float clear = 1.0;
    if (uPart == 0 && uCloudSize.z > 0.016) {  // the steam between here and the flame, which is already drawn, dims it
        float to = clamp(-B / A, t0, t1), step_ = to / 32.0, rho = 0.0;
        for (int i = 0; i < 32; ++i) rho += steam(ray * (float(i) + 0.5) * step_ - uCloud, false);
        clear = exp(-rho * step_ * uCloudSize.z * 0.085);
    }
    oCol = vec4(light, 1.0 - through) * clear;
})";

// Explosions, and the glowing air around the ship as it comes back.
static const char* kBlastFS = GLSL_VERSION GLSL_SKY GLSL_NOISE R"(
in vec2 vUV; out vec4 oCol;
uniform vec3 uFwd, uRight, uUp, uSun; uniform vec2 uTan; uniform sampler2D uDepth;
uniform int uPart;                          // 0 = an explosion, 1 = air glowing around the ship
uniform vec3 uAt; uniform float uAge, uSize, uGrounded; uniform vec2 uDrift;  // relative to the camera; s; m/s
uniform vec3 uTail, uNose, uFlow; uniform float uHeat, uTime;  // the ship, and which way it flies

// The explosion: a ball of fire that rises, curls over into a mushroom and burns out into
// black smoke, with a wall of dust racing out along the ground.
float ball_r, ball_z, dust_r, dust_h;
vec2 thick(vec3 p, bool fine) {  // x: how dense, y: how much of it is ground dust
    float up = max(p.z, 0.0), puff = 1.0 / (9.0 * uSize + 0.14 * ball_r);
    p.xy -= uDrift * uAge * clamp(up / 150.0, 0.1, 1.0);
    float turn = uAge * 0.8;
    vec3 q = p * puff + vec3(0, 0, -turn);
    q += 0.6 * vec3(noise(q * 0.6 + 3.0), noise(q * 0.6 + 17.0), noise(q * 0.6 + 29.0));
    float n = 0.56 * noise(q) + 0.28 * noise(q * 2.2 + 7.0);
    n += fine ? 0.11 * noise(q * 4.7 + 2.0) + 0.05 * noise(q * 10.0) : 0.08;
    float bump = 1.9 * (n - 0.5);
    vec3 b = p - vec3(0, 0, ball_z);
    b.z *= b.z < 0.0 ? 1.35 : 1.0;
    float d = length(b) / ball_r, rho = smoothstep(0.0, 0.35, 1.0 - d + bump);
    if (uGrounded > 0.0) {
        float r = length(p.xy), stem = r / (ball_r * (0.30 + 0.28 * exp(-up / (18.0 * uSize))) + 1.0);
        float inside = smoothstep(ball_z, ball_z * 0.6, up);
        rho = max(rho, inside * smoothstep(0.0, 0.4, 1.0 - stem + bump) * 0.9);
        float ring = (r - 0.72 * dust_r) / (0.38 * dust_r), h = up / (dust_h * (0.45 + 0.75 * smoothstep(0.2, 0.9, r / dust_r)));
        float low = smoothstep(0.0, 0.5, 1.0 - h - 0.55 * max(ring, 0.0) * max(ring, 0.0) - 0.25 * ring * ring * step(ring, 0.0) + 1.3 * bump);
        low *= smoothstep(0.0, 0.5, uAge) * 0.55;
        if (p.z < 0.0) return vec2(0);
        return low > rho ? vec2(low, 1.0) : vec2(rho, low / max(rho + low, 1e-3));
    }
    return vec2(rho, 0.0);
}
vec3 fire(float t) {  // 0 dull red to 1 white-hot
    return mix(mix(vec3(1.6, 0.16, 0.01), vec3(7.0, 1.9, 0.22), smoothstep(0.0, 0.45, t)), vec3(17.0, 10.5, 4.6), smoothstep(0.45, 1.0, t)) * smoothstep(0.0, 0.18, t);
}
void main() {
    vec2 sc = (vUV * 2.0 - 1.0) * uTan;
    vec3 ray = normalize(uFwd + uRight * sc.x + uUp * sc.y);
    float wall = 0.3 / max(texture(uDepth, vUV).r, 1e-9) / dot(ray, uFwd);
    float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    if (uPart == 1) {
        vec3 axis = uNose - uTail; float L = length(axis); axis /= L;
        vec3 mid = 0.5 * (uNose + uTail) - uFlow * 45.0;
        float B = dot(ray, mid), D = B * B - dot(mid, mid) + 92.0 * 92.0;
        if (D <= 0.0) discard;
        float t0 = max(B - sqrt(D), 0.1), t1 = min(B + sqrt(D), wall);
        if (t1 <= t0) discard;
        const int N = 96;
        float dt = (t1 - t0) / float(N), t = t0 + dt * dither;
        vec3 side = normalize(cross(uFlow, axis)), light = vec3(0);
        for (int i = 0; i < N; ++i, t += dt) {
            vec3 p = ray * t - uTail;
            float back = -dot(p - axis * clamp(dot(p, axis), 0.0, L), uFlow);  // behind the belly's middle
            vec3 c = p + uFlow * max(back, 0.0);
            float s = clamp(dot(c, axis), 1.5, L - 5.0), r = length(c - axis * s), gone = max(back, 0.0);
            vec3 q = vec3(dot(p, side) * 0.45, dot(p, axis) * 0.42, (back + uTime * 160.0) * 0.045);
            float n = fbm(q), wide = 5.2 + 0.05 * gone;
            // A bright skin of air pressed against the belly, streaming off the edges.
            float skin = exp(-pow((r - wide - 0.35) / (0.75 + 0.09 * gone), 2.0)) * exp(-gone / 15.0);
            float wake = exp(-pow(r / (wide * 0.95), 4.0)) * smoothstep(3.0, 14.0, gone) * exp(-gone / 21.0) * 0.10;
            float e = skin * (0.15 + 1.5 * n * n) + wake * smoothstep(0.30, 0.80, n) * 1.5;
            vec3 col = mix(vec3(5.5, 2.3, 1.2), vec3(2.6, 0.72, 1.05), smoothstep(-4.0, 18.0, back));
            light += col * e * dt * 0.10;
        }
        oCol = vec4(light * uHeat, 0.0);
        return;
    }
    float a = uAge, S = uSize;
    ball_r = S * (64.0 * (1.0 - exp(-2.4 * a)) + 5.5 * a) + 2.0;
    ball_z = uGrounded * (S * (20.0 + 17.0 * a * (1.0 - 0.018 * a)) * (1.0 - exp(-2.0 * a)) + 0.25 * ball_r);
    dust_r = S * (35.0 + 150.0 * (1.0 - exp(-0.42 * a))); dust_h = S * (6.0 + 16.0 * (1.0 - exp(-0.5 * a)));
    float top = ball_z + 1.7 * ball_r, low = uGrounded > 0.0 ? -1.0 : -1.7 * ball_r, wide = max(1.7 * ball_r, 1.5 * dust_r * uGrounded) + 12.0 * a;
    vec3 o = -uAt;
    // The shock: a thin shell of squeezed air going out at the speed of sound.
    vec3 light = vec3(0); float through = 1.0;
    float shell = 340.0 * a + 10.0, along = dot(o, ray), miss = sqrt(max(dot(o, o) - along * along, 0.0));
    if (a < 1.6 && length(o) > shell && along < 0.0 && -along < wall) {
        float edge = exp(-pow((miss - shell) / (2.0 + 0.02 * shell), 2.0)) * (1.0 - a / 1.6);
        light += vec3(0.9) * edge * 0.35; through *= 1.0 - 0.30 * edge;
    }
    float A = max(dot(ray.xy, ray.xy), 1e-6), B = dot(o.xy, ray.xy), D = B * B - A * (dot(o.xy, o.xy) - wide * wide);
    if (D > 0.0) {
        D = sqrt(D);
        float rz = abs(ray.z) < 1e-5 ? 1e-5 : ray.z, z0 = (low - o.z) / rz, z1 = (top - o.z) / rz;
        float t0 = max(max((-B - D) / A, min(z0, z1)), 0.1), t1 = min(min((-B + D) / A, max(z0, z1)), wall);
        const int N = 160;
        float dt = (t1 - t0) / float(N), t = t0 + dt * dither;
        vec3 above = env(vec3(0, 0, 1), 8.0) * 1.1, below = vec3(0.34, 0.31, 0.27);
        float thin = exp(-max(a - 9.0, 0.0) * 0.10), heat = exp(-a * 0.21), k = 0.16 / sqrt(S);
        if (t1 > t0) for (int i = 0; i < N && through > 0.01; ++i, t += dt) {
            vec3 p = ray * t + o;
            vec2 rho = thick(p, true);
            if (rho.x <= 0.002) continue;
            float block = 0.0;
            for (int j = 1; j <= 3; ++j) block += thick(p + uSun * float(j * j) * 4.5 * S, false).x * float(2 * j - 1) * 4.5 * S;
            float sun = 0.78 * exp(-block * k * 1.1) + 0.22 * exp(-block * k * 0.12);
            vec3 skin = mix(mix(vec3(0.30, 0.25, 0.21), vec3(0.085, 0.078, 0.072), smoothstep(0.5, 6.0, a)), vec3(0.52, 0.45, 0.36), rho.y);
            vec3 c = skin * (SUN * 0.30 * sun + mix(below, above, clamp(p.z / max(top, 1.0) + 0.2, 0.0, 1.0)) * 0.55);
            // It burns where it is thick, longest inside the rolling cap.
            float lump = fbm(p / (13.0 * S + 0.10 * ball_r) + vec3(0, 0, -uAge * 0.7)), core = 1.0 - smoothstep(0.1, 1.25, length(p - vec3(uDrift * a * clamp(p.z / 150.0, 0.1, 1.0), ball_z)) / ball_r);
            float burn = heat * 1.25 + 0.95 * (lump - 0.5) * (0.5 + 1.2 * smoothstep(0.0, 3.0, a)) + 0.22 * core - 0.10 - 0.05 * a;
            c += fire(clamp(burn, 0.0, 1.0)) * (1.0 - rho.y) * smoothstep(0.05, 0.5, rho.x);
            c += vec3(2.6, 0.95, 0.25) * heat * heat * rho.y * 0.8;  // the dust, lit by it
            float gone = 1.0 - exp(-rho.x * k * thin * dt);
            light += through * gone * c;
            through *= 1.0 - gone;
        }
    }
    float flash = exp(-a * 9.0) * exp(-miss * miss / (S * S * 9000.0)) * step(along, 0.0);
    light += vec3(30.0, 24.0, 17.0) * flash;
    oCol = vec4(min(light, vec3(60.0)), 1.0 - through);
})";

// A see-through upright beam that marks the catch point, with a brighter ring every 100 m.
static const char* kBeamFS = GLSL_VERSION R"(
in vec2 vUV; out vec4 oCol;
uniform vec3 uFwd, uRight, uUp, uFoot; uniform vec2 uTan; uniform sampler2D uDepth;  // foot relative to the camera
void main() {
    vec2 q = (vUV * 2.0 - 1.0) * uTan;
    vec3 d = uFwd + uRight * q.x + uUp * q.y;  // t along it is the depth
    float flat2 = max(dot(d.xy, d.xy), 1e-6), t = dot(uFoot.xy, d.xy) / flat2, high = d.z * t - uFoot.z;
    if (t < 1.0 || high < 0.0 || 0.3 / t < texture(uDepth, vUV).r) discard;
    float off = abs(d.x * uFoot.y - d.y * uFoot.x) / sqrt(flat2), pixel = t * 2.0 * uTan.y / float(textureSize(uDepth, 0).y);
    float ring = high > 50.0 ? 1.0 - smoothstep(1.5, 3.0, abs(mod(high + 50.0, 100.0) - 50.0)) : 0.0;
    float wide = max(0.7, 1.5 * pixel) * (1.0 + 2.0 * ring);
    float a = (1.0 - smoothstep(wide - pixel, wide + pixel, off)) * (0.42 + 0.35 * ring);
    oCol = vec4(0.35, 0.95, 0.50, a);
})";

static const char* kPostFS = GLSL_VERSION R"(
in vec2 vUV; out vec4 oCol; uniform sampler2D uTex; uniform float uTime;
// Smooth lookup into the small copies of the image, so the glow is not blocky.
vec3 soft(float lod) {
    vec2 px = 0.75 / vec2(textureSize(uTex, int(lod)));
    vec3 s = vec3(0);
    for (int x = -1; x <= 1; ++x) for (int y = -1; y <= 1; ++y)
        s += textureLod(uTex, vUV + vec2(x, y) * px, lod).rgb * float((2 - abs(x)) * (2 - abs(y)));
    return s / 16.0;
}
void main() {
    vec3 x = texture(uTex, vUV).rgb, glow = 0.35 * soft(2.0) + 0.28 * soft(4.0) + 0.22 * soft(5.0) + 0.15 * soft(6.0);
    x = mix(x, glow, 0.055) + max(glow - 1.4, 0.0) * 0.16;
    vec2 q = vUV - 0.5;
    x *= 1.40 * (1.0 - 0.45 * dot(q, q));
    // Film response (Hill's fit of ACES): bright colours fade to white as film does.
    x = mat3(0.59719, 0.07600, 0.02840, 0.35458, 0.90834, 0.13383, 0.04823, 0.01566, 0.83777) * x;
    x = (x * (x + 0.0245786) - 0.000090537) / (x * (0.983729 * x + 0.4329510) + 0.238081);
    x = mat3(1.60475, -0.10208, -0.00327, -0.53108, 1.10813, -0.07276, -0.07367, -0.00605, 1.07602) * x;
    x = pow(clamp(x, 0.0, 1.0), vec3(1.0 / 2.2));
    float g = fract(52.9829189 * fract(dot(gl_FragCoord.xy + 5.588238 * mod(floor(uTime * 60.0), 64.0), vec2(0.06711056, 0.00583715)))) - 0.5;
    oCol = vec4(x + g * 0.012, 1);  // a touch of grain, which also hides banding
})";

static const char* kTextVS = GLSL_VERSION R"(
layout(location=0) in vec4 a; layout(location=1) in vec4 c;
uniform vec2 uSize; out vec2 vUV; out vec4 vCol;
void main() { vUV = a.zw; vCol = c; gl_Position = vec4(a.x / uSize.x * 2 - 1, 1 - a.y / uSize.y * 2, 0, 1); })";
static const char* kTextFS = GLSL_VERSION R"(
in vec2 vUV; in vec4 vCol; out vec4 oCol; uniform sampler2D uTex;
void main() { oCol = vec4(vCol.rgb, vCol.a * (vUV.x < 0 ? 1.0 : texture(uTex, vUV).r)); })";
