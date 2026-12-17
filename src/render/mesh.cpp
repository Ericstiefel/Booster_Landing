#include "render/mesh.h"
#include "render/gl.h"

void MeshBuilder::quad(V3 a, V3 b, V3 c, V3 d, V3 n, const Material& m) {
    unsigned i = (unsigned)verts.size();
    for (V3 p : {a, b, c, d}) verts.push_back({p, n, m.color, m.metal, m.rough});
    for (unsigned k : {0u, 1u, 2u, 0u, 2u, 3u}) idx.push_back(i + k);
}

void MeshBuilder::box(V3 c, V3 h, V3 ax, V3 ay, V3 az, const Material& m) {
    V3 e[3] = {ax * h.x, ay * h.y, az * h.z}, n[3] = {ax, ay, az};
    for (int i = 0; i < 3; ++i)
        for (float s : {-1.0f, 1.0f}) {
            V3 o = c + e[i] * s, u = e[(i + 1) % 3], v = e[(i + 2) % 3];
            quad(o - u - v, o + u - v, o + u + v, o - u + v, n[i] * s, m);
        }
}

static void basis(V3 d, V3& u, V3& v) {
    u = normalize(cross(fabsf(d.z) < 0.99f ? v3(0, 0, 1) : v3(1, 0, 0), d));
    v = cross(d, u);
}

void MeshBuilder::beam(V3 a, V3 b, float w, const Material& m) {
    V3 d = b - a, u, v;
    float len = length(d);
    d = d * (1 / len);
    basis(d, u, v);
    box((a + b) * 0.5f, v3(w / 2, w / 2, len / 2), u, v, d, m);
}

void MeshBuilder::tube(V3 a, V3 b, float ra, float rb, int seg, bool caps, const Material& m) {
    V3 d = b - a, u, v;
    float len = length(d);
    d = d * (1 / len);
    basis(d, u, v);
    unsigned base = (unsigned)verts.size();
    for (int i = 0; i <= seg; ++i) {
        float t = 2 * kPi * i / seg;
        V3 r = u * cosf(t) + v * sinf(t);
        V3 n = normalize(r + d * ((ra - rb) / len));
        verts.push_back({a + r * ra, n, m.color, m.metal, m.rough});
        verts.push_back({b + r * rb, n, m.color, m.metal, m.rough});
    }
    for (int i = 0; i < seg; ++i) {
        unsigned k = base + 2 * i;
        for (unsigned j : {0u, 2u, 3u, 0u, 3u, 1u}) idx.push_back(k + j);
    }
    if (caps) for (int e = 0; e < 2; ++e) {
        V3 c = e ? b : a, n = e ? d : d * -1.0f;
        float r = e ? rb : ra;
        unsigned k = (unsigned)verts.size();
        verts.push_back({c, n, m.color, m.metal, m.rough});
        for (int i = 0; i <= seg; ++i) {
            float t = 2 * kPi * i / seg;
            verts.push_back({c + (u * cosf(t) + v * sinf(t)) * r, n, m.color, m.metal, m.rough});
            if (i) { idx.push_back(k); idx.push_back(k + i); idx.push_back(k + i + 1); }
        }
    }
}

void MeshBuilder::dome(V3 c, float r, float h, int seg, const Material& m) {
    const int rings = 8;
    for (int i = 0; i < rings; ++i) {
        float a = kPi / 2 * i / rings, b = kPi / 2 * (i + 1) / rings;
        tube(c + v3(0, 0, h * sinf(a)), c + v3(0, 0, h * sinf(b)), r * cosf(a), maxf(r * cosf(b), 0.001f), seg, false, m);
    }
}

Mesh upload(const MeshBuilder& b) {
    Mesh m;
    unsigned buf[2];
    glGenVertexArrays(1, &m.vao);
    glBindVertexArray(m.vao);
    glGenBuffers(2, buf);
    glBindBuffer(GL_ARRAY_BUFFER, buf[0]);
    glBufferData(GL_ARRAY_BUFFER, b.verts.size() * sizeof(Vertex), b.verts.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buf[1]);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, b.idx.size() * 4, b.idx.data(), GL_STATIC_DRAW);
    const int sizes[] = {3, 3, 3, 2};
    size_t off = 0;
    for (int i = 0; i < 4; ++i) {
        glEnableVertexAttribArray(i);
        glVertexAttribPointer(i, sizes[i], GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<void*>(off));
        off += sizes[i] * 4;
    }
    m.count = (int)b.idx.size();
    return m;
}
