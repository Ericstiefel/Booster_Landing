// Procedural mesh building.
#pragma once
#include "core/math.h"
#include <vector>

struct Material { V3 color; float metal, rough; };
struct Vertex { V3 pos, nrm, col; float metal, rough; };

struct MeshBuilder {
    std::vector<Vertex> verts;
    std::vector<unsigned> idx;

    void quad(V3 a, V3 b, V3 c, V3 d, V3 n, const Material& m);
    void box(V3 c, V3 half, const Material& m) { box(c, half, v3(1, 0, 0), v3(0, 1, 0), v3(0, 0, 1), m); }
    void box(V3 c, V3 half, V3 ax, V3 ay, V3 az, const Material& m);
    // Square beam of width w between two points.
    void beam(V3 a, V3 b, float w, const Material& m);
    // Cylinder or cone frustum along a->b.
    void tube(V3 a, V3 b, float ra, float rb, int seg, bool caps, const Material& m);
    void dome(V3 c, float r, float h, int seg, const Material& m);
};

struct Mesh { unsigned vao = 0; int count = 0; };
Mesh upload(const MeshBuilder& b);
