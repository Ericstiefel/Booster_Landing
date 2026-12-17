// Small vector/quaternion library usable from both C++ and CUDA.
#pragma once
#include <cmath>

#ifdef __CUDACC__
#define HD __host__ __device__ inline
#else
#define HD inline
#endif

constexpr float kPi = 3.14159265358979f;
constexpr float kDeg = kPi / 180.0f;

HD float minf(float a, float b) { return a < b ? a : b; }
HD float maxf(float a, float b) { return a > b ? a : b; }
HD float clampf(float x, float lo, float hi) { return minf(maxf(x, lo), hi); }
// Move x toward target by at most max_delta.
HD float approach(float x, float target, float max_delta) {
    return x + clampf(target - x, -max_delta, max_delta);
}

struct V3 { float x, y, z; };
HD V3 v3(float x, float y, float z) { V3 r; r.x = x; r.y = y; r.z = z; return r; }
HD V3 operator+(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
HD V3 operator-(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
HD V3 operator*(V3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
HD float dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
HD V3 cross(V3 a, V3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
HD float length(V3 a) { return sqrtf(dot(a, a)); }
HD V3 normalize(V3 a) { return a * (1.0f / length(a)); }

// Unit quaternion, body -> world.
struct Quat { float w, x, y, z; };
HD Quat quat(float w, float x, float y, float z) { Quat q; q.w = w; q.x = x; q.y = y; q.z = z; return q; }
HD Quat axis_angle(V3 axis, float a) {
    float s = sinf(0.5f * a);
    return quat(cosf(0.5f * a), axis.x * s, axis.y * s, axis.z * s);
}
HD Quat operator*(Quat a, Quat b) {
    return quat(a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w);
}
HD Quat conj(Quat q) { return quat(q.w, -q.x, -q.y, -q.z); }
HD V3 rotate(Quat q, V3 v) {
    V3 u = v3(q.x, q.y, q.z);
    V3 t = cross(u, v) * 2.0f;
    return v + t * q.w + cross(u, t);
}
