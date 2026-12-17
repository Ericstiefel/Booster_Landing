#include "learn/policy.h"
#include <cstdio>
#include <cstring>

namespace {
struct Header {
    char magic[4] = {'R', 'L', 'P', '1'};
    int obs = OBS_COUNT, act = ACT_COUNT, hidden = 0, layers = 0, iteration = 0;
    float span = 0, whole = 0;
    double decisions = 0, seen = 0;
};
}

std::string Checkpoint::save(const char* path) const {
    // Through a second file, so that stopping halfway cannot spoil the last good one.
    const std::string tmp = std::string(path) + ".tmp", failed = std::string("could not write ") + path;
    FILE* f = std::fopen(tmp.c_str(), "wb");
    if (!f) return failed;
    Header h;
    h.hidden = shape.hidden;
    h.layers = shape.layers;
    h.iteration = iteration;
    h.span = span;
    h.whole = whole;
    h.decisions = decisions;
    h.seen = seen;
    bool ok = std::fwrite(&h, sizeof h, 1, f) == 1;
    for (const std::vector<float>* v : {&mean, &var, &weights}) ok &= std::fwrite(v->data(), 4, v->size(), f) == v->size();
    ok &= std::fclose(f) == 0;
    if (ok) {
        std::remove(path);
        ok = std::rename(tmp.c_str(), path) == 0;
    }
    return ok ? "" : failed;
}

std::string Checkpoint::load(const char* path) {
    FILE* f = std::fopen(path, "rb");
    if (!f) return std::string("could not open ") + path;
    Header h;
    const Header want;
    bool ok = std::fread(&h, sizeof h, 1, f) == 1 && !std::memcmp(h.magic, want.magic, 4);
    if (ok && (h.obs != OBS_COUNT || h.act != ACT_COUNT)) {
        std::fclose(f);
        return std::string(path) + " was trained with different inputs; train it again";
    }
    ok = ok && h.hidden > 0 && h.hidden <= 4096 && h.layers > 0 && h.layers <= 16;
    if (ok) {
        shape.hidden = h.hidden;
        shape.layers = h.layers;
        iteration = h.iteration;
        span = h.span;
        whole = h.whole;
        decisions = h.decisions;
        seen = h.seen;
        mean.resize(OBS_COUNT);
        var.resize(OBS_COUNT);
        weights.resize(total_size());
        for (std::vector<float>* v : {&mean, &var, &weights}) ok &= std::fread(v->data(), 4, v->size(), f) == v->size();
    }
    std::fclose(f);
    return ok ? "" : std::string(path) + " is not a trained agent";
}

Action Checkpoint::act(const Obs& o) const {
    std::vector<float> x(OBS_COUNT), y;
    for (int k = 0; k < OBS_COUNT; ++k) x[k] = normalize_obs(o.v[k], mean[k], var[k]);
    const float* w = weights.data();
    for (int l = 0; l <= shape.layers; ++l) {
        const int in = (int)x.size(), out = l < shape.layers ? shape.hidden : kActorOut;
        const float* b = w + in * out;
        y.assign(out, 0);
        for (int j = 0; j < out; ++j) {
            float s = b[j];
            for (int i = 0; i < in; ++i) s += x[i] * w[j * in + i];
            y[j] = l < shape.layers ? elu(s) : s;
        }
        x = y;
        w = b + out;
    }
    Action a;
    for (int k = 0; k < ACT_COUNT; ++k) a.u[k] = clampf(x[kMeans + k], -1, 1);
    for (int i = 0; i < kEngines; ++i) {
        bool on = can_switch(o.v[OBS_READY + i]) && engine_odds(x[kOnOff + i], o.v[OBS_LEVEL + i] > 0) > 0;
        a.u[ACT_ENGINE0 + i] = engine_action(on, x[kMeans + i]);
    }
    return a;
}
