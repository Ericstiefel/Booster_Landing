#include "learn/ppo.h"
#include <cublas_v2.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define CU(x) do { cudaError_t e_ = (x); if (e_ != cudaSuccess) { \
    std::fprintf(stderr, "CUDA error %s at %s:%d\n", cudaGetErrorString(e_), __FILE__, __LINE__); \
    std::exit(1); } } while (0)
#define BL(x) do { cublasStatus_t e_ = (x); if (e_ != CUBLAS_STATUS_SUCCESS) { \
    std::fprintf(stderr, "cuBLAS error %d at %s:%d\n", (int)e_, __FILE__, __LINE__); \
    std::exit(1); } } while (0)

static constexpr int kBlock = 256;
static int blocks(size_t n) { return (int)((n + kBlock - 1) / kBlock); }

template <class T> static T* alloc(size_t n) {
    T* p = nullptr;
    CU(cudaMalloc(&p, n * sizeof(T)));
    CU(cudaMemset(p, 0, n * sizeof(T)));
    return p;
}

// ---- The networks. Batches are column-major: value k of sample i is at [k * n + i],
// as in BatchSim.

// Adds the offsets and bends each value (the last layer stays straight).
__global__ void activate_kernel(float* y, const float* b, int n, int out, bool bend) {
    size_t i = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= (size_t)n * out) return;
    float v = y[i] + b[i / n];
    y[i] = bend ? elu(v) : v;
}
// Slope of the bend, worked out from its result.
__global__ void unbend_kernel(float* d, const float* y, size_t count) {
    size_t i = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
    if (i < count && y[i] < 0) d[i] *= y[i] + 1;
}

struct Mlp {
    struct Layer { int in, out; size_t w, b; float *y, *d; };  // offsets into the weights; results; gradients
    std::vector<Layer> layers;

    // Returns where the next thing in the weight array goes.
    size_t build(const NetShape& s, int out, size_t at, int most) {
        int in = OBS_COUNT;
        for (int l = 0; l <= s.layers; ++l) {
            Layer a;
            a.in = in;
            a.out = l < s.layers ? s.hidden : out;
            a.w = at;
            a.b = at + (size_t)a.in * a.out;
            at = a.b + a.out;
            a.y = alloc<float>((size_t)most * a.out);
            a.d = alloc<float>((size_t)most * a.out);
            layers.push_back(a);
            in = a.out;
        }
        return at;
    }
    void free() { for (Layer& a : layers) { cudaFree(a.y); cudaFree(a.d); } }

    float* forward(cublasHandle_t h, const float* weights, const float* x, int n) {
        const float one = 1, zero = 0;
        for (size_t l = 0; l < layers.size(); ++l) {
            Layer& a = layers[l];
            BL(cublasSgemm(h, CUBLAS_OP_N, CUBLAS_OP_N, n, a.out, a.in, &one, x, n, weights + a.w, a.in, &zero, a.y, n));
            activate_kernel<<<blocks((size_t)n * a.out), kBlock>>>(a.y, weights + a.b, n, a.out, l + 1 < layers.size());
            x = a.y;
        }
        return layers.back().y;
    }
    // Expects the loss's slope against the outputs in layers.back().d.
    void backward(cublasHandle_t h, const float* weights, float* grad, const float* x, const float* ones, int n) {
        const float one = 1, zero = 0;
        for (int l = (int)layers.size() - 1; l >= 0; --l) {
            Layer& a = layers[l];
            const float* in = l ? layers[l - 1].y : x;
            BL(cublasSgemm(h, CUBLAS_OP_T, CUBLAS_OP_N, a.in, a.out, n, &one, in, n, a.d, n, &zero, grad + a.w, a.in));
            BL(cublasSgemv(h, CUBLAS_OP_T, n, a.out, &one, a.d, n, ones, 1, &zero, grad + a.b, 1));
            if (!l) break;
            float* below = layers[l - 1].d;
            BL(cublasSgemm(h, CUBLAS_OP_N, CUBLAS_OP_T, n, a.in, a.out, &one, a.d, n, weights + a.w, a.in, &zero, below, n));
            unbend_kernel<<<blocks((size_t)n * a.in), kBlock>>>(below, in, (size_t)n * a.in);
        }
    }
};

__global__ void normalize_kernel(const float* obs, float* x, const float* mean, const float* var, int n) {
    size_t i = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= (size_t)n * OBS_COUNT) return;
    int k = (int)(i / n);
    x[i] = normalize_obs(obs[i], mean[k], var[k]);
}

// ---- Playing.

// What was played, [step * n + environment]; arrays with several values per decision
// are [step][value][environment].
struct Rollout {
    float *obs, *drawn;     // drawn: the random value behind each action, before clamping
    int *on, *ready, *lit;  // bit per engine: chosen to burn; free to choose; burning before
    float *logp, *value, *reward, *adv, *ret;
    int* done;
};
struct Minibatch {
    float *x, *drawn, *logp, *adv, *ret;
    int *on, *ready, *lit;
};

HD float log_sigmoid(float z) { return z > 0 ? -log1pf(expf(-z)) : z - log1pf(expf(z)); }
HD float log_normal(float x, float mean, float log_spread) {
    float z = (x - mean) * expf(-log_spread);
    return -0.5f * z * z - log_spread - 0.9189385f;
}

// Picks an action for every environment, with or without exploring.
__global__ void act_kernel(const float* out, const float* obs, const float* log_spread, float* actions,
                           Rollout r, size_t at, int n, unsigned seed, bool explore) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    unsigned mine = hash_u(seed, i, 5);
    int on = 0, ready = 0, lit = 0;
    float logp = 0;
    for (int k = 0; k < ACT_COUNT; ++k) {
        float mean = out[(size_t)(kMeans + k) * n + i];
        float x = explore ? mean + expf(log_spread[k]) * gaussian(mine, 1, k) : mean;
        bool counts = true;
        float u = clampf(x, -1, 1);
        if (k < kEngines) {
            bool was = obs[(size_t)(OBS_LEVEL + k) * n + i] > 0;
            counts = false;
            if (was) lit |= 1 << k;
            if (can_switch(obs[(size_t)(OBS_READY + k) * n + i])) {
                float z = engine_odds(out[(size_t)(kOnOff + k) * n + i], was);
                ready |= 1 << k;
                counts = explore ? uniform01(mine, 2, k) < 1 / (1 + expf(-z)) : z > 0;
                if (counts) on |= 1 << k;
                logp += log_sigmoid(counts ? z : -z);
            }
            u = engine_action(counts, x);
        }
        if (counts) logp += log_normal(x, mean, log_spread[k]);  // the throttle of a dark engine does nothing
        actions[(size_t)k * n + i] = u;
        if (r.drawn) r.drawn[at * ACT_COUNT + (size_t)k * n + i] = x;
    }
    if (!r.drawn) return;
    r.on[at + i] = on;
    r.ready[at + i] = ready;
    r.lit[at + i] = lit;
    r.logp[at + i] = logp;
}

// Generalised advantage estimation, backwards through each environment's decisions.
__global__ void advantage_kernel(Rollout r, const float* next_value, int n, int steps, float gamma, float lambda) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    float next = next_value[i], adv = 0;
    for (int t = steps - 1; t >= 0; --t) {
        size_t at = (size_t)t * n + i;
        float go = r.done[at] ? 0.0f : 1.0f;  // every ending is a real one, the time limit too: it is in the inputs
        adv = r.reward[at] + gamma * go * next - r.value[at] + gamma * lambda * go * adv;
        next = r.value[at];
        r.adv[at] = adv;
        r.ret[at] = adv + next;
    }
}
__global__ void scale_kernel(float* x, size_t n, float shift, float scale) {
    size_t i = (size_t)blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) x[i] = (x[i] - shift) * scale;
}

// Sums and squares of every input over the rollout: one block per input and step.
__global__ void moments_kernel(const float* obs, double* sums, int n) {
    int k = blockIdx.x % OBS_COUNT;
    double a = 0, b = 0;
    for (int i = threadIdx.x; i < n; i += blockDim.x) {
        double x = obs[(size_t)blockIdx.x * n + i];
        a += x;
        b += x * x;
    }
    atomicAdd(&sums[k], a);
    atomicAdd(&sums[OBS_COUNT + k], b);
}

// ---- Learning.

// Puts 2^bits numbers in a random order: every step can be undone, so none repeats.
HD unsigned shuffled(unsigned x, int bits, unsigned seed) {
    unsigned mask = bits < 32 ? (1u << bits) - 1 : ~0u;
    int half = bits / 2 + 1;
    for (unsigned k = 0; k < 4; ++k) {
        x = (x + hash_u(seed, k, 1)) & mask;
        x = (x * (hash_u(seed, k, 2) | 1u)) & mask;
        x ^= x >> half;
    }
    return x;
}

// Copies out a random part of the rollout; `first` is where it starts in the shuffled order.
__global__ void gather_kernel(Rollout r, Minibatch m, const float* mean, const float* var,
                              int n, int steps, int bits, unsigned seed, unsigned first, int size) {
    int b = blockIdx.x * blockDim.x + threadIdx.x;
    if (b >= size) return;
    size_t s = shuffled(first + b, bits, seed);
    while (s >= (size_t)n * steps) s = shuffled((unsigned)s, bits, seed);
    size_t t = s / n, i = s % n;
    for (int k = 0; k < OBS_COUNT; ++k) m.x[(size_t)k * size + b] = normalize_obs(r.obs[(t * OBS_COUNT + k) * n + i], mean[k], var[k]);
    for (int k = 0; k < ACT_COUNT; ++k) m.drawn[(size_t)k * size + b] = r.drawn[(t * ACT_COUNT + k) * n + i];
    m.on[b] = r.on[s];
    m.ready[b] = r.ready[s];
    m.lit[b] = r.lit[s];
    m.logp[b] = r.logp[s];
    m.adv[b] = r.adv[s];
    m.ret[b] = r.ret[s];
}

// Per-sample results that get added up: slopes against the spreads, then these.
enum Tally : int { T_SPREAD, T_POLICY = T_SPREAD + ACT_COUNT, T_VALUE, T_ENTROPY, T_RANGE, T_KL, T_CLIPPED, T_COUNT };

// The PPO loss of each sample and its slope against the networks' outputs.
__global__ void loss_kernel(Minibatch m, const float* out, const float* value, const float* log_spread,
                            float* d_out, float* d_value, float* tally, int size, float clip, float entropy) {
    int b = blockIdx.x * blockDim.x + threadIdx.x;
    if (b >= size) return;
    const float share = 1.0f / size;
    const int on = m.on[b], ready = m.ready[b], lit = m.lit[b];
    auto put = [&](int k, float x) { tally[(size_t)k * size + b] = x * share; };
    float logp = 0, ent = 0, range = 0;
    for (int k = 0; k < ACT_COUNT; ++k) {
        float mean = out[(size_t)(kMeans + k) * size + b];
        if (k >= kEngines || on >> k & 1) logp += log_normal(m.drawn[(size_t)k * size + b], mean, log_spread[k]);
        ent += log_spread[k];
        float past = maxf(fabsf(mean) - 1, 0.0f);  // beyond the stops, where nothing else pulls it back
        range += past * past;
        if (k < kEngines && ready >> k & 1) {
            float z = engine_odds(out[(size_t)(kOnOff + k) * size + b], lit >> k & 1), p = 1 / (1 + expf(-z));
            logp += log_sigmoid(on >> k & 1 ? z : -z);
            ent -= p * log_sigmoid(z) + (1 - p) * log_sigmoid(-z);
        }
    }
    const float kRange = 0.01f;
    float change = logp - m.logp[b], ratio = expf(minf(change, 10.0f)), A = m.adv[b];
    float plain = ratio * A, held = clampf(ratio, 1 - clip, 1 + clip) * A;
    float slope = plain <= held ? -plain : 0.0f;  // of the loss, against logp
    float miss = value[b] - m.ret[b];

    for (int k = 0; k < ACT_COUNT; ++k) {
        bool counts = k >= kEngines || on >> k & 1;
        float mean = out[(size_t)(kMeans + k) * size + b], inv = expf(-log_spread[k]);
        float z = (m.drawn[(size_t)k * size + b] - mean) * inv;
        float d = counts ? slope * z * inv : 0.0f;
        d += 2 * kRange * (mean > 1 ? mean - 1 : mean < -1 ? mean + 1 : 0.0f);
        d_out[(size_t)(kMeans + k) * size + b] = d * share;
        put(T_SPREAD + k, (counts ? slope * (z * z - 1) : 0.0f) - entropy);
        if (k >= kEngines) continue;
        float g = 0;
        if (ready >> k & 1) {
            float o = engine_odds(out[(size_t)(kOnOff + k) * size + b], lit >> k & 1), p = 1 / (1 + expf(-o));
            g = slope * ((on >> k & 1) - p) + entropy * o * p * (1 - p);
        }
        d_out[(size_t)(kOnOff + k) * size + b] = g * share;
    }
    d_value[b] = miss * share;
    put(T_POLICY, -minf(plain, held));
    put(T_VALUE, 0.5f * miss * miss);
    put(T_ENTROPY, ent);
    put(T_RANGE, kRange * range);
    put(T_KL, ratio - 1 - change);
    put(T_CLIPPED, fabsf(ratio - 1) > clip ? 1.0f : 0.0f);
}

__global__ void adam_kernel(float* w, const float* g, float* m, float* v, int n, float lr, float scale,
                            float fix1, float fix2, float lo, float hi) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    float d = g[i] * scale;
    m[i] = 0.9f * m[i] + 0.1f * d;
    v[i] = 0.999f * v[i] + 0.001f * d * d;
    w[i] = clampf(w[i] - lr * (m[i] * fix1) / (sqrtf(v[i] * fix2) + 1e-5f), lo, hi);
}

struct Ppo::Impl {
    BatchSim& sim;
    PpoConfig cfg;
    unsigned seed, calls = 0;
    int n, most, bits = 0;
    size_t total;  // decisions in a rollout
    cublasHandle_t blas;
    Mlp actor, critic;
    size_t spread_at, critic_at, size;
    std::vector<void*> owned;
    float *w, *g, *m1, *m2, *x, *ones, *tally, *sums;
    float *mean, *var;  // of the inputs
    double* moments;
    std::vector<double> sum, square;
    double seen = 0;
    Rollout r;
    Minibatch mb;
    long long updates = 0;
    float lr, entropy, target_kl;
    int iteration = 0;
    double decisions = 0;

    template <class T> void make(T*& p, size_t count) {
        p = alloc<T>(count);
        owned.push_back(p);
    }

    Impl(BatchSim& s, const PpoConfig& c, unsigned sd) : sim(s), cfg(c), seed(sd), n(s.size()), lr(c.lr), entropy(c.entropy), target_kl(c.target_kl) {
        total = (size_t)n * cfg.steps;
        cfg.minibatch = (int)std::min<size_t>(cfg.minibatch, total);
        while ((size_t)1 << bits < total) ++bits;
        most = std::max(n, cfg.minibatch);
        BL(cublasCreate(&blas));
        spread_at = actor.build(cfg.net, kActorOut, 0, most);
        critic_at = spread_at + ACT_COUNT;
        size = critic.build(cfg.net, 1, critic_at, most);
        for (float** p : {&w, &g, &m1, &m2}) make(*p, size);
        make(x, (size_t)most * OBS_COUNT);
        make(tally, (size_t)cfg.minibatch * T_COUNT);
        make(sums, T_COUNT);
        make(ones, total);
        scale_kernel<<<blocks(total), kBlock>>>(ones, total, -1, 1);
        make(mean, OBS_COUNT);
        make(var, OBS_COUNT);
        make(moments, 2 * OBS_COUNT);
        sum.assign(OBS_COUNT, 0);
        square.assign(OBS_COUNT, 0);

        make(r.obs, total * OBS_COUNT);
        make(r.drawn, total * ACT_COUNT);
        for (int** p : {&r.on, &r.ready, &r.lit, &r.done}) make(*p, total);
        for (float** p : {&r.logp, &r.value, &r.reward, &r.adv, &r.ret}) make(*p, total);
        const size_t b = cfg.minibatch;
        make(mb.x, b * OBS_COUNT);
        make(mb.drawn, b * ACT_COUNT);
        for (int** p : {&mb.on, &mb.ready, &mb.lit}) make(*p, b);
        for (float** p : {&mb.logp, &mb.adv, &mb.ret}) make(*p, b);

        // Random weights scaled to keep values the same size from layer to layer; nearly
        // zero for the actor's last one, so that it starts out impartial.
        std::vector<float> init(size, 0.0f);
        unsigned k = 0;
        for (const Mlp* net : {&actor, &critic})
            for (const Mlp::Layer& a : net->layers) {
                float gain = &a != &net->layers.back() ? 1.4f : net == &actor ? 0.01f : 1.0f;
                for (int i = 0; i < a.in * a.out; ++i) init[a.w + i] = gain / std::sqrt((float)a.in) * gaussian(seed, 99, k++);
            }
        for (int i = 0; i < ACT_COUNT; ++i) init[spread_at + i] = std::log(cfg.spread);
        CU(cudaMemcpy(w, init.data(), size * 4, cudaMemcpyHostToDevice));
        std::vector<float> unit(OBS_COUNT, 1.0f);
        CU(cudaMemcpy(var, unit.data(), OBS_COUNT * 4, cudaMemcpyHostToDevice));
    }
    ~Impl() {
        actor.free();
        critic.free();
        for (void* p : owned) cudaFree(p);
        cublasDestroy(blas);
    }

    void normalize(const float* obs, int count) {
        normalize_kernel<<<blocks((size_t)count * OBS_COUNT), kBlock>>>(obs, x, mean, var, count);
    }

    // Updates the running average and variance of the inputs from the rollout.
    void learn_inputs() {
        CU(cudaMemset(moments, 0, 2 * OBS_COUNT * sizeof(double)));
        moments_kernel<<<OBS_COUNT * cfg.steps, kBlock>>>(r.obs, moments, n);
        std::vector<double> now(2 * OBS_COUNT);
        CU(cudaMemcpy(now.data(), moments, now.size() * sizeof(double), cudaMemcpyDeviceToHost));
        seen += (double)total;
        std::vector<float> a(OBS_COUNT), b(OBS_COUNT);
        for (int k = 0; k < OBS_COUNT; ++k) {
            sum[k] += now[k];
            square[k] += now[OBS_COUNT + k];
            double avg = sum[k] / seen;
            a[k] = (float)avg;
            b[k] = (float)std::max(square[k] / seen - avg * avg, 0.0);
        }
        CU(cudaMemcpy(mean, a.data(), OBS_COUNT * 4, cudaMemcpyHostToDevice));
        CU(cudaMemcpy(var, b.data(), OBS_COUNT * 4, cudaMemcpyHostToDevice));
    }

    void play() {
        for (int t = 0; t < cfg.steps; ++t) {
            const size_t at = (size_t)t * n;
            float* obs = r.obs + at * OBS_COUNT;
            CU(cudaMemcpy(obs, sim.observations(), (size_t)n * OBS_COUNT * 4, cudaMemcpyDeviceToDevice));
            normalize(obs, n);
            float* out = actor.forward(blas, w, x, n);
            act_kernel<<<blocks(n), kBlock>>>(out, obs, w + spread_at, sim.actions(), r, at, n, hash_u(seed, ++calls, 21), true);
            CU(cudaMemcpy(r.value + at, critic.forward(blas, w, x, n), (size_t)n * 4, cudaMemcpyDeviceToDevice));
            sim.advance();
            CU(cudaMemcpy(r.reward + at, sim.rewards(), (size_t)n * 4, cudaMemcpyDeviceToDevice));
            CU(cudaMemcpy(r.done + at, sim.dones(), (size_t)n * 4, cudaMemcpyDeviceToDevice));
        }
        scale_kernel<<<blocks(total), kBlock>>>(r.reward, total, 0, cfg.reward_scale);
        normalize(sim.observations(), n);
        float* next = critic.forward(blas, w, x, n);
        advantage_kernel<<<blocks(n), kBlock>>>(r, next, n, cfg.steps, cfg.gamma, cfg.lambda);
        CU(cudaGetLastError());
    }

    // Average and standard deviation of an array over the rollout.
    void describe(const float* a, float& avg, float& dev) {
        float s, q;
        BL(cublasSdot(blas, (int)total, a, 1, ones, 1, &s));
        BL(cublasSdot(blas, (int)total, a, 1, a, 1, &q));
        avg = s / total;
        dev = std::sqrt(std::max(q / total - avg * avg, 1e-12f));
    }

    void gather(unsigned order, unsigned first) {
        gather_kernel<<<blocks(cfg.minibatch), kBlock>>>(r, mb, mean, var, n, cfg.steps, bits, order, first, cfg.minibatch);
    }
    // Runs both networks on the gathered minibatch. Fills `t` with the tallies and, on
    // request, works out the gradient.
    void evaluate(float* t, bool gradient) {
        const int b = cfg.minibatch;
        const float one = 1, zero = 0;
        float* out = actor.forward(blas, w, mb.x, b);
        float* value = critic.forward(blas, w, mb.x, b);
        loss_kernel<<<blocks(b), kBlock>>>(mb, out, value, w + spread_at, actor.layers.back().d, critic.layers.back().d, tally, b, cfg.clip, entropy);
        BL(cublasSgemv(blas, CUBLAS_OP_T, b, T_COUNT, &one, tally, b, ones, 1, &zero, sums, 1));
        if (gradient) {
            actor.backward(blas, w, g, mb.x, ones, b);
            critic.backward(blas, w, g, mb.x, ones, b);
            CU(cudaMemcpy(g + spread_at, sums + T_SPREAD, ACT_COUNT * 4, cudaMemcpyDeviceToDevice));
        }
        CU(cudaMemcpy(t, sums, T_COUNT * 4, cudaMemcpyDeviceToHost));
    }

    void adam(size_t from, size_t to, float rate, float scale, float lo = -1e30f, float hi = 1e30f) {
        float fix1 = (float)(1 / (1 - std::pow(0.9, (double)updates))), fix2 = (float)(1 / (1 - std::pow(0.999, (double)updates)));
        adam_kernel<<<blocks(to - from), kBlock>>>(w + from, g + from, m1 + from, m2 + from, (int)(to - from), rate, scale, fix1, fix2, lo, hi);
    }
    float clip_scale(size_t from, size_t to) {
        float norm;
        BL(cublasSnrm2(blas, (int)(to - from), g + from, 1, &norm));
        return norm > cfg.max_grad ? cfg.max_grad / norm : 1.0f;
    }
};

Ppo::Ppo(BatchSim& sim, const PpoConfig& cfg, unsigned seed) : p_(new Impl(sim, cfg, seed)) {}
Ppo::~Ppo() { delete p_; }

void Ppo::set_boldness(float b) {
    p_->entropy = p_->cfg.entropy * b;
    p_->target_kl = p_->cfg.target_kl * (0.3f + 0.7f * b);
}

void Ppo::collect() {
    if (!p_->seen) {  // a first look, only to learn the size of the inputs
        p_->play();
        p_->learn_inputs();
    }
    p_->play();
}

PpoReport Ppo::update() {
    Impl& p = *p_;
    float avg, dev, wrong;
    PpoReport rep;
    p.describe(p.r.ret, avg, dev);
    const float varied = dev;
    p.describe(p.r.adv, avg, wrong);  // what the critic missed
    rep.explained = 1 - wrong * wrong / (varied * varied);
    scale_kernel<<<blocks(p.total), kBlock>>>(p.r.adv, p.total, avg, 1 / (wrong + 1e-6f));

    const int parts = (int)(p.total / p.cfg.minibatch);
    float t[T_COUNT] = {};
    for (int e = 0; e < p.cfg.epochs; ++e) {
        unsigned order = hash_u(p.seed, ++p.calls, 22);
        for (int k = 0; k < parts; ++k) {
            p.gather(order, (unsigned)k * p.cfg.minibatch);
            p.evaluate(t, true);
            // Bigger steps while the behaviour barely changes, smaller ones when it jumps.
            if (t[T_KL] > 2 * p.target_kl) p.lr = std::max(p.lr / 1.5f, 1e-5f);
            else if (t[T_KL] < 0.5f * p.target_kl) p.lr = std::min(p.lr * 1.1f, 1e-3f);
            ++p.updates;
            float a = p.clip_scale(0, p.critic_at), c = p.clip_scale(p.critic_at, p.size);
            p.adam(0, p.spread_at, p.lr, a);
            p.adam(p.spread_at, p.critic_at, p.lr, a, std::log(p.cfg.min_spread), 0.0f);
            p.adam(p.critic_at, p.size, p.cfg.critic_lr, c);
            rep.policy_loss += t[T_POLICY];
            rep.value_loss += t[T_VALUE];
            rep.entropy += t[T_ENTROPY];
            rep.kl += t[T_KL];
            rep.clipped += t[T_CLIPPED];
        }
    }
    for (float* v : {&rep.policy_loss, &rep.value_loss, &rep.entropy, &rep.kl, &rep.clipped}) *v /= p.cfg.epochs * parts;
    rep.lr = p.lr;
    float s[ACT_COUNT];
    CU(cudaMemcpy(s, p.w + p.spread_at, sizeof s, cudaMemcpyDeviceToHost));
    for (float v : s) rep.spread += std::exp(v) / ACT_COUNT;
    p.learn_inputs();  // only now: the old probabilities were worked out with the old averages
    p.iteration++;
    p.decisions += (double)p.total;
    CU(cudaGetLastError());
    return rep;
}

void Ppo::act(BatchSim& other) {
    Impl& p = *p_;
    const int n = other.size();
    if (n > p.most) {
        std::fprintf(stderr, "Ppo::act: at most %d environments\n", p.most);
        std::exit(1);
    }
    p.normalize(other.observations(), n);
    Rollout none = {};
    float* out = p.actor.forward(p.blas, p.w, p.x, n);
    act_kernel<<<blocks(n), kBlock>>>(out, other.observations(), p.w + p.spread_at, other.actions(), none, 0, n, 0, false);
    CU(cudaGetLastError());
}

Checkpoint Ppo::checkpoint() const {
    const Impl& p = *p_;
    Checkpoint c;
    c.shape = p.cfg.net;
    c.iteration = p.iteration;
    c.decisions = p.decisions;
    c.seen = p.seen;
    c.mean.resize(OBS_COUNT);
    c.var.resize(OBS_COUNT);
    c.weights.resize(p.size);
    CU(cudaMemcpy(c.mean.data(), p.mean, OBS_COUNT * 4, cudaMemcpyDeviceToHost));
    CU(cudaMemcpy(c.var.data(), p.var, OBS_COUNT * 4, cudaMemcpyDeviceToHost));
    CU(cudaMemcpy(c.weights.data(), p.w, p.size * 4, cudaMemcpyDeviceToHost));
    return c;
}
void Ppo::restore(const Checkpoint& c) {
    Impl& p = *p_;
    if (c.weights.size() != p.size) {
        std::fprintf(stderr, "Ppo::restore: the network has another shape\n");
        std::exit(1);
    }
    p.iteration = c.iteration;
    p.lr = 1e-5f;  // a finished agent is easily wrecked by the first steps, before Adam has its averages
    p.decisions = c.decisions;
    p.seen = c.seen;
    for (int k = 0; k < OBS_COUNT; ++k) {
        p.sum[k] = c.mean[k] * c.seen;
        p.square[k] = ((double)c.var[k] + (double)c.mean[k] * c.mean[k]) * c.seen;
    }
    CU(cudaMemcpy(p.mean, c.mean.data(), OBS_COUNT * 4, cudaMemcpyHostToDevice));
    CU(cudaMemcpy(p.var, c.var.data(), OBS_COUNT * 4, cudaMemcpyHostToDevice));
    CU(cudaMemcpy(p.w, c.weights.data(), p.size * 4, cudaMemcpyHostToDevice));
}

float Ppo::check_gradient() {
    Impl& p = *p_;
    const size_t n = p.size;
    std::vector<float> w0(n), grad(n), w(n);
    float t[T_COUNT] = {};
    auto loss = [&]() { return (double)t[T_POLICY] + t[T_VALUE] - p.entropy * t[T_ENTROPY] + t[T_RANGE]; };
    p.gather(5, 0);
    CU(cudaMemcpy(w0.data(), p.w, n * 4, cudaMemcpyDeviceToHost));
    // Step away from the weights that played, to have old and new differ.
    w = w0;
    for (size_t i = 0; i < n; ++i) w[i] += 0.002f * gaussian(3, 7, (unsigned)i);
    const std::vector<float> here = w;
    CU(cudaMemcpy(p.w, here.data(), n * 4, cudaMemcpyHostToDevice));
    p.evaluate(t, true);
    CU(cudaMemcpy(grad.data(), p.g, n * 4, cudaMemcpyDeviceToHost));
    // Each part of the weights on its own, so that a large one cannot hide a wrong small one.
    std::vector<std::pair<size_t, size_t>> parts = {{p.spread_at, p.critic_at}};
    for (const Mlp* net : {&p.actor, &p.critic})
        for (const Mlp::Layer& a : net->layers) {
            parts.push_back({a.w, a.b});
            parts.push_back({a.b, a.b + a.out});
        }
    float worst = 0;
    for (auto& part : parts) {
        double norm = 0;
        for (size_t i = part.first; i < part.second; ++i) norm += (double)grad[i] * grad[i];
        norm = std::sqrt(norm);
        if (!(norm > 0)) { worst = 1e9f; break; }
        double best = 1e9;
        for (double h : {3e-2, 1e-2, 3e-3}) {  // too long is curved, too short drowns in rounding
            double f[2];
            for (int s = 0; s < 2; ++s) {
                w = here;
                for (size_t i = part.first; i < part.second; ++i) w[i] += (float)((s ? h : -h) * grad[i] / norm);
                CU(cudaMemcpy(p.w, w.data(), n * 4, cudaMemcpyHostToDevice));
                p.evaluate(t, false);
                f[s] = loss();
            }
            best = std::min(best, std::fabs((f[1] - f[0]) / (2 * h) / norm - 1));
        }
        worst = std::max(worst, (float)best);
    }
    CU(cudaMemcpy(p.w, w0.data(), n * 4, cudaMemcpyHostToDevice));
    return worst;
}
