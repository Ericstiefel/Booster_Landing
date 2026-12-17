#include "sim/sim.h"
#include "sim/env.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static constexpr int kWords = sizeof(EnvState) / 4;
static_assert(sizeof(EnvState) % 4 == 0, "EnvState must be made of 4-byte members");
static constexpr int kBlock = 256;

#define CU(x) do { cudaError_t e_ = (x); if (e_ != cudaSuccess) { \
    std::fprintf(stderr, "CUDA error %s at %s:%d\n", cudaGetErrorString(e_), __FILE__, __LINE__); \
    std::exit(1); } } while (0)

__device__ EnvState load(const unsigned* w, int n, int i) {
    EnvState e;
    unsigned* p = reinterpret_cast<unsigned*>(&e);
    for (int k = 0; k < kWords; ++k) p[k] = w[(size_t)k * n + i];
    return e;
}
__device__ void store(unsigned* w, int n, int i, const EnvState& e) {
    const unsigned* p = reinterpret_cast<const unsigned*>(&e);
    for (int k = 0; k < kWords; ++k) w[(size_t)k * n + i] = p[k];
}

__device__ void store_obs(float* obs, int n, int i, const Obs& o) {
    for (int k = 0; k < OBS_COUNT; ++k) obs[(size_t)k * n + i] = o.v[k];
}

// Begins an attempt from the bank, with gusts of its own.
__device__ void start_attempt(const StartBank::View& b, EnvState& e, unsigned seed) {
    int flight = 0, frame = 0;
    bool whole = uniform01(seed, 1, 0) < b.whole;
    for (int tries = 0; tries < 8; ++tries) {
        flight = min((int)(uniform01(seed, 2, tries) * b.flights), b.flights - 1);
        if (whole) break;
        int last = b.last[flight];
        if (last < 0) continue;
        int from = max(0, last - (int)(b.span / (StartBank::kEvery * 0.01f)));
        frame = min(from + (int)(uniform01(seed, 3, tries) * (last - from + 1)), last);
        break;
    }
    e = b.frames[(size_t)flight * b.capacity + frame];
    e.seed = seed;
    e.earned = 0;
}

__global__ void start_kernel(unsigned* w, float* obs, int n, SimConfig c, StartBank::View b, unsigned seed) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    EnvState e;
    start_attempt(b, e, hash_u(seed, i, 11));
    store(w, n, i, e);
    store_obs(obs, n, i, observe(c, e));
}

__global__ void observe_kernel(const unsigned* w, float* obs, int n, SimConfig c) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) store_obs(obs, n, i, observe(c, load(w, n, i)));
}

__global__ void last_kernel(const EnvState* frames, int* last, int flights, int capacity, int count) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= flights) return;
    last[i] = -1;
    for (int k = 0; k < count; ++k) {
        int o = frames[(size_t)i * capacity + k].outcome;
        if (o == RUNNING) continue;
        if (o == CAUGHT) last[i] = k - 1;
        break;
    }
}

__global__ void reset_kernel(unsigned* w, float* obs, int n, SimConfig c, unsigned seed) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    EnvState e;
    reset_env(c, e, c.scripted ? i % SC_COUNT : i, seed);
    store(w, n, i, e);
    store_obs(obs, n, i, observe(c, e));
}

__global__ void advance_kernel(unsigned* w, const float* act, float* obs, float* rewards, int* dones,
                               BatchStats* stats, int n, SimConfig c, StartBank::View starts) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    EnvState e = load(w, n, i);
    Action a;
    for (int k = 0; k < ACT_COUNT; ++k) a.u[k] = act[(size_t)k * n + i];
    StepResult r = advance_env(c, e, a);
    if (r.done) {
        float earned = e.earned, seconds = e.step * c.dt;
        if (starts.frames) start_attempt(starts, e, hash_u(e.seed, e.step, 13 + i));
        else next_attempt(c, e);
        atomicAdd((unsigned long long*)&stats->ended[r.done], 1ULL);
        atomicAdd(&stats->reward, (double)earned);
        atomicAdd(&stats->seconds, (double)seconds);
    }
    rewards[i] = r.reward;
    dones[i] = r.done;
    store(w, n, i, e);
    store_obs(obs, n, i, observe(c, e));
}

__global__ void step_kernel(unsigned* w, const float* act, int n, SimConfig c, int steps) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    EnvState e = load(w, n, i);
    if (c.scripted || c.autopilot == 1) {
        for (int s = 0; s < steps && e.outcome == RUNNING; ++s) step_env(c, e);
    } else {
        Action a;
        for (int k = 0; k < ACT_COUNT; ++k) a.u[k] = act[(size_t)k * n + i];
        for (int s = 0; s < steps && e.outcome == RUNNING; ++s) step_env(c, e, a);
    }
    store(w, n, i, e);
}

__global__ void capture_kernel(const unsigned* w, int n, const int* envs, int slots, EnvState* out, int capacity, int frame) {
    int s = blockIdx.x * blockDim.x + threadIdx.x;
    if (s < slots) out[(size_t)s * capacity + frame] = load(w, n, envs[s]);
}

BatchSim::BatchSim(int n, const SimConfig& cfg) : n_(n), cfg_(cfg) {
    CU(cudaMalloc(&words_, (size_t)n * sizeof(EnvState)));
    CU(cudaMalloc(&actions_, (size_t)n * sizeof(Action)));
    CU(cudaMemset(actions_, 0, (size_t)n * sizeof(Action)));
    CU(cudaMalloc(&obs_, (size_t)n * sizeof(Obs)));
    CU(cudaMalloc(&rewards_, (size_t)n * sizeof(float)));
    CU(cudaMalloc(&dones_, (size_t)n * sizeof(int)));
    CU(cudaMalloc(&stats_, sizeof(BatchStats)));
    reset();
}
BatchSim::~BatchSim() {
    free_recorder();
    cudaFree(obs_);
    cudaFree(rewards_);
    cudaFree(dones_);
    cudaFree(stats_);
    cudaFree(words_);
    cudaFree(actions_);
}

void BatchSim::reset(unsigned seed) {
    reset_kernel<<<(n_ + kBlock - 1) / kBlock, kBlock>>>(words_, obs_, n_, cfg_, seed);
    CU(cudaGetLastError());
    CU(cudaMemset(rewards_, 0, (size_t)n_ * sizeof(float)));
    CU(cudaMemset(dones_, 0, (size_t)n_ * sizeof(int)));
    CU(cudaMemset(stats_, 0, sizeof(BatchStats)));
    frames_ = 0;
    if (slots_) capture();
}
void BatchSim::advance() {
    advance_kernel<<<(n_ + kBlock - 1) / kBlock, kBlock>>>(words_, actions_, obs_, rewards_, dones_, stats_, n_, cfg_, starts_);
    CU(cudaGetLastError());
}
void BatchSim::start_from(const StartBank& bank, unsigned seed) {
    starts_ = bank.view;
    start_kernel<<<(n_ + kBlock - 1) / kBlock, kBlock>>>(words_, obs_, n_, cfg_, starts_, seed);
    CU(cudaGetLastError());
    CU(cudaMemset(stats_, 0, sizeof(BatchStats)));
}
void BatchSim::observe() {
    observe_kernel<<<(n_ + kBlock - 1) / kBlock, kBlock>>>(words_, obs_, n_, cfg_);
    CU(cudaGetLastError());
}

StartBank::~StartBank() {
    cudaFree(frames_);
    cudaFree(last_);
}
void StartBank::fill(const SimConfig& cfg, const std::vector<int>& levels, int flights, unsigned seed) {
    const int total = flights * (int)levels.size();
    int capacity = 0;  // frames for the level with the longest flights
    for (int l : levels) {
        SimConfig c = cfg;
        set_level(c, l);
        capacity = std::max(capacity, (int)std::ceil(c.max_time / c.dt) / kEvery + 3);
    }
    for (size_t k = 0; k < levels.size(); ++k) {
        SimConfig c = cfg;
        set_level(c, levels[k]);
        c.autopilot = 1;
        BatchSim sim(flights, c);
        sim.reset(hash_u(seed, (unsigned)k, 17));
        std::vector<int> envs(flights);
        for (int i = 0; i < flights; ++i) envs[i] = i;
        sim.record(envs, kEvery);
        sim.step((int)std::ceil(c.max_time / c.dt) + 1);
        if (total != view.flights || capacity != view.capacity || !frames_) {
            cudaFree(frames_);
            cudaFree(last_);
            CU(cudaMalloc(&frames_, (size_t)total * capacity * sizeof(EnvState)));
            CU(cudaMalloc(&last_, total * sizeof(int)));
            view.frames = frames_;
            view.last = last_;
            view.flights = total;
            view.capacity = capacity;
        }
        const size_t row = sim.capacity_ * sizeof(EnvState);  // one flight
        CU(cudaMemcpy2D(frames_ + k * flights * capacity, capacity * sizeof(EnvState), sim.rec_, row, row, flights, cudaMemcpyDeviceToDevice));
        last_kernel<<<(flights + kBlock - 1) / kBlock, kBlock>>>(sim.rec_, last_ + k * flights, flights, sim.capacity_, sim.frames_);
        CU(cudaGetLastError());
    }
}
std::vector<Obs> BatchSim::read_observations() const {
    std::vector<float> t((size_t)n_ * OBS_COUNT);
    CU(cudaMemcpy(t.data(), obs_, t.size() * sizeof(float), cudaMemcpyDeviceToHost));
    std::vector<Obs> out(n_);
    for (int i = 0; i < n_; ++i)
        for (int k = 0; k < OBS_COUNT; ++k) out[i].v[k] = t[(size_t)k * n_ + i];
    return out;
}
std::vector<Action> BatchSim::read_actions() const {
    std::vector<float> t((size_t)n_ * ACT_COUNT);
    CU(cudaMemcpy(t.data(), actions_, t.size() * sizeof(float), cudaMemcpyDeviceToHost));
    std::vector<Action> out(n_);
    for (int i = 0; i < n_; ++i)
        for (int k = 0; k < ACT_COUNT; ++k) out[i].u[k] = t[(size_t)k * n_ + i];
    return out;
}
std::vector<StepResult> BatchSim::read_results() const {
    std::vector<float> r(n_);
    std::vector<int> d(n_);
    CU(cudaMemcpy(r.data(), rewards_, r.size() * sizeof(float), cudaMemcpyDeviceToHost));
    CU(cudaMemcpy(d.data(), dones_, d.size() * sizeof(int), cudaMemcpyDeviceToHost));
    std::vector<StepResult> out(n_);
    for (int i = 0; i < n_; ++i) { out[i].reward = r[i]; out[i].done = d[i]; }
    return out;
}
BatchStats BatchSim::stats() {
    BatchStats s;
    CU(cudaMemcpy(&s, stats_, sizeof s, cudaMemcpyDeviceToHost));
    CU(cudaMemset(stats_, 0, sizeof s));
    return s;
}
void BatchSim::step(int steps) {
    while (steps > 0) {
        int k = slots_ ? std::min(steps, until_) : steps;
        step_kernel<<<(n_ + kBlock - 1) / kBlock, kBlock>>>(words_, actions_, n_, cfg_, k);
        CU(cudaGetLastError());
        steps -= k;
        if (slots_ && (until_ -= k) == 0) capture();
    }
}

void BatchSim::free_recorder() {
    cudaFree(rec_envs_);
    cudaFree(rec_);
    rec_envs_ = nullptr;
    rec_ = nullptr;
    slots_ = 0;
}
void BatchSim::record(const std::vector<int>& envs, int every) {
    free_recorder();
    if (envs.empty()) return;
    for (int i : envs) if (i < 0 || i >= n_ || every < 1) {
        std::fprintf(stderr, "BatchSim::record: bad environment or spacing\n");
        std::exit(1);
    }
    slots_ = (int)envs.size();
    every_ = every;
    capacity_ = (int)std::ceil(cfg_.max_time / cfg_.dt) / every + 3;
    CU(cudaMalloc(&rec_envs_, envs.size() * sizeof(int)));
    CU(cudaMemcpy(rec_envs_, envs.data(), envs.size() * sizeof(int), cudaMemcpyHostToDevice));
    CU(cudaMalloc(&rec_, envs.size() * capacity_ * sizeof(EnvState)));
    frames_ = 0;
    capture();
}
void BatchSim::capture() {
    until_ = every_;
    if (frames_ == capacity_) return;  // every attempt has timed out by now
    capture_kernel<<<(slots_ + kBlock - 1) / kBlock, kBlock>>>(words_, n_, rec_envs_, slots_, rec_, capacity_, frames_++);
    CU(cudaGetLastError());
}
Recording BatchSim::recording(int slot) const {
    Recording r;
    r.cfg = cfg_;
    if (slot < 0 || slot >= slots_) return r;
    r.frames.resize(frames_);
    CU(cudaMemcpy(r.frames.data(), rec_ + (size_t)slot * capacity_, frames_ * sizeof(EnvState), cudaMemcpyDeviceToHost));
    // Finished environments are frozen, so drop the repeats after the result.
    for (size_t i = 0; i < r.frames.size(); ++i)
        if (r.frames[i].outcome != RUNNING) { r.frames.resize(i + 1); break; }
    return r;
}
void BatchSim::set_actions(const std::vector<Action>& a) {
    if ((int)a.size() != n_) {
        std::fprintf(stderr, "BatchSim::set_actions: need one action per environment\n");
        std::exit(1);
    }
    std::vector<float> t((size_t)n_ * ACT_COUNT);
    for (int i = 0; i < n_; ++i)
        for (int k = 0; k < ACT_COUNT; ++k) t[(size_t)k * n_ + i] = a[i].u[k];
    CU(cudaMemcpy(actions_, t.data(), t.size() * sizeof(float), cudaMemcpyHostToDevice));
}
void BatchSim::sync() const { CU(cudaDeviceSynchronize()); }

EnvState BatchSim::read(int i) const {
    EnvState e;
    CU(cudaMemcpy2D(&e, 4, words_ + i, (size_t)n_ * 4, 4, kWords, cudaMemcpyDeviceToHost));
    return e;
}
std::vector<EnvState> BatchSim::read_all() const {
    std::vector<unsigned> w((size_t)n_ * kWords);
    CU(cudaMemcpy(w.data(), words_, w.size() * 4, cudaMemcpyDeviceToHost));
    std::vector<EnvState> out(n_);
    for (int i = 0; i < n_; ++i) {
        unsigned tmp[kWords];
        for (int k = 0; k < kWords; ++k) tmp[k] = w[(size_t)k * n_ + i];
        std::memcpy(&out[i], tmp, sizeof(EnvState));
    }
    return out;
}
