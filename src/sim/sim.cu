#include "sim/sim.h"
#include "sim/craft.h"
#ifdef SHIP_AGENT
#include "sim/ship_player.h"
#else
#include "sim/player.h"
#endif
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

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
    store_obs(obs, n, i, Craft(c).observe(e));
}

__global__ void observe_kernel(const unsigned* w, float* obs, int n, SimConfig c) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) store_obs(obs, n, i, Craft(c).observe(load(w, n, i)));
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
    store_obs(obs, n, i, Craft(c).observe(e));
}

__global__ void advance_kernel(unsigned* w, const float* act, float* obs, float* rewards, int* dones,
                               BatchStats* stats, int n, SimConfig c, StartBank::View starts) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    EnvState e = load(w, n, i);
    Action a;
    for (int k = 0; k < ACT_COUNT; ++k) a.u[k] = act[(size_t)k * n + i];
    const Craft craft(c);
    StepResult r = craft.advance(e, a);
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
    store_obs(obs, n, i, craft.observe(e));
}

__global__ void step_kernel(unsigned* w, const float* act, int n, SimConfig c, int steps) {
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    EnvState e = load(w, n, i);
    if (c.scripted || c.autopilot == 1) {
        for (int s = 0; s < steps && e.outcome == RUNNING; ++s) step_env(c, e);
    } else {
        const Craft craft(c);
        Action a;
        for (int k = 0; k < ACT_COUNT; ++k) a.u[k] = act[(size_t)k * n + i];
        for (int s = 0; s < steps && e.outcome == RUNNING; ++s) craft.step(e, a);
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
void StartBank::keep(int flights, int capacity) {
    if (flights == view.flights && capacity == view.capacity && frames_) return;
    cudaFree(frames_);
    cudaFree(last_);
    CU(cudaMalloc(&frames_, (size_t)flights * capacity * sizeof(EnvState)));
    CU(cudaMalloc(&last_, flights * sizeof(int)));
    view.frames = frames_;
    view.last = last_;
    view.flights = flights;
    view.capacity = capacity;
}
#ifdef SHIP_AGENT
// What somebody playing might leave the agent with: steered here and there, then toward the
// tower, and taken over at any moment. Returns how many states it kept.
static int fly_by_hand(LaunchConfig l, unsigned seed, float every, EnvState* frames, int capacity) {
    set_ship_player(l);
    l.home.prop = kShipProp + 4000 - 16000 * uniform01(seed, 8, 0);  // full tanks well within the range
    const Descent d(l);
    EnvState e = ship_start(l, (int)(seed >> 8), seed);
    ShipFeel feel = {};
    ShipHands g;
    Stick k;
    const float wild = 60 * uniform01(seed, 8, 1) * uniform01(seed, 8, 2), early = uniform01(seed, 8, 4) < 0.2f ? 40 * uniform01(seed, 8, 5) : 1e9f;
    const float from = 70 * uniform01(seed, 8, 3) * uniform01(seed, 8, 6);
    float change = 0;
    int n = 0;
    while (e.outcome == RUNNING && n < capacity) {
        const float t = e.step * d.k.dt;
        if (t >= change) {
            change = t + 0.5f + 3 * uniform01(seed, 9, e.step);
            const ShipApproach at = read_ship(d, e, g.coming);
            const bool lost = t < wild;
            auto key = [&](float off, int c) { return lost ? floorf(3 * uniform01(seed, 10 + c, e.step)) - 1 : off > 6 ? -1.0f : off < -6 ? 1.0f : 0.0f; };
            const V3 east = l.site.east();
            const float flip = g.phase == HP_BELLY ? kFlipCarry : 0;
            k.x = key(at.off.x + flip * east.x, 0);
            k.y = key(at.off.y + flip * east.y, 1);
            k.trim = at.lined ? -1.0f : lost && uniform01(seed, 12, e.step) < 0.3f ? 1.0f : 0.0f;
            if (g.phase == HP_BELLY) k.trim = 0;
        }
        if (t > early) k.burn = true;
        step_ship_down(d, e, fly_ship(d, e, feel, k, g), feel);
        if (e.outcome != RUNNING || t < from + n * every) continue;
        EnvState& kept = frames[n++] = e;
        hand_over(d, kept);
        kept.touched = e.touched;
    }
    // The last moments of a wreck are past saving.
    return e.outcome == CAUGHT || n == capacity ? n : std::max(0, n - 20);
}

// The guidance only runs on the processor: fly there, on every core, then copy.
void StartBank::fill(const SimConfig& cfg, const std::vector<int>& levels, int flights, unsigned seed, float by_hand) {
    const int total = flights * (int)levels.size();
    const float every = kEvery * cfg.dt;
    const int capacity = (int)(HomeConfig().agent_time / every) + 2;
    std::vector<EnvState> frames((size_t)total * capacity);
    std::vector<int> last(total, -1);
    std::atomic<int> next{0};
    std::vector<std::thread> team;
    for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t) team.emplace_back([&] {
        for (int i; (i = next++) < total;) {
            SimConfig c = cfg;
            craft_level(c, levels[i / flights]);
            const LaunchConfig l = Craft::around(c);
            if (i % flights < by_hand * flights) {
                EnvState* to = &frames[(size_t)i * capacity];
                int n = 0;
                for (unsigned k = 0; n == 0; ++k) n = fly_by_hand(l, hash_u(seed, (unsigned)i, 18 + k), every, to, capacity);
                last[i] = n - 1;
                continue;
            }
            const std::vector<HomeFrame> all = fly_home(l, hash_u(seed, (unsigned)i, 17), 0);
            float from = -1;
            int n = 0;
            for (const HomeFrame& f : all) {
                if (from < 0 && (f.e.pos.z > l.home.agent_from || !(f.e.failed >> 3 & 1))) continue;
                if (from < 0) from = f.clock;
                if (f.e.outcome == CAUGHT) last[i] = n - 1;
                if (f.e.outcome != RUNNING || n == capacity) break;
                if (f.clock < from + n * every) continue;
                EnvState& e = frames[(size_t)i * capacity + n++] = f.e;
                e.step = (int)((f.clock - from) / cfg.dt + 0.5f);
            }
        }
    });
    for (std::thread& t : team) t.join();
    keep(total, capacity);
    CU(cudaMemcpy(frames_, frames.data(), frames.size() * sizeof(EnvState), cudaMemcpyHostToDevice));
    CU(cudaMemcpy(last_, last.data(), last.size() * sizeof(int), cudaMemcpyHostToDevice));
}
#else
// What somebody playing might leave the agent with: steered here and there, then toward the
// tower, and taken over at any moment. Returns how many states it kept.
static int fly_by_hand(const SimConfig& usual, unsigned seed, float every, EnvState* frames, int capacity) {
    SimConfig c = usual;
    set_player(c);
    c.vehicle.landing_prop -= 25000 * uniform01(seed, 8, 0);
    EnvState e = {};
    reset_env(c, e, (int)(seed >> 8), seed);
    Stick k;
    const float wild = 45 * uniform01(seed, 8, 1) * uniform01(seed, 8, 2), from = 60 * uniform01(seed, 8, 3) * uniform01(seed, 8, 6);
    const float early = uniform01(seed, 8, 4) < 0.2f ? 30 * uniform01(seed, 8, 5) : 1e9f;
    float change = 0;
    int n = 0;
    while (e.outcome == RUNNING && n < capacity) {
        const float t = e.step * c.dt;
        if (t >= change) {
            change = t + 0.5f + 3 * uniform01(seed, 9, e.step);
            const Approach at = read_approach(c, e, read_flight(c, e));
            const V3 off = pins_off(c.world, e);
            const bool lost = t < wild;
            auto key = [&](float x, int way) { return lost ? floorf(3 * uniform01(seed, 10 + way, e.step)) - 1 : x > 6 ? -1.0f : x < -6 ? 1.0f : 0.0f; };
            k.x = key(off.x, 0);
            k.y = key(off.y, 1);
            k.trim = at.lined ? -1.0f : lost && uniform01(seed, 12, e.step) < 0.3f ? 1.0f : 0.0f;
            if (e.phase == PH_COAST) k.trim = 0;
        }
        if (t > early) k.burn = true;
        step_env(c, e, player(c, e, k));
        if (e.outcome != RUNNING || t < from + n * every) continue;
        EnvState& kept = frames[n++] = e;
        kept.step = kept.starts = kept.relights = kept.lit = 0;
        kept.f.strain = kept.f.spun = kept.f.wear = kept.f.astray = 0;
        kept.f.peak[0] = kept.f.peak[1] = c.heat.ambient;
        for (int z = 0; z < kHeatZones; ++z) kept.f.peak[z >= 2] = maxf(kept.f.peak[z >= 2], kept.f.temp[z]);
        kept.time_limit = usual.max_time;
        kept.phase = PH_COAST;
    }
    // The last moments of a wreck are past saving.
    return e.outcome == CAUGHT || n == capacity ? n : std::max(0, n - 14);
}

void StartBank::fill(const SimConfig& cfg, const std::vector<int>& levels, int flights, unsigned seed, float by_hand) {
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
        keep(total, capacity);
        const size_t row = sim.capacity_ * sizeof(EnvState);  // one flight
        CU(cudaMemcpy2D(frames_ + k * flights * capacity, capacity * sizeof(EnvState), sim.rec_, row, row, flights, cudaMemcpyDeviceToDevice));
        last_kernel<<<(flights + kBlock - 1) / kBlock, kBlock>>>(sim.rec_, last_ + k * flights, flights, sim.capacity_, sim.frames_);
        CU(cudaGetLastError());
        const int mine = (int)(by_hand * flights);
        if (!mine) continue;
        // These are flown on the processor, on every core, in place of the first few.
        std::vector<EnvState> frames((size_t)mine * capacity);
        std::vector<int> last(mine, -1);
        std::atomic<int> next{0};
        std::vector<std::thread> team;
        for (unsigned t = 0; t < std::max(1u, std::thread::hardware_concurrency()); ++t) team.emplace_back([&] {
            for (int i; (i = next++) < mine;) {
                int n = 0;
                for (unsigned again = 0; n == 0; ++again) n = fly_by_hand(c, hash_u(seed, (unsigned)(i + k * flights), 18 + again), kEvery * c.dt, &frames[(size_t)i * capacity], capacity);
                last[i] = n - 1;
            }
        });
        for (std::thread& t : team) t.join();
        CU(cudaMemcpy(frames_ + k * flights * capacity, frames.data(), frames.size() * sizeof(EnvState), cudaMemcpyHostToDevice));
        CU(cudaMemcpy(last_ + k * flights, last.data(), last.size() * sizeof(int), cudaMemcpyHostToDevice));
    }
}
#endif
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
