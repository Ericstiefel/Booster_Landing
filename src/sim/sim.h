// Batch of environments living on the GPU.
#pragma once
#include "sim/agent.h"
#include "sim/recording.h"
#include <vector>

// Attempts that have ended since the last stats() call.
struct BatchStats {
    long long ended[OUTCOME_COUNT] = {};  // by Outcome
    double reward = 0, seconds = 0;       // totals over those attempts
    long long attempts() const { long long n = 0; for (long long k : ended) n += k; return n; }
};

// Moments from flights of the reference pilot (for the ship, of its guidance), kept on the GPU as places for attempts
// to begin. Only the situation is taken over, nothing about what the pilot did next.
class StartBank {
public:
    StartBank() = default;
    ~StartBank();
    StartBank(const StartBank&) = delete;
    StartBank& operator=(const StartBank&) = delete;
    // Flies `flights` of each listed level and keeps the state every half second. by_hand: the
    // share of the flights that a person made a mess of, so that the agent can take over from one.
    void fill(const SimConfig& cfg, const std::vector<int>& levels, int flights, unsigned seed, float by_hand = 0);

    struct View {
        const EnvState* frames = nullptr;  // device, [flight * capacity + frame]
        const int* last = nullptr;         // device, last frame before the catch, or -1 if not caught
        int flights = 0, capacity = 0;
        float span = 0;   // frames: start at most this long before the catch
        float whole = 1;  // share of attempts flown from the very start instead
    };
    View view;
    static constexpr int kEvery = 50;  // steps between frames

private:
    void keep(int flights, int capacity);  // makes room
    EnvState* frames_ = nullptr;
    int* last_ = nullptr;
};

class BatchSim {
public:
    BatchSim(int n, const SimConfig& cfg);
    ~BatchSim();
    BatchSim(const BatchSim&) = delete;
    BatchSim& operator=(const BatchSim&) = delete;

    // Scripted: environment i runs scenario i % SC_COUNT. Otherwise every
    // environment starts at the spawn point with its own weather.
    void reset(unsigned seed = 1);
    void step(int steps = 1);

    // Used when SimConfig::autopilot is 0, and held until changed. The device
    // array has action k of environment i at [k * n + i].
    void set_actions(const std::vector<Action>& a);
    float* actions() { return actions_; }

    // For learning: one decision everywhere, held for action_repeat steps. Attempts
    // that end are scored, then restarted at once with new weather; their
    // observation is already the new attempt's first. Recording only covers step().
    void advance();
    // Attempts begin from the bank instead (it must outlive this). Restarts all of them.
    void start_from(const StartBank& bank, unsigned seed);
    // Change where new attempts begin, leaving the running ones alone.
    void set_starts(const StartBank& bank) { starts_ = bank.view; }
    void observe();  // refresh observations(); advance() does it by itself, step() does not
    const float* observations() const { return obs_; }  // device, [k * n + i], k < OBS_COUNT
    const float* rewards() const { return rewards_; }   // device, [i]
    const int* dones() const { return dones_; }         // device, [i]: 0, or the Outcome
    std::vector<Obs> read_observations() const;
    std::vector<Action> read_actions() const;
    std::vector<StepResult> read_results() const;
    BatchStats stats();  // and starts counting again

    EnvState read(int i) const;
    std::vector<EnvState> read_all() const;
    void sync() const;

    // Record the listed environments every `every` steps, starting now. Frames
    // stay on the GPU until recording() is called. reset() starts them over.
    void record(const std::vector<int>& envs, int every = 2);
    Recording recording(int slot) const;  // slot = index into the list above

    int size() const { return n_; }
    const SimConfig& config() const { return cfg_; }

private:
    friend class StartBank;
    void capture();
    void free_recorder();

    int n_;
    SimConfig cfg_;
    StartBank::View starts_;
    int slots_ = 0, every_ = 0, until_ = 0, frames_ = 0, capacity_ = 0;
    int* rec_envs_ = nullptr;        // device: environment of each slot
    EnvState* rec_ = nullptr;        // device: [slot * capacity + frame]
    float* actions_ = nullptr;       // device
    float *obs_ = nullptr, *rewards_ = nullptr;
    int* dones_ = nullptr;
    BatchStats* stats_ = nullptr;    // device
    unsigned* words_ = nullptr;      // device memory, word k of env i at [k * n + i]
};
