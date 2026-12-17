// Proximal policy optimisation on the GPU: plays the batch for a while, then improves
// the network from what happened, over and over.
#pragma once
#include "learn/policy.h"
#include "sim/sim.h"

struct PpoConfig {
    NetShape net;
    int steps      = 64;      // decisions per environment between updates
    int minibatch  = 65536;
    int epochs     = 4;       // passes over the data per update
    float gamma    = 0.999f;  // 20 decisions a second: what happens 35 s later counts half
    float lambda   = 0.96f;
    float clip     = 0.2f;
    float lr       = 5e-4f;   // starting point; from there it follows target_kl
    float critic_lr = 5e-4f;
    float target_kl = 0.01f;
    float entropy  = 0.002f;
    float max_grad = 1.0f;
    float reward_scale = 0.2f;
    float spread   = 0.5f;    // starting noise on throttles, gimbal and fins
    float min_spread = 0.05f;
};

struct PpoReport {
    float policy_loss = 0, value_loss = 0, entropy = 0, kl = 0, clipped = 0, lr = 0, spread = 0;
    float explained = 0;  // share of the returns' variance that the critic predicts
};

class Ppo {
public:
    // The simulation must outlive this, and needs SimConfig::autopilot = 0.
    Ppo(BatchSim& sim, const PpoConfig& cfg, unsigned seed = 1);
    ~Ppo();
    Ppo(const Ppo&) = delete;
    Ppo& operator=(const Ppo&) = delete;

    void collect();      // play cfg.steps decisions everywhere
    PpoReport update();  // learn from them
    // 1 = explore and change freely, as at the start; 0 = only refine what works.
    void set_boldness(float b);

    // Fills another simulation's actions with the best ones for its current
    // observations, without exploring.
    void act(BatchSim& other);

    Checkpoint checkpoint() const;
    void restore(const Checkpoint& c);

    // For the tests: compares the gradient of each part of the weights with the measured
    // slope of the loss along it. Returns the largest relative error.
    float check_gradient();

private:
    struct Impl;
    Impl* p_;
};
