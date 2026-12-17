// Whole launches, flown on the processor and recorded.
#pragma once
#include "sim/recording.h"
#include "sim/stack.h"

struct LaunchRecording {
    LaunchConfig cfg;
    std::vector<StackState> frames;  // every second step; the last is the state when it ended

    float begin() const { return -cfg.stack.countdown; }  // s from T-0
    float end() const { return launch_clock(cfg, frames.back()); }
    StackState sample(float clock) const;  // interpolated, clamped to the recorded range
};

LaunchRecording fly_launch(const LaunchConfig& cfg, int id, unsigned seed);
std::vector<LaunchRecording> fly_launches(const LaunchConfig& cfg, int count, unsigned seed);  // on every core
