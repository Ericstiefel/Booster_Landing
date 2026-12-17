// Flies a handful of attempts on the processor, recording each. This is what the viewer
// uses, so watching needs no NVIDIA card. Training uses BatchSim instead.
#pragma once
#include "sim/agent.h"
#include "sim/recording.h"
#include <functional>

// `act` decides when cfg.autopilot is 3, from several threads at once. Same weather as
// environments 0..n-1 of a BatchSim reset with this seed.
std::vector<Recording> fly_attempts(const SimConfig& cfg, int n, unsigned seed, const std::function<Action(const Obs&)>& act);
