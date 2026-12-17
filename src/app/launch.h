// Watching whole flights: launch, staging, the booster's return and the ship's mission.
// Cameras, telemetry, window, video and screenshots.
#pragma once
#include "render/renderer.h"
#include "sim/mission.h"

enum Follow { FOLLOW_AUTO, FOLLOW_BOOSTER, FOLLOW_SHIP };

struct LaunchView {
    int pick = 0, cam = -1, w = 1600, h = 900, fps = 60;
    int follow = FOLLOW_AUTO;
    float time = 0, speed = 1;   // time: s from T-0
    bool overlay = true, film = false;  // film: the short one, with the best of the flight
    unsigned seed = 1;
    const char *shot = nullptr, *video = nullptr;
    Camera free_cam;
    Lander lander;               // lands the booster; empty for the hand-written pilot
    Lander ship_lander;          // and the ship; empty for its guidance
};

constexpr int kLaunches = 12;  // how many to fly and step through with N and P

int run_launch(const LaunchConfig& cfg, const LaunchView& view);  // the program's exit code
