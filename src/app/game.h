// The game: catch the booster, then the ship, by hand, with the trained agent to take over at
// any moment. The flying is in sim/play.h.
#pragma once
#include "learn/policy.h"
#include "render/renderer.h"
#include <string>

struct GameOptions {
    int level = 0, w = 1600, h = 900;
    unsigned seed = 1;
    const Checkpoint *booster = nullptr, *ship = nullptr;  // the agents; none: nobody to hand over to
    // For trying it out without a window: plays by a script of keys, "2:ENTER 5-7.5:LEFT", or
    // with "bot" by one that reads the display, into a video or up to one picture.
    const char *keys = nullptr, *video = nullptr, *shot = nullptr;
    float seconds = 60;
    int fps = 60;
};
int play_game(const GameOptions& o);  // the program's exit code
