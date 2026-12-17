// Flying the booster by hand, live. Controls are in player.h; keys in game.cpp.
#pragma once
#include "render/renderer.h"
#include "render/window.h"

// Plays until the person quits (false) or switches to watching the pilot (true).
// `cfg` sets the level and is updated if they change it.
bool run_game(SimConfig& cfg, unsigned seed, Window& win, Renderer& ren);
