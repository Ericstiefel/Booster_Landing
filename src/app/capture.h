// Saving what is on screen, for the viewer and the game. Both return a message to show.
#pragma once
#include "render/renderer.h"
#include "sim/recording.h"

std::string save_shot(Renderer& ren);  // the current image, as captures/shot_NNN.png
// Saves the recording, then renders its video in a separate background process.
std::string start_capture(const Recording& rec);
// Renders a video the same way by starting this program again with the same options and `more`.
std::string start_capture(const char* name, const std::string& more);
