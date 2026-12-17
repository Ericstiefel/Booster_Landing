// Loads the photographs in assets/: JPEG through Windows' own decoder, and Radiance
// .hdr skies. Both exit with a message if a file is missing or damaged.
#pragma once
#include <string>
#include <vector>

struct Image { int w = 0, h = 0; std::vector<unsigned char> rgb; };     // top row first
struct HdrImage { int w = 0, h = 0; std::vector<float> rgb; };

Image load_jpg(const std::string& name);
HdrImage load_hdr(const std::string& name);

// Full path of a file that comes with the program: the folder that holds assets/ is the
// one the program is in, or one above it.
std::string data_path(const std::string& name);
