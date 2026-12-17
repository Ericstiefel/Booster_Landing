// Streams rendered frames to ffmpeg, which encodes them as H.264 MP4.
#pragma once
#include <cstdio>
#include <string>

class VideoWriter {
public:
    ~VideoWriter() { close(); }
    // Both return an empty string on success, otherwise what went wrong.
    std::string open(const char* path, int w, int h, int fps);
    std::string close();
    // RGB pixels, bottom row first (as OpenGL returns them).
    bool frame(const unsigned char* rgb);

private:
    FILE* pipe_ = nullptr;
    size_t bytes_ = 0;
};
