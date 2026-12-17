#include "app/video.h"
#include <windows.h>

static std::string find_ffmpeg() {
    char buf[MAX_PATH];
    if (SearchPathA(nullptr, "ffmpeg.exe", nullptr, MAX_PATH, buf, nullptr)) return buf;
    // A terminal opened before ffmpeg was installed has an old PATH, so also
    // search the user's saved one.
    DWORD size = 32768;
    std::string path(size, '\0');
    if (RegGetValueA(HKEY_CURRENT_USER, "Environment", "Path", RRF_RT_REG_SZ | RRF_RT_REG_EXPAND_SZ, nullptr, &path[0], &size) == ERROR_SUCCESS &&
        SearchPathA(path.c_str(), "ffmpeg.exe", nullptr, MAX_PATH, buf, nullptr))
        return buf;
    return "";
}

std::string VideoWriter::open(const char* path, int w, int h, int fps) {
    if (w % 2 || h % 2) return "video width and height must be even";
    // The path goes through the command shell, so refuse characters it would act on.
    if (std::string(path).find_first_of("\"%&|<>^") != std::string::npos) return "video path contains unsupported characters";
    std::string exe = find_ffmpeg();
    if (exe.empty()) return "ffmpeg not found (winget install Gyan.FFmpeg)";
    char args[256];
    std::snprintf(args, sizeof args,
                  " -y -loglevel error -f rawvideo -pix_fmt rgb24 -s %dx%d -r %d -i - "
                  "-vf vflip -c:v libx264 -preset medium -crf 18 -pix_fmt yuv420p -movflags +faststart ", w, h, fps);
    std::string cmd = "\"\"" + exe + "\"" + args + "\"" + path + "\"\"";
    pipe_ = _popen(cmd.c_str(), "wb");
    bytes_ = (size_t)w * h * 3;
    return pipe_ ? "" : "could not start ffmpeg";
}

bool VideoWriter::frame(const unsigned char* rgb) { return pipe_ && std::fwrite(rgb, 1, bytes_, pipe_) == bytes_; }

std::string VideoWriter::close() {
    if (!pipe_) return "";
    int code = _pclose(pipe_);
    pipe_ = nullptr;
    return code == 0 ? "" : "ffmpeg failed to write the video";
}
