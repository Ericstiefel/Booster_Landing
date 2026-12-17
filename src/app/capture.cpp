#include "app/capture.h"
#include <cstdio>

std::string save_shot(Renderer& ren) {
    CreateDirectoryA("captures", nullptr);
    char path[64];
    int n = 0;
    do std::snprintf(path, sizeof path, "captures/shot_%03d.png", n++);
    while (GetFileAttributesA(path) != INVALID_FILE_ATTRIBUTES);
    return std::string(ren.save_png(path) ? "Saved " : "Error: could not write ") + path;
}

// captures/NAME_date_time, without an extension.
static std::string new_name(const char* name) {
    CreateDirectoryA("captures", nullptr);
    char base[96];
    SYSTEMTIME t;
    GetLocalTime(&t);
    std::snprintf(base, sizeof base, "captures/%s_%04d%02d%02d_%02d%02d%02d_%03d", name, t.wYear, t.wMonth, t.wDay,
                  t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
    return base;
}

static std::string render_video(std::string cmd, const std::string& base) {
    char exe[MAX_PATH];
    GetModuleFileNameA(nullptr, exe, MAX_PATH);
    cmd += " --video " + base + ".mp4";
    STARTUPINFOA si = {sizeof si};
    PROCESS_INFORMATION pi = {};
    if (!CreateProcessA(exe, &cmd[0], nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi))
        return "Error: could not start the video export";
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return "Rendering " + base + ".mp4 in the background";
}

std::string start_capture(const Recording& rec) {
    const std::string base = new_name("attempt"), log = base + ".rlog", err = rec.save(log.c_str());
    if (!err.empty()) return "Error: " + err;
    return render_video("viewer --cam auto --replay " + log, base);
}

std::string start_capture(const char* name, const std::string& more) {
    return render_video(GetCommandLineA() + more, new_name(name));
}
