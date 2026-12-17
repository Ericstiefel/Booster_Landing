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

std::string start_capture(const Recording& rec) {
    CreateDirectoryA("captures", nullptr);
    char base[64], log[80], exe[MAX_PATH];
    SYSTEMTIME t;
    GetLocalTime(&t);
    std::snprintf(base, sizeof base, "captures/attempt_%04d%02d%02d_%02d%02d%02d_%03d", t.wYear, t.wMonth, t.wDay,
                  t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
    std::snprintf(log, sizeof log, "%s.rlog", base);
    std::string err = rec.save(log);
    if (!err.empty()) return "Error: " + err;
    GetModuleFileNameA(nullptr, exe, MAX_PATH);
    std::string cmd = std::string("\"") + exe + "\" --cam auto --replay " + log + " --video " + base + ".mp4";
    STARTUPINFOA si = {sizeof si};
    PROCESS_INFORMATION pi = {};
    if (!CreateProcessA(exe, &cmd[0], nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi))
        return "Error: could not start the video export";
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return std::string("Rendering ") + base + ".mp4 in the background";
}
