#pragma once
#include "render/gl.h"

struct Window {
    HWND hwnd = nullptr;
    HDC dc = nullptr;
    int width = 0, height = 0;
    bool open = true;
    bool down[256] = {};
    bool pressed[256] = {};       // went down since the last poll()
    float mouse_dx = 0, mouse_dy = 0, wheel = 0;  // drag (either button) since last poll

    void create(int w, int h, bool visible);
    void poll();
    void swap() { SwapBuffers(dc); }
};
