#include "render/window.h"
#include <windowsx.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

static int last_x, last_y;

static LRESULT CALLBACK proc(HWND h, UINT m, WPARAM w, LPARAM l) {
    Window* win = reinterpret_cast<Window*>(GetWindowLongPtrA(h, GWLP_USERDATA));
    if (win) switch (m) {
    case WM_CLOSE: win->open = false; return 0;
    case WM_SIZE: win->width = LOWORD(l); win->height = HIWORD(l); return 0;
    case WM_KILLFOCUS: std::memset(win->down, 0, sizeof win->down); return 0;
    case WM_KEYDOWN:
        if (w < 256) { if (!(l & (1 << 30))) win->pressed[w] = true; win->down[w] = true; }
        return 0;
    case WM_KEYUP: if (w < 256) win->down[w] = false; return 0;
    case WM_LBUTTONDOWN: case WM_RBUTTONDOWN:
        SetCapture(h); last_x = GET_X_LPARAM(l); last_y = GET_Y_LPARAM(l); return 0;
    case WM_LBUTTONUP: case WM_RBUTTONUP: ReleaseCapture(); return 0;
    case WM_MOUSEMOVE:
        if (w & (MK_LBUTTON | MK_RBUTTON)) {
            int x = GET_X_LPARAM(l), y = GET_Y_LPARAM(l);
            win->mouse_dx += x - last_x; win->mouse_dy += y - last_y;
            last_x = x; last_y = y;
        }
        return 0;
    case WM_MOUSEWHEEL: win->wheel += GET_WHEEL_DELTA_WPARAM(w) / 120.0f; return 0;
    }
    return DefWindowProcA(h, m, w, l);
}

void Window::create(int w, int h, bool visible) {
    SetProcessDPIAware();
    HINSTANCE inst = GetModuleHandleA(nullptr);
    WNDCLASSA wc = {};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = proc;
    wc.hInstance = inst;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.lpszClassName = "RocketLanding";
    RegisterClassA(&wc);
    RECT r = {0, 0, w, h};
    AdjustWindowRect(&r, WS_OVERLAPPEDWINDOW, FALSE);
    hwnd = CreateWindowA(wc.lpszClassName, "Rocket Landing", WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
                         r.right - r.left, r.bottom - r.top, nullptr, nullptr, inst, nullptr);
    dc = GetDC(hwnd);
    width = w; height = h;

    PIXELFORMATDESCRIPTOR pfd = {sizeof pfd, 1, PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER, PFD_TYPE_RGBA, 32};
    SetPixelFormat(dc, ChoosePixelFormat(dc, &pfd), &pfd);
    HGLRC tmp = wglCreateContext(dc);
    wglMakeCurrent(dc, tmp);
    typedef HGLRC(WINAPI * CreateCtx)(HDC, HGLRC, const int*);
    auto create_ctx = reinterpret_cast<CreateCtx>(wglGetProcAddress("wglCreateContextAttribsARB"));
    const int attr[] = {0x2091, 4, 0x2092, 6, 0x9126, 1, 0};  // 4.6 core profile
    HGLRC ctx = create_ctx ? create_ctx(dc, nullptr, attr) : nullptr;
    if (!ctx) give_up("This needs graphics hardware and a driver with OpenGL 4.6.\n\nUpdating the graphics driver often helps.");
    wglMakeCurrent(dc, ctx);
    wglDeleteContext(tmp);
    load_gl();
    typedef BOOL(WINAPI * SwapInterval)(int);
    if (auto si = reinterpret_cast<SwapInterval>(wglGetProcAddress("wglSwapIntervalEXT"))) si(1);

    SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(this));
    if (visible) ShowWindow(hwnd, SW_SHOW);
}

void Window::poll() {
    std::memset(pressed, 0, sizeof pressed);
    mouse_dx = mouse_dy = wheel = 0;
    MSG m;
    while (PeekMessageA(&m, nullptr, 0, 0, PM_REMOVE)) { TranslateMessage(&m); DispatchMessageA(&m); }
}
