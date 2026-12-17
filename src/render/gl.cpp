#include "render/gl.h"
#include <cstdio>
#include <cstdlib>
#include <string>

#define X(ret, name, args) ret (APIENTRY* name) args = nullptr;
GL_FUNCS(X)
#undef X

void give_up(const std::string& why) {
    std::fprintf(stderr, "Error: %s\n", why.c_str());
    if (!GetConsoleWindow()) std::exit(1);  // in the background
    DWORD ids[2];
    if (GetConsoleProcessList(ids, 2) <= 1)  // started by a double click: the console closes at once
        MessageBoxA(nullptr, why.c_str(), "Rocket Landing", MB_ICONERROR);
    std::exit(1);
}

void load_gl() {
#define X(ret, name, args) \
    name = reinterpret_cast<ret (APIENTRY*) args>(wglGetProcAddress(#name)); \
    if (!name) give_up("The graphics driver lacks the OpenGL function " #name ".\n\nUpdating it often helps.");
    GL_FUNCS(X)
#undef X
}

static GLuint compile(const char* name, GLenum type, const char* src) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        give_up(std::string("Shader '") + name + "' failed:\n" + log);
    }
    return s;
}

GLuint build_program(const char* name, const char* vs, const char* fs) {
    GLuint p = glCreateProgram();
    glAttachShader(p, compile(name, GL_VERTEX_SHADER, vs));
    glAttachShader(p, compile(name, GL_FRAGMENT_SHADER, fs));
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetProgramInfoLog(p, sizeof log, nullptr, log);
        give_up(std::string("Program '") + name + "' failed:\n" + log);
    }
    return p;
}
