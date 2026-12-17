#include "render/gl.h"
#include <cstdio>
#include <cstdlib>

#define X(ret, name, args) ret (APIENTRY* name) args = nullptr;
GL_FUNCS(X)
#undef X

void load_gl() {
#define X(ret, name, args) \
    name = reinterpret_cast<ret (APIENTRY*) args>(wglGetProcAddress(#name)); \
    if (!name) { std::fprintf(stderr, "Missing OpenGL function %s\n", #name); std::exit(1); }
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
        std::fprintf(stderr, "Shader '%s' failed:\n%s\n", name, log);
        std::exit(1);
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
        std::fprintf(stderr, "Program '%s' failed:\n%s\n", name, log);
        std::exit(1);
    }
    return p;
}
