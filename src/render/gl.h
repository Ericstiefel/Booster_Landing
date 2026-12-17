// Minimal OpenGL 4.6 loader: only the functions this project uses.
#pragma once
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <GL/gl.h>
#include <cstddef>
#include <string>

// Reports a problem where it will be seen, and quits.
[[noreturn]] void give_up(const std::string& why);

typedef char GLchar;
typedef ptrdiff_t GLsizeiptr;

#define GL_FUNCS(X) \
 X(GLuint, glCreateShader, (GLenum)) \
 X(void, glShaderSource, (GLuint, GLsizei, const GLchar* const*, const GLint*)) \
 X(void, glCompileShader, (GLuint)) \
 X(void, glGetShaderiv, (GLuint, GLenum, GLint*)) \
 X(void, glGetShaderInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*)) \
 X(GLuint, glCreateProgram, (void)) \
 X(void, glAttachShader, (GLuint, GLuint)) \
 X(void, glLinkProgram, (GLuint)) \
 X(void, glGetProgramiv, (GLuint, GLenum, GLint*)) \
 X(void, glGetProgramInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*)) \
 X(void, glUseProgram, (GLuint)) \
 X(GLint, glGetUniformLocation, (GLuint, const GLchar*)) \
 X(void, glUniform1i, (GLint, GLint)) \
 X(void, glUniform1f, (GLint, GLfloat)) \
 X(void, glUniform1fv, (GLint, GLsizei, const GLfloat*)) \
 X(void, glUniform2f, (GLint, GLfloat, GLfloat)) \
 X(void, glUniform3f, (GLint, GLfloat, GLfloat, GLfloat)) \
 X(void, glUniform4f, (GLint, GLfloat, GLfloat, GLfloat, GLfloat)) \
 X(void, glUniform3fv, (GLint, GLsizei, const GLfloat*)) \
    X(void, glUniform2fv, (GLint, GLsizei, const GLfloat*)) \
    X(void, glUniform4fv, (GLint, GLsizei, const GLfloat*)) \
 X(void, glUniformMatrix3fv, (GLint, GLsizei, GLboolean, const GLfloat*)) \
 X(void, glUniformMatrix4fv, (GLint, GLsizei, GLboolean, const GLfloat*)) \
 X(void, glGenVertexArrays, (GLsizei, GLuint*)) \
 X(void, glBindVertexArray, (GLuint)) \
 X(void, glGenBuffers, (GLsizei, GLuint*)) \
 X(void, glBindBuffer, (GLenum, GLuint)) \
 X(void, glBufferData, (GLenum, GLsizeiptr, const void*, GLenum)) \
 X(void, glEnableVertexAttribArray, (GLuint)) \
 X(void, glVertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*)) \
 X(void, glGenFramebuffers, (GLsizei, GLuint*)) \
 X(void, glBindFramebuffer, (GLenum, GLuint)) \
 X(void, glDeleteFramebuffers, (GLsizei, const GLuint*)) \
 X(void, glFramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint)) \
 X(void, glGenRenderbuffers, (GLsizei, GLuint*)) \
 X(void, glBindRenderbuffer, (GLenum, GLuint)) \
 X(void, glDeleteRenderbuffers, (GLsizei, const GLuint*)) \
 X(void, glRenderbufferStorageMultisample, (GLenum, GLsizei, GLenum, GLsizei, GLsizei)) \
 X(void, glFramebufferRenderbuffer, (GLenum, GLenum, GLenum, GLuint)) \
 X(GLenum, glCheckFramebufferStatus, (GLenum)) \
 X(void, glBlitFramebuffer, (GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum)) \
 X(void, glActiveTexture, (GLenum)) \
 X(void, glGenerateMipmap, (GLenum)) \
 X(void, glClipControl, (GLenum, GLenum))

#define X(ret, name, args) extern ret (APIENTRY* name) args;
GL_FUNCS(X)
#undef X

#define GL_FRAGMENT_SHADER 0x8B30
#define GL_VERTEX_SHADER 0x8B31
#define GL_COMPILE_STATUS 0x8B81
#define GL_LINK_STATUS 0x8B82
#define GL_ARRAY_BUFFER 0x8892
#define GL_ELEMENT_ARRAY_BUFFER 0x8893
#define GL_STATIC_DRAW 0x88E4
#define GL_STREAM_DRAW 0x88E0
#define GL_FRAMEBUFFER 0x8D40
#define GL_READ_FRAMEBUFFER 0x8CA8
#define GL_DRAW_FRAMEBUFFER 0x8CA9
#define GL_RENDERBUFFER 0x8D41
#define GL_COLOR_ATTACHMENT0 0x8CE0
#define GL_DEPTH_ATTACHMENT 0x8D00
#define GL_FRAMEBUFFER_COMPLETE 0x8CD5
#define GL_RGBA16F 0x881A
#define GL_R8 0x8229
#define GL_RGB16F 0x881B
#define GL_SRGB8 0x8C41
#define GL_MIRRORED_REPEAT 0x8370
#define GL_TEXTURE_MAX_ANISOTROPY 0x84FE
#define GL_RG 0x8227
#define GL_RG32F 0x8230
#define GL_DEPTH_COMPONENT32F 0x8CAC
#define GL_TEXTURE0 0x84C0
#define GL_TEXTURE1 0x84C1
#define GL_CLAMP_TO_EDGE 0x812F
#define GL_CLAMP_TO_BORDER 0x812D
#define GL_TEXTURE_COMPARE_MODE 0x884C
#define GL_TEXTURE_COMPARE_FUNC 0x884D
#define GL_COMPARE_REF_TO_TEXTURE 0x884E
#define GL_MULTISAMPLE 0x809D
#define GL_ZERO_TO_ONE 0x935F
#define GL_LOWER_LEFT 0x8CA1

void load_gl();
GLuint build_program(const char* name, const char* vs, const char* fs);
