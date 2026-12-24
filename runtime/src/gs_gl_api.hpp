// SPDX-License-Identifier: GPL-3.0-or-later
// The OpenGL 3.3 core entry points of the GS host backend, declared here (types, constants, function pointer table) so that the library
// needs no GL header and no link-time dependency: the functions are loaded from the context that is current (see gs_gl_ctx.hpp).
#pragma once

#include <cstddef>
#include <cstdint>

namespace ps2rt {
namespace gl {

using GLenum = unsigned int;
using GLuint = unsigned int;
using GLint = int;
using GLsizei = int;
using GLboolean = unsigned char;
using GLbitfield = unsigned int;
using GLfloat = float;
using GLchar = char;
using GLsizeiptr = std::ptrdiff_t;
using GLintptr = std::ptrdiff_t;

enum : GLenum {
  FALSE_ = 0, TRUE_ = 1,
  DEPTH_BUFFER_BIT = 0x100, COLOR_BUFFER_BIT = 0x4000,
  POINTS = 0, LINES = 1, TRIANGLES = 4, TRIANGLE_STRIP = 5,
  NEVER = 0x200, LESS = 0x201, EQUAL = 0x202, LEQUAL = 0x203, GREATER = 0x204, NOTEQUAL = 0x205, GEQUAL = 0x206, ALWAYS = 0x207,
  ZERO = 0, ONE = 1, SRC_ALPHA = 0x302, ONE_MINUS_SRC_ALPHA = 0x303, DST_ALPHA = 0x304, ONE_MINUS_DST_ALPHA = 0x305,
  CONSTANT_ALPHA = 0x8003, ONE_MINUS_CONSTANT_ALPHA = 0x8004, SRC1_ALPHA = 0x8589, ONE_MINUS_SRC1_ALPHA = 0x88FB,
  FUNC_ADD = 0x8006, FUNC_SUBTRACT = 0x800A, FUNC_REVERSE_SUBTRACT = 0x800B,
  FRONT_AND_BACK = 0x408,
  BLEND = 0xBE2, DEPTH_TEST = 0xB71, SCISSOR_TEST = 0xC11, CULL_FACE = 0xB44, DITHER = 0xBD0,
  UNPACK_ALIGNMENT = 0xCF5, PACK_ALIGNMENT = 0xD05, UNPACK_ROW_LENGTH = 0xCF2, PACK_ROW_LENGTH = 0xD02,
  UNSIGNED_BYTE = 0x1401, UNSIGNED_INT = 0x1405, FLOAT = 0x1406,
  DEPTH_COMPONENT = 0x1902, RGBA = 0x1908,
  TEXTURE_2D = 0xDE1, TEXTURE_MIN_FILTER = 0x2801, TEXTURE_MAG_FILTER = 0x2800, TEXTURE_WRAP_S = 0x2802, TEXTURE_WRAP_T = 0x2803,
  NEAREST = 0x2600, CLAMP_TO_EDGE = 0x812F,
  RGBA8 = 0x8058, DEPTH_COMPONENT32F = 0x8CAC, R16UI = 0x8234, R32UI = 0x8236, R32F = 0x822E, RED = 0x1903, RED_INTEGER = 0x8D94, UNSIGNED_SHORT = 0x1403,
  TEXTURE0 = 0x84C0,
  FRAMEBUFFER = 0x8D40, READ_FRAMEBUFFER = 0x8CA8, DRAW_FRAMEBUFFER = 0x8CA9,
  COLOR_ATTACHMENT0 = 0x8CE0, DEPTH_ATTACHMENT = 0x8D00, FRAMEBUFFER_COMPLETE = 0x8CD5,
  ARRAY_BUFFER = 0x8892, UNIFORM_BUFFER = 0x8A11, STREAM_DRAW = 0x88E0, DYNAMIC_DRAW = 0x88E8,
  FRAGMENT_SHADER = 0x8B30, VERTEX_SHADER = 0x8B31, COMPILE_STATUS = 0x8B81, LINK_STATUS = 0x8B82, INFO_LOG_LENGTH = 0x8B84,
  VERSION = 0x1F02, RENDERER = 0x1F01, NO_ERROR_ = 0,
  NONE_ = 0, BACK_LEFT = 0x0402,
  MAJOR_VERSION = 0x821B, MINOR_VERSION = 0x821C,
  STENCIL_BUFFER_BIT = 0x400,
};

#define PS2RT_GL_FUNCS(X)                                                                                                         \
  X(const unsigned char*, GetString, (GLenum))                                                                                    \
  X(GLenum, GetError, ())                                                                                                         \
  X(void, GetIntegerv, (GLenum, GLint*))                                                                                          \
  X(void, Enable, (GLenum))                                                                                                       \
  X(void, Disable, (GLenum))                                                                                                      \
  X(void, Viewport, (GLint, GLint, GLsizei, GLsizei))                                                                             \
  X(void, Scissor, (GLint, GLint, GLsizei, GLsizei))                                                                              \
  X(void, Clear, (GLbitfield))                                                                                                    \
  X(void, ClearColor, (GLfloat, GLfloat, GLfloat, GLfloat))                                                                       \
  X(void, ClearDepth, (double))                                                                                                   \
  X(void, ColorMask, (GLboolean, GLboolean, GLboolean, GLboolean))                                                                \
  X(void, DepthMask, (GLboolean))                                                                                                 \
  X(void, DepthFunc, (GLenum))                                                                                                    \
  X(void, BlendFuncSeparate, (GLenum, GLenum, GLenum, GLenum))                                                                    \
  X(void, BlendEquationSeparate, (GLenum, GLenum))                                                                                \
  X(void, BlendColor, (GLfloat, GLfloat, GLfloat, GLfloat))                                                                       \
  X(void, GenTextures, (GLsizei, GLuint*))                                                                                        \
  X(void, DeleteTextures, (GLsizei, const GLuint*))                                                                               \
  X(void, BindTexture, (GLenum, GLuint))                                                                                          \
  X(void, TexImage2D, (GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*))                               \
  X(void, TexSubImage2D, (GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void*))                            \
  X(void, TexParameteri, (GLenum, GLenum, GLint))                                                                                 \
  X(void, ActiveTexture, (GLenum))                                                                                                \
  X(void, GenFramebuffers, (GLsizei, GLuint*))                                                                                    \
  X(void, DeleteFramebuffers, (GLsizei, const GLuint*))                                                                           \
  X(void, BindFramebuffer, (GLenum, GLuint))                                                                                      \
  X(void, FramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint))                                                          \
  X(GLenum, CheckFramebufferStatus, (GLenum))                                                                                     \
  X(void, ReadPixels, (GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void*))                                                    \
  X(void, PixelStorei, (GLenum, GLint))                                                                                           \
  X(void, CopyTexSubImage2D, (GLenum, GLint, GLint, GLint, GLint, GLint, GLsizei, GLsizei))                                    \
  X(void, ReadBuffer, (GLenum))                                                                                                   \
  X(void, DrawBuffers, (GLsizei, const GLenum*))                                                                                  \
  X(void, BlitFramebuffer, (GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLint, GLbitfield, GLenum))                          \
  X(void, GenBuffers, (GLsizei, GLuint*))                                                                                         \
  X(void, DeleteBuffers, (GLsizei, const GLuint*))                                                                                \
  X(void, BindBuffer, (GLenum, GLuint))                                                                                           \
  X(void, BindBufferBase, (GLenum, GLuint, GLuint))                                                                               \
  X(void, BufferData, (GLenum, GLsizeiptr, const void*, GLenum))                                                                  \
  X(void, BufferSubData, (GLenum, GLintptr, GLsizeiptr, const void*))                                                             \
  X(void, GenVertexArrays, (GLsizei, GLuint*))                                                                                    \
  X(void, BindVertexArray, (GLuint))                                                                                              \
  X(void, EnableVertexAttribArray, (GLuint))                                                                                      \
  X(void, VertexAttribPointer, (GLuint, GLint, GLenum, GLboolean, GLsizei, const void*))                                          \
  X(void, DrawArrays, (GLenum, GLint, GLsizei))                                                                                   \
  X(GLuint, CreateShader, (GLenum))                                                                                               \
  X(void, ShaderSource, (GLuint, GLsizei, const GLchar* const*, const GLint*))                                                    \
  X(void, CompileShader, (GLuint))                                                                                                \
  X(void, GetShaderiv, (GLuint, GLenum, GLint*))                                                                                  \
  X(void, GetShaderInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*))                                                                 \
  X(void, DeleteShader, (GLuint))                                                                                                 \
  X(GLuint, CreateProgram, ())                                                                                                    \
  X(void, AttachShader, (GLuint, GLuint))                                                                                         \
  X(void, BindAttribLocation, (GLuint, GLuint, const GLchar*))                                                                    \
  X(void, BindFragDataLocationIndexed, (GLuint, GLuint, GLuint, const GLchar*))                                                   \
  X(void, LinkProgram, (GLuint))                                                                                                  \
  X(void, GetProgramiv, (GLuint, GLenum, GLint*))                                                                                 \
  X(void, GetProgramInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*))                                                                \
  X(void, UseProgram, (GLuint))                                                                                                   \
  X(GLint, GetUniformLocation, (GLuint, const GLchar*))                                                                           \
  X(GLuint, GetUniformBlockIndex, (GLuint, const GLchar*))                                                                        \
  X(void, UniformBlockBinding, (GLuint, GLuint, GLuint))                                                                          \
  X(void, Uniform1i, (GLint, GLint))                                                                                              \
  X(void, Uniform2i, (GLint, GLint, GLint))                                                                                       \
  X(void, Uniform4i, (GLint, GLint, GLint, GLint, GLint))                                                                         \
  X(void, Uniform4f, (GLint, GLfloat, GLfloat, GLfloat, GLfloat))                                                                 \
  X(void, Flush, ())                                                                                                              \
  X(void, Finish, ())

struct Funcs {
#define X(ret, name, args) ret(*name) args = nullptr;
  PS2RT_GL_FUNCS(X)
#undef X
  // Loads every entry point through `get`; the name of the first one missing, null when all are there.
  const char* load(void* (*get)(const char*)) {
#define X(ret, name, args)                                    \
  name = reinterpret_cast<ret(*) args>(get("gl" #name));       \
  if (!name) return "gl" #name;
    PS2RT_GL_FUNCS(X)
#undef X
    return nullptr;
  }
};

}  // namespace gl
}  // namespace ps2rt
