// SPDX-License-Identifier: GPL-3.0-or-later
#include "gs_gl_ctx.hpp"

#if defined(__linux__) || defined(__FreeBSD__)
#include <dlfcn.h>
#define PS2RT_HAVE_EGL 1
#endif

namespace ps2rt {
namespace gl {

#ifdef PS2RT_HAVE_EGL
namespace {

using EGLDisplay = void*;
using EGLConfig = void*;
using EGLContext = void*;
using EGLSurface = void*;
using EGLint = std::int32_t;
using EGLBoolean = unsigned int;
using EGLenum = unsigned int;

constexpr EGLenum kPlatformSurfaceless = 0x31DD;  // EGL_PLATFORM_SURFACELESS_MESA
constexpr EGLint kNone = 0x3038, kSurfaceType = 0x3033, kPbufferBit = 1, kRenderableType = 0x3040, kOpenGLBit = 8;
constexpr EGLint kCtxMajor = 0x3098, kCtxMinor = 0x30FB, kCtxProfile = 0x30FD, kCoreBit = 1;
constexpr EGLenum kOpenGLApi = 0x30A2;

struct Egl {
  void* lib = nullptr;
  EGLDisplay (*GetDisplay)(void*) = nullptr;
  EGLDisplay (*GetPlatformDisplay)(EGLenum, void*, const EGLint*) = nullptr;  // eglGetPlatformDisplayEXT
  EGLBoolean (*Initialize)(EGLDisplay, EGLint*, EGLint*) = nullptr;
  EGLBoolean (*BindAPI)(EGLenum) = nullptr;
  EGLBoolean (*ChooseConfig)(EGLDisplay, const EGLint*, EGLConfig*, EGLint, EGLint*) = nullptr;
  EGLContext (*CreateContext)(EGLDisplay, EGLConfig, EGLContext, const EGLint*) = nullptr;
  EGLBoolean (*MakeCurrent)(EGLDisplay, EGLSurface, EGLSurface, EGLContext) = nullptr;
  EGLBoolean (*DestroyContext)(EGLDisplay, EGLContext) = nullptr;
  void* (*GetProcAddress)(const char*) = nullptr;
  EGLint (*GetError)() = nullptr;
};

class EglContext : public Context {
public:
  Egl egl;
  EGLDisplay dpy = nullptr;
  EGLContext ctx = nullptr;
  std::string renderer;

  ~EglContext() override {
    if (ctx) {
      egl.MakeCurrent(dpy, nullptr, nullptr, nullptr);
      egl.DestroyContext(dpy, ctx);
    }
    // The library stays loaded: Mesa does not like being unloaded while its threads wind down.
  }
  bool make_current() override { return egl.MakeCurrent(dpy, nullptr, nullptr, ctx) != 0; }
  void release() override { egl.MakeCurrent(dpy, nullptr, nullptr, nullptr); }
  void* proc(const char* name) override { return egl.GetProcAddress(name); }
  std::string description() override { return renderer; }
};

template <class F>
bool sym(void* lib, const char* name, F& out) {
  out = reinterpret_cast<F>(dlsym(lib, name));
  return out != nullptr;
}

}  // namespace

std::unique_ptr<Context> create_context(std::string* why) {
  auto fail = [&](const std::string& m) -> std::unique_ptr<Context> {
    if (why) *why = m;
    return nullptr;
  };
  auto c = std::make_unique<EglContext>();
  Egl& e = c->egl;
  e.lib = dlopen("libEGL.so.1", RTLD_NOW | RTLD_LOCAL);
  if (!e.lib) e.lib = dlopen("libEGL.so", RTLD_NOW | RTLD_LOCAL);
  if (!e.lib) return fail("libEGL is not installed");
  if (!sym(e.lib, "eglGetDisplay", e.GetDisplay) || !sym(e.lib, "eglInitialize", e.Initialize) || !sym(e.lib, "eglBindAPI", e.BindAPI) ||
      !sym(e.lib, "eglChooseConfig", e.ChooseConfig) || !sym(e.lib, "eglCreateContext", e.CreateContext) ||
      !sym(e.lib, "eglMakeCurrent", e.MakeCurrent) || !sym(e.lib, "eglDestroyContext", e.DestroyContext) ||
      !sym(e.lib, "eglGetProcAddress", e.GetProcAddress) || !sym(e.lib, "eglGetError", e.GetError))
    return fail("libEGL lacks an entry point");
  e.GetPlatformDisplay = reinterpret_cast<decltype(e.GetPlatformDisplay)>(e.GetProcAddress("eglGetPlatformDisplayEXT"));
  c->dpy = e.GetPlatformDisplay ? e.GetPlatformDisplay(kPlatformSurfaceless, nullptr, nullptr) : nullptr;
  if (!c->dpy) c->dpy = e.GetDisplay(nullptr);
  EGLint maj = 0, min = 0;
  if (!c->dpy || !e.Initialize(c->dpy, &maj, &min)) return fail("EGL cannot be initialised (no device?)");
  if (!e.BindAPI(kOpenGLApi)) return fail("EGL has no desktop OpenGL");
  const EGLint cfg_attr[] = {kSurfaceType, kPbufferBit, kRenderableType, kOpenGLBit, kNone};
  EGLConfig cfg = nullptr;
  EGLint n = 0;
  if (!e.ChooseConfig(c->dpy, cfg_attr, &cfg, 1, &n) || n < 1) return fail("EGL has no configuration for OpenGL");
  const EGLint ctx_attr[] = {kCtxMajor, 3, kCtxMinor, 3, kCtxProfile, kCoreBit, kNone};
  c->ctx = e.CreateContext(c->dpy, cfg, nullptr, ctx_attr);
  if (!c->ctx) return fail("no OpenGL 3.3 core context");
  if (!c->make_current()) return fail("the OpenGL context cannot be made current without a surface");
  using GetStringFn = const unsigned char* (*)(unsigned int);
  const auto gs = reinterpret_cast<GetStringFn>(e.GetProcAddress("glGetString"));
  if (gs) {
    const unsigned char* r = gs(0x1F01);
    const unsigned char* v = gs(0x1F02);
    c->renderer = std::string(r ? reinterpret_cast<const char*>(r) : "?") + " (OpenGL " + (v ? reinterpret_cast<const char*>(v) : "?") + ")";
  }
  c->release();
  return c;
}

#else

std::unique_ptr<Context> create_context(std::string* why) {
  if (why) *why = "the OpenGL backend needs EGL, which this platform build does not use";
  return nullptr;
}

#endif

}  // namespace gl
}  // namespace ps2rt
