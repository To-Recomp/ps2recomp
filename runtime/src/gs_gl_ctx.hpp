// SPDX-License-Identifier: GPL-3.0-or-later
// An OpenGL 3.3 core context with no window: EGL on a surfaceless platform (Mesa), loaded at run time so that nothing links to a GL or
// EGL library. Other platforms get no context (the backend then reports that it is unavailable).
#pragma once

#include <memory>
#include <string>

#include "gs_gl_api.hpp"

namespace ps2rt {
namespace gl {

class Context {
public:
  virtual ~Context() = default;
  virtual bool make_current() = 0;
  virtual void release() = 0;
  virtual void* proc(const char* name) = 0;
  virtual std::string description() = 0;  // the driver's renderer string
};

// Null with `why` set when there is no EGL, no device or no 3.3 core profile.
std::unique_ptr<Context> create_context(std::string* why);

}  // namespace gl
}  // namespace ps2rt
