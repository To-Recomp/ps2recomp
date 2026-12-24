// SPDX-License-Identifier: GPL-3.0-or-later
// An OpenGL 3.3 core context with no window: EGL on a surfaceless platform (Mesa), loaded at run time so that nothing links to a GL or
// EGL library. Other platforms get no context (the backend then reports that it is unavailable).
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "gs_gl_api.hpp"
#include "ps2rt/gs_backend.hpp"

namespace ps2rt {
namespace gl {

// The backend's context: its own surfaceless EGL one (create_context) or a window's (GlHost, given by the front end).
using Context = ps2rt::GlHost;

// Null with `why` set when there is no EGL, no device or no 3.3 core profile.
std::unique_ptr<Context> create_context(std::string* why);

// A context that draws to an off-screen surface of width x height and behaves like a window's (can_swap, drawable_size): swap() copies the
// pixels it was given into *shown (RGBA, first row at the bottom). For the tests of presenting, which have no window to look at.
std::unique_ptr<Context> create_pbuffer_context(std::string* why, int width, int height, std::vector<std::uint32_t>* shown);

}  // namespace gl
}  // namespace ps2rt
