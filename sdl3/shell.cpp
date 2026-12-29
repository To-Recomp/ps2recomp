// SPDX-License-Identifier: GPL-3.0-or-later
#include "shell.hpp"

#include <SDL3/SDL.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <stdexcept>

#ifdef PS2RT_OVERLAY
#include "torecomp/overlay/overlay.h"
#endif
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace ps2rt::sdl3 {

namespace {

namespace fs = std::filesystem;

// ---------------------------------------------------------------------------------------------------------------------------------- OpenGL
// The few entry points the picture needs, loaded through SDL (the overlay loads its own).
#ifdef _WIN32
#define PS2RT_GL __stdcall
#else
#define PS2RT_GL
#endif
using GLenum = unsigned;
using GLuint = unsigned;
using GLint = int;
using GLsizei = int;
using GLbitfield = unsigned;
using GLchar = char;
constexpr GLenum GL_TEXTURE_2D = 0x0DE1, GL_RGBA = 0x1908, GL_RGBA8 = 0x8058, GL_UNSIGNED_BYTE = 0x1401, GL_TEXTURE_MIN_FILTER = 0x2801, GL_TEXTURE_MAG_FILTER = 0x2800,
                 GL_TEXTURE_WRAP_S = 0x2802, GL_TEXTURE_WRAP_T = 0x2803, GL_NEAREST = 0x2600, GL_LINEAR = 0x2601, GL_CLAMP_TO_EDGE = 0x812F, GL_COLOR_BUFFER_BIT = 0x4000,
                 GL_TRIANGLE_STRIP = 0x0005, GL_VERTEX_SHADER = 0x8B31, GL_FRAGMENT_SHADER = 0x8B30, GL_COMPILE_STATUS = 0x8B81, GL_LINK_STATUS = 0x8B82,
                 GL_UNPACK_ALIGNMENT = 0x0CF5, GL_SCISSOR_TEST = 0x0C11, GL_BLEND = 0x0BE2, GL_DEPTH_TEST = 0x0B71, GL_CULL_FACE = 0x0B44, GL_TEXTURE0 = 0x84C0;

struct Gl {
  void(PS2RT_GL* GenTextures)(GLsizei, GLuint*) = nullptr;
  void(PS2RT_GL* DeleteTextures)(GLsizei, const GLuint*) = nullptr;
  void(PS2RT_GL* BindTexture)(GLenum, GLuint) = nullptr;
  void(PS2RT_GL* TexImage2D)(GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*) = nullptr;
  void(PS2RT_GL* TexSubImage2D)(GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void*) = nullptr;
  void(PS2RT_GL* TexParameteri)(GLenum, GLenum, GLint) = nullptr;
  void(PS2RT_GL* PixelStorei)(GLenum, GLint) = nullptr;
  void(PS2RT_GL* Viewport)(GLint, GLint, GLsizei, GLsizei) = nullptr;
  void(PS2RT_GL* ClearColor)(float, float, float, float) = nullptr;
  void(PS2RT_GL* Clear)(GLbitfield) = nullptr;
  void(PS2RT_GL* Disable)(GLenum) = nullptr;
  void(PS2RT_GL* ActiveTexture)(GLenum) = nullptr;
  GLuint(PS2RT_GL* CreateShader)(GLenum) = nullptr;
  void(PS2RT_GL* ShaderSource)(GLuint, GLsizei, const GLchar* const*, const GLint*) = nullptr;
  void(PS2RT_GL* CompileShader)(GLuint) = nullptr;
  void(PS2RT_GL* GetShaderiv)(GLuint, GLenum, GLint*) = nullptr;
  void(PS2RT_GL* GetShaderInfoLog)(GLuint, GLsizei, GLsizei*, GLchar*) = nullptr;
  void(PS2RT_GL* DeleteShader)(GLuint) = nullptr;
  GLuint(PS2RT_GL* CreateProgram)() = nullptr;
  void(PS2RT_GL* AttachShader)(GLuint, GLuint) = nullptr;
  void(PS2RT_GL* LinkProgram)(GLuint) = nullptr;
  void(PS2RT_GL* GetProgramiv)(GLuint, GLenum, GLint*) = nullptr;
  void(PS2RT_GL* UseProgram)(GLuint) = nullptr;
  void(PS2RT_GL* DeleteProgram)(GLuint) = nullptr;
  GLint(PS2RT_GL* GetUniformLocation)(GLuint, const GLchar*) = nullptr;
  void(PS2RT_GL* Uniform1i)(GLint, GLint) = nullptr;
  void(PS2RT_GL* GenVertexArrays)(GLsizei, GLuint*) = nullptr;
  void(PS2RT_GL* BindVertexArray)(GLuint) = nullptr;
  void(PS2RT_GL* DeleteVertexArrays)(GLsizei, const GLuint*) = nullptr;
  void(PS2RT_GL* DrawArrays)(GLenum, GLint, GLsizei) = nullptr;
  void(PS2RT_GL* ReadPixels)(GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void*) = nullptr;

  bool load() {
    bool ok = true;
    auto get = [&](auto& fn, const char* name) {
      fn = reinterpret_cast<std::remove_reference_t<decltype(fn)>>(SDL_GL_GetProcAddress(name));
      ok = ok && fn;
    };
    get(GenTextures, "glGenTextures"); get(DeleteTextures, "glDeleteTextures"); get(BindTexture, "glBindTexture"); get(TexImage2D, "glTexImage2D");
    get(TexSubImage2D, "glTexSubImage2D"); get(TexParameteri, "glTexParameteri"); get(PixelStorei, "glPixelStorei"); get(Viewport, "glViewport");
    get(ClearColor, "glClearColor"); get(Clear, "glClear"); get(Disable, "glDisable"); get(ActiveTexture, "glActiveTexture"); get(CreateShader, "glCreateShader");
    get(ShaderSource, "glShaderSource"); get(CompileShader, "glCompileShader"); get(GetShaderiv, "glGetShaderiv"); get(GetShaderInfoLog, "glGetShaderInfoLog");
    get(DeleteShader, "glDeleteShader"); get(CreateProgram, "glCreateProgram"); get(AttachShader, "glAttachShader"); get(LinkProgram, "glLinkProgram");
    get(GetProgramiv, "glGetProgramiv"); get(UseProgram, "glUseProgram"); get(DeleteProgram, "glDeleteProgram"); get(GetUniformLocation, "glGetUniformLocation");
    get(Uniform1i, "glUniform1i"); get(GenVertexArrays, "glGenVertexArrays"); get(BindVertexArray, "glBindVertexArray"); get(DeleteVertexArrays, "glDeleteVertexArrays");
    get(DrawArrays, "glDrawArrays"); get(ReadPixels, "glReadPixels");
    return ok;
  }
};

const char* const kVertex = "#version 330 core\n"
                            "out vec2 uv;\n"
                            "void main() { vec2 p = vec2(float(gl_VertexID & 1), float(gl_VertexID >> 1)); uv = vec2(p.x, 1.0 - p.y); gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0); }\n";
const char* const kFragment = "#version 330 core\n"
                              "in vec2 uv; uniform sampler2D tex; out vec4 color;\n"
                              "void main() { color = vec4(texture(tex, uv).rgb, 1.0); }\n";

// ---------------------------------------------------------------------------------------------------------------------------------- inputs
// The names of the settings file: gamepad inputs in the launcher's vocabulary (Xbox positions).
struct PadName {
  const char* name;
  enum Kind { Button, Axis } kind;
  int code;       // SDL_GamepadButton or SDL_GamepadAxis
  int direction;  // Axis: +1 or -1
  int threshold;  // Axis: how far counts as pressed
};
constexpr int kTrigger = 8000, kStick = 16000;
const PadName kPadNames[] = {
    {"A", PadName::Button, SDL_GAMEPAD_BUTTON_SOUTH, 0, 0},
    {"B", PadName::Button, SDL_GAMEPAD_BUTTON_EAST, 0, 0},
    {"X", PadName::Button, SDL_GAMEPAD_BUTTON_WEST, 0, 0},
    {"Y", PadName::Button, SDL_GAMEPAD_BUTTON_NORTH, 0, 0},
    {"LB", PadName::Button, SDL_GAMEPAD_BUTTON_LEFT_SHOULDER, 0, 0},
    {"RB", PadName::Button, SDL_GAMEPAD_BUTTON_RIGHT_SHOULDER, 0, 0},
    {"Start", PadName::Button, SDL_GAMEPAD_BUTTON_START, 0, 0},
    {"Back", PadName::Button, SDL_GAMEPAD_BUTTON_BACK, 0, 0},
    {"L3", PadName::Button, SDL_GAMEPAD_BUTTON_LEFT_STICK, 0, 0},
    {"R3", PadName::Button, SDL_GAMEPAD_BUTTON_RIGHT_STICK, 0, 0},
    {"D-pad Up", PadName::Button, SDL_GAMEPAD_BUTTON_DPAD_UP, 0, 0},
    {"D-pad Down", PadName::Button, SDL_GAMEPAD_BUTTON_DPAD_DOWN, 0, 0},
    {"D-pad Left", PadName::Button, SDL_GAMEPAD_BUTTON_DPAD_LEFT, 0, 0},
    {"D-pad Right", PadName::Button, SDL_GAMEPAD_BUTTON_DPAD_RIGHT, 0, 0},
    {"Right Paddle 1", PadName::Button, SDL_GAMEPAD_BUTTON_RIGHT_PADDLE1, 0, 0},
    {"Left Paddle 1", PadName::Button, SDL_GAMEPAD_BUTTON_LEFT_PADDLE1, 0, 0},
    {"Right Paddle 2", PadName::Button, SDL_GAMEPAD_BUTTON_RIGHT_PADDLE2, 0, 0},
    {"Left Paddle 2", PadName::Button, SDL_GAMEPAD_BUTTON_LEFT_PADDLE2, 0, 0},
    {"LT", PadName::Axis, SDL_GAMEPAD_AXIS_LEFT_TRIGGER, 1, kTrigger},
    {"RT", PadName::Axis, SDL_GAMEPAD_AXIS_RIGHT_TRIGGER, 1, kTrigger},
    {"Left Stick Up", PadName::Axis, SDL_GAMEPAD_AXIS_LEFTY, -1, kStick},
    {"Left Stick Down", PadName::Axis, SDL_GAMEPAD_AXIS_LEFTY, 1, kStick},
    {"Left Stick Left", PadName::Axis, SDL_GAMEPAD_AXIS_LEFTX, -1, kStick},
    {"Left Stick Right", PadName::Axis, SDL_GAMEPAD_AXIS_LEFTX, 1, kStick},
    {"Right Stick Up", PadName::Axis, SDL_GAMEPAD_AXIS_RIGHTY, -1, kStick},
    {"Right Stick Down", PadName::Axis, SDL_GAMEPAD_AXIS_RIGHTY, 1, kStick},
    {"Right Stick Left", PadName::Axis, SDL_GAMEPAD_AXIS_RIGHTX, -1, kStick},
    {"Right Stick Right", PadName::Axis, SDL_GAMEPAD_AXIS_RIGHTX, 1, kStick},
};
struct PadAlias { const char* alias; const char* name; };
const PadAlias kPadAliases[] = {{"Cross", "A"}, {"Circle", "B"}, {"Square", "X"}, {"Triangle", "Y"}, {"R4", "Right Paddle 1"}, {"L4", "Left Paddle 1"}, {"PR", "Right Paddle 2"}, {"PL", "Left Paddle 2"}};

const PadName* find_pad_name(const std::string& name) {
  for (const PadName& p : kPadNames)
    if (name == p.name) return &p;
  for (const PadAlias& a : kPadAliases)
    if (name == a.alias) return find_pad_name(a.name);
  return nullptr;
}

std::vector<std::string> split_names(const std::string& joined) {
  std::vector<std::string> out;
  size_t from = 0;
  while (from <= joined.size()) {
    size_t to = joined.find('|', from);
    if (to == std::string::npos) to = joined.size();
    if (to > from) out.push_back(joined.substr(from, to - from));
    from = to + 1;
  }
  return out;
}

struct Bindings {
  std::array<std::vector<SDL_Scancode>, kActionCount> keys;
  std::array<std::vector<const PadName*>, kActionCount> pad;
  std::array<std::vector<SDL_Scancode>, kHotkeyCount> hot_keys;
  std::array<std::vector<const PadName*>, kHotkeyCount> hot_pad;
  static Bindings from(const Settings& s) {
    Bindings b;
    for (int h = 0; h < kHotkeyCount; ++h) {
      for (const std::string& n : split_names(s.hot_keys[static_cast<size_t>(h)])) {
        const SDL_Scancode sc = SDL_GetScancodeFromName(n.c_str());
        if (sc != SDL_SCANCODE_UNKNOWN) b.hot_keys[static_cast<size_t>(h)].push_back(sc);
        else std::fprintf(stderr, "settings: unknown key name \"%s\" for %s\n", n.c_str(), kHotkeyNames[h]);
      }
      for (const std::string& n : split_names(s.hot_pad[static_cast<size_t>(h)])) {
        if (const PadName* p = find_pad_name(n)) b.hot_pad[static_cast<size_t>(h)].push_back(p);
        else std::fprintf(stderr, "settings: unknown gamepad input \"%s\" for %s\n", n.c_str(), kHotkeyNames[h]);
      }
    }
    for (int a = 0; a < kActionCount; ++a) {
      for (const std::string& n : split_names(s.keys[static_cast<size_t>(a)])) {
        const SDL_Scancode sc = SDL_GetScancodeFromName(n.c_str());
        if (sc != SDL_SCANCODE_UNKNOWN) b.keys[static_cast<size_t>(a)].push_back(sc);
        else std::fprintf(stderr, "settings: unknown key name \"%s\" for %s\n", n.c_str(), kActionNames[a]);
      }
      for (const std::string& n : split_names(s.pad[static_cast<size_t>(a)])) {
        if (const PadName* p = find_pad_name(n)) b.pad[static_cast<size_t>(a)].push_back(p);
        else std::fprintf(stderr, "settings: unknown gamepad input \"%s\" for %s\n", n.c_str(), kActionNames[a]);
      }
    }
    return b;
  }
};

bool pad_pressed(SDL_Gamepad* g, const PadName& p) {
  if (p.kind == PadName::Button) return SDL_GetGamepadButton(g, static_cast<SDL_GamepadButton>(p.code));
  const int v = SDL_GetGamepadAxis(g, static_cast<SDL_GamepadAxis>(p.code)) * p.direction;
  return v >= p.threshold;
}

std::uint8_t stick_byte(SDL_Gamepad* g, SDL_GamepadAxis a) { return static_cast<std::uint8_t>(std::clamp((SDL_GetGamepadAxis(g, a) >> 8) + 128, 0, 255)); }

using clock_type = std::chrono::steady_clock;

}  // namespace

// ---------------------------------------------------------------------------------------------------------------------------------- Impl
struct Shell::Impl
#ifdef PS2RT_OVERLAY
    : public torecomp::overlay::Host
#endif
{
  ShellOptions opt;
  AudioFill fill;
  SDL_Window* window = nullptr;
  SDL_GLContext context = nullptr;
  Gl gl;
  GLuint program = 0, vao = 0, texture = 0;
  int tex_w = 0, tex_h = 0;
  bool vsync = false;
  std::atomic<double> aspect{4.0 / 3.0};
  std::atomic<int> live_speed{1}, live_resolution{1};
  std::atomic<bool> live_wide{false}, live_paused{false}, ff_held{false}, menu_open{false};
  StateHandler state_act;
  StateInfoFn state_info_fn;
  std::array<bool, kHotkeyCount> hot_was{};
  std::string settings_path;
  fs::file_time_type file_time{};
  std::uintmax_t file_size = 0;
  bool file_seen = false;
  clock_type::time_point next_file_check = clock_type::now();
  Settings file;     // what settings.toml says
  Settings applied;  // what is in effect: the file, with the command line over it until the player changes that setting
  Bindings bindings;
  std::vector<SDL_Gamepad*> gamepads;
  Pad pad_state;
  bool suspended = false;
  std::uint16_t blocked = 0;  // controls held when the overlay closed: the game sees them again once they are let go
  bool resumed = false;
  bool done = false;
  std::atomic<bool> swap{false};
  bool guide_down = false;
  std::atomic<bool> guide_request{false};
  // Capture of a key or a gamepad input for a rebinding.
  struct Capture {
    bool active = false, keyboard = false, armed = false, ready = false;
    std::string name;
  } capture;
  // sound
  SDL_AudioStream* stream = nullptr;
  std::string audio_device;
  // frame rate of the game's own frames
  std::atomic<std::uint64_t> game_frames{0};
  std::uint64_t counted_frames = 0;
  clock_type::time_point counted_at = clock_type::now();
  double game_fps = 0.0;
  int window_pixels_w = 0, window_pixels_h = 0;
  std::function<void(std::vector<StatRow>&, bool)> stats_provider;
  std::string shot_dir;
  int shot_count = 0;
  std::string last_overlay_error;
#ifdef PS2RT_OVERLAY
  std::unique_ptr<torecomp::overlay::Overlay> overlay;
#endif

  // ---- start and stop ------------------------------------------------------------------------------------------------------------
  Impl(const ShellOptions& o, AudioFill f) : opt(o), fill(std::move(f)) {
    // SDL drops the controller's events while it does not consider the window focused, and a window started by the launcher may
    // not be: the game and the Guide button would then not answer. The SFC and GBA players set the same.
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMEPAD)) {
      std::fprintf(stderr, "SDL: %s\n", SDL_GetError());
      throw std::runtime_error("SDL_Init failed");
    }
    try {
      start();
    } catch (...) {
      stop();
      throw;
    }
  }

  void start() {
    if (opt.data_dir.empty())
      if (const char* d = std::getenv("RECOMPLAUNCHER_DATA")) opt.data_dir = d;
    if (opt.manifest.empty())
      if (const char* m = std::getenv("TOREC_MANIFEST")) opt.manifest = m;
    if (!opt.data_dir.empty()) settings_path = (fs::path(opt.data_dir) / "settings.toml").string();
    std::string problems;
    file = settings_path.empty() ? default_settings() : load_settings(settings_path, &problems);
    if (!problems.empty()) std::fprintf(stderr, "%s: %s", settings_path.c_str(), problems.c_str());
    note_file_state();
    applied = file;
    aspect = opt.aspect;
    if (opt.cli_scale > 0) applied.scale = std::clamp(opt.cli_scale, 1, 6);
    if (opt.cli_fullscreen) applied.fullscreen = true;

    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    window = SDL_CreateWindow(opt.title.c_str(), opt.width * applied.scale, opt.height * applied.scale,
                              SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | (applied.fullscreen ? SDL_WINDOW_FULLSCREEN : 0));
    if (!window) throw std::runtime_error(std::string("SDL_CreateWindow: ") + SDL_GetError());
    context = SDL_GL_CreateContext(window);
    if (!context) throw std::runtime_error(std::string("OpenGL 3.3: ") + SDL_GetError());
    if (!gl.load()) throw std::runtime_error("OpenGL: missing entry points");
    vsync = SDL_GL_SetSwapInterval(1);
    if (!vsync) std::fprintf(stderr, "SDL: no V-Sync (%s); pacing the window by a short sleep\n", SDL_GetError());
    build_pipeline();
    SDL_GetWindowSizeInPixels(window, &window_pixels_w, &window_pixels_h);

    bindings = Bindings::from(applied);
    publish_live();
    open_gamepads();
    SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, "1024");  // the device asks for 23 ms at a time, as it always did
    open_audio();
    if (const char* d = std::getenv("PS2RT_WINDOW_SHOT")) shot_dir = d;
    start_overlay();
  }

  void start_overlay() {
#ifdef PS2RT_OVERLAY
    if (opt.manifest.empty()) {
      std::fprintf(stderr, "[overlay] no manifest (TOREC_MANIFEST): the settings overlay is off\n");
      return;
    }
    torecomp::overlay::Options o;
    o.manifest_path = opt.manifest;
    o.paths.data = opt.data_dir;
    o.paths.install = fs::path(opt.manifest).parent_path().string();
    o.host = this;
    std::string error;
    overlay = torecomp::overlay::Overlay::create(window, o, error);
    if (!overlay) std::fprintf(stderr, "[overlay] %s: the settings overlay is off\n", error.c_str());
#endif
  }

  void stop() {
#ifdef PS2RT_OVERLAY
    overlay.reset();  // before the context
#endif
    close_audio();
    for (SDL_Gamepad* g : gamepads) SDL_CloseGamepad(g);
    gamepads.clear();
    if (context) {
      if (texture) gl.DeleteTextures(1, &texture);
      if (vao) gl.DeleteVertexArrays(1, &vao);
      if (program) gl.DeleteProgram(program);
      SDL_GL_DestroyContext(context);
      context = nullptr;
    }
    if (window) SDL_DestroyWindow(window);
    window = nullptr;
    SDL_Quit();
  }

  // ---- the picture ---------------------------------------------------------------------------------------------------------------
  GLuint compile(GLenum kind, const char* source) {
    const GLuint s = gl.CreateShader(kind);
    gl.ShaderSource(s, 1, &source, nullptr);
    gl.CompileShader(s);
    GLint ok = 0;
    gl.GetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
      char log[512] = {};
      gl.GetShaderInfoLog(s, sizeof log, nullptr, log);
      throw std::runtime_error(std::string("shader: ") + log);
    }
    return s;
  }

  void build_pipeline() {
    const GLuint vs = compile(GL_VERTEX_SHADER, kVertex), fs_ = compile(GL_FRAGMENT_SHADER, kFragment);
    program = gl.CreateProgram();
    gl.AttachShader(program, vs);
    gl.AttachShader(program, fs_);
    gl.LinkProgram(program);
    GLint ok = 0;
    gl.GetProgramiv(program, GL_LINK_STATUS, &ok);
    gl.DeleteShader(vs);
    gl.DeleteShader(fs_);
    if (!ok) throw std::runtime_error("OpenGL: the picture's program does not link");
    gl.UseProgram(program);
    gl.Uniform1i(gl.GetUniformLocation(program, "tex"), 0);
    gl.GenVertexArrays(1, &vao);
    gl.GenTextures(1, &texture);
    gl.ActiveTexture(GL_TEXTURE0);
    gl.BindTexture(GL_TEXTURE_2D, texture);
    gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    set_filter(applied.linear);
    std::vector<std::uint32_t> black(static_cast<size_t>(opt.width) * static_cast<size_t>(opt.height), 0xff000000u);
    upload(black.data(), opt.width, opt.height);
  }

  void set_filter(bool linear) {
    gl.ActiveTexture(GL_TEXTURE0);
    gl.BindTexture(GL_TEXTURE_2D, texture);
    gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, linear ? GL_LINEAR : GL_NEAREST);
    gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, linear ? GL_LINEAR : GL_NEAREST);
  }

  void upload(const std::uint32_t* rgba, int w, int h) {
    gl.ActiveTexture(GL_TEXTURE0);
    gl.BindTexture(GL_TEXTURE_2D, texture);
    gl.PixelStorei(GL_UNPACK_ALIGNMENT, 4);
    if (w != tex_w || h != tex_h) {
      gl.TexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(GL_RGBA8), w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
      tex_w = w;
      tex_h = h;
    } else {
      gl.TexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    }
  }

  void present(const std::uint32_t* rgba, int w, int h) {
    if (rgba && w > 0 && h > 0) upload(rgba, w, h);
    SDL_GetWindowSizeInPixels(window, &window_pixels_w, &window_pixels_h);
    const int pw = window_pixels_w, ph = window_pixels_h;
    gl.Disable(GL_SCISSOR_TEST);
    gl.Disable(GL_BLEND);
    gl.Disable(GL_DEPTH_TEST);
    gl.Disable(GL_CULL_FACE);
    gl.Viewport(0, 0, pw, ph);
    gl.ClearColor(0, 0, 0, 1);
    gl.Clear(GL_COLOR_BUFFER_BIT);
    int vw = pw, vh = ph;
    const double want = aspect.load();
    if (static_cast<double>(pw) / std::max(ph, 1) > want) vw = static_cast<int>(std::lround(ph * want));
    else vh = static_cast<int>(std::lround(pw / want));
    gl.Viewport((pw - vw) / 2, (ph - vh) / 2, vw, vh);
    gl.UseProgram(program);
    gl.BindVertexArray(vao);
    gl.ActiveTexture(GL_TEXTURE0);
    gl.BindTexture(GL_TEXTURE_2D, texture);
    gl.DrawArrays(GL_TRIANGLE_STRIP, 0, 4);
    gl.BindVertexArray(0);
    gl.Viewport(0, 0, pw, ph);
    measure_fps();
#ifdef PS2RT_OVERLAY
    if (overlay) overlay->draw(pw, ph, game_fps);
#endif
    if (!shot_dir.empty()) shoot(pw, ph);
    SDL_GL_SwapWindow(window);
    if (!vsync) SDL_Delay(4);
  }

  void measure_fps() {
    const auto now = clock_type::now();
    const double dt = std::chrono::duration<double>(now - counted_at).count();
    if (dt < 0.5) return;
    const std::uint64_t n = game_frames.load(std::memory_order_relaxed);
    game_fps = static_cast<double>(n - counted_frames) / dt;
    counted_frames = n;
    counted_at = now;
  }

  // The test aid: a file DIR/shot asks for a picture of the window, DIR/shot-N.ppm.
  void shoot(int w, int h) {
    std::error_code ec;
    const fs::path request = fs::path(shot_dir) / "shot";
    if (!fs::exists(request, ec)) return;
    fs::remove(request, ec);
    std::vector<unsigned char> px(static_cast<size_t>(w) * static_cast<size_t>(h) * 4);
    gl.ReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    const std::string path = (fs::path(shot_dir) / ("shot-" + std::to_string(++shot_count) + ".ppm")).string();
    if (std::FILE* f = std::fopen(path.c_str(), "wb")) {
      std::fprintf(f, "P6\n%d %d\n255\n", w, h);
      std::vector<unsigned char> row(static_cast<size_t>(w) * 3);
      for (int y = h - 1; y >= 0; --y) {
        for (int x = 0; x < w; ++x) std::memcpy(&row[static_cast<size_t>(x) * 3], &px[(static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)) * 4], 3);
        std::fwrite(row.data(), 1, row.size(), f);
      }
      std::fclose(f);
      std::fprintf(stderr, "window picture: %s\n", path.c_str());
    }
  }

  // ---- sound ---------------------------------------------------------------------------------------------------------------------
  static void SDLCALL on_audio(void* user, SDL_AudioStream* s, int additional, int /*total*/) {
    Impl& im = *static_cast<Impl*>(user);
    std::int16_t buf[1024 * 2];
    while (additional >= 4) {
      const int frames = std::min(additional / 4, 1024);
      im.fill(buf, static_cast<std::uint32_t>(frames));
      SDL_PutAudioStreamData(s, buf, frames * 4);
      additional -= frames * 4;
    }
  }

  void open_audio() {
    close_audio();
    SDL_AudioDeviceID dev = SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK;
    if (!applied.device.empty()) {
      int count = 0;
      if (SDL_AudioDeviceID* ids = SDL_GetAudioPlaybackDevices(&count)) {
        for (int i = 0; i < count; ++i) {
          const char* n = SDL_GetAudioDeviceName(ids[i]);
          if (n && applied.device == n) dev = ids[i];
        }
        SDL_free(ids);
      }
      if (dev == SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK) std::fprintf(stderr, "sound: no device named \"%s\", using the system's\n", applied.device.c_str());
    }
    SDL_AudioSpec want{};
    want.freq = 44100;
    want.format = SDL_AUDIO_S16;
    want.channels = 2;
    stream = SDL_OpenAudioDeviceStream(dev, &want, &Impl::on_audio, this);
    if (!stream) {
      std::fprintf(stderr, "SDL audio: %s (continuing without sound)\n", SDL_GetError());
      return;
    }
    audio_device = applied.device;
    apply_volume();
    SDL_ResumeAudioStreamDevice(stream);
  }

  void close_audio() {
    if (stream) SDL_DestroyAudioStream(stream);  // closes its device too and waits for a callback in progress
    stream = nullptr;
  }

  void apply_volume() {
    if (stream) SDL_SetAudioStreamGain(stream, applied.volume * applied.volume);  // the perceived volume is the square root of the gain
  }

  // ---- controllers ---------------------------------------------------------------------------------------------------------------
  void open_gamepad(SDL_JoystickID id) {
    for (SDL_Gamepad* g : gamepads)
      if (SDL_GetGamepadID(g) == id) return;
    if (SDL_Gamepad* g = SDL_OpenGamepad(id)) {
      std::fprintf(stderr, "controller: %s\n", SDL_GetGamepadName(g));
      gamepads.push_back(g);
    }
  }

  void open_gamepads() {
    int n = 0;
    if (SDL_JoystickID* ids = SDL_GetGamepads(&n)) {
      for (int i = 0; i < n; ++i) open_gamepad(ids[i]);
      SDL_free(ids);
    }
  }

  void close_gamepad(SDL_JoystickID id) {
    for (auto it = gamepads.begin(); it != gamepads.end(); ++it) {
      if (SDL_GetGamepadID(*it) == id) {
        SDL_CloseGamepad(*it);
        gamepads.erase(it);
        return;
      }
    }
  }

  // ---- settings ------------------------------------------------------------------------------------------------------------------
  void note_file_state() {
    std::error_code ec;
    file_seen = !settings_path.empty() && fs::exists(settings_path, ec);
    if (file_seen) {
      file_time = fs::last_write_time(settings_path, ec);
      file_size = fs::file_size(settings_path, ec);
    }
  }

  // Re-reads settings.toml when it changed; what changed in the file is applied, what the command line gave stays until then.
  void reload(bool force) {
    if (settings_path.empty()) return;
    std::error_code ec;
    const bool exists = fs::exists(settings_path, ec);
    const auto time = exists ? fs::last_write_time(settings_path, ec) : fs::file_time_type{};
    const auto size = exists ? fs::file_size(settings_path, ec) : 0;
    if (!force && exists == file_seen && time == file_time && size == file_size) return;
    file_seen = exists;
    file_time = time;
    file_size = size;
    std::string problems;
    const Settings now = load_settings(settings_path, &problems);
    if (!problems.empty()) std::fprintf(stderr, "%s: %s", settings_path.c_str(), problems.c_str());
    Settings next = applied;
    if (now.fullscreen != file.fullscreen) next.fullscreen = now.fullscreen;
    if (now.scale != file.scale) next.scale = now.scale;
    if (now.linear != file.linear) next.linear = now.linear;
    if (now.volume != file.volume) next.volume = now.volume;
    if (now.device != file.device) next.device = now.device;
    if (now.language != file.language) next.language = now.language;
    if (now.keys != file.keys) next.keys = now.keys;
    if (now.pad != file.pad) next.pad = now.pad;
    if (now.hot_keys != file.hot_keys) next.hot_keys = now.hot_keys;
    if (now.hot_pad != file.hot_pad) next.hot_pad = now.hot_pad;
    if (now.speed != file.speed) next.speed = now.speed;
    if (now.pause_in_menu != file.pause_in_menu) next.pause_in_menu = now.pause_in_menu;
    if (now.state_slot != file.state_slot) next.state_slot = now.state_slot;
    if (now.resolution != file.resolution) next.resolution = now.resolution;
    if (now.wide != file.wide) next.wide = now.wide;
    file = now;
    apply(next);
  }

  void apply(const Settings& next) {
    const Settings before = applied;
    applied = next;
    if (next.fullscreen != before.fullscreen) SDL_SetWindowFullscreen(window, next.fullscreen);
    if (next.scale != before.scale && !next.fullscreen) SDL_SetWindowSize(window, opt.width * next.scale, opt.height * next.scale);
    if (next.linear != before.linear) set_filter(next.linear);
    if (next.volume != before.volume) apply_volume();
    if (next.device != audio_device) open_audio();
    if (next.keys != before.keys || next.pad != before.pad || next.hot_keys != before.hot_keys || next.hot_pad != before.hot_pad) bindings = Bindings::from(next);
    publish_live();
  }

  // The settings the console's game thread reads, as atomics.
  void publish_live() {
    live_speed = opt.can_speed ? applied.speed : 1;
    live_resolution = opt.can_resolution ? applied.resolution : 1;
    live_wide = opt.can_widescreen && applied.wide;
  }

  bool hot_down(int h) {
    int count = 0;
    const bool* keys = SDL_GetKeyboardState(&count);
    for (const SDL_Scancode sc : bindings.hot_keys[static_cast<size_t>(h)])
      if (keys && sc < count && keys[sc]) return true;
    for (SDL_Gamepad* g : gamepads)
      for (const PadName* p : bindings.hot_pad[static_cast<size_t>(h)])
        if (pad_pressed(g, *p)) return true;
    return false;
  }

  // The player's own controls: fast-forward (held) and the state actions (on the press), never while the overlay is open or a rebinding is being captured.
  void read_hotkeys() {
    const bool live = !suspended && !capture.active;
    ff_held = opt.can_speed && live && hot_down(kFastForward);
    live_speed = opt.can_speed ? (ff_held ? 4 : applied.speed) : 1;
    for (const int h : {static_cast<int>(kStateSave), static_cast<int>(kStateLoad)}) {
      const bool down = opt.can_states && live && hot_down(h);
      if (down && !hot_was[static_cast<size_t>(h)] && state_act) {
        const StateReply r = state_act(h == kStateSave, applied.state_slot, french());
        std::fprintf(stderr, "state: %s\n", r.message.c_str());
#ifdef PS2RT_OVERLAY
        if (overlay) overlay->notify(r.message, !r.ok);
#endif
      }
      hot_was[static_cast<size_t>(h)] = down;
    }
  }

  void toggle_fullscreen() {
    const bool want = !applied.fullscreen;
#ifdef PS2RT_OVERLAY
    if (overlay && !settings_path.empty()) {
      std::string error;
      if (overlay->instance().set_raw("main", "video/fullscreen", want ? "true" : "false", error)) {
        // A command-line choice is over now: the file says what the player just chose.
        Settings next = applied;
        next.fullscreen = want;
        file.fullscreen = want;
        note_file_state();
        apply(next);
        return;
      }
    }
#endif
    Settings next = applied;
    next.fullscreen = want;
    apply(next);
  }

  // ---- events and input ----------------------------------------------------------------------------------------------------------
  bool french() const { return applied.language == "fr"; }

  void keyboard_capture(const SDL_Event& e) {
    if (e.type != SDL_EVENT_KEY_DOWN || e.key.repeat) return;
    if (e.key.scancode == SDL_SCANCODE_ESCAPE) {
      capture = Capture{};
      return;
    }
    // F1 is the overlay's, F9 and F11 the player's own.
    if (e.key.scancode == SDL_SCANCODE_F1 || e.key.scancode == SDL_SCANCODE_F9 || e.key.scancode == SDL_SCANCODE_F11) return;
    const char* n = SDL_GetScancodeName(e.key.scancode);
    if (!n || !*n) return;
    // The launcher's spellings, which the manifest's `names` turn back into SDL's in the file ("Shift" is the left one: the right one keeps its name).
    const std::string sdl = n;
    capture.name = sdl == "Left Shift" ? "Shift" : sdl == "Left Ctrl" ? "Ctrl" : sdl == "Left Alt" ? "Alt" : sdl == "PageUp" ? "Page Up" : sdl == "PageDown" ? "Page Down" : sdl == "CapsLock" ? "Caps Lock" : sdl;
    capture.ready = true;
  }

  void pad_capture() {
    bool any = false;
    const PadName* hit = nullptr;
    for (SDL_Gamepad* g : gamepads) {
      for (const PadName& p : kPadNames) {
        if (!pad_pressed(g, p)) continue;
        any = true;
        if (!hit) hit = &p;
      }
      if (SDL_GetGamepadButton(g, SDL_GAMEPAD_BUTTON_GUIDE)) any = true;
    }
    if (!capture.armed) {
      capture.armed = !any;  // what was held when the capture began must be let go first
    } else if (hit) {
      capture.name = hit->name;
      capture.ready = true;
    }
  }

  void read_pad() {
    pad_state = Pad{};
    // Guide: opens and closes the overlay, whatever else the pad does.
    bool guide = false;
    for (SDL_Gamepad* g : gamepads) guide = guide || SDL_GetGamepadButton(g, SDL_GAMEPAD_BUTTON_GUIDE);
    if (guide && !guide_down && !(capture.active && !capture.keyboard)) guide_request = true;
    guide_down = guide;
    if (capture.active && !capture.keyboard && !capture.ready) pad_capture();
    if (suspended || capture.active) return;
    int count = 0;
    const bool* keys = SDL_GetKeyboardState(&count);
    for (int a = 0; a < kActionCount; ++a) {
      bool held = false;
      for (const SDL_Scancode sc : bindings.keys[static_cast<size_t>(a)]) held = held || (keys && sc < count && keys[sc]);
      for (SDL_Gamepad* g : gamepads)
        for (const PadName* p : bindings.pad[static_cast<size_t>(a)]) held = held || pad_pressed(g, *p);
      if (held) pad_state.actions = static_cast<std::uint16_t>(pad_state.actions | (1u << a));
    }
    if (resumed) {  // the button that closed the overlay is still down: not the game's
      blocked = pad_state.actions;
      resumed = false;
    }
    blocked = static_cast<std::uint16_t>(blocked & pad_state.actions);
    pad_state.actions = static_cast<std::uint16_t>(pad_state.actions & ~blocked);
    for (SDL_Gamepad* g : gamepads) {
      if (!pad_state.l3) pad_state.l3 = SDL_GetGamepadButton(g, SDL_GAMEPAD_BUTTON_LEFT_STICK);
      if (!pad_state.r3) pad_state.r3 = SDL_GetGamepadButton(g, SDL_GAMEPAD_BUTTON_RIGHT_STICK);
    }
    if (!gamepads.empty()) {  // the first controller's sticks
      SDL_Gamepad* g = gamepads.front();
      pad_state.lx = stick_byte(g, SDL_GAMEPAD_AXIS_LEFTX);
      pad_state.ly = stick_byte(g, SDL_GAMEPAD_AXIS_LEFTY);
      pad_state.rx = stick_byte(g, SDL_GAMEPAD_AXIS_RIGHTX);
      pad_state.ry = stick_byte(g, SDL_GAMEPAD_AXIS_RIGHTY);
    }
  }

  bool poll() {
    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      if (e.type == SDL_EVENT_QUIT || e.type == SDL_EVENT_WINDOW_CLOSE_REQUESTED) done = true;
      bool taken = false;
#ifdef PS2RT_OVERLAY
      taken = overlay && overlay->process_event(e);
#endif
      if (capture.active && capture.keyboard && !capture.ready) {
        keyboard_capture(e);
        if (e.type == SDL_EVENT_KEY_DOWN || e.type == SDL_EVENT_KEY_UP) continue;  // a capture owns the keyboard
      }
      if (taken) continue;  // the overlay is open: the game does not see it
      switch (e.type) {
        case SDL_EVENT_GAMEPAD_ADDED: open_gamepad(e.gdevice.which); break;
        case SDL_EVENT_GAMEPAD_REMOVED: close_gamepad(e.gdevice.which); break;
        case SDL_EVENT_KEY_DOWN:
          if (e.key.repeat) break;
          if (e.key.scancode == SDL_SCANCODE_ESCAPE) done = true;
          else if (e.key.scancode == SDL_SCANCODE_F11) toggle_fullscreen();
          else if (e.key.scancode == SDL_SCANCODE_F9) swap = true;
          break;
        default: break;
      }
    }
    const auto now = clock_type::now();
    if (now >= next_file_check) {  // the launcher may edit the file while the game runs
      next_file_check = now + std::chrono::seconds(1);
      reload(false);
    }
    read_pad();
    read_hotkeys();
#ifdef PS2RT_OVERLAY
    if (overlay && overlay->quit_requested()) done = true;
#endif
    return !done;
  }

#ifdef PS2RT_OVERLAY
  // ---- the overlay's Host --------------------------------------------------------------------------------------------------------
  std::vector<std::string> list(const std::string& name) override {
    std::vector<std::string> names;
    if (name == "audio.devices") {
      int count = 0;
      if (SDL_AudioDeviceID* ids = SDL_GetAudioPlaybackDevices(&count)) {
        for (int i = 0; i < count; ++i)
          if (const char* n = SDL_GetAudioDeviceName(ids[i])) names.emplace_back(n);
        SDL_free(ids);
      }
    } else if (name == "gamepads") {
      for (SDL_Gamepad* g : gamepads) {
        const char* n = SDL_GetGamepadName(g);
        names.emplace_back(n && *n ? n : "Gamepad");
      }
    }
    return names;
  }
  void changed(const torecomp::overlay::Setting&) override { reload(true); }
  void begin_capture(bool pad) override {
    capture = Capture{};
    capture.active = true;
    capture.keyboard = !pad;
  }
  bool capturing() override { return capture.active; }
  bool poll_capture(std::string& name) override {
    if (!capture.ready) return false;
    name = std::move(capture.name);
    capture = Capture{};
    return true;
  }
  void cancel_capture() override { capture = Capture{}; }
  void set_suspended(bool s) override {
    if (suspended && !s) resumed = true;
    suspended = s;
    menu_open = s;
    publish_live();
  }
  bool supports(const std::string& cap) override {
    namespace c = torecomp::overlay::capability;
    return (cap == c::speed && opt.can_speed) || (cap == c::pause && opt.can_pause) || (cap == c::states && opt.can_states) ||
           (cap == c::resolution && opt.can_resolution) || (cap == c::widescreen && opt.can_widescreen);
  }
  void set_paused(bool p) override { live_paused = p && opt.can_pause; }
  torecomp::overlay::StateResult save_state(int slot, const std::string& language) override {
    const StateReply r = state_act ? state_act(true, slot, language == "fr") : StateReply{};
    return {r.ok, r.message};
  }
  torecomp::overlay::StateResult load_state(int slot, const std::string& language) override {
    const StateReply r = state_act ? state_act(false, slot, language == "fr") : StateReply{};
    return {r.ok, r.message};
  }
  torecomp::overlay::StateSlot state_info(int slot, const std::string& language) override {
    const StateSlotInfo i = state_info_fn ? state_info_fn(slot, language == "fr") : StateSlotInfo{};
    return {i.used, i.when};
  }
  bool take_toggle_request() override { return guide_request.exchange(false); }
  bool can_restart() override { return opt.allow_restart; }
  void restart() override {
    restart_asked = true;
    done = true;
  }
  void quit() override { done = true; }
  bool stats(torecomp::overlay::HostStats& out) override {
    out.game_fps = game_fps;
    if (window_pixels_w > 0) {
      char buf[64];
      std::snprintf(buf, sizeof buf, "%dx%d > %dx%d", tex_w, tex_h, window_pixels_w, window_pixels_h);
      out.render = buf;
    }
    if (stats_provider) {
      std::vector<StatRow> rows;
      stats_provider(rows, french());
      for (StatRow& r : rows) out.rows.push_back({std::move(r.label), std::move(r.value), r.fraction});
    }
    return true;
  }
#endif
  bool restart_asked = false;
};

// ---------------------------------------------------------------------------------------------------------------------------------- Shell
Shell::Shell(const ShellOptions& options, AudioFill fill) : impl_(std::make_unique<Impl>(options, std::move(fill))) {}
Shell::~Shell() {
  if (impl_) impl_->stop();
}
bool Shell::poll() { return impl_->poll(); }
const Shell::Pad& Shell::pad() const { return impl_->pad_state; }
bool Shell::take_swap_request() { return impl_->swap.exchange(false); }
void Shell::present(const std::uint32_t* rgba, int w, int h) { impl_->present(rgba, w, h); }
void Shell::note_frame() { impl_->game_frames.fetch_add(1, std::memory_order_relaxed); }
bool Shell::audio_open() const { return impl_->stream != nullptr; }
void Shell::set_stats(std::function<void(std::vector<StatRow>&, bool)> provider) { impl_->stats_provider = std::move(provider); }
bool Shell::restart_requested() const { return impl_->restart_asked; }
Settings Shell::settings() const { return impl_->applied; }
int Shell::speed() const { return impl_->live_speed.load(); }
bool Shell::paused() const { return impl_->live_paused.load(); }
int Shell::resolution() const { return impl_->live_resolution.load(); }
bool Shell::wide() const { return impl_->live_wide.load(); }
void Shell::set_aspect(double aspect) { impl_->aspect = aspect; }
void Shell::set_state_handlers(StateHandler act, StateInfoFn info) {
  impl_->state_act = std::move(act);
  impl_->state_info_fn = std::move(info);
}
bool Shell::overlay_visible() const {
#ifdef PS2RT_OVERLAY
  return impl_->overlay && impl_->overlay->visible();
#else
  return false;
#endif
}

int restart_self(char** argv) {
#ifdef _WIN32
  char exe[MAX_PATH * 4];
  const DWORD n = GetModuleFileNameA(nullptr, exe, sizeof exe);
  if (n == 0 || n >= sizeof exe) return -1;
  std::string cmd;
  for (char** a = argv; *a; ++a) {  // CommandLineToArgvW's rules
    std::string q = "\"";
    size_t slashes = 0;
    for (const char* c = *a; *c; ++c) {
      if (*c == '\\') {
        ++slashes;
        q += *c;
      } else if (*c == '"') {
        q.append(slashes, '\\');
        q += "\\\"";
        slashes = 0;
      } else {
        slashes = 0;
        q += *c;
      }
    }
    q.append(slashes, '\\');
    q += "\"";
    cmd += (cmd.empty() ? "" : " ") + q;
  }
  STARTUPINFOA si{};
  si.cb = sizeof si;
  PROCESS_INFORMATION pi{};
  if (!CreateProcessA(exe, cmd.data(), nullptr, nullptr, TRUE, 0, nullptr, nullptr, &si, &pi)) return -1;
  WaitForSingleObject(pi.hProcess, INFINITE);
  DWORD code = 0;
  GetExitCodeProcess(pi.hProcess, &code);
  CloseHandle(pi.hProcess);
  CloseHandle(pi.hThread);
  return static_cast<int>(code);
#else
#ifdef __linux__
  execv("/proc/self/exe", argv);
#else
  execv(argv[0], argv);
#endif
  return -1;
#endif
}

}  // namespace ps2rt::sdl3
