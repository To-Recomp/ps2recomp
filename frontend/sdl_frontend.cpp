// SPDX-License-Identifier: GPL-3.0-or-later
#include "sdl_frontend.hpp"

// The runner has its own main(): SDL must not rename it to SDL_main (Windows), and SDL_Init must be told main ran.
#define SDL_MAIN_HANDLED
#include <SDL.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace ps2rt {

namespace {

enum Bit { kSelect = 0, kL3, kR3, kStart, kUp, kRight, kDown, kLeft, kL2, kR2, kL1, kR1, kTriangle, kCircle, kCross, kSquare };

const char* const kBitNames[16] = {"select", "l3", "r3", "start", "up", "right", "down", "left", "l2", "r2", "l1", "r1", "triangle", "circle", "cross", "square"};

// Keyboard layout: arrows are the directional pad, X = cross, C = circle, Z = square, S = triangle, Enter = start, Backspace or right
// shift = select, Q/W = L1/R1, E/R = L2/R2.
int key_bit(SDL_Keycode k) {
  switch (k) {
    case SDLK_UP: return kUp;
    case SDLK_DOWN: return kDown;
    case SDLK_LEFT: return kLeft;
    case SDLK_RIGHT: return kRight;
    case SDLK_x: return kCross;
    case SDLK_c: return kCircle;
    case SDLK_z: return kSquare;
    case SDLK_s: return kTriangle;
    case SDLK_RETURN: return kStart;
    case SDLK_RSHIFT: case SDLK_BACKSPACE: return kSelect;
    case SDLK_q: return kL1;
    case SDLK_w: return kR1;
    case SDLK_e: return kL2;
    case SDLK_r: return kR2;
    default: return -1;
  }
}

int button_bit(Uint8 b) {
  switch (b) {
    case SDL_CONTROLLER_BUTTON_A: return kCross;
    case SDL_CONTROLLER_BUTTON_B: return kCircle;
    case SDL_CONTROLLER_BUTTON_X: return kSquare;
    case SDL_CONTROLLER_BUTTON_Y: return kTriangle;
    case SDL_CONTROLLER_BUTTON_BACK: return kSelect;
    case SDL_CONTROLLER_BUTTON_START: return kStart;
    case SDL_CONTROLLER_BUTTON_LEFTSTICK: return kL3;
    case SDL_CONTROLLER_BUTTON_RIGHTSTICK: return kR3;
    case SDL_CONTROLLER_BUTTON_LEFTSHOULDER: return kL1;
    case SDL_CONTROLLER_BUTTON_RIGHTSHOULDER: return kR1;
    case SDL_CONTROLLER_BUTTON_DPAD_UP: return kUp;
    case SDL_CONTROLLER_BUTTON_DPAD_DOWN: return kDown;
    case SDL_CONTROLLER_BUTTON_DPAD_LEFT: return kLeft;
    case SDL_CONTROLLER_BUTTON_DPAD_RIGHT: return kRight;
    default: return -1;
  }
}

std::uint8_t stick(Sint16 v) { return static_cast<std::uint8_t>((static_cast<int>(v) + 32768) >> 8); }

}  // namespace

int pad_bit_for_name(const std::string& name) {
  for (int i = 0; i < 16; ++i) {
    if (name == kBitNames[i]) return i;
  }
  return -1;
}

// The window's OpenGL context as the host GS backend sees it.
struct GlShared {
  SDL_Window* window = nullptr;
  SDL_GLContext ctx = nullptr;
};

class SdlGlHost final : public GlHost {
public:
  explicit SdlGlHost(std::shared_ptr<GlShared> sh) : sh_(std::move(sh)) {}
  ~SdlGlHost() override {
    if (sh_->ctx) {
      SDL_GL_MakeCurrent(sh_->window, nullptr);
      SDL_GL_DeleteContext(sh_->ctx);
      sh_->ctx = nullptr;
    }
  }
  bool make_current() override { return sh_->ctx && SDL_GL_MakeCurrent(sh_->window, sh_->ctx) == 0; }
  void release() override { SDL_GL_MakeCurrent(sh_->window, nullptr); }
  void* proc(const char* name) override { return SDL_GL_GetProcAddress(name); }
  std::string description() override {
    using GetStringFn = const unsigned char* (*)(unsigned int);
    const auto get = reinterpret_cast<GetStringFn>(SDL_GL_GetProcAddress("glGetString"));
    if (!get) return "?";
    const unsigned char* r = get(0x1F01);
    const unsigned char* v = get(0x1F02);
    return std::string(r ? reinterpret_cast<const char*>(r) : "?") + " (OpenGL " + (v ? reinterpret_cast<const char*>(v) : "?") + ", window)";
  }
  bool can_swap() const override { return true; }
  void drawable_size(int* w, int* h) override { SDL_GL_GetDrawableSize(sh_->window, w, h); }
  void swap() override { SDL_GL_SwapWindow(sh_->window); }

private:
  std::shared_ptr<GlShared> sh_;
};

struct SdlFrontend::Impl {
  Gs& gs;
  PadInput& pad;
  FrontendOptions options;
  SDL_Window* window = nullptr;
  SDL_Renderer* renderer = nullptr;
  SDL_Texture* texture = nullptr;
  int tex_w = 0, tex_h = 0;
  SDL_AudioDeviceID audio = 0;
  AudioSource source;
  std::mutex source_mu;
  std::atomic<std::uint64_t> audio_asked{0}, audio_short{0};  // frames the device asked for, frames the source could not give
  std::chrono::steady_clock::time_point audio_opened;
  int audio_freq = 48000;
  SDL_GameController* controller = nullptr;
  std::uint16_t keys_down = 0;     // bits set while a key holds the button
  std::uint16_t pad_down = 0;      // bits set while a controller button holds it
  std::uint8_t lx = 0x80, ly = 0x80, rx = 0x80, ry = 0x80;
  bool l2_axis = false, r2_axis = false;
  std::uint16_t published_buttons = 0xFFFF;                                 // what publish() last wrote
  std::uint8_t published_axes[4] = {0x80, 0x80, 0x80, 0x80};
  std::atomic<std::uint64_t> presented{0};
  std::shared_ptr<GlShared> gl;  // set in OpenGL mode
  bool gl_host_taken = false;

  Impl(Gs& g, PadInput& p, FrontendOptions o) : gs(g), pad(p), options(std::move(o)) {}

  // What the window's own input (keys, controller) changed since the last call is written to the pad; a bit it did not change stays as
  // it is, so a scripted or --control press survives the window's polling (a window that rewrote the whole word wiped every script).
  void publish() {
    std::uint16_t down = keys_down | pad_down;
    if (l2_axis) down |= 1u << kL2;
    if (r2_axis) down |= 1u << kR2;
    const std::uint16_t now = static_cast<std::uint16_t>(~down);
    const std::uint16_t changed = static_cast<std::uint16_t>(now ^ published_buttons);
    if (changed) {
      pad.buttons.fetch_and(static_cast<std::uint16_t>(~changed | now));
      pad.buttons.fetch_or(static_cast<std::uint16_t>(changed & now));
      published_buttons = now;
    }
    if (lx != published_axes[0]) pad.left_x = published_axes[0] = lx;
    if (ly != published_axes[1]) pad.left_y = published_axes[1] = ly;
    if (rx != published_axes[2]) pad.right_x = published_axes[2] = rx;
    if (ry != published_axes[3]) pad.right_y = published_axes[3] = ry;
  }

  void open_first_controller() {
    if (controller) return;
    for (int i = 0; i < SDL_NumJoysticks(); ++i) {
      if (SDL_IsGameController(i)) {
        controller = SDL_GameControllerOpen(i);
        if (controller) return;
      }
    }
  }

  static void SDLCALL audio_callback(void* user, Uint8* stream, int len) {
    auto* self = static_cast<Impl*>(user);
    const std::size_t frames = static_cast<std::size_t>(len) / 4;
    std::size_t got = 0;
    {
      std::lock_guard<std::mutex> g(self->source_mu);
      if (self->source) got = self->source(reinterpret_cast<std::int16_t*>(stream), frames);
    }
    if (got < frames) std::memset(stream + got * 4, 0, (frames - got) * 4);
    self->audio_asked += frames;
    self->audio_short += frames - got;
  }

  void open_audio() {
    SDL_AudioSpec want;
    SDL_zero(want);
    want.freq = 48000;
    want.format = AUDIO_S16SYS;
    want.channels = 2;
    want.samples = 1024;
    want.callback = &Impl::audio_callback;
    want.userdata = this;
    SDL_AudioSpec have;
    audio = SDL_OpenAudioDevice(nullptr, 0, &want, &have, 0);
    if (audio == 0) {
      std::fprintf(stderr, "frontend: no sound device (%s)\n", SDL_GetError());
      return;
    }
    audio_freq = have.freq;
    audio_opened = std::chrono::steady_clock::now();
    SDL_PauseAudioDevice(audio, 0);
  }

  void ensure_texture(int w, int h) {
    if (texture && w == tex_w && h == tex_h) return;
    if (texture) SDL_DestroyTexture(texture);
    texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ABGR8888, SDL_TEXTUREACCESS_STREAMING, w, h);
    tex_w = w;
    tex_h = h;
    SDL_RenderSetLogicalSize(renderer, w, w * 3 / 4);  // the picture is shown at 4:3 whatever its pixel size
  }
};

SdlFrontend::SdlFrontend(Gs& gs, PadInput& pad, FrontendOptions options) : impl_(new Impl(gs, pad, std::move(options))) {
  Impl& s = *impl_;
  SDL_SetMainReady();
  if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO | SDL_INIT_GAMECONTROLLER) != 0) {
    const std::string msg = std::string("SDL_Init: ") + SDL_GetError();
    delete impl_;
    throw std::runtime_error(msg);
  }
  const int scale = std::max(1, s.options.scale);
  Uint32 flags = SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI | (s.options.fullscreen ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0);
  if (s.options.opengl) {
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
    flags |= SDL_WINDOW_OPENGL;
  }
  s.window = SDL_CreateWindow(s.options.title.c_str(), SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, 640 * scale, 480 * scale, flags);
  if (!s.window) {
    const std::string msg = std::string("SDL_CreateWindow: ") + SDL_GetError();
    SDL_Quit();
    delete impl_;
    throw std::runtime_error(msg);
  }
  if (s.options.opengl) {
    SDL_GLContext ctx = SDL_GL_CreateContext(s.window);
    if (!ctx) {
      const std::string msg = std::string("SDL_GL_CreateContext: ") + SDL_GetError();
      SDL_DestroyWindow(s.window);
      SDL_Quit();
      delete impl_;
      throw std::runtime_error(msg);
    }
    SDL_GL_SetSwapInterval(0);  // the front end paces the pictures itself, and a swap that waits would hold the GS's lock
    SDL_GL_MakeCurrent(s.window, nullptr);  // the backend makes it current on the thread that draws
    s.gl = std::make_shared<GlShared>();
    s.gl->window = s.window;
    s.gl->ctx = ctx;
  } else {
    s.renderer = SDL_CreateRenderer(s.window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!s.renderer) s.renderer = SDL_CreateRenderer(s.window, -1, SDL_RENDERER_SOFTWARE);
    if (!s.renderer) {
      const std::string msg = std::string("SDL_CreateRenderer: ") + SDL_GetError();
      SDL_DestroyWindow(s.window);
      SDL_Quit();
      delete impl_;
      throw std::runtime_error(msg);
    }
    SDL_SetRenderDrawColor(s.renderer, 0, 0, 0, 255);
  }
  s.open_audio();
  s.open_first_controller();
}

std::unique_ptr<GlHost> SdlFrontend::take_gl_host() {
  if (!impl_->gl || impl_->gl_host_taken) return nullptr;
  impl_->gl_host_taken = true;
  return std::make_unique<SdlGlHost>(impl_->gl);
}

SdlFrontend::~SdlFrontend() {
  Impl& s = *impl_;
  if (s.audio) SDL_CloseAudioDevice(s.audio);
  if (s.controller) SDL_GameControllerClose(s.controller);
  if (s.gl) {
    // The backend draws on the window's context: it goes (with the context) before the window does.
    if (s.gl_host_taken) {
      s.gs.vram_view();
      s.gs.set_backend(nullptr);
    } else if (s.gl->ctx) {
      SDL_GL_DeleteContext(s.gl->ctx);
    }
  }
  if (s.texture) SDL_DestroyTexture(s.texture);
  if (s.renderer) SDL_DestroyRenderer(s.renderer);
  SDL_DestroyWindow(s.window);
  SDL_Quit();
  delete impl_;
}

void SdlFrontend::set_audio_source(AudioSource source) {
  std::lock_guard<std::mutex> g(impl_->source_mu);
  impl_->source = std::move(source);
}

const std::atomic<std::uint64_t>& SdlFrontend::presented() const { return impl_->presented; }

std::string SdlFrontend::audio_report() const {
  const Impl& s = *impl_;
  if (!s.audio) return std::string();
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - s.audio_opened).count();
  const double rate = static_cast<double>(s.audio_freq);
  const char* driver = SDL_GetCurrentAudioDriver();
  char line[256];
  std::snprintf(line, sizeof line, "audio: %s, %d Hz; the device asked for %.1f s of sound in %.1f s of run time, %.1f s of it the machine could not supply (silence)", driver ? driver : "?",
                s.audio_freq, static_cast<double>(s.audio_asked.load()) / rate, wall, static_cast<double>(s.audio_short.load()) / rate);
  return line;
}

bool SdlFrontend::run(const std::atomic<bool>& stop) {
  Impl& s = *impl_;
  Gs::Frame frame;
  bool have_picture = false;
  std::uint64_t seen = ~0ull;  // the GS's generation of the picture on the texture
  bool redraw = false;         // the window was uncovered or resized: the picture is shown again
  while (!stop) {
    // Frame pacing: a presentation every 1/60 s at most whatever the renderer does (without vsync it would run flat out and take the
    // GS lock away from the machine).
    const auto frame_start = std::chrono::steady_clock::now();
    SDL_Event e;
    while (SDL_PollEvent(&e)) {
      switch (e.type) {
        case SDL_QUIT: return true;
        case SDL_WINDOWEVENT:
          if (e.window.event == SDL_WINDOWEVENT_EXPOSED || e.window.event == SDL_WINDOWEVENT_SIZE_CHANGED || e.window.event == SDL_WINDOWEVENT_RESTORED) redraw = true;
          break;
        case SDL_KEYDOWN:
        case SDL_KEYUP: {
          if (e.key.repeat) break;
          const bool down = e.type == SDL_KEYDOWN;
          if (down && e.key.keysym.sym == SDLK_F11) {
            const bool fs = (SDL_GetWindowFlags(s.window) & SDL_WINDOW_FULLSCREEN_DESKTOP) != 0;
            SDL_SetWindowFullscreen(s.window, fs ? 0 : SDL_WINDOW_FULLSCREEN_DESKTOP);
          }
          const int bit = key_bit(e.key.keysym.sym);
          if (bit >= 0) {
            if (down) s.keys_down |= static_cast<std::uint16_t>(1u << bit);
            else s.keys_down &= static_cast<std::uint16_t>(~(1u << bit));
          }
          break;
        }
        case SDL_CONTROLLERDEVICEADDED: s.open_first_controller(); break;
        case SDL_CONTROLLERDEVICEREMOVED:
          if (s.controller && e.cdevice.which == SDL_JoystickInstanceID(SDL_GameControllerGetJoystick(s.controller))) {
            SDL_GameControllerClose(s.controller);
            s.controller = nullptr;
            s.pad_down = 0;
            s.lx = s.ly = s.rx = s.ry = 0x80;
            s.l2_axis = s.r2_axis = false;
            s.open_first_controller();
          }
          break;
        case SDL_CONTROLLERBUTTONDOWN:
        case SDL_CONTROLLERBUTTONUP: {
          const int bit = button_bit(e.cbutton.button);
          if (bit >= 0) {
            if (e.type == SDL_CONTROLLERBUTTONDOWN) s.pad_down |= static_cast<std::uint16_t>(1u << bit);
            else s.pad_down &= static_cast<std::uint16_t>(~(1u << bit));
          }
          break;
        }
        case SDL_CONTROLLERAXISMOTION:
          switch (e.caxis.axis) {
            case SDL_CONTROLLER_AXIS_LEFTX: s.lx = stick(e.caxis.value); break;
            case SDL_CONTROLLER_AXIS_LEFTY: s.ly = stick(e.caxis.value); break;
            case SDL_CONTROLLER_AXIS_RIGHTX: s.rx = stick(e.caxis.value); break;
            case SDL_CONTROLLER_AXIS_RIGHTY: s.ry = stick(e.caxis.value); break;
            case SDL_CONTROLLER_AXIS_TRIGGERLEFT: s.l2_axis = e.caxis.value > 16000; break;
            case SDL_CONTROLLER_AXIS_TRIGGERRIGHT: s.r2_axis = e.caxis.value > 16000; break;
            default: break;
          }
          break;
        default: break;
      }
    }
    s.publish();
    // The picture is composed again only when the GS did something since the last one.
    const std::uint64_t gen = s.gs.generation();
    if (s.gl) {
      // OpenGL mode: the backend draws the picture on the window itself (from its host surfaces when it has them)
      if ((gen != seen || redraw) && s.gs.present()) {
        seen = gen;
        redraw = false;
        s.presented.fetch_add(1, std::memory_order_relaxed);
      }
    } else {
      if (gen != seen && s.gs.read_frame(frame) && frame.width > 0 && frame.height > 0) {
        s.ensure_texture(frame.width, frame.height);
        SDL_UpdateTexture(s.texture, nullptr, frame.rgba.data(), frame.width * 4);
        have_picture = true;
        seen = gen;
        s.presented.fetch_add(1, std::memory_order_relaxed);
      }
      SDL_RenderClear(s.renderer);
      if (have_picture) SDL_RenderCopy(s.renderer, s.texture, nullptr, nullptr);
      SDL_RenderPresent(s.renderer);
    }
    if (s.options.status) {
      const std::string title = s.options.status();
      if (!title.empty()) SDL_SetWindowTitle(s.window, title.c_str());
    }
    const auto spent = std::chrono::steady_clock::now() - frame_start;
    const auto period = std::chrono::microseconds(16667);
    if (spent < period) SDL_Delay(static_cast<Uint32>(std::chrono::duration_cast<std::chrono::milliseconds>(period - spent).count()));
  }
  return false;
}

}  // namespace ps2rt
