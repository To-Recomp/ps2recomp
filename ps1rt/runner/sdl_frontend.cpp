// SPDX-License-Identifier: GPL-3.0-or-later
#include "sdl_frontend.hpp"

#include <algorithm>
#include <cstring>
#include <mutex>
#include <stdexcept>

#include "shell.hpp"

namespace ps1rt {

namespace {
using ps2rt::sdl3::Action;
// The pad word bit of each action (0 = select ... 15 = square, as Sio::set_pad): south is cross, east circle, west square, north triangle.
constexpr int kBit[ps2rt::sdl3::kActionCount] = {
    /*up*/ 4, /*down*/ 6, /*left*/ 7, /*right*/ 5, /*south*/ 14, /*east*/ 13, /*west*/ 15, /*north*/ 12, /*l1*/ 10, /*r1*/ 11, /*l2*/ 8, /*r2*/ 9, /*start*/ 3, /*select*/ 0,
};
}  // namespace

struct SdlFrontend::Impl {
  Machine& m;
  std::unique_ptr<ps2rt::sdl3::Shell> shell;
  std::mutex mu;
  std::vector<u32> frame;
  int fw = 0, fh = 0;
  bool fresh = false;
  explicit Impl(Machine& machine) : m(machine) {}
};

SdlFrontend::SdlFrontend(Machine& machine, std::string title, int scale, bool fullscreen, bool allow_restart, bool can_states) : impl_(std::make_unique<Impl>(machine)) {
  ps2rt::sdl3::ShellOptions o;
  o.title = std::move(title);
  o.width = 320;
  o.height = 240;
  o.aspect = 4.0 / 3.0;  // the picture keeps its 4:3 shape whatever its pixel size
  o.cli_scale = scale;
  o.cli_fullscreen = fullscreen;
  o.allow_restart = allow_restart;
  o.can_speed = true;
  o.can_pause = true;
  o.can_states = can_states;
  o.can_resolution = true;
  Impl* im = impl_.get();
  impl_->shell = std::make_unique<ps2rt::sdl3::Shell>(o, [im](std::int16_t* stereo, std::uint32_t frames) {
    // Paused: silence, and the SPU is not asked for anything (its audio is part of the frozen game, not to be generated ahead of it).
    if (im->shell->paused()) {
      std::memset(stereo, 0, frames * 4u);
      return;
    }
    im->m.spu.render(reinterpret_cast<s16*>(stereo), frames, static_cast<u32>(im->shell->speed()));
  });
}

SdlFrontend::~SdlFrontend() = default;

void SdlFrontend::set_state_hooks(StateAct act, StateInfo info) {
  impl_->shell->set_state_handlers(
      [act = std::move(act)](bool save, int slot, bool french) {
        const auto r = act(save, slot, french);
        return ps2rt::sdl3::StateReply{r.first, r.second};
      },
      [info = std::move(info)](int slot, bool french) {
        const auto r = info(slot, french);
        return ps2rt::sdl3::StateSlotInfo{r.first, r.second};
      });
}

int SdlFrontend::resolution() const { return impl_->shell->resolution(); }
int SdlFrontend::speed() const { return impl_->shell->speed(); }
bool SdlFrontend::paused() const { return impl_->shell->paused(); }

bool SdlFrontend::restart_requested() const { return impl_->shell->restart_requested(); }

void SdlFrontend::publish_frame() {
  std::vector<u32> pic;
  int w = 0, h = 0;
  if (!impl_->m.gpu.display(pic, w, h)) {
    pic.assign(320 * 240, 0xff000000u);
    w = 320;
    h = 240;
  }
  {
    std::lock_guard<std::mutex> g(impl_->mu);
    impl_->frame.swap(pic);
    impl_->fw = w;
    impl_->fh = h;
    impl_->fresh = true;
  }
  impl_->shell->note_frame();
}

void SdlFrontend::run(const std::atomic<bool>& stop) {
  Impl& s = *impl_;
  std::vector<u32> pic;
  while (!stop) {
    if (!s.shell->poll()) return;
    if (s.shell->take_swap_request()) swap_requested = true;
    // Pad state: held keys and controller buttons (active low).
    const ps2rt::sdl3::Shell::Pad& p = s.shell->pad();
    u16 word = 0xffff;
    for (int a = 0; a < ps2rt::sdl3::kActionCount; ++a)
      if (p.actions & (1u << a)) word &= static_cast<u16>(~(1u << kBit[a]));
    if (p.l3) word &= static_cast<u16>(~(1u << 1));
    if (p.r3) word &= static_cast<u16>(~(1u << 2));
    s.m.sio.set_pad(0, word, p.rx, p.ry, p.lx, p.ly, true);  // always a DualShock: see runner.cpp

    int w = 0, h = 0;
    bool fresh = false;
    {
      std::lock_guard<std::mutex> g(s.mu);
      if (s.fresh) {
        pic.swap(s.frame);
        w = s.fw;
        h = s.fh;
        s.fresh = false;
        fresh = true;
      }
    }
    s.shell->present(fresh && w > 0 && h > 0 ? pic.data() : nullptr, w, h);
  }
}

}  // namespace ps1rt
