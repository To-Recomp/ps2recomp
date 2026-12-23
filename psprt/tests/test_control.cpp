// SPDX-License-Identifier: GPL-3.0-or-later
// The --control line protocol: frames run only when asked, answers come in order, bad lines do not end the session.
#include <sstream>

#include "psprt/control.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {
struct Fake : ControlHost {
  u64 f = 0;
  std::vector<std::pair<u32, u64>> presses;
  std::vector<u8> mem = std::vector<u8>(16, 0xab);
  bool quit_called = false;
  std::string ring_asked;
  u64 frame() const override { return f; }
  void press(u32 m, u64 h) override { presses.emplace_back(m, h); }
  bool shot(const std::string& p) override { return p != "bad"; }
  bool peek(u32 a, u32 n, std::vector<u8>& out) override {
    if (a + n > mem.size()) return false;
    out.assign(mem.begin() + a, mem.begin() + a + n);
    return true;
  }
  bool poke(u32 a, const std::vector<u8>& b) override {
    if (a + b.size() > mem.size()) return false;
    std::copy(b.begin(), b.end(), mem.begin() + a);
    return true;
  }
  bool dump(const std::string&) override { return true; }
  bool ring(const std::string& p, u32 n) override { ring_asked = p + ":" + std::to_string(n); return p != "bad"; }
  u64 hash() override { return 0x1234; }
  std::vector<std::pair<std::string, u64>> stats() override { return {{"frames", f}, {"stencil test func 3", 7}}; }
  void quit() override { quit_called = true; }
};

// Runs the session the way the machine does: one on_frame per frame until the host quits.
std::string play(const std::string& script, Fake& h, u64 max_frames = 100) {
  std::istringstream in(script);
  std::ostringstream out;
  ControlSession s(in, out, h);
  while (!h.quit_called && h.f < max_frames) {
    ++h.f;
    s.on_frame();
  }
  return out.str();
}
}  // namespace

int main() {
  {
    Fake h;
    const std::string out = play("frame\nrun 5\nframe\nrun 2\nquit\n", h);
    // commands before the first `run` execute in frame 1; `run 5` ends in frame 6, `run 2` in frame 8
    CHECK(out == "ok frame 1\nok frame 6\nok frame 6\nok frame 8\nok\n");
    CHECK(h.f == 8 && h.quit_called);
  }
  {
    Fake h;
    const std::string out = play("ring a.txt\nring b.txt 100\nring bad\nring c 0\nring d 70000\nring e 5 6\n", h);
    CHECK(out == "ok\nok\nerr ring PATH [N]: needs PSPRT_BLOCK_RING=1 and code from psp-gen --trace-blocks\nerr ring PATH [N]: needs PSPRT_BLOCK_RING=1 and code from psp-gen --trace-blocks\n"
                 "err ring PATH [N]: needs PSPRT_BLOCK_RING=1 and code from psp-gen --trace-blocks\nerr ring PATH [N]: needs PSPRT_BLOCK_RING=1 and code from psp-gen --trace-blocks\n");
    CHECK(h.ring_asked == "bad:4096");  // the last accepted request: a.txt (4096), b.txt (100), then bad (4096)
  }
  {
    Fake h;
    const std::string out = play("stats\npress cross+circle 3\npress nonsense 3\npress up 0\nbogus\npoke 2 beef\npeek 1 4\npeek 14 4\npoke 99 00\nshot bad\nshot x\nhash\n", h);
    CHECK(h.presses.size() == 1 && h.presses[0].first == (0x4000u | 0x2000u) && h.presses[0].second == 3);
    CHECK(out ==
          "ok frames=1 stencil_test_func_3=7\nok\nerr press BUTTONS HOLD (buttons joined by +)\nerr press BUTTONS HOLD (buttons joined by +)\nerr unknown command bogus\nok\n"
          "ok abbeefab\nerr peek ADDR LEN (main RAM or VRAM, at most 1 MiB)\nerr poke ADDR HEXBYTES (main RAM or VRAM)\n"
          "err cannot write the picture\nok\nok 0000000000001234\n");
    CHECK(h.quit_called);  // end of input ends the game
  }
  return g_failures ? 1 : 0;
}
