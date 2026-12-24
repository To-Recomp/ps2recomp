// SPDX-License-Identifier: GPL-3.0-or-later
// VU1 on a thread of its own (Vif1::enable_async, ADR 0008): the same VIF stream gives the same VU1 memory, the same GS state and the
// same GS events as the VU1 running on the feeding thread, and what the program can see does not depend on how fast the thread is.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <thread>
#include <vector>

#include "ps2rt/gif.hpp"
#include "ps2rt/gs.hpp"
#include "ps2rt/vif.hpp"
#include "vu1_asm.hpp"

using namespace t;

namespace {

struct GifTag { u32 w[4]; };
GifTag gtag(u32 nloop, u32 eop, u32 flg, u32 nreg, u32 regs_lo) { return GifTag{{nloop | (eop << 15), (flg << 26) | (nreg << 28), regs_lo, 0}}; }

constexpr u32 kPacketAt = 100;  // quadword address of the packet the program sends

struct Machine {
  std::unique_ptr<ps2rt::Memory> mem = std::make_unique<ps2rt::Memory>();
  ps2rt::Gs gs;
  ps2rt::Gif gif{gs, true};
  std::unique_ptr<ps2rt::Vif1> vif;
  explicit Machine(bool async) {
    vif.reset(new ps2rt::Vif1(*mem, gif));
    if (async) CHECK(vif->enable_async(gif));
  }
  void send(const std::vector<u32>& w) { vif->write_words(reinterpret_cast<const std::uint8_t*>(w.data()), w.size()); }
};

struct Lcg {
  u64 s;
  u32 next(u32 n) { s = s * 6364136223846793005ull + 1442695040888963407ull; return static_cast<u32>((s >> 33) % n); }
};

// A GIF packet of two A+D writes (tag, SIGNAL or FINISH, LABEL) as UNPACK V4-32 data into the packet's place.
std::vector<u32> packet_unpack(u32 k) {
  std::vector<u32> v;
  v.push_back((0x01u << 24) | 0x0101);  // STCYCL cl=1 wl=1, STMOD off: the words arrive as they are
  v.push_back(0x05u << 24);
  v.push_back((0x6Cu << 24) | (3u << 16) | kPacketAt);
  const GifTag tag = gtag(2, 1, 0, 1, 0xE);
  v.insert(v.end(), tag.w, tag.w + 4);
  if (k % 3 == 0) {  // FINISH
    v.insert(v.end(), {0, 0, 0x61, 0});
  } else {           // SIGNAL id k
    v.insert(v.end(), {k + 1, 0xFFFFFFFFu, 0x60, 0});
  }
  v.insert(v.end(), {k * 7 + 1, 0xFFFFFFFFu, 0x62, 0});  // LABEL
  return v;
}

// A random UNPACK somewhere in data memory away from the packet, with a random mask, row, mode and write cycle.
std::vector<u32> random_unpack(Lcg& r) {
  std::vector<u32> v;
  v.push_back((0x01u << 24) | (r.next(2) ? 0x0102 : 0x0101));            // STCYCL: cl=2 wl=1 or cl=1 wl=1 (writes spread or packed)
  v.push_back((0x05u << 24) | r.next(3));                              // STMOD: off, offset, difference
  v.push_back(0x30u << 24 | 0);                                        // STROW
  for (int i = 0; i < 4; ++i) v.push_back(r.next(1000));
  v.push_back(0x20u << 24);                                            // STMASK
  v.push_back(r.next(2) ? 0 : r.next(0xFFFFFFFFu));
  static const u32 fmts[] = {0xC, 0x8, 0x4, 0x0, 0xD, 0x9, 0x5, 0x1, 0xE, 0xA, 0x6, 0x2, 0xF};  // V4/V3/V2/V1 of 32, 16 and 8 bits, V4-5551
  const u32 fmt = fmts[r.next(13)], vn = fmt >> 2, vl = fmt & 3;
  const u32 size = fmt == 15 ? 2 : (vn + 1) * (vl == 0 ? 4 : vl == 1 ? 2 : 1);
  const u32 num = 1 + r.next(12), addr = 200 + r.next(600);
  const bool masked = r.next(2);
  v.push_back(((0x60u | fmt | (masked ? 0x10u : 0u)) << 24) | (num << 16) | addr | (r.next(2) ? (1u << 14) : 0u));
  const u32 words = (num * size + 3) / 4;
  for (u32 i = 0; i < words; ++i) v.push_back(r.next(0xFFFFFFFFu));
  return v;
}

struct Observed {
  std::vector<u32> csr;            // CSR event bits seen after each chunk (and cleared)
  std::vector<u32> irq;            // whether the GS interrupt was pending after each chunk
  u32 final_csr = 0;
  u64 siglblid = 0;
  std::vector<std::uint8_t> data;            // VU1 data memory at the end
  u64 vram_hash = 0;
};

Observed run(bool async, u32 iterations, bool jitter, std::vector<u32>* stream_log = nullptr) {
  Machine m(async);
  Lcg rnd{12345}, jit{99};
  Prog p;
  p.add(UNOP, IADDIU(1, 0, kPacketAt));
  p.add(UNOP, L2(108, 0, 0, 1));  // XGKICK vi1
  p.end();
  std::vector<u32> up;
  up.push_back((0x4Au << 24) | ((p.pc() & 0xFF) << 16) | 0);
  for (u64 x : p.w) { up.push_back(static_cast<u32>(x)); up.push_back(static_cast<u32>(x >> 32)); }
  m.send(up);
  Observed o;
  const auto observe = [&] {
    o.csr.push_back(m.gs.csr_bits() & 3);
    m.gs.priv_write(0x1000, 3);  // clear SIGNAL and FINISH
    o.irq.push_back(m.gs.take_interrupt() ? 1 : 0);
  };
  for (u32 k = 0; k < iterations; ++k) {
    m.send(random_unpack(rnd));
    m.send(packet_unpack(k));
    m.send({(0x14u << 24) | 0});  // MSCAL 0
    if (jitter && jit.next(3) == 0) std::this_thread::sleep_for(std::chrono::microseconds(50 + jit.next(400)));
    observe();
  }
  m.vif->sync();
  observe();
  o.final_csr = o.csr.back();
  o.siglblid = m.gs.priv_read(0x1080);
  o.data.assign(m.vif->vu1_data(), m.vif->vu1_data() + 16384);
  const std::uint8_t* v = m.gs.vram();
  u64 h = 1469598103934665603ull;
  for (u32 i = 0; i < 4u << 20; i += 64) h = (h ^ v[i]) * 1099511628211ull;
  o.vram_hash = h;
  (void)stream_log;
  return o;
}

}  // namespace

int main() {
  const u32 n = 200;
  const Observed ref = run(false, n, false);
  const Observed a1 = run(true, n, false);
  const Observed a2 = run(true, n, true);   // a feeder that is sometimes slow: the thread finishes first, or not, at random
  const Observed a3 = run(true, n, true);

  // What the thread did to VU1 and to the GS is what the feeding thread's VU1 does: memory, local memory, the last signal and label.
  CHECK(a1.data == ref.data);
  CHECK(a2.data == ref.data);
  CHECK_EQ(a1.siglblid, ref.siglblid);
  CHECK_EQ(a2.siglblid, ref.siglblid);
  CHECK_EQ(a1.vram_hash, ref.vram_hash);
  CHECK_EQ(a2.vram_hash, ref.vram_hash);
  CHECK(ref.siglblid != 0);

  // When the program sees the events does not depend on the host's timing: every run sees the same at every step.
  CHECK(a1.csr == a2.csr && a1.csr == a3.csr);
  CHECK(a1.irq == a2.irq && a1.irq == a3.irq);

  // The events come a fixed distance behind the stream, not the moment the thread has made them: the first chunks show none,
  // whatever the thread's speed, and by the end (after sync) they all arrived.
  u32 early = 0, total = 0;
  for (u32 k = 0; k < n; ++k) {
    if (k < ps2rt::Vif1::kEventLag / 3) early += a1.csr[k] + a1.irq[k];
    total += a1.csr[k] != 0;
  }
  CHECK_EQ(early, 0);
  CHECK(total > 0);
  CHECK(ref.csr[0] != 0);  // the thread-less VU1 reports at once

  if (failures()) {
    std::printf("%d check(s) failed\n", failures());
    return 1;
  }
  std::puts("vu1 thread tests passed");
  return 0;
}
