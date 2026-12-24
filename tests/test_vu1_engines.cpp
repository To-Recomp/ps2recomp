// The VU1 engine against the frozen reference interpreter (tests/vu1_ref): random microprograms over random machines (operands from a
// pool of the awkward values: zeros of both signs, denormals, exponent 255, the largest and smallest normals, cancellation) run on
// both; every register, flag, the data memory and the packets must come out equal.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

#include "ref_vu1.hpp"
#include "vu1.hpp"

using namespace ps2rt;

namespace {

std::uint64_t g_block_pairs = 0, g_interp_pairs = 0, g_early = 0, g_native = 0;  // what the block engine and the machine code back end did over all the programs
int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

struct Sink : GifSink {
  std::uint64_t h = replay::kFnvBasis;
  int n = 0;
  void submit(int path, const std::uint8_t* data, std::size_t qwords) override {
    const std::uint32_t head[2] = {static_cast<std::uint32_t>(path), static_cast<std::uint32_t>(qwords)};
    h = replay::fnv(h, head, sizeof head);
    h = replay::fnv(h, data, qwords * 16);
    ++n;
  }
};

std::mt19937_64 rng(2024);
std::uint32_t r32() { return static_cast<std::uint32_t>(rng()); }

std::uint32_t special_float() {
  switch (r32() % 20) {
    case 0: return 0;
    case 1: return 0x80000000u;
    case 2: return 0x00000001u | ((r32() & 1) << 31);                 // denormal
    case 3: return (r32() & 0x007FFFFFu) | ((r32() & 1) << 31);       // denormal
    case 4: return 0x7F800000u | (r32() & 0x807FFFFFu);               // exponent 255 (inf / nan patterns)
    case 5: return 0x7F7FFFFFu | ((r32() & 1) << 31);                 // largest normal
    case 6: return 0x00800000u | ((r32() & 1) << 31);                 // smallest normal
    case 7: return 0x3F800000u | ((r32() & 1) << 31);                 // 1.0
    case 8: return 0x7F000000u | (r32() & 0x807FFFFFu);               // huge
    case 9: return 0x00800000u | (r32() & 0x807FFFFFu);               // tiny
    case 10: return 0x3F800001u;                                      // 1 + ulp (cancellation)
    case 11: return 0xBF800000u;
    case 12: return 0x5F000000u | (r32() & 0x00FFFFFFu);
    default: {
      // a modest value
      const float f = static_cast<float>(static_cast<int>(r32() % 20000) - 10000) / static_cast<float>(1 + r32() % 64);
      std::uint32_t b;
      std::memcpy(&b, &f, 4);
      return b;
    }
  }
}

std::uint32_t reg(int n) { return r32() % n; }

std::uint32_t upper_word() {
  for (;;) {
    const std::uint32_t dest = r32() % 16, ft = reg(6), fs = reg(6), fd = reg(6);
    std::uint32_t f;
    switch (r32() % 8) {
      case 0: f = r32() % 0x1C; break;          // add/sub/madd/msub/max/mini with a broadcast operand, mulbc
      case 1: f = 0x1C + r32() % 0x14; break;   // the Q and I forms and the vector forms
      case 2: f = 0x28 + r32() % 6; break;
      default: f = 0x3C + (r32() & 3); break;  // special group: the accumulator forms, conversions, ABS, CLIP, OPMULA
    }
    std::uint32_t w = (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | f;
    // special group: idx = (fd << 2) | (f & 3), fd chosen from the valid indices
    if (f >= 0x3C) {
      static const int kIdx[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 44, 45, 46, 47};
      const int idx = kIdx[r32() % (sizeof kIdx / sizeof kIdx[0])];
      w = (dest << 21) | (ft << 16) | (fs << 11) | (static_cast<std::uint32_t>(idx >> 2) << 6) | (0x3Cu | (idx & 3));
    }
    // validate on a scratch reference machine
    vu1ref::Core probe;
    vu1ref::Pending pd;
    try {
      probe.upper(w, pd);
    } catch (const Fault&) {
      continue;
    }
    return w;
  }
}

std::uint32_t special(std::uint32_t fd, std::uint32_t f, std::uint32_t dest, std::uint32_t ft, std::uint32_t fs) {
  return (0x40u << 25) | (dest << 21) | (ft << 16) | (fs << 11) | (fd << 6) | f;
}

std::uint32_t lower_word(int pos, int total, bool allow_branch) {
  const std::uint32_t dest = r32() % 16, it = 1 + reg(7), is = 1 + reg(7), vfr = reg(6), imm = r32() % 64, imm11 = imm & 0x7FF;
  switch (r32() % 30) {
    case 0: return (0u << 25) | (dest << 21) | (vfr << 16) | (is << 11) | imm11;                  // LQ
    case 1: return (1u << 25) | (dest << 21) | (it << 16) | (vfr << 11) | imm11;                  // SQ
    case 2: return (4u << 25) | (dest << 21) | (it << 16) | (is << 11) | imm11;                   // ILW
    case 3: return (5u << 25) | (dest << 21) | (it << 16) | (is << 11) | imm11;                   // ISW
    case 4: return (8u << 25) | ((imm >> 11) << 21) | (it << 16) | (is << 11) | imm11;           // IADDIU
    case 5: return (9u << 25) | (it << 16) | (is << 11) | imm11;                                  // ISUBIU
    case 6: return special(1 + reg(7), 0x30 + (r32() % 2), 0, it, is);                           // IADD ISUB
    case 7: return special(1 + reg(7), 0x34 + (r32() % 2), 0, it, is);                           // IAND IOR
    case 8: return special(r32() & 31, 0x32, 0, it, is);                                          // IADDI
    case 9: return special(12, 0x3C, dest, vfr, reg(6));                                          // MOVE
    case 10: return special(12, 0x3D, dest, vfr, reg(6));                                         // MR32
    case 11: return special(13, 0x3C + (r32() & 3), dest, vfr, is);                               // LQI SQI LQD SQD
    case 12: return special(14, 0x3C + (r32() % 3), r32() % 16, vfr, reg(6));                       // DIV SQRT RSQRT (dest holds the lane selects)
    case 13: return special(14, 0x3F, 0, 0, 0);                                                   // WAITQ
    case 14: return special(15, 0x3C + (r32() % 4), dest, it, is) | 0;                            // MTIR MFIR ILWR ISWR
    case 15: return special(16, 0x3C + (r32() & 3), r32() % 16, vfr, reg(6));                        // RNEXT RGET RINIT RXOR
    case 16: return special(25, 0x3C, dest, vfr, 0);                                              // MFP
    case 17: return special(26, 0x3C + (r32() & 1), 0, it, 0);                                    // XTOP XITOP
    case 18: return special(28 + r32() % 4, 0x3C + (r32() & 3), r32() % 4, 0, reg(6));              // EFU group
    case 19: return special(30, 0x3F, 0, 0, 0);                                                   // WAITP
    case 20: { static const int k[] = {0x10, 0x11, 0x12, 0x13}; return (static_cast<std::uint32_t>(k[r32() % 4]) << 25) | (r32() & 0xFFFFFF); }  // FC*
    case 21: { static const int k[] = {0x14, 0x16, 0x17}; return (static_cast<std::uint32_t>(k[r32() % 3]) << 25) | (((r32() >> 11) & 1) << 21) | (it << 16) | (r32() & 0x7FF); }  // FSEQ FSAND FSOR
    case 22: return (0x15u << 25) | (r32() & 0x1FFFFFF);                                          // FSSET
    case 23: { static const int k[] = {0x18, 0x1A, 0x1B}; return (static_cast<std::uint32_t>(k[r32() % 3]) << 25) | (it << 16) | (is << 11); }  // FMEQ FMAND FMOR
    case 24: return (0x1Cu << 25) | (it << 16);                                                   // FCGET
    case 25: case 26: {
      if (!allow_branch || pos + 3 >= total) return 0x8000033Cu;
      const int span = total - 1 - (pos + 1);
      const int off = 1 + static_cast<int>(r32() % static_cast<std::uint32_t>(span > 1 ? span : 1));
      static const int op[] = {0x20, 0x28, 0x29, 0x2C, 0x2D, 0x2E, 0x2F};
      const int o = op[r32() % 7];
      return (static_cast<std::uint32_t>(o) << 25) | (it << 16) | (is << 11) | (static_cast<std::uint32_t>(off) & 0x7FF);
    }
    default: return 0x8000033Cu;  // NOP
  }
}

struct Prog {
  std::vector<std::uint64_t> pairs;
};

Prog make_program() {
  Prog p;
  const int n = std::getenv("ONEOP") ? 1 : 8 + static_cast<int>(r32() % 40);
  bool prev_branch = false;
  for (int i = 0; i < n; ++i) {
    std::uint32_t hi = (r32() % 6 == 0) ? 0x000002FFu : upper_word();
    std::uint32_t lo = lower_word(i, n, !prev_branch && i < n - 3);
    const std::uint32_t op = lo >> 25;
    const bool is_branch = (op >= 0x20 && op <= 0x2F && op != 0x2A && op != 0x2B) || op == 0x24 || op == 0x25;
    prev_branch = is_branch;
    if (r32() % 25 == 0 && !is_branch) {  // LOI: the lower word is a float
      hi |= 0x80000000u;
      lo = special_float();
    }
    p.pairs.push_back((static_cast<std::uint64_t>(hi) << 32) | lo);
  }
  // E bit on a pair, then its delay slot, then more code that must not run
  p.pairs.push_back((static_cast<std::uint64_t>(upper_word() | 0x40000000u) << 32) | 0x8000033Cu);
  p.pairs.push_back((static_cast<std::uint64_t>(upper_word()) << 32) | 0x8000033Cu);
  for (int i = 0; i < 4; ++i) p.pairs.push_back((static_cast<std::uint64_t>(upper_word()) << 32) | 0x8000033Cu);
  return p;
}


template <class C>
void setup(C& c, const Prog& p, std::mt19937_64& g) {
  std::memset(c.micro, 0, sizeof c.micro);
  for (std::size_t i = 0; i < p.pairs.size(); ++i) std::memcpy(c.micro + i * 8, &p.pairs[i], 8);
  (void)g;
}

void fill_state(replay::Vu1Regs& r, std::vector<std::uint8_t>& data) {
  std::memset(&r, 0, sizeof r);
  for (int i = 0; i < 32; ++i)
    for (int k = 0; k < 4; ++k) r.vf[i].w[k] = special_float();
  r.vf[0].w[0] = r.vf[0].w[1] = r.vf[0].w[2] = 0;
  r.vf[0].w[3] = 0x3F800000u;
  for (int i = 1; i < 16; ++i) r.vi[i] = static_cast<std::uint16_t>(r32() % 400);
  for (int k = 0; k < 4; ++k) { const std::uint32_t b = special_float(); std::memcpy(&r.acc[k], &b, 4); }
  std::uint32_t b = special_float(); std::memcpy(&r.q, &b, 4);
  b = special_float(); std::memcpy(&r.p, &b, 4);
  b = special_float(); std::memcpy(&r.i, &b, 4);
  r.r = 0x3F800000u | (r32() & 0x7FFFFF);
  r.status = r32() & 0xFFF; r.mac = r32() & 0xFFFF; r.clip = r32() & 0xFFFFFF;
  r.top = r32() & 0x3FF; r.itop = r32() & 0x3FF;
  data.resize(16384);
  for (std::size_t i = 0; i < data.size(); i += 4) {
    const std::uint32_t v = (r32() & 3) ? special_float() : (r32() % 500);
    std::memcpy(&data[i], &v, 4);
  }
}

// A loop: a counter in vi15 (which the random lower words never touch), a body of random pairs without branches, the counter step and the
// backward branch with a random pair in its delay slot, run 2 to 6 times; then the E bit. Blocks start at the loop head again and again, with
// results of the last iteration still in flight: the entry checks and the carried-over pipelines.
Prog make_loop_program() {
  Prog p;
  const std::uint32_t iters = 2 + r32() % 5;
  auto pair = [](std::uint32_t hi, std::uint32_t lo) { return (static_cast<std::uint64_t>(hi) << 32) | lo; };
  p.pairs.push_back(pair(0x000002FFu, (8u << 25) | (15u << 16) | iters));  // IADDIU vi15, vi0, iters
  const int body = 3 + static_cast<int>(r32() % 14);
  const int head = static_cast<int>(p.pairs.size());
  for (int i = 0; i < body; ++i) {
    std::uint32_t hi = (r32() % 6 == 0) ? 0x000002FFu : upper_word();
    std::uint32_t lo = lower_word(i, body, false);
    if (r32() % 25 == 0) { hi |= 0x80000000u; lo = special_float(); }
    p.pairs.push_back(pair(hi, lo));
  }
  p.pairs.push_back(pair((r32() % 3 == 0) ? 0x000002FFu : upper_word(), (9u << 25) | (15u << 16) | (15u << 11) | 1));  // ISUBIU vi15, vi15, 1
  const int br = static_cast<int>(p.pairs.size());
  const std::uint32_t off = static_cast<std::uint32_t>(head - (br + 1)) & 0x7FFu;
  p.pairs.push_back(pair(upper_word(), (0x29u << 25) | (15u << 16) | off));  // IBNE vi15, vi0, head
  p.pairs.push_back(pair(upper_word(), 0x8000033Cu));                           // delay slot
  p.pairs.push_back(pair(upper_word() | 0x40000000u, 0x8000033Cu));
  for (int i = 0; i < 5; ++i) p.pairs.push_back(pair(upper_word(), 0x8000033Cu));
  return p;
}

// Several programs one after the other on the same machine (micro memory rewritten between them, as an MPG upload does, the machine as the
// last one left it): every engine must leave what the reference leaves, and the block engine must not run a program it translated before the upload.
void run_sequence(int seed_info, const std::vector<Prog>& progs) {
  replay::Vu1Regs regs;
  std::vector<std::uint8_t> data;
  fill_state(regs, data);
  auto run_all = [&](auto& core, Sink& sink, std::string& fault) {
    core.sink = &sink;
    std::memcpy(core.data, data.data(), data.size());
    core.load_regs(regs);
    for (const Prog& p : progs) {
      setup(core, p, rng);
      try { core.run(0); } catch (const Fault& f) { fault = f.what(); return; }
    }
  };
  vu1ref::Core ref;
  Sink s2;
  std::string e2;
  run_all(ref, s2, e2);
  for (int e = 0; e < 3; ++e) {
    vu1::Core c;
    c.engine = e == 0 ? vu1::Engine::Interp : e == 1 ? vu1::Engine::Fast : vu1::Engine::Jit;
    Sink s1;
    std::string e1;
    run_all(c, s1, e1);
    if (e) { g_block_pairs += c.stats.block_pairs; g_interp_pairs += c.stats.interp_pairs; g_early += c.stats.early_exits; }
    if (e == 2) g_native += c.stats.native_blocks;
    CHECK(e1 == e2, "sequence %d (engine %d): fault '%s' vs reference '%s'", seed_info, e, e1.c_str(), e2.c_str());
    if (!e1.empty() || !e2.empty()) continue;
    replay::Vu1Regs a, b;
    c.save_regs(a);
    ref.save_regs(b);
    CHECK(std::memcmp(&a, &b, sizeof a) == 0 && std::memcmp(c.data, ref.data, 16384) == 0, "sequence %d (engine %d): the machine differs from the reference", seed_info, e);
    CHECK(s1.h == s2.h && s1.n == s2.n, "sequence %d (engine %d): packets differ", seed_info, e);
  }
}


std::uint64_t check_engine(const Prog& p, const replay::Vu1Regs& regs, const std::vector<std::uint8_t>& data, vu1ref::Core& ref, const Sink& s2, const std::string& e2, int seed_info, int variant,
                           vu1::Engine engine);

void run_one(int seed_info) {
  const Prog p = make_program();
  replay::Vu1Regs regs;
  std::vector<std::uint8_t> data;
  fill_state(regs, data);
  vu1ref::Core ref;
  Sink s2;
  ref.sink = &s2;
  setup(ref, p, rng);
  std::memcpy(ref.data, data.data(), data.size());
  ref.load_regs(regs);
  std::string e2;
  try { ref.run(0); } catch (const Fault& f) { e2 = f.what(); }
  // The engine twice where the CPU has AVX2: with the 256-bit FMAC routines and with the SSE2 ones (identical results by construction,
  // which this checks); the pairs of a Core are decoded with whichever set is selected when it first runs them.
  for (int variant = 0; variant < 2; ++variant) {
    if (variant == 1 && !vu1::avx2_active()) break;
    vu1::force_sse2(variant == 1);
    const std::uint64_t ci = check_engine(p, regs, data, ref, s2, e2, seed_info, variant, vu1::Engine::Interp);
    const std::uint64_t cf = check_engine(p, regs, data, ref, s2, e2, seed_info, variant, vu1::Engine::Fast);
    const std::uint64_t cj = check_engine(p, regs, data, ref, s2, e2, seed_info, variant, vu1::Engine::Jit);
    // the block engine's and the machine code's cycle count (what the flags and the Q/P latencies were timed by) is the interpreter's
    CHECK(ci == cj, "program %d (variant %d): cycles %llu (machine code) vs %llu (interpreter)", seed_info, variant, static_cast<unsigned long long>(cj), static_cast<unsigned long long>(ci));
    if (ci != cf || ci != cj) for (std::size_t i = 0; i < p.pairs.size(); ++i) std::printf("    %2zu: %08x %08x\n", i, static_cast<std::uint32_t>(p.pairs[i] >> 32), static_cast<std::uint32_t>(p.pairs[i]));
    CHECK(ci == cf, "program %d (variant %d): cycles %llu (block engine) vs %llu (interpreter)", seed_info, variant, static_cast<unsigned long long>(cf), static_cast<unsigned long long>(ci));
  }
  vu1::force_sse2(false);
}

std::uint64_t check_engine(const Prog& p, const replay::Vu1Regs& regs, const std::vector<std::uint8_t>& data, vu1ref::Core& ref, const Sink& s2, const std::string& e2, int seed_info, int variant,
                           vu1::Engine engine) {
  vu1::Core fast;
  fast.engine = engine;
  Sink s1;
  fast.sink = &s1;
  setup(fast, p, rng);
  std::memcpy(fast.data, data.data(), data.size());
  fast.load_regs(regs);
  std::string e1;
  try { fast.run(0); } catch (const Fault& f) { e1 = f.what(); }
  CHECK(e1 == e2, "program %d (variant %d, engine %d): fault differs: '%s' vs reference '%s'", seed_info, variant, static_cast<int>(engine), e1.c_str(), e2.c_str());
  if (!e1.empty() || !e2.empty()) return 0;
  replay::Vu1Regs a, b;
  fast.save_regs(a);
  ref.save_regs(b);
  const bool same = std::memcmp(&a, &b, sizeof a) == 0 && std::memcmp(fast.data, ref.data, 16384) == 0;
  if (!same) {
    for (int i = 0; i < 32; ++i)
      if (std::memcmp(&a.vf[i], &b.vf[i], 16)) std::printf("  vf%d: %08x %08x %08x %08x vs reference %08x %08x %08x %08x\n", i, a.vf[i].w[0], a.vf[i].w[1], a.vf[i].w[2], a.vf[i].w[3], b.vf[i].w[0], b.vf[i].w[1], b.vf[i].w[2], b.vf[i].w[3]);
    for (int i = 0; i < 4; ++i) if (std::memcmp(&a.acc[i], &b.acc[i], 4)) std::printf("  acc%d differs\n", i);
    std::printf("  status %03x/%03x mac %04x/%04x clip %06x/%06x q %08x/%08x p %08x/%08x r %08x/%08x tpc %u/%u\n", a.status, b.status, a.mac, b.mac, a.clip, b.clip,
                *reinterpret_cast<std::uint32_t*>(&a.q), *reinterpret_cast<std::uint32_t*>(&b.q), *reinterpret_cast<std::uint32_t*>(&a.p), *reinterpret_cast<std::uint32_t*>(&b.p), a.r, b.r, a.tpc, b.tpc);
    for (int i = 0; i < 16; ++i) if (a.vi[i] != b.vi[i]) std::printf("  vi%d %u vs %u\n", i, a.vi[i], b.vi[i]);
    if (std::memcmp(fast.data, ref.data, 16384)) std::printf("  data memory differs\n");
    for (std::size_t i = 0; i < p.pairs.size() && i < 20; ++i) std::printf("    %2zu: %08x %08x\n", i, static_cast<std::uint32_t>(p.pairs[i] >> 32), static_cast<std::uint32_t>(p.pairs[i]));
  }
  CHECK(same, "program %d (variant %d, engine %d): the machine differs from the reference", seed_info, variant, static_cast<int>(engine));
  CHECK(s1.h == s2.h && s1.n == s2.n, "program %d (variant %d, engine %d): packets differ", seed_info, variant, static_cast<int>(engine));
  return fast.cycle;
}

}  // namespace

int main(int argc, char** argv) {
  const int programs = argc > 1 ? std::atoi(argv[1]) : 4000;
  for (int i = 0; i < programs && g_fail < 5; ++i) {
    run_one(i);
    if (i % 4 == 0) run_sequence(i, {make_loop_program()});
    if (i % 4 == 1) run_sequence(i, {make_program(), make_program(), make_loop_program()});
  }
  // the sequences must have run mostly in blocks, and left some of them before their end (entry stalls, waits for Q/P): else nothing was tested
  CHECK(g_block_pairs > 5 * g_interp_pairs && g_early > 0, "block engine ran %llu pairs in blocks, %llu in the interpreter, %llu early exits", static_cast<unsigned long long>(g_block_pairs), static_cast<unsigned long long>(g_interp_pairs), static_cast<unsigned long long>(g_early));
  CHECK(!vu1::avx2_cpu() || g_native > 0, "no block ran as machine code on a CPU with AVX2");
  if (g_fail) {
    std::printf("%d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("vu1 engine tests passed (%d random programs)\n", programs);
  return 0;
}
