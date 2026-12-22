// SPDX-License-Identifier: GPL-3.0-or-later
// Synthetic words and a synthetic module only; no game data.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "a64rt/exec.hpp"
#include "a64rt/runtime.hpp"
#include "ps2recomp/a64.hpp"
#include "ps2recomp/codegen_a64.hpp"
#include "ps2recomp/nro.hpp"

using namespace ps2recomp;
using a64rt::Cpu;
using a64rt::u64;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)
#define CHECK_EQ(a, b)                                                                                                              \
  do {                                                                                                                              \
    const auto va_ = (a);                                                                                                           \
    const auto vb_ = (b);                                                                                                           \
    if (!(va_ == vb_)) {                                                                                                            \
      std::fprintf(stderr, "%s:%d: %s == %s failed: %llx vs %llx\n", __FILE__, __LINE__, #a, #b, (unsigned long long)va_, (unsigned long long)vb_); \
      ++g_failures;                                                                                                                 \
    }                                                                                                                               \
  } while (0)

static std::string dis(std::uint32_t raw, std::uint64_t pc = 0x1000) { return a64::disassemble(a64::decode(raw), pc); }

static void test_decode_text() {
  struct T { std::uint32_t raw; const char* text; };
  const T t[] = {
      {0xd503201f, "nop"}, {0xd65f03c0, "ret"}, {0x91000400, "add x0, x0, #0x1"}, {0xd1004129, "sub x9, x9, #0x10"}, {0xf100051f, "cmp x8, #0x1"},
      {0xaa0103e0, "mov x0, x1"}, {0x52800020, "mov w0, #0x1"}, {0x910003fd, "mov x29, sp"}, {0xa9bf7bfd, "stp x29, x30, [sp, #-0x10]!"},
      {0xf9400108, "ldr x8, [x8]"}, {0x79c00108, "ldrsh w8, [x8]"}, {0xb8a95908, "ldrsw x8, [x8, w9, uxtw #2]"}, {0x9b0a7d28, "mul x8, x9, x10"},
      {0xd3430d08, "ubfx x8, x8, #3, #1"}, {0x93407d08, "sxtw x8, w8"}, {0x9a881020, "csel x0, x1, x8, ne"}, {0x1a9f17e8, "cset w8, eq"},
      {0xb4000048, "cbz x8, #0x1008"}, {0x54000041, "b.ne #0x1008"}, {0x14000010, "b #0x1040"}, {0x94000010, "bl #0x1040"}, {0xd63f0100, "blr x8"},
      {0xd61f0100, "br x8"}, {0x1e202008, "fcmp s0, #0.0"}, {0x1e612808, "fadd d8, d0, d1"}, {0x9e780000, "fcvtzs x0, d0"}, {0x1e260000, "fmov w0, s0"},
      {0x5e21d805, "scvtf s5, s0"}, {0x1ac80c28, "sdiv w8, w1, w8"}, {0x93c81d29, "extr x9, x9, x8, #7"}, {0xdac01108, "clz x8, x8"}, {0xdac00d08, "rev x8, x8"},
      {0xa8c17bfd, "ldp x29, x30, [sp], #0x10"}, {0xf8408c08, "ldr x8, [x0, #0x8]!"}, {0x08dffc08, "ldarb w8, [x0]"}, {0x88017c08, "stxr w1, w8, [x0]"},
  };
  for (const T& x : t) {
    const std::string got = dis(x.raw);
    if (got != x.text) std::fprintf(stderr, "%08x: got '%s', expected '%s'\n", x.raw, got.c_str(), x.text);
    CHECK(got == x.text);
  }
  CHECK(a64::decode(0x00000000).op == a64::Op::Udf);
  CHECK(a64::decode(0xffffffff).op == a64::Op::Invalid);
  // pc-relative forms use the pc argument
  CHECK(dis(0x10000000 | 8, 0x2000) == "adr x8, #0x2000");
  CHECK(a64::decode(0x90000008).imm == 0);  // adrp x8, <page of pc>
  // a decoder usable at compile time
  static_assert(a64::decode(0x91000400).op == a64::Op::AddSubImm, "constexpr decode");
}

// helpers
static Cpu fresh() { return Cpu(); }
static void run(Cpu& c, std::uint32_t raw, u64 pc = 0x10000) { a64rt::exec(c, a64::decode(raw), pc); }
static double d_of(const Cpu& c, int n) { double d; std::memcpy(&d, &c.v[n].lo, 8); return d; }
static void set_d(Cpu& c, int n, double d) { std::memcpy(&c.v[n].lo, &d, 8); c.v[n].hi = 0; }
static float f_of(const Cpu& c, int n) { float f; const std::uint32_t b = static_cast<std::uint32_t>(c.v[n].lo); std::memcpy(&f, &b, 4); return f; }
static void set_f(Cpu& c, int n, float f) { std::uint32_t b; std::memcpy(&b, &f, 4); c.v[n].lo = b; c.v[n].hi = 0; }

static void test_integer() {
  Cpu c = fresh();
  c.x[8] = 1;
  run(c, 0xf100051f);  // cmp x8, #1
  CHECK(c.z == 1 && c.c == 1 && c.n == 0 && c.vf == 0);
  c.x[8] = 0;
  run(c, 0xf100051f);
  CHECK(c.n == 1 && c.c == 0 && c.z == 0 && c.vf == 0);
  c.x[8] = 0x8000000000000000ull;
  run(c, 0xf100051f);  // INT64_MIN - 1 overflows
  CHECK(c.vf == 1 && c.c == 1);
  c = fresh();
  c.x[9] = 6;
  c.x[10] = 7;
  run(c, 0x9b0a7d28);  // mul x8, x9, x10
  CHECK_EQ(c.x[8], 42u);
  c.x[8] = 0x10;
  run(c, 0xd3430d08);  // ubfx x8, x8, #3, #1: bit 3 of 0x10 is 0
  CHECK_EQ(c.x[8], 0u);
  c.x[8] = 0x18;
  run(c, 0xd3430d08);
  CHECK_EQ(c.x[8], 1u);
  c.x[8] = 0x80000000u;
  run(c, 0x93407d08);  // sxtw x8, w8
  CHECK_EQ(c.x[8], 0xffffffff80000000ull);
  c.x[1] = 11;
  c.x[8] = 22;
  c.z = 0;
  run(c, 0x9a881020);  // csel x0, x1, x8, ne
  CHECK_EQ(c.x[0], 11u);
  c.z = 1;
  run(c, 0x9a881020);
  CHECK_EQ(c.x[0], 22u);
  c.z = 1;
  run(c, 0x1a9f17e8);  // cset w8, eq
  CHECK_EQ(c.x[8], 1u);
  c.x[1] = 0xfffffff9u;  // -7
  c.x[8] = 2;
  run(c, 0x1ac80c28);  // sdiv w8, w1, w8
  CHECK_EQ(c.x[8], 0xfffffffdull);
  c.x[8] = 0;
  c.x[1] = 5;
  run(c, 0x1ac80c28);  // division by zero gives 0
  CHECK_EQ(c.x[8], 0u);
  c.x[8] = 0x00ffull;
  run(c, 0xdac01108);  // clz x8, x8
  CHECK_EQ(c.x[8], 56u);
  c.x[8] = 0x0102030405060708ull;
  run(c, 0xdac00d08);  // rev x8, x8
  CHECK_EQ(c.x[8], 0x0807060504030201ull);
  c.x[9] = 0xAB;
  c.x[8] = 0x80;
  run(c, 0x93c81d29);  // extr x9, x9, x8, #7: (x9:x8) >> 7
  CHECK_EQ(c.x[9], (0x80ull >> 7) | (0xABull << 57));
  c.x[0] = 0xaa;  // movk / movz / movn through exec
  run(c, 0x52800020);  // mov w0, #1
  CHECK_EQ(c.x[0], 1u);
  // the zero register reads 0 and ignores writes; 31 as a base is the stack pointer
  c.sp = 0x1234;
  run(c, 0x910003fd);  // mov x29, sp
  CHECK_EQ(c.x[29], 0x1234u);
  c.x[0] = 0;
  run(c, 0xd2800000);  // mov x0, #0
  CHECK_EQ(c.x[0], 0u);
}

static void test_memory() {
  alignas(16) std::uint8_t buf[256] = {};
  Cpu c = fresh();
  const u64 base = reinterpret_cast<u64>(buf);
  c.sp = base + 128;
  c.x[29] = 0xaaaa;
  c.x[30] = 0xbbbb;
  run(c, 0xa9bf7bfd);  // stp x29, x30, [sp, #-0x10]!
  CHECK_EQ(c.sp, base + 112);
  u64 a, b;
  std::memcpy(&a, buf + 112, 8);
  std::memcpy(&b, buf + 120, 8);
  CHECK_EQ(a, 0xaaaau);
  CHECK_EQ(b, 0xbbbbu);
  c.x[29] = c.x[30] = 0;
  run(c, 0xa8c17bfd);  // ldp x29, x30, [sp], #0x10
  CHECK_EQ(c.x[29], 0xaaaau);
  CHECK_EQ(c.x[30], 0xbbbbu);
  CHECK_EQ(c.sp, base + 128);
  const std::int16_t neg = -2;
  std::memcpy(buf + 32, &neg, 2);
  c.x[8] = base + 32;
  run(c, 0x79c00108);  // ldrsh w8, [x8]
  CHECK_EQ(c.x[8], 0xfffffffeull);
  const std::int32_t w[3] = {5, -6, 7};
  std::memcpy(buf + 64, w, 12);
  c.x[8] = base + 64;
  c.x[9] = 1;
  run(c, 0xb8a95908);  // ldrsw x8, [x8, w9, uxtw #2]
  CHECK_EQ(c.x[8], 0xfffffffffffffffaull);
  const u64 eight = 0x1122334455667788ull;
  std::memcpy(buf + 8, &eight, 8);
  c.x[0] = base;
  run(c, 0xf8408c08);  // ldr x8, [x0, #8]!
  CHECK_EQ(c.x[8], eight);
  CHECK_EQ(c.x[0], base + 8);
  // load-exclusive / store-exclusive
  std::uint32_t cell = 7;
  c.x[0] = reinterpret_cast<u64>(&cell);
  c.x[8] = 9;
  run(c, 0x88017c08);  // stxr w1, w8, [x0] without a load-exclusive fails
  CHECK_EQ(c.x[1], 1u);
  CHECK_EQ(cell, 7u);
  run(c, 0x885f7c08);  // ldxr w8, [x0]
  CHECK_EQ(c.x[8], 7u);
  c.x[8] = 9;
  run(c, 0x88017c08);
  CHECK_EQ(c.x[1], 0u);
  CHECK_EQ(cell, 9u);
}

static void test_fp() {
  Cpu c = fresh();
  set_d(c, 0, 1.5);
  set_d(c, 1, 2.25);
  run(c, 0x1e612808);  // fadd d8, d0, d1
  CHECK(d_of(c, 8) == 3.75);
  set_f(c, 1, 1.0f);
  set_f(c, 2, 2.0f);
  run(c, 0x1e222828);  // fadd s8, s1, s2
  CHECK(f_of(c, 8) == 3.0f);
  set_f(c, 0, -1.0f);
  run(c, 0x1e202008);  // fcmp s0, #0.0
  CHECK(c.n == 1 && c.z == 0 && c.c == 0 && c.vf == 0);
  set_f(c, 0, std::nanf(""));
  run(c, 0x1e202008);  // unordered
  CHECK(c.n == 0 && c.z == 0 && c.c == 1 && c.vf == 1);
  run(c, 0x1e6e1008);  // fmov d8, #1.0
  CHECK(c.v[8].lo == 0x3ff0000000000000ull && c.v[8].hi == 0);
  set_d(c, 0, -2.9);
  run(c, 0x9e780000);  // fcvtzs x0, d0
  CHECK_EQ(c.x[0], static_cast<u64>(-2));
  set_d(c, 0, std::nan(""));
  run(c, 0x9e780000);
  CHECK_EQ(c.x[0], 0u);
  set_d(c, 0, 1e30);
  run(c, 0x9e780000);
  CHECK_EQ(c.x[0], 0x7fffffffffffffffull);
  set_f(c, 0, 1.0f);
  run(c, 0x1e260000);  // fmov w0, s0
  CHECK_EQ(c.x[0], 0x3f800000u);
  c.v[0].lo = 7;
  run(c, 0x5e21d805);  // scvtf s5, s0 on the integer held in s0
  CHECK(f_of(c, 5) == 7.0f);
  c.v[7] = {123, 456};
  run(c, 0x2f00e407);  // movi d7, #0
  CHECK(c.v[7].lo == 0 && c.v[7].hi == 0);
  // an invalid operation gives the default NaN with the sign clear
  set_d(c, 0, 0.0);
  set_d(c, 1, HUGE_VAL);
  run(c, 0x1e610808);  // fmul d8, d0, d1: 0 * inf
  CHECK_EQ(c.v[8].lo, 0x7ff8000000000000ull);
}

static void test_crc32() {
  // crc32b over "123456789" with the conventional initial value and final xor gives 0xcbf43926
  Cpu c = fresh();
  std::uint32_t crc = 0xffffffffu;
  for (const char* p = "123456789"; *p; ++p) {
    c.x[0] = crc;
    c.x[1] = static_cast<unsigned char>(*p);
    run(c, 0x1ac14000);  // crc32b w0, w0, w1
    crc = static_cast<std::uint32_t>(c.x[0]);
  }
  CHECK_EQ(~crc, 0xcbf43926u);
}

// ---- a synthetic module -----------------------------------------------------------------------------------------------------------------

namespace {
void put32(std::vector<std::uint8_t>& b, std::size_t o, std::uint32_t v) { std::memcpy(&b[o], &v, 4); }
void put64(std::vector<std::uint8_t>& b, std::size_t o, std::uint64_t v) { std::memcpy(&b[o], &v, 8); }

// text 0x0-0x1000 (code at 0x100), rodata 0x1000-0x2000 (MOD0, dynamic, tables), data 0x2000-0x3000, bss 0x1000
std::vector<std::uint8_t> synthetic_nro() {
  std::vector<std::uint8_t> f(0x3000, 0);
  put32(f, 0, 0x14000040);       // b +0x100
  put32(f, 4, 0x1000);           // MOD0 offset
  std::memcpy(&f[0x10], "NRO0", 4);
  put32(f, 0x14, 0);
  put32(f, 0x18, 0x3000);
  put32(f, 0x20, 0);      put32(f, 0x24, 0x1000);
  put32(f, 0x28, 0x1000); put32(f, 0x2c, 0x1000);
  put32(f, 0x30, 0x2000); put32(f, 0x34, 0x1000);
  put32(f, 0x38, 0x1000);
  put32(f, 0x100, 0xd65f03c0);   // func_a: ret
  put32(f, 0x110, 0xd65f03c0);   // func_b (init): ret
  // MOD0
  std::memcpy(&f[0x1000], "MOD0", 4);
  put32(f, 0x1004, 0x40);        // dynamic at 0x1040
  // dynamic
  std::size_t d = 0x1040;
  auto dyn = [&](std::uint64_t tag, std::uint64_t val) { put64(f, d, tag); put64(f, d + 8, val); d += 16; };
  dyn(4, 0x1400);      // DT_HASH
  dyn(5, 0x1300);      // DT_STRTAB
  dyn(6, 0x1200);      // DT_SYMTAB
  dyn(10, 0x40);       // DT_STRSZ
  dyn(11, 24);         // DT_SYMENT
  dyn(7, 0x1500);      // DT_RELA
  dyn(8, 24 * 3);      // DT_RELASZ
  dyn(23, 0x1600);     // DT_JMPREL
  dyn(2, 24);          // DT_PLTRELSZ
  dyn(36, 0x1700);     // DT_RELR
  dyn(35, 16);         // DT_RELRSZ
  dyn(37, 8);
  dyn(25, 0x2040);     // DT_INIT_ARRAY
  dyn(27, 8);          // DT_INIT_ARRAYSZ
  dyn(0, 0);
  // strings: "\0func_a\0imp_fn\0imp_obj\0"
  const char strs[] = "\0func_a\0imp_fn\0imp_obj";
  std::memcpy(&f[0x1300], strs, sizeof strs);
  // symbols (24 bytes): name u32, info u8, other u8, shndx u16, value u64, size u64
  auto sym = [&](int i, std::uint32_t name, std::uint8_t info, std::uint16_t shndx, std::uint64_t value, std::uint64_t size) {
    const std::size_t o = 0x1200 + 24 * i;
    put32(f, o, name);
    f[o + 4] = info;
    std::memcpy(&f[o + 6], &shndx, 2);
    put64(f, o + 8, value);
    put64(f, o + 16, size);
  };
  sym(1, 1, 0x12, 1, 0x100, 16);   // func_a: global FUNC, defined
  sym(2, 8, 0x12, 0, 0, 0);        // imp_fn: undefined FUNC
  sym(3, 15, 0x11, 0, 0, 0);       // imp_obj: undefined OBJECT
  put32(f, 0x1400, 1);             // nbucket
  put32(f, 0x1404, 4);             // nchain = number of symbols
  // RELA: ABS64 data+0 -> func_a + 8; GLOB_DAT data+8 -> imp_fn; ABS64 data+0x10 -> imp_obj
  auto rela = [&](std::size_t o, std::uint64_t off, std::uint32_t sym_i, std::uint32_t type, std::int64_t add) {
    put64(f, o, off);
    put64(f, o + 8, (static_cast<std::uint64_t>(sym_i) << 32) | type);
    put64(f, o + 16, static_cast<std::uint64_t>(add));
  };
  rela(0x1500, 0x2000, 1, 257, 8);
  rela(0x1518, 0x2008, 2, 1025, 0);
  rela(0x1530, 0x2010, 3, 257, 0);
  rela(0x1600, 0x2018, 2, 1026, 0);  // JMPREL: JUMP_SLOT data+0x18 -> imp_fn
  // RELR: an address (0x2020) then a bitmap marking the words at +8 and +16 after it
  put64(f, 0x1700, 0x2020);
  put64(f, 0x1708, (0b11ull << 1) | 1);
  put64(f, 0x2020, 0x110);   // RELATIVE words hold their addend: func_b, 0x100, 0x200
  put64(f, 0x2028, 0x100);
  put64(f, 0x2030, 0x200);
  put64(f, 0x2040, 0x110);   // the init array word (a RELR relocation: it is not marked above, so mark it by hand in the test)
  return f;
}

bool g_init_ran = false;
bool g_import_ran = false;
void guest_func_b(Cpu&) { g_init_ran = true; }
void host_imp(Cpu& c) { g_import_ran = true; c.x[0] = c.x[0] + 1; }
}  // namespace

static void test_module() {
  Nro n = Nro::parse(synthetic_nro());
  CHECK_EQ(n.text_size, 0x1000u);
  CHECK_EQ(n.data_offset, 0x2000u);
  CHECK_EQ(n.bss_size, 0x1000u);
  CHECK(n.find("func_a") != nullptr && n.find("func_a")->value == 0x100);
  CHECK(n.find("imp_fn") == nullptr);  // undefined
  CHECK_EQ(n.symbols.size(), 4u);
  // RELR gave three RELATIVE relocations
  unsigned relative = 0, abs64 = 0, glob = 0, slot = 0;
  for (const auto& r : n.relocs) {
    relative += r.kind == NroReloc::Relative;
    abs64 += r.kind == NroReloc::Abs64;
    glob += r.kind == NroReloc::GlobDat;
    slot += r.kind == NroReloc::JumpSlot;
  }
  CHECK_EQ(relative, 3u);
  CHECK_EQ(abs64, 2u);
  CHECK_EQ(glob, 1u);
  CHECK_EQ(slot, 1u);

  a64rt::Imports imp;
  imp.add_function("imp_fn", host_imp);
  static int object = 0;
  imp.add_object("imp_obj", &object);
  static const a64rt::FuncEntry funcs[] = {{0x110, &guest_func_b}};
  a64rt::register_module(funcs, 1, n.text_size);
  const auto missing = a64rt::load_module(n, imp);
  CHECK(missing.empty());
  const u64 base = a64rt::g_base;
  CHECK((base & 0xfff) == 0);
  auto word = [&](u64 off) { u64 v; std::memcpy(&v, reinterpret_cast<void*>(base + off), 8); return v; };
  CHECK_EQ(word(0x2000), base + 0x100 + 8);          // ABS64 against a defined symbol
  CHECK_EQ(word(0x2010), reinterpret_cast<u64>(&object));  // an imported object resolves to the host's storage
  CHECK_EQ(word(0x2020), base + 0x110);              // RELR address entry
  CHECK_EQ(word(0x2028), base + 0x100);              // RELR bitmap entries
  CHECK_EQ(word(0x2030), base + 0x200);
  // an imported function is called through its GOT word
  u64 lo, hi;
  a64rt::import_arena(lo, hi);
  CHECK_EQ(word(0x2008), lo + 16 * 2);
  CHECK_EQ(word(0x2018), word(0x2008));
  Cpu c;
  c.x[0] = 41;
  a64rt::call_indirect(c, word(0x2008));
  CHECK(g_import_ran && c.x[0] == 42);
  a64rt::call_indirect(c, base + 0x110);  // a recompiled function
  CHECK(g_init_ran);
  // a mapped module's memory is writable and the bss is zero
  CHECK_EQ(word(0x3000), 0u);

  // the generator on this module: functions come from the symbol and the relocation pointer to 0x110
  GenOptions opt;
  opt.ns = "t";
  GenStats st;
  const auto files = a64::generate(n, opt, &st);
  CHECK(st.functions >= 2u);  // func_a and func_b, plus whatever the relocated words point to
  std::string all;
  for (const auto& f : files) all += f.text;
  CHECK(all.find("void f_00000100(a64rt::Cpu& c)") != std::string::npos);
  CHECK(all.find("void f_00000110(a64rt::Cpu& c)") != std::string::npos);
  CHECK(all.find("func_a") != std::string::npos);
  CHECK(all.find("register_t()") != std::string::npos);
}

static void test_generated_flow() {
  // A function with a loop, a conditional branch, a call and a tail call, assembled by hand:
  //   0x100: movz w0,#0 ; L: add w0,w0,#1 ; cmp w0,#3 ; b.ne L ; bl 0x200 ; b 0x300
  std::vector<std::uint8_t> f = synthetic_nro();
  put32(f, 0x100, 0x52800000);  // mov w0, #0
  put32(f, 0x104, 0x11000400);  // add w0, w0, #1
  put32(f, 0x108, 0x71000c1f);  // cmp w0, #3
  put32(f, 0x10c, 0x54ffffc1);  // b.ne #-8 (0x104)
  put32(f, 0x110, 0x94000000 | 0x1c);  // bl 0x110 + 0x70 = 0x180
  put32(f, 0x114, 0x14000000 | 0x2c);  // b 0x114 + 0xb0 = 0x1c4  (a tail call)
  put32(f, 0x180, 0xd65f03c0);
  put32(f, 0x1c4, 0xd65f03c0);
  put64(f, 0x2040, 0x100);
  Nro n = Nro::parse(f);
  GenOptions opt;
  opt.ns = "t";
  const auto files = a64::generate(n, opt);
  std::string all;
  for (const auto& x : files) all += x.text;
  CHECK(all.find("L_00000104:;") != std::string::npos);
  CHECK(all.find("if (a64rt::cond(c, 1)) goto L_00000104;") != std::string::npos);
  CHECK(all.find("f_00000180(c);") != std::string::npos);
  CHECK(all.find("f_000001c4(c); return;") != std::string::npos);
}

int main() {
  test_decode_text();
  test_integer();
  test_memory();
  test_fp();
  test_crc32();
  test_module();
  test_generated_flow();
  if (g_failures) {
    std::fprintf(stderr, "%d failures\n", g_failures);
    return 1;
  }
  std::puts("a64 tests passed");
  return 0;
}
