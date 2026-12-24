// SPDX-License-Identifier: GPL-3.0-or-later
// Synthetic executables and instruction words only; no game data.
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ps2recomp/analysis.hpp"
#include "ps2recomp/elf.hpp"
#include "ps2recomp/r3000.hpp"
#include "ps2recomp/r5900.hpp"
#include "ps2recomp/sdk.hpp"

using namespace ps2recomp;

static int g_failures = 0;
#define CHECK(cond)                                                                    \
  do {                                                                                 \
    if (!(cond)) {                                                                     \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond);    \
      ++g_failures;                                                                    \
    }                                                                                  \
  } while (0)
#define CHECK_THROWS(expr)                                                             \
  do {                                                                                 \
    bool threw_ = false;                                                               \
    try { expr; } catch (const Error&) { threw_ = true; }                              \
    if (!threw_) { std::fprintf(stderr, "%s:%d: expected Error from %s\n", __FILE__, __LINE__, #expr); ++g_failures; } \
  } while (0)

using Bytes = std::vector<std::uint8_t>;

static std::string dis(std::uint32_t raw, std::uint32_t pc = 0x100000) { return r5900::disassemble(r5900::decode(raw, pc)); }

static void test_decode_text() {
  // Words taken from a real PS2 executable's start-up code and function prologues.
  CHECK(dis(0x70000c28) == "padduw at,zero,zero");
  CHECK(dis(0x27bdff80) == "addiu sp,sp,-128");
  CHECK(dis(0xffbf0060) == "sd ra,96(sp)");
  CHECK(dis(0x7fb40050) == "sq s4,80(sp)");
  CHECK(dis(0x0080a02d) == "daddu s4,a0,zero");
  CHECK(dis(0x03e00008) == "jr ra");
  CHECK(dis(0x3c03003f) == "lui v1,0x3f");
  CHECK(dis(0x0003143c) == "dsll32 v0,v1,16");
  CHECK(dis(0x7ba500d0) == "lq a1,208(sp)");
  CHECK(dis(0x00000000) == "sll zero,zero,0");
  // R5900-only: mult with a destination, MMI, three-operand madd, lqc2/sqc2, VU0 macro, mfsa.
  CHECK(dis(0x00430818) == "mult at,v0,v1");
  CHECK(dis(0x70622c28) == "padduw a1,v1,v0");  // MMI1
  CHECK(dis(0xd8a20010) == "lqc2 $vf2,16(a1)");
  CHECK(dis(0xf8a20010) == "sqc2 $vf2,16(a1)");
  CHECK(dis(0x4be31040) == "vaddx.xyzw $vf1,$vf2,$vf3");  // COP2 macro (VU0)
  // Opcodes the R5900 does not have stay invalid: ll, ddiv, ldc1.
  CHECK(!r5900::decode(0xc0220000, 0).valid());
  CHECK(!r5900::decode(0x0043001e, 0).valid());
  CHECK(!r5900::decode(0xd4220000, 0).valid());
  CHECK(dis(0xc0220000) == ".word 0xc0220000");
}

static void test_flow() {
  using r5900::Flow;
  const auto jal = r5900::decode(0x0c040000 | 0x10, 0x00100000);  // jal 0x100040
  CHECK(jal.flow == Flow::Call && jal.target == 0x00100040 && jal.has_delay_slot() && jal.falls_through());
  const auto j = r5900::decode(0x08040010, 0x00100000);
  CHECK(j.flow == Flow::Jump && j.target == 0x00100040 && !j.falls_through());
  // Target region comes from the delay slot's address: a jump at the last word of a 256 MiB region.
  CHECK(r5900::decode(0x08000001, 0x0FFFFFFC).target == 0x10000004);
  const auto beq = r5900::decode(0x1040fffe, 0x00100010);  // beq v0,zero,-2 words -> pc+4-8
  CHECK(beq.flow == Flow::Branch && beq.target == 0x0010000C);
  const auto beql = r5900::decode(0x5040ffff, 0x00100010);
  CHECK(beql.flow == Flow::BranchLikely && beql.target == 0x00100010);
  CHECK(r5900::decode(0x03e00008, 0).flow == Flow::Return);
  CHECK(r5900::decode(0x00400008, 0).flow == Flow::JumpReg);
  CHECK(r5900::decode(0x0040f809, 0).flow == Flow::CallReg);
  CHECK(r5900::decode(0x0000000c, 0).flow == Flow::Trap);
  CHECK(r5900::decode(0x42000018, 0).flow == Flow::Eret);
  CHECK(r5900::decode(0x04110003, 0x1000).flow == Flow::Call);  // bgezal
  CHECK(r5900::decode(0x4500fffd, 0x1000).flow == Flow::Branch);  // bc1f
}

// ---- synthetic ELF -----------------------------------------------------------------------------

struct Seg {
  std::uint32_t vaddr, filesz, memsz, flags;
  Bytes data;
};

static void put32(Bytes& b, std::size_t at, std::uint32_t v) {
  for (int i = 0; i < 4; ++i) b[at + i] = static_cast<std::uint8_t>(v >> (8 * i));
}
static void put16(Bytes& b, std::size_t at, std::uint16_t v) { b[at] = v & 255; b[at + 1] = v >> 8; }

static Bytes make_elf(std::uint32_t entry, const std::vector<Seg>& segs, std::uint16_t machine = 8) {
  Bytes b(52 + 32 * segs.size(), 0);
  std::memcpy(b.data(), "\x7f" "ELF", 4);
  b[4] = 1; b[5] = 1; b[6] = 1;
  put16(b, 16, 2); put16(b, 18, machine);
  put32(b, 20, 1); put32(b, 24, entry); put32(b, 28, 52); put32(b, 36, 0x20924000);
  put16(b, 40, 52); put16(b, 42, 32); put16(b, 44, static_cast<std::uint16_t>(segs.size()));
  std::uint32_t off = static_cast<std::uint32_t>(b.size());
  for (std::size_t i = 0; i < segs.size(); ++i) {
    const std::size_t ph = 52 + 32 * i;
    put32(b, ph, 1); put32(b, ph + 4, off); put32(b, ph + 8, segs[i].vaddr); put32(b, ph + 12, segs[i].vaddr);
    put32(b, ph + 16, segs[i].filesz); put32(b, ph + 20, segs[i].memsz); put32(b, ph + 24, segs[i].flags);
    off += segs[i].filesz;
  }
  for (const auto& s : segs) b.insert(b.end(), s.data.begin(), s.data.end());
  return b;
}

static Bytes words(const std::vector<std::uint32_t>& w) {
  Bytes b(w.size() * 4);
  for (std::size_t i = 0; i < w.size(); ++i) put32(b, i * 4, w[i]);
  return b;
}

static void test_elf() {
  const Bytes code = words({0x27bdfff0, 0x03e00008, 0x27bd0010});
  Elf e = Elf::parse(make_elf(0x100000, {{0x100000, 12, 12, 5, code}}));
  CHECK(e.entry() == 0x100000 && e.flags() == 0x20924000 && e.segments().size() == 1);
  std::uint32_t w = 0;
  CHECK(e.word(0x100004, w) && w == 0x03e00008);
  CHECK(!e.word(0x100002, w) && !e.word(0x100010, w) && !e.word(0x50, w));
  std::uint32_t lo = 0, hi = 0;
  CHECK(e.code_range(lo, hi) && lo == 0x100000 && hi == 0x10000C);

  // A patch replaces one instruction word of the recompiled code and refuses addresses with no file bytes behind them.
  CHECK(e.patch_word(0x100008, 0x24020001) && e.word(0x100008, w) && w == 0x24020001);
  CHECK(e.word(0x100004, w) && w == 0x03e00008);  // the neighbours are untouched
  CHECK(!e.patch_word(0x10000C, 0) && !e.patch_word(0x100002, 0) && !e.patch_word(0x50, 0));

  // The linker's several overlapping .bss views become one segment; .bss never counts as code.
  Elf b = Elf::parse(make_elf(0x100000, {{0x100000, 12, 12, 7, code}, {0x200000, 0, 0x100, 7, {}}, {0x200000, 0, 0x300, 7, {}},
                                         {0x200080, 0, 0x40, 6, {}}}));
  CHECK(b.segments().size() == 2 && b.segments()[1].mem_size == 0x300);
  CHECK(b.word(0x2000FC, w) && w == 0);
  CHECK(b.code_range(lo, hi) && hi == 0x10000C);

  CHECK_THROWS(Elf::parse(Bytes(10, 0)));
  CHECK_THROWS(Elf::parse(make_elf(0x100000, {{0x100000, 12, 12, 5, code}}, 3)));  // x86
  Bytes bad = make_elf(0x100000, {{0x100000, 12, 12, 5, code}});
  put32(bad, 52 + 4, 0x7FFFFFF0);  // data offset out of the file
  CHECK_THROWS(Elf::parse(bad));
  Bytes big = make_elf(0x100000, {{0x100000, 12, 0x7FFFFFFF, 5, code}});
  CHECK_THROWS(Elf::parse(big));  // memory size beyond what the EE has
  CHECK_THROWS(Elf::parse(make_elf(0x100000, {{0x100000, 12, 12, 5, code}, {0x100008, 12, 12, 5, code}})));  // overlap with data
  CHECK_THROWS(Elf::parse(make_elf(0x100000, {{0x100000, 16, 8, 5, Bytes(16)}})));  // filesz > memsz
}

static std::uint32_t J(std::uint32_t t) { return 0x08000000u | ((t >> 2) & 0x3FFFFFF); }
static std::uint32_t JAL(std::uint32_t t) { return 0x0C000000u | ((t >> 2) & 0x3FFFFFF); }
static constexpr std::uint32_t NOP = 0, JR_RA = 0x03e00008, ADDIU_SP_M16 = 0x27bdfff0, ADDIU_SP_P16 = 0x27bd0010;

static void test_analysis_discovers_functions() {
  // 0x100000 entry: jal f; nop; jal g; nop; j 0x100000 area end (loop)
  // f (0x100040): prologue, branch, return.  g (0x100080): leaf reached by a jal only.
  // h (0x100060): prologue, referenced only by a data pointer.   k (0x100070): prologue, referenced by nothing.
  std::vector<std::uint32_t> w(0x80, NOP);
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  w[at(0x100000)] = JAL(0x100040); w[at(0x100004)] = NOP;
  w[at(0x100008)] = JAL(0x100080); w[at(0x10000C)] = NOP;
  w[at(0x100010)] = J(0x100010);   w[at(0x100014)] = NOP;
  w[at(0x100040)] = ADDIU_SP_M16;
  w[at(0x100044)] = 0x10400002;  // beq v0,zero,+2
  w[at(0x100048)] = NOP;
  w[at(0x10004C)] = NOP;
  w[at(0x100050)] = JR_RA; w[at(0x100054)] = ADDIU_SP_P16;
  w[at(0x100080)] = JR_RA; w[at(0x100084)] = NOP;
  w[at(0x100060)] = ADDIU_SP_M16; w[at(0x100064)] = JR_RA; w[at(0x100068)] = ADDIU_SP_P16;
  w[at(0x100070)] = ADDIU_SP_M16; w[at(0x100074)] = JR_RA; w[at(0x100078)] = ADDIU_SP_P16;
  // data table after the code holding h's address
  std::vector<std::uint32_t> all = w;
  all.push_back(0x100060);
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, static_cast<std::uint32_t>(all.size() * 4), static_cast<std::uint32_t>(all.size() * 4), 5, words(all)}}));
  const Analysis a = analyze(e);
  CHECK(a.functions.count(0x100000) && a.origins.at(0x100000) == Origin::EntryPoint);
  CHECK(a.functions.count(0x100040) && a.origins.at(0x100040) == Origin::DirectCall);
  CHECK(a.functions.count(0x100080) && a.origins.at(0x100080) == Origin::DirectCall);
  CHECK(a.functions.count(0x100060) && a.origins.at(0x100060) == Origin::DataPointer);
  CHECK(a.functions.count(0x100070) && a.origins.at(0x100070) == Origin::Sweep);
  // f spans its delay slot and the branch is followed: 0x100040 .. 0x100058.
  CHECK(a.functions.at(0x100040).end == 0x100058);
  CHECK(a.functions.at(0x100000).calls.size() == 2);
  CHECK(a.invalid_words == 0);
}

static void test_analysis_sweep_rejects_data() {
  // A prologue-looking word followed by data that is not an instruction must not become a function.
  std::vector<std::uint32_t> w(0x40, NOP);
  w[0] = JR_RA; w[1] = NOP;
  w[0x10] = ADDIU_SP_M16;
  w[0x11] = 0xC0220000;  // ll: not on the R5900
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, 0x100, 0x100, 5, words(w)}}));
  const Analysis a = analyze(e);
  CHECK(a.functions.size() == 1);
  CHECK(a.invalid_words == 0);
}

static void test_analysis_jump_table() {
  // switch: sltiu v0,a0,3 ; beq v0,zero,default ; sll v0,a0,2 ; lui v1,0x10 ; addiu v1,v1,table ; addu v1,v1,v0 ; lw v0,0(v1) ; jr v0
  std::vector<std::uint32_t> w(0x80, NOP);
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  const std::uint32_t table = 0x100100;
  w[at(0x100000)] = ADDIU_SP_M16;
  w[at(0x100004)] = 0x2c820003;                      // sltiu v0,a0,3
  w[at(0x100008)] = 0x10400010;                      // beq v0,zero,+16 -> default at 0x10004c
  w[at(0x10000C)] = 0x00041080;                      // sll v0,a0,2
  w[at(0x100010)] = 0x3c030010;                      // lui v1,0x10
  w[at(0x100014)] = 0x24630000 | (table & 0xFFFF);   // addiu v1,v1,0x100
  w[at(0x100018)] = 0x00621821;                      // addu v1,v1,v0
  w[at(0x10001C)] = 0x8c620000;                      // lw v0,0(v1)
  w[at(0x100020)] = NOP;
  w[at(0x100024)] = 0x00400008;                      // jr v0
  w[at(0x100028)] = NOP;
  for (std::uint32_t c : {0x100030u, 0x100038u, 0x100040u}) { w[at(c)] = 0x24020001; w[at(c) + 1] = J(0x100050); }
  w[at(0x100050)] = JR_RA; w[at(0x100054)] = ADDIU_SP_P16;
  w[at(0x10004C)] = NOP;
  w[at(table)] = 0x100030; w[at(table) + 1] = 0x100038; w[at(table) + 2] = 0x100040;
  // The entry stub sits in front, at 0x0FFFE0.
  std::vector<std::uint32_t> img(8, NOP);
  img[0] = JAL(0x100000); img[2] = J(0x0FFFE8);
  img.insert(img.end(), w.begin(), w.end());
  const Elf e = Elf::parse(make_elf(0x0FFFE0, {{0x0FFFE0, static_cast<std::uint32_t>(img.size() * 4), static_cast<std::uint32_t>(img.size() * 4), 5, words(img)}}));
  const Analysis a = analyze(e);
  const Function& f = a.functions.at(0x100000);
  CHECK(f.jump_tables == 1 && f.indirect_jumps == 0);
  CHECK(f.end >= 0x100058);  // the three case bodies and the join were reached through the table
  CHECK(a.owner[(0x100038 - a.code_lo) / 4] == 0x100000 && a.owner[(0x100040 - a.code_lo) / 4] == 0x100000);
}

static void test_analysis_pointer_table_past_reached_code() {
  // A table of eight function pointers lies past everything the entry point reaches; its targets (static constructors) lie there too.
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  std::vector<std::uint32_t> w(0x200, NOP);
  w[at(0x100000)] = ADDIU_SP_M16; w[at(0x100004)] = JR_RA; w[at(0x100008)] = ADDIU_SP_P16;  // the entry function
  const std::uint32_t table = 0x100400;
  for (unsigned k = 0; k < 8; ++k) {
    const std::uint32_t f = 0x100200 + 0x20 * k;
    w[at(f)] = ADDIU_SP_M16; w[at(f + 4)] = JAL(0x100300); w[at(f + 8)] = NOP; w[at(f + 12)] = JR_RA; w[at(f + 16)] = ADDIU_SP_P16;
    w[at(table) + k] = f;
  }
  w[at(0x100300)] = JR_RA; w[at(0x100304)] = NOP;  // shared helper, reached only from the constructors
  // Three pointers are a coincidence, not a table.
  std::vector<std::uint32_t> few = w;
  for (unsigned k = 3; k < 8; ++k) few[at(table) + k] = 0;
  const auto load = [&](const std::vector<std::uint32_t>& v) {
    return Elf::parse(make_elf(0x100000, {{0x100000, static_cast<std::uint32_t>(v.size() * 4), static_cast<std::uint32_t>(v.size() * 4), 5, words(v)}}));
  };
  const Analysis a = analyze(load(w));
  for (unsigned k = 0; k < 8; ++k) CHECK(a.functions.count(0x100200 + 0x20 * k));
  CHECK(a.functions.count(0x100300));
  const Analysis b = analyze(load(few));
  CHECK(!b.functions.count(0x100200 + 0x20 * 5));
}

static void test_analysis_long_leaf_by_constant() {
  // A frameless function of 300 instructions whose address is built with lui/addiu (a callback table filled on the stack) is found:
  // the straight-ahead check for its return must not give up after a few hundred words.
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  std::vector<std::uint32_t> w(0x400, NOP);
  const std::uint32_t leaf = 0x100200;
  w[at(0x100000)] = ADDIU_SP_M16;
  w[at(0x100004)] = 0x3c040010;                        // lui a0,0x10
  w[at(0x100008)] = 0x24840000u | (leaf & 0xFFFF);     // addiu a0,a0,low
  w[at(0x10000C)] = JAL(0x100800); w[at(0x100010)] = NOP;  // a function further on keeps the leaf inside the reached code
  w[at(0x100014)] = JR_RA; w[at(0x100018)] = ADDIU_SP_P16;
  w[at(0x100800)] = ADDIU_SP_M16; w[at(0x100804)] = JR_RA; w[at(0x100808)] = ADDIU_SP_P16;
  w[at(leaf - 8)] = JR_RA; w[at(leaf - 4)] = ADDIU_SP_P16;  // the function before ends right here
  for (unsigned k = 0; k < 300; ++k) w[at(leaf) + k] = 0x00851021;  // addu v0,a0,a1
  w[at(leaf) + 300] = JR_RA; w[at(leaf) + 301] = NOP;
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, 0x1000, 0x1000, 5, words(w)}}));
  const Analysis a = analyze(e);
  CHECK(a.functions.count(leaf));
  CHECK(a.functions.count(leaf) && a.functions.at(leaf).end == leaf + 4 * 302);
}

static void test_analysis_extra_entries() {
  // A leaf function (no prologue) that only an overlay calls: the executable's own analysis never reaches it, but the entries the
  // overlays name are seeds. An entry outside the code or off the word grid is ignored.
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  std::vector<std::uint32_t> w(0x40, NOP);
  w[at(0x100000)] = ADDIU_SP_M16; w[at(0x100004)] = JR_RA; w[at(0x100008)] = ADDIU_SP_P16;  // the entry function
  w[at(0x100020)] = 0x00851021; w[at(0x100024)] = JR_RA; w[at(0x100028)] = NOP;             // addu v0,a0,a1 ; jr ra
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, 0x100, 0x100, 5, words(w)}}));
  CHECK(!analyze(e).functions.count(0x100020));
  AnalysisOptions o;
  o.extra_entries = {0x100020, 0x100022, 0x900000};
  const Analysis a = analyze(e, o);
  CHECK(a.functions.count(0x100020) && a.origins.at(0x100020) == Origin::DirectCall);
  CHECK(!a.functions.count(0x100022) && !a.functions.count(0x900000));
  CHECK(a.functions.at(0x100020).end == 0x10002C);
}

static void test_mwo3_overlay_constructors_past_the_text() {
  // An overlay image: header, a function, then data, then constructor thunks that the header's constructor list names, behind the
  // size the header gives for the code (the battle overlay of a Metrowerks game has its 288 thunks there).
  const std::uint32_t base = 0x400000;
  std::vector<std::uint32_t> w(0x100, 0);
  auto at = [](std::uint32_t off) { return off / 4; };
  std::memcpy(&w[0], "MWo3", 4);
  w[1] = 1; w[2] = base; w[3] = 0x100;  // code size: the header and the function
  w[6] = base + 0x300; w[7] = base + 0x30C;  // three constructors
  w[at(0x80)] = ADDIU_SP_M16; w[at(0x84)] = JR_RA; w[at(0x88)] = ADDIU_SP_P16;
  w.resize(0x400 / 4, 0);
  for (std::uint32_t k = 0; k < 3; ++k) {
    const std::uint32_t thunk = 0x200 + 0x20 * k;  // strings (data) lie between the text and the thunks
    w[at(thunk)] = ADDIU_SP_M16; w[at(thunk + 4)] = JR_RA; w[at(thunk + 8)] = ADDIU_SP_P16;
    w[at(0x300) + k] = base + thunk;
  }
  const Bytes bytes = words(w);
  Elf::Mwo3 m;
  CHECK(Elf::parse_mwo3(bytes, m));
  CHECK(m.base == base && m.ctors.size() == 3 && m.ctors[0] == base + 0x200);
  CHECK(m.code_size == 0x260);  // the last thunk starts at 0x240 and a thunk is a stride (0x20) long
  const Elf e = Elf::from_raw(base, bytes, base + 0x80, m.code_size);
  AnalysisOptions o;
  o.whole_code_range = true;
  o.extra_entries = m.ctors;
  const Analysis a = analyze(e, o);
  CHECK(a.functions.count(base + 0x80));
  for (std::uint32_t k = 0; k < 3; ++k) CHECK(a.functions.count(base + 0x200 + 0x20 * k));
  // With the size the header gives, the thunks are data: no function there.
  const Analysis b = analyze(Elf::from_raw(base, bytes, base + 0x80, 0x100), o);
  CHECK(!b.functions.count(base + 0x200));
  Elf::Mwo3 none;
  CHECK(!Elf::parse_mwo3(Bytes(0x100, 0), none));
}

static void test_sdk_identification() {
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  std::vector<std::uint32_t> w(0x100, 0);
  auto lui = [](unsigned rt, std::uint32_t v) { return 0x3c000000u | (rt << 16) | (v >> 16); };
  auto addiu = [](unsigned rt, unsigned rs, std::uint32_t v) { return 0x24000000u | (rs << 21) | (rt << 16) | (v & 0xFFFF); };
  auto func = [&](std::uint32_t entry, std::uint32_t str) {
    w[at(entry)] = ADDIU_SP_M16;
    w[at(entry + 4)] = lui(4, str);
    w[at(entry + 8)] = addiu(4, 4, str);
    w[at(entry + 12)] = JR_RA;
    w[at(entry + 16)] = ADDIU_SP_P16;
  };
  w[at(0x100000)] = JAL(0x100040); w[at(0x100008)] = JAL(0x100080); w[at(0x100010)] = JAL(0x1000A0);
  w[at(0x100018)] = JAL(0x1000C0); w[at(0x100020)] = J(0x100020);
  func(0x100040, 0x100200);  // loads "sceFooBar: failed"
  func(0x100080, 0x100220);  // loads "libpad: bad"
  func(0x1000A0, 0x100240);  // loads "sceShared: x"
  func(0x1000C0, 0x100240);  // loads it too
  auto stub = [&](std::uint32_t a, int nr) {
    w[at(a)] = 0x24030000u | (static_cast<std::uint32_t>(nr) & 0xFFFF); w[at(a + 4)] = 0x0000000C; w[at(a + 8)] = JR_RA; w[at(a + 12)] = 0;
  };
  stub(0x100100, 0x20);   // CreateThread
  stub(0x100110, -0x34);  // iWakeupThread
  stub(0x100120, 0x10);   // AddIntcHandler
  stub(0x100130, 0x10);   // AddIntcHandler2: the second wrapper of the same syscall
  stub(0x100140, 0x3f00 & 0xFF);  // 0x00: in no table position of its own, no name needed
  Bytes data = words(w);
  auto put_str = [&](std::uint32_t a, const char* s) { std::memcpy(data.data() + (a - 0x100000), s, std::strlen(s) + 1); };
  put_str(0x100200, "sceFooBar: failed\n");
  put_str(0x100220, "libpad: bad");
  put_str(0x100240, "sceShared: x");
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, static_cast<std::uint32_t>(data.size()), static_cast<std::uint32_t>(data.size()), 5, data}}));
  const auto fns = identify_sdk(e, analyze(e));
  auto find = [&](std::uint32_t a) -> const SdkFunction* {
    for (const auto& f : fns) if (f.address == a) return &f;
    return nullptr;
  };
  CHECK(find(0x100100) && find(0x100100)->name == "CreateThread" && find(0x100100)->library == "kernel");
  CHECK(find(0x100110) && find(0x100110)->name == "iWakeupThread");
  CHECK(find(0x100120) && find(0x100120)->name == "AddIntcHandler");
  CHECK(find(0x100130) && find(0x100130)->name == "AddIntcHandler2");
  CHECK(find(0x100140) && find(0x100140)->name.empty());  // syscall 0: a wrapper without a name
  CHECK(find(0x100040) && find(0x100040)->name == "sceFooBar" && find(0x100040)->library == "sdk");
  CHECK(find(0x100040)->reason == "string \"sceFooBar: failed\"");  // the trailing newline is not part of it
  CHECK(find(0x100080) && find(0x100080)->name.empty() && find(0x100080)->library == "pad");
  // A message loaded by two functions names neither.
  CHECK(find(0x1000A0) && find(0x1000A0)->name.empty() && find(0x1000C0) && find(0x1000C0)->name.empty());
  CHECK(!find(0x100000));
  CHECK(std::string(syscall_name(-0x34)) == "iWakeupThread" && syscall_name(0x7777) == nullptr);
}

static void test_sdk_rpc_bind() {
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  std::vector<std::uint32_t> w(0x100, 0);
  auto lui_a1 = [](std::uint32_t v) { return 0x3c050000u | (v >> 16); };
  auto ori_a1 = [](std::uint32_t v) { return 0x34a50000u | (v & 0xFFFF); };
  const std::uint32_t kDaddu_a2_zero = 0x0000302d;  // daddu a2,zero,zero (the delay slot of the call)
  // A caller binds `id`: lui a1; jal bind; ori a1 (delay slot sets the low half); a2 cleared before the call.
  auto caller = [&](std::uint32_t entry, std::uint32_t id) {
    w[at(entry)] = ADDIU_SP_M16;
    w[at(entry + 4)] = lui_a1(id);
    w[at(entry + 8)] = kDaddu_a2_zero;
    w[at(entry + 12)] = JAL(0x100100);
    w[at(entry + 16)] = ori_a1(id);
    w[at(entry + 20)] = JR_RA;
    w[at(entry + 24)] = ADDIU_SP_P16;
  };
  w[at(0x100000)] = JAL(0x100040); w[at(0x100008)] = JAL(0x100060); w[at(0x100010)] = JAL(0x100080);
  w[at(0x100018)] = JAL(0x1000A0); w[at(0x100020)] = JAL(0x1000C0); w[at(0x100028)] = J(0x100028);
  caller(0x100040, 0x80000100);  // pad
  caller(0x100060, 0x80000400);  // mc
  caller(0x100080, 0x80004950);  // an IOP module of the game
  caller(0x1000A0, 0x80000597);  // cdvd (but no Libcdvd string: no name)
  // The same bind in a function that also loads a libcdvd message: Sony's sceCdSearchFile.
  w[at(0x1000C0)] = ADDIU_SP_M16; w[at(0x1000C4)] = 0x3c040010; w[at(0x1000C8)] = 0x24840300;  // a0 = 0x100300
  w[at(0x1000CC)] = lui_a1(0x80000597); w[at(0x1000D0)] = kDaddu_a2_zero; w[at(0x1000D4)] = JAL(0x100100);
  w[at(0x1000D8)] = ori_a1(0x80000597); w[at(0x1000DC)] = JR_RA; w[at(0x1000E0)] = ADDIU_SP_P16;
  w[at(0x100100)] = JR_RA; w[at(0x100104)] = 0;  // sceSifBindRpc
  Bytes data = words(w);
  std::memcpy(data.data() + 0x300, "Libcdvd bind err CdSearchFile", 30);  // preceded by zero bytes
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, static_cast<std::uint32_t>(data.size()), static_cast<std::uint32_t>(data.size()), 5, data}}));
  const auto fns = identify_sdk(e, analyze(e));
  auto find = [&](std::uint32_t a) -> const SdkFunction* {
    for (const auto& f : fns) if (f.address == a) return &f;
    return nullptr;
  };
  CHECK(find(0x100100) && find(0x100100)->name == "sceSifBindRpc" && find(0x100100)->library == "sif");
  CHECK(find(0x100040) && find(0x100040)->library == "pad" && find(0x100040)->name.empty());
  CHECK(find(0x100060) && find(0x100060)->library == "mc");
  CHECK(find(0x100080) && find(0x100080)->library == "rpc");
  CHECK(find(0x1000C0) && find(0x1000C0)->name == "sceCdSearchFile" && find(0x1000C0)->library == "cdvd");
  CHECK(find(0x1000A0) && find(0x1000A0)->library == "cdvd" && find(0x1000A0)->name.empty());
}

static void test_sdk_rpc_call() {
  auto at = [](std::uint32_t a) { return (a - 0x100000) / 4; };
  std::vector<std::uint32_t> w(0x200, 0);
  auto lui = [](unsigned rt, std::uint32_t v) { return 0x3c000000u | (rt << 16) | (v >> 16); };
  auto addiu = [](unsigned rt, unsigned rs, std::int32_t v) { return 0x24000000u | (rs << 21) | (rt << 16) | (static_cast<std::uint32_t>(v) & 0xFFFF); };
  auto ori = [](unsigned rt, unsigned rs, std::uint32_t v) { return 0x34000000u | (rs << 21) | (rt << 16) | (v & 0xFFFF); };
  auto daddu = [](unsigned rd, unsigned rs, unsigned rt) { return (rs << 21) | (rt << 16) | (rd << 11) | 0x2d; };
  auto branch = [](std::uint32_t op, unsigned rs, unsigned rt, int words_ahead) {
    return (op << 26) | (rs << 21) | (rt << 16) | (static_cast<std::uint32_t>(words_ahead) & 0xFFFF);
  };
  const unsigned a0 = 4, a1 = 5, a2 = 6, v0 = 2, s0 = 16;
  const std::uint32_t kBind = 0x100100, kCall = 0x100110;
  const std::uint32_t kMc = 0x200000, kPad = 0x200040, kCd = 0x200080;
  w[at(kBind)] = JR_RA; w[at(kCall)] = JR_RA;
  // bind(client, id, 0)
  auto binder = [&](std::uint32_t entry, std::uint32_t client, std::uint32_t id) {
    std::uint32_t k = at(entry);
    w[k++] = lui(a0, client); w[k++] = addiu(a0, a0, client & 0xFFFF); w[k++] = lui(a1, id); w[k++] = ori(a1, a1, id);
    w[k++] = daddu(a2, 0, 0); w[k++] = JAL(kBind); w[k++] = 0; w[k++] = JR_RA; w[k++] = 0;
  };
  // call(client, number, 0), plus extra constants the function builds
  auto sender = [&](std::uint32_t entry, std::uint32_t client, int number, std::initializer_list<int> extra) {
    std::uint32_t k = at(entry);
    for (int e : extra) w[k++] = addiu(v0, 0, e);
    w[k++] = lui(a0, client); w[k++] = addiu(a0, a0, client & 0xFFFF); w[k++] = addiu(a1, 0, number);
    w[k++] = daddu(a2, 0, 0); w[k++] = JAL(kCall); w[k++] = 0; w[k++] = JR_RA; w[k++] = 0;
  };
  binder(0x100140, kMc, 0x80000400);
  binder(0x100170, kPad, 0x80000100);
  binder(0x1001A0, kCd, 0x80000597);
  sender(0x100200, kMc, 2, {});            // sceMcOpen
  sender(0x100240, kMc, 3, {});            // sceMcClose
  sender(0x100280, kMc, 5, {});            // 5 is sent by two functions: neither is named
  sender(0x1002C0, kMc, 5, {});
  sender(0x100300, kPad, 1, {14});         // one pad command constant, used by no other function
  sender(0x100340, kPad, 1, {6, 15});      // two commands: not named, and 6 stays free
  // A loop rewrites s0 before the call: the client is no longer known.
  {
    std::uint32_t k = at(0x100380);
    w[k++] = lui(s0, kMc); w[k++] = addiu(s0, s0, kMc & 0xFFFF);
    w[k++] = addiu(s0, s0, 0x40); w[k++] = branch(5, s0, 0, -2); w[k++] = 0;  // bne s0,zero,back
    w[k++] = daddu(a0, s0, 0); w[k++] = addiu(a1, 0, 4); w[k++] = daddu(a2, 0, 0); w[k++] = JAL(kCall); w[k++] = 0; w[k++] = JR_RA; w[k++] = 0;
  }
  // A forward branch joins two paths that agree on s0: the client survives.
  {
    std::uint32_t k = at(0x1003C0);
    w[k++] = lui(s0, kMc); w[k++] = addiu(s0, s0, kMc & 0xFFFF);
    w[k++] = branch(4, v0, 0, 1); w[k++] = 0;  // beq v0,zero,+1
    w[k++] = addiu(v0, 0, 7);
    w[k++] = daddu(a0, s0, 0); w[k++] = addiu(a1, 0, 6); w[k++] = daddu(a2, 0, 0); w[k++] = JAL(kCall); w[k++] = 0; w[k++] = JR_RA; w[k++] = 0;
  }
  {
    std::uint32_t k = 0;
    for (std::uint32_t f : {0x100140u, 0x100170u, 0x1001A0u, 0x100200u, 0x100240u, 0x100280u, 0x1002C0u, 0x100300u, 0x100340u, 0x100380u, 0x1003C0u}) {
      w[k++] = JAL(f); w[k++] = 0;
    }
    w[k++] = J(0x100000 + 4 * k);
  }
  const Bytes data = words(w);
  const Elf e = Elf::parse(make_elf(0x100000, {{0x100000, static_cast<std::uint32_t>(data.size()), static_cast<std::uint32_t>(data.size()), 5, data}}));
  const auto fns = identify_sdk(e, analyze(e));
  auto find = [&](std::uint32_t addr) -> const SdkFunction* {
    for (const auto& f : fns) if (f.address == addr) return &f;
    return nullptr;
  };
  CHECK(find(kBind) && find(kBind)->name == "sceSifBindRpc");
  CHECK(find(kCall) && find(kCall)->name == "sceSifCallRpc");
  CHECK(find(0x100200) && find(0x100200)->name == "sceMcOpen" && find(0x100200)->library == "mc");
  CHECK(find(0x100240) && find(0x100240)->name == "sceMcClose");
  CHECK(find(0x100280) && find(0x100280)->name.empty() && find(0x100280)->library == "mc");
  CHECK(find(0x1002C0) && find(0x1002C0)->name.empty());
  CHECK(find(0x100300) && find(0x100300)->name == "scePadPortClose" && find(0x100300)->library == "pad");
  CHECK(find(0x100340) && find(0x100340)->name.empty() && find(0x100340)->library == "pad");
  CHECK(!find(0x100380));  // the loop changed s0
  CHECK(find(0x1003C0) && find(0x1003C0)->name == "sceMcWrite");
}

// ---- PlayStation 1 (R3000A) -----------------------------------------------------------------------------------------------

static Bytes make_psx(std::uint32_t pc, std::uint32_t vaddr, const Bytes& text) {
  Bytes b(0x800 + text.size(), 0);
  std::memcpy(b.data(), "PS-X EXE", 8);
  put32(b, 0x10, pc);
  put32(b, 0x18, vaddr);
  put32(b, 0x1C, static_cast<std::uint32_t>(text.size()));
  std::memcpy(b.data() + 0x800, text.data(), text.size());
  return b;
}

static std::string dis3(std::uint32_t raw, std::uint32_t pc = 0x80010000) { return r5900::disassemble(r3000::decode(raw, pc)); }

static void test_r3000_decode() {
  CHECK(dis3(0x27bdffe8) == "addiu sp,sp,-24");
  CHECK(dis3(0x03e00008) == "jr ra");
  CHECK(dis3(0x42000010) == "rfe");
  CHECK(dis3(0x40086000) == "mfc0 t0,$12");
  CHECK(dis3(0x48c82000) == "ctc2 t0,$4");
  CHECK(dis3(0x4a180001) == "cop2 0x0180001");  // RTPS
  CHECK(dis3(0xc9a40010) == "lwc2 $c2r4,16(t5)");
  const r5900::Insn jal = r3000::decode(0x0c004000, 0x80010000);
  CHECK(jal.flow == r5900::Flow::Call && jal.target == 0x80010000);
  const r5900::Insn al = r3000::decode(0x04110003, 0x80010000);  // bgezal zero,+3
  CHECK(al.flow == r5900::Flow::Call && al.target == 0x80010010);
  // Opcodes the R3000A lacks: 64-bit loads, likely branches, COP1, MMI, ll, trap-immediates, movz.
  CHECK(!r3000::decode(0xdfbf0060, 0).valid());  // ld
  CHECK(!r3000::decode(0x50000001, 0).valid());  // beql
  CHECK(!r3000::decode(0x44800000, 0).valid());  // mtc1
  CHECK(!r3000::decode(0x70000c28, 0).valid());  // MMI
  CHECK(!r3000::decode(0xc0220000, 0).valid());  // ll
  CHECK(!r3000::decode(0x0000000a, 0).valid());  // movz
  CHECK(r3000::decode(0x00000000, 0).valid());
}

static void test_psx_exe_and_analysis() {
  // main (entry): prologue, jal f, jal g, jr ra.  f: frame, jr ra.  g: leaf, called through a pointer table word... here by jal.
  const std::uint32_t base = 0x80010000;
  Bytes code = words({ADDIU_SP_M16, JAL(base + 0x40), NOP, JAL(base + 0x60), NOP, JR_RA, ADDIU_SP_P16});
  code.resize(0x40, 0);
  const Bytes f = words({ADDIU_SP_M16, JR_RA, ADDIU_SP_P16});
  code.insert(code.end(), f.begin(), f.end());
  code.resize(0x60, 0);
  const Bytes g = words({JR_RA, NOP});
  code.insert(code.end(), g.begin(), g.end());
  const Elf e = Elf::from_psx(make_psx(base, base, code));
  CHECK(e.entry() == base);
  std::uint32_t lo = 0, hi = 0;
  CHECK(e.code_range(lo, hi) && lo == base && hi == base + 0x68);
  const Analysis a = analyze(e, AnalysisOptions{Isa::R3000});
  CHECK(a.functions.size() == 3 && a.functions.count(base + 0x40) && a.functions.count(base + 0x60));
  CHECK(a.origins.at(base + 0x40) == Origin::DirectCall && a.invalid_words == 0);
  // The same words as an R5900 program decode too, but an R3000A-invalid opcode on the reached path is reported.
  Bytes bad = code;
  put32(bad, 0x44, 0xdfbf0060);  // ld ra,96(sp) in the delay slot of the first jal: not R3000A
  const Analysis b = analyze(Elf::from_psx(make_psx(base, base, bad)), AnalysisOptions{Isa::R3000});
  CHECK(b.invalid_words >= 1 && b.invalid_at.count(base + 0x44));

  CHECK_THROWS(Elf::from_psx(Bytes(0x900, 0)));  // magic
  Bytes huge = make_psx(base, base, code);
  put32(huge, 0x1C, 0x7FFFFFF0);
  CHECK_THROWS(Elf::from_psx(huge));  // size beyond the file
  CHECK_THROWS(Elf::from_psx(make_psx(0x00010000, 0x00010000, code)));  // not in KSEG0
  CHECK_THROWS(Elf::from_psx(make_psx(base, base, Bytes())));
}

int main() {
  test_r3000_decode();
  test_psx_exe_and_analysis();
  test_decode_text();
  test_flow();
  test_elf();
  test_analysis_discovers_functions();
  test_analysis_sweep_rejects_data();
  test_analysis_jump_table();
  test_analysis_pointer_table_past_reached_code();
  test_analysis_long_leaf_by_constant();
  test_analysis_extra_entries();
  test_mwo3_overlay_constructors_past_the_text();
  test_sdk_identification();
  test_sdk_rpc_bind();
  test_sdk_rpc_call();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all tests passed");
  return 0;
}
