// SPDX-License-Identifier: GPL-3.0-or-later
// Allegrex decoder and PSP module loader. Synthetic words and a synthetic PRX built in memory; no game data.
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "ps2recomp/allegrex.hpp"
#include "ps2recomp/analysis.hpp"
#include "ps2recomp/codegen.hpp"
#include "ps2recomp/psp_module.hpp"

using namespace ps2recomp;
using r5900::Flow;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)
#define CHECK_THROWS(expr)                                                                                                   \
  do {                                                                                                                       \
    bool threw_ = false;                                                                                                     \
    try { expr; } catch (const Error&) { threw_ = true; }                                                                    \
    if (!threw_) { std::fprintf(stderr, "%s:%d: expected Error from %s\n", __FILE__, __LINE__, #expr); ++g_failures; }       \
  } while (0)

using Bytes = std::vector<std::uint8_t>;
static std::string dis(std::uint32_t raw, std::uint32_t pc = 0x08804000) { return allegrex::disassemble(allegrex::decode(raw, pc)); }

static void test_integer_and_extensions() {
  CHECK(dis(0x27bdfff0) == "addiu sp,sp,-16");
  CHECK(dis(0x03e00008) == "jr ra");
  CHECK(dis(0x7c041620) == "seh v0,a0");      // seh rd=v0, rt=a0
  CHECK(dis(0x7c040420 | (2u << 11)) == "seb v0,a0");
  CHECK(dis(0x7c823900) == "ext v0,a0,4,8");  // msbd 7, lsb 4
  CHECK(dis(0x7c825904) == "ins v0,a0,4,8");  // msb 11, lsb 4
  CHECK(dis(0x00801016) == "clz v0,a0");
  CHECK(dis(0x00801017) == "clo v0,a0");
  CHECK(dis(0x0085102c) == "max v0,a0,a1");
  CHECK(dis(0x0085102d) == "min v0,a0,a1");
  CHECK(dis(0x0085100b) == "movn v0,a0,a1");
  CHECK(dis(0x0085100a) == "movz v0,a0,a1");
  CHECK(dis(0x0085001c) == "madd a0,a1");
  CHECK(dis(0x0085002f) == "msubu a0,a1");
  CHECK(dis(0x7c0410a0) == "wsbh v0,a0");
  CHECK(dis(0x7c0410e0) == "wsbw v0,a0");
  CHECK(dis(0x7c041520) == "bitrev v0,a0");
  CHECK(dis(0x002410c2) == "rotr v0,a0,3");
  CHECK(dis(0x00a41046) == "rotrv v0,a0,a1");  // rd=v0 rt=a0 rs=a1, sa=1
  CHECK(dis(0x00241042) == "rotr v0,a0,1");
  CHECK(dis(0x70000000).rfind(".word", 0) == 0);  // halt is not decoded
  CHECK(dis(0x44000000 | (31u << 21)).rfind(".word", 0) == 0);
  // The PS2/PS1 only instructions are not Allegrex.
  CHECK(!allegrex::decode(0x70000c28, 0).valid());  // padduw
  CHECK(!allegrex::decode(0xffbf0060, 0).valid());  // sd
}

static void test_flow() {
  const std::uint32_t pc = 0x08804100;
  auto i = allegrex::decode(0x03e00008, pc);
  CHECK(i.flow == Flow::Return && i.has_delay_slot());
  i = allegrex::decode(0x0080f809, pc);  // jalr ra,a0
  CHECK(i.flow == Flow::CallReg);
  i = allegrex::decode(0x0c200040, pc);  // jal 0x80100
  CHECK(i.flow == Flow::Call && i.target == 0x00800100u);
  i = allegrex::decode(0x1000fffe, pc);  // beq zero,zero,-2 words
  CHECK(i.flow == Flow::Branch && i.target == pc + 4 - 8);
  i = allegrex::decode(0x5440ffff, pc);  // bnel v0,zero,-1
  CHECK(i.flow == Flow::BranchLikely && i.target == pc);
  i = allegrex::decode(0x04110003, pc);  // bgezal zero,+3
  CHECK(i.flow == Flow::Call && i.target == pc + 4 + 12);
  i = allegrex::decode(0x45030002, pc);  // bc1tl +2
  CHECK(i.flow == Flow::BranchLikely && i.target == pc + 4 + 8);
  i = allegrex::decode(0x45000001, pc);  // bc1f +1
  CHECK(i.flow == Flow::Branch && i.target == pc + 8);
  i = allegrex::decode(0x49010002, pc);  // bvt 0,+2
  CHECK(i.flow == Flow::Branch && std::string(i.name) == "bvt" && i.target == pc + 12);
  i = allegrex::decode(0x49020002, pc);  // bvfl
  CHECK(i.flow == Flow::BranchLikely && std::string(i.name) == "bvfl");
  i = allegrex::decode(0x0000000c, pc);
  CHECK(i.flow == Flow::Trap);
}

static void test_fpu() {
  CHECK(dis(0xc4820010) == "lwc1 $f2,16(a0)");
  CHECK(dis(0xe4820010) == "swc1 $f2,16(a0)");
  CHECK(dis(0x4604103c) == "c.lt.s $f2,$f4");
  CHECK(dis(0x46000824) == "cvt.w.s $f0,$f1");
  CHECK(dis(0x46800020) == "cvt.s.w $f0,$f0");
  CHECK(dis(0x46041080) == "add.s $f2,$f2,$f4");  // fd=2 fs=2 ft=4: 0x46000000 | ft<<16 | fs<<11 | fd<<6 | 0
  CHECK(dis(0x44822000) == "mtc1 v0,$f4");
  CHECK(dis(0x44421000) == "cfc1 v0,$f2");
  CHECK(dis(0x4600080d) == "trunc.w.s $f0,$f1");
}

static void test_vfpu() {
  auto i = allegrex::decode(0xd8800000, 0);  // lv.q C000,0(a0)
  CHECK(i.valid() && std::string(i.name) == "lv.q" && allegrex::is_vfpu(i));
  CHECK(dis(0xd8800000) == "lv.q C000,0(a0)");
  CHECK(dis(0xf8800010) == "sv.q C000,16(a0)");
  CHECK(dis(0xc8a10004) == "lv.s S010,4(a1)");
  CHECK(dis(0x60008080) == "vadd.q C000,C000,C000");
  CHECK(dis(0x60000000) == "vadd.s S000,S000,S000");
  CHECK(allegrex::vfpu_size(0x60008080) == 4 && allegrex::vfpu_size(0x60000000) == 1 && allegrex::vfpu_size(0x60008000) == 3 && allegrex::vfpu_size(0x60000080) == 2);
  CHECK(std::string(allegrex::decode(0xf1808080, 0).name) == "vtfm4.q");
  CHECK(std::string(allegrex::decode(0xf0008080, 0).name) == "vmmul.q");
  CHECK(std::string(allegrex::decode(0xd0100000, 0).name) == "vrcp.s" && std::string(allegrex::decode(0xd0108000, 0).name) == "vrcp.t");
  CHECK(std::string(allegrex::decode(0xdc000000, 0).name) == "vpfxs");
  CHECK(std::string(allegrex::decode(0xffff0320, 0).name) == "vsync");
  CHECK(std::string(allegrex::decode(0x48600000 | (4u << 16), 0).name) == "mfv");
  CHECK(std::string(allegrex::decode(0x48e00000 | (4u << 16), 0).name) == "mtv");
  CHECK(!allegrex::decode(0xfc000000, 0).valid());
}

// ---- A synthetic PRX ---------------------------------------------------------------------------------------------------------------------
static void put16(Bytes& b, std::size_t at, std::uint16_t v) { b[at] = v & 0xff; b[at + 1] = v >> 8; }
static void put32(Bytes& b, std::size_t at, std::uint32_t v) { for (unsigned k = 0; k < 4; ++k) b[at + k] = static_cast<std::uint8_t>(v >> (8 * k)); }
static std::uint32_t get32(const Bytes& b, std::size_t at) { return b[at] | (b[at + 1] << 8) | (b[at + 2] << 16) | (static_cast<std::uint32_t>(b[at + 3]) << 24); }

constexpr std::size_t kSeg = 0x80;  // file offset of the loaded segment; its vaddr is 0
static Bytes make_prx(bool packed_relocs = false, bool encrypted = false) {
  Bytes b(kSeg + 0x400 + 0x80, 0);
  std::memcpy(b.data(), "\x7f" "ELF\1\1\1", 7);
  put16(b, 16, 0xffa0);
  put16(b, 18, 8);
  put32(b, 20, 1);
  put32(b, 24, 0);
  put32(b, 28, 52);  // phoff
  put32(b, 36, 0x10a23001);
  put16(b, 40, 52);
  put16(b, 42, 32);
  put16(b, 44, 2);  // two program headers: the load segment, the relocation table
  auto text = [&](std::uint32_t vaddr, std::uint32_t w) { put32(b, kSeg + vaddr, w); };
  // ph 0: PT_LOAD
  put32(b, 52, 1); put32(b, 56, kSeg); put32(b, 60, 0); put32(b, 64, kSeg + 0x200);  // paddr: file offset of the module info
  put32(b, 68, 0x300); put32(b, 72, 0x500); put32(b, 76, 7); put32(b, 80, 0x10);
  // text: lui/addiu pair needing a carry, jal, jr ra
  text(0x00, 0x3c020000);  // lui v0,0
  text(0x04, 0x24427ff0);  // addiu v0,v0,0x7ff0
  text(0x08, 0x0c000010);  // jal 0x40
  text(0x0c, 0x00000000);
  text(0x10, 0x03e00008);
  text(0x14, 0x00000000);
  text(0x100, 0x20);       // a code pointer in data
  // module info at 0x200
  put16(b, kSeg + 0x200, 0);
  b[kSeg + 0x202] = 1; b[kSeg + 0x203] = 1;
  std::memcpy(&b[kSeg + 0x204], "TEST", 5);
  text(0x220, 0x300);  // gp
  text(0x224, 0x240);  // ent_top
  text(0x228, 0x250);  // ent_end
  text(0x22c, 0x280);  // stub_top
  text(0x230, 0x294);  // stub_end
  // export entry at 0x240: syslib exports, one function (module_start) and no variables; table at 0x260
  text(0x240, 0);
  put16(b, kSeg + 0x244, 0); put16(b, kSeg + 0x246, 0x8000);
  b[kSeg + 0x248] = 4; b[kSeg + 0x249] = 0; put16(b, kSeg + 0x24a, 1);
  text(0x24c, 0x260);
  text(0x260, 0xD632ACDBu);
  text(0x264, 0x10);  // module_start = 0x10 (jr ra)
  // import entry at 0x280: library "IoFileMgrForUser", one function; names at 0x2c0, nids at 0x2a0, stubs at 0x2b0
  text(0x280, 0x2c0);
  put16(b, kSeg + 0x284, 0x11); put16(b, kSeg + 0x286, 0x4001);
  b[kSeg + 0x288] = 5; b[kSeg + 0x289] = 0; put16(b, kSeg + 0x28a, 1);
  text(0x28c, 0x2a0);
  text(0x290, 0x2b0);
  text(0x2a0, 0x109f50bcu);  // sceIoOpen
  text(0x2b0, 0x03e00008);
  text(0x2b4, 0);
  std::memcpy(&b[kSeg + 0x2c0], "IoFileMgrForUser", 17);
  // relocation table (ph 1) at file offset kSeg + 0x300: Elf32_Rel {offset, type | ofs seg << 8 | addr seg << 16}
  const std::size_t rel = kSeg + 0x300;
  struct R { std::uint32_t off, type; };
  const std::vector<R> rels = {{0x00, 5}, {0x04, 6}, {0x08, 4}, {0x100, 2}, {0x220, 2}, {0x224, 2}, {0x228, 2}, {0x22c, 2}, {0x230, 2},
                               {0x24c, 2}, {0x264, 2}, {0x280, 2}, {0x28c, 2}, {0x290, 2}};
  for (std::size_t k = 0; k < rels.size(); ++k) {
    put32(b, rel + 8 * k, rels[k].off);
    put32(b, rel + 8 * k + 4, rels[k].type);
  }
  put32(b, 84, packed_relocs ? 0x700000a1u : 0x700000a0u); put32(b, 88, static_cast<std::uint32_t>(rel)); put32(b, 92, 0); put32(b, 96, 0);
  put32(b, 100, static_cast<std::uint32_t>(8 * rels.size())); put32(b, 104, 0); put32(b, 108, 0); put32(b, 112, 4);
  if (encrypted) std::memcpy(b.data(), "~PSP", 4);
  return b;
}

static void test_prx_loader() {
  const PspModule m = load_psp_module(make_prx(), 0x08804000);
  CHECK(m.relocatable && m.base == 0x08804000u);
  CHECK(m.name == "TEST" && m.version_major == 1 && m.version_minor == 1);
  CHECK(m.start == 0x08804010u && m.image.entry() == 0x08804010u);
  CHECK(m.gp == 0x08804300u);
  std::uint32_t w = 0;
  // HI16/LO16: 0x08804000 + 0x7ff0 = 0x0880bff0; the high half rounds up because the low half is negative as a 16-bit value.
  CHECK(m.image.word(0x08804000, w) && w == 0x3c020881u);
  CHECK(m.image.word(0x08804004, w) && w == 0x2442bff0u);
  CHECK(m.image.word(0x08804008, w) && w == (0x0c000000u | (0x08804040u >> 2 & 0x03ffffffu)));
  CHECK(m.image.word(0x08804100, w) && w == 0x08804020u);
  CHECK(m.relocations.at(5) == 1 && m.relocations.at(6) == 1 && m.relocations.at(4) == 1 && m.relocations.at(2) == 11);
  CHECK(m.unpaired_lo16 == 0);
  CHECK(m.imports.size() == 1 && m.imports[0].library == "IoFileMgrForUser" && m.imports[0].nid == 0x109f50bcu && m.imports[0].stub == 0x088042b0u &&
        m.imports[0].name == "sceIoOpen");
  CHECK(m.exports.size() == 1 && m.exports[0].nid == 0xD632ACDBu && m.exports[0].address == 0x08804010u);
  CHECK(load_psp_module(make_prx(), 0x09000000).start == 0x09000010u);
  CHECK_THROWS(load_psp_module(make_prx(true)));         // compressed relocation format
  CHECK_THROWS(load_psp_module(make_prx(false, true)));  // ~PSP: encrypted, never decrypted here
  Bytes bad = make_prx();
  put32(bad, kSeg + 0x300 + 4, 7);  // R_MIPS_GPREL16 is not supported
  CHECK_THROWS(load_psp_module(bad));
  Bytes hi_only = make_prx();
  put32(hi_only, kSeg + 0x300 + 8 + 4, 2);  // the LO16 becomes R_MIPS_32: the HI16 has no partner
  CHECK_THROWS(load_psp_module(hi_only));
}

// A section table with the import stubs split into one ".sceStub.text.<library>" section per library (a build of the Narikiri Dungeon X
// prototype): the stub area is their union, not the last one.
static void test_split_stub_sections() {
  Bytes b = make_prx();
  const std::size_t names = b.size();
  const char strtab[] = "\0.text\0.sceStub.text.A\0.sceStub.text.B\0.shstrtab";
  b.insert(b.end(), strtab, strtab + sizeof strtab);
  while (b.size() % 4) b.push_back(0);
  const std::size_t sh = b.size();
  b.resize(sh + 5 * 40, 0);
  auto section = [&](unsigned i, std::uint32_t name, std::uint32_t type, std::uint32_t addr, std::uint32_t off, std::uint32_t size) {
    put32(b, sh + 40 * i, name); put32(b, sh + 40 * i + 4, type); put32(b, sh + 40 * i + 12, addr); put32(b, sh + 40 * i + 16, off); put32(b, sh + 40 * i + 20, size);
  };
  section(1, 1, 1, 0x00, kSeg, 0x20);
  section(2, 7, 1, 0x2b0, kSeg + 0x2b0, 8);
  section(3, 23, 1, 0x2b8, kSeg + 0x2b8, 8);
  section(4, 39, 3, 0, static_cast<std::uint32_t>(names), sizeof strtab);
  put32(b, 32, static_cast<std::uint32_t>(sh));
  put16(b, 46, 40);
  put16(b, 48, 5);
  put16(b, 50, 4);
  const PspModule m = load_psp_module(b, 0x08804000);
  CHECK(m.text_lo == 0x08804000u && m.text_hi == 0x08804020u);
  CHECK(m.stub_lo == 0x088042b0u && m.stub_hi == 0x088042c0u);
}

static void test_nids() {
  CHECK(psp_nid_of("sceIoOpen") == 0x109f50bcu);
  CHECK(psp_nid_of("sceKernelCreateThread") == 0x446d8de6u);
  CHECK(std::string(psp_nid_name("ThreadManForUser", 0x446d8de6u)) == "sceKernelCreateThread");
  CHECK(psp_nid_name("ThreadManForUser", 0x12345678u) == nullptr);
  CHECK(psp_nid_name("NoSuchLibrary", 0x446d8de6u) == nullptr);
  CHECK(std::string(psp_nid_name("sceGe_user", psp_nid_of("sceGeListEnQueue"))) == "sceGeListEnQueue");
}

static void test_analysis_on_module() {
  const PspModule m = load_psp_module(make_prx());
  AnalysisOptions o;
  o.isa = Isa::Allegrex;
  const Analysis a = analyze(m.image, o);
  CHECK(a.functions.count(0x08804010u) == 1);  // module_start
}

static void test_name_table() {
  const auto path = std::filesystem::temp_directory_path() / "ps2recomp_names_test.tsv";
  {
    std::ofstream o(path, std::ios::binary);
    o << "psp_address\tswitch_symbol\tconfidence\tpsp_function\n"  // a header line is skipped
      << "0x0880c450\tmap_draw\tcertain\tf_0880c450\n"
      << "08812000\tfm_event_menu\n"
      << "# comment\n"
      << "0x08813000\t\n"  // no name
      << "0x08814000\tinit_movie\r\n"
      << "field_base:8011e5a0\tev05_main\n";
  }
  const auto table = read_name_table(path.string());
  std::filesystem::remove(path);
  const auto& t = table.program;
  CHECK(t.size() == 3);
  CHECK(table.overlays.at("field_base").at(0x8011e5a0u) == "ev05_main");
  CHECK(t.at(0x0880c450u) == "map_draw");  // the other columns are ignored
  CHECK(t.at(0x08812000u) == "fm_event_menu");
  CHECK(t.at(0x08814000u) == "init_movie");  // CR dropped
  GenOptions o;
  o.names = t;
  CHECK(name_comment(o, 0x08812000u) == "// fm_event_menu\n");
  CHECK(name_comment(o, 0x08999999u).empty());
  CHECK_THROWS(read_name_table("/no/such/names.tsv"));
}

int main() {
  test_name_table();
  test_integer_and_extensions();
  test_flow();
  test_fpu();
  test_vfpu();
  test_prx_loader();
  test_split_stub_sections();
  test_nids();
  test_analysis_on_module();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("all tests passed");
  return 0;
}
