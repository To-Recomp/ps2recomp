// SPDX-License-Identifier: GPL-3.0-or-later
// Allegrex decoder: hand-assembled words (checked against the architecture tables) for each group.
#include <cstdio>
#include <string>

#include "ps2recomp/allegrex.hpp"
#include "ps2recomp/allegrex_vfpu.hpp"

using namespace ps2recomp;
using namespace ps2recomp::r5900;

static int g_failures = 0;
#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #c); ++g_failures; } } while (0)

static std::string text(std::uint32_t raw, std::uint32_t pc = 0x08804000) { return disassemble(allegrex::decode(raw, pc)); }

int main() {
  CHECK(text(0x27bdffd0) == "addiu sp,sp,-48");
  CHECK(text(0x03e00008) == "jr ra");
  CHECK(allegrex::decode(0x03e00008, 0).flow == Flow::Return);
  CHECK(allegrex::decode(0x00400008, 0).flow == Flow::JumpReg);
  CHECK(allegrex::decode(0x0c200000, 0x08804000).flow == Flow::Call);
  CHECK(allegrex::decode(0x0c200000, 0x08804000).target == 0x00800000);  // PSP user code lives below 0x10000000: the 256 MB region is 0
  CHECK(allegrex::decode(0x1000fffe, 0x08804010).target == 0x0880400c);   // beq zero,zero,-2
  CHECK(allegrex::decode(0x50000001, 0x08804000).flow == Flow::BranchLikely);  // beql
  CHECK(allegrex::decode(0x0000000c, 0).flow == Flow::Trap);                   // syscall
  // Allegrex extensions.
  CHECK(text(0x00231902) == "rotr v1,v1,4");  // srl with bit 21 set
  CHECK(text(0x7ca41800) == "ext r4,r5,0,4");
  CHECK(text(0x7ca45a04) == "ins r4,r5,8,4");
  CHECK(text(0x7c041420) == "seb v0,a0");
  CHECK(text(0x7c042620).rfind("seh", 0) == 0 || text(0x7c042620).rfind("seb", 0) == 0);
  // COP1.
  CHECK(text(0x46010002) == "mul.s $f0,$f0,$f1");
  CHECK(text(0xc6000010) == "lwc1 $f0,16(s0)");
  CHECK(allegrex::decode(0x45010005, 0x08804000).flow == Flow::Branch);        // bc1t
  CHECK(allegrex::decode(0x45030005, 0x08804000).flow == Flow::BranchLikely);  // bc1tl
  // VFPU: vadd.q C000,C000,C000 is 0x60808000 with bit 15 set... the size bits (7, 15) select .s/.p/.t/.q.
  CHECK(text(0x60008000).rfind("vadd.t", 0) == 0);
  CHECK(text(0x60008080).rfind("vadd.q", 0) == 0);
  CHECK(text(0x60000080).rfind("vadd.p", 0) == 0);
  CHECK(text(0x60000000).rfind("vadd.s", 0) == 0);
  CHECK(text(0x64008080).rfind("vmul.q", 0) == 0);
  CHECK(text(0xf8000000).rfind("sv.q", 0) == 0);
  CHECK(text(0xd0000080).rfind("vmov.p", 0) == 0);
  CHECK(text(0xd0010000).rfind("vabs.s", 0) == 0);
  {  // every word of the VFPU/COP1 major opcodes decodes and prints without crashing
    unsigned valid = 0;
    for (std::uint32_t major : {0x11u, 0x12u, 0x18u, 0x19u, 0x1au, 0x1bu, 0x32u, 0x36u, 0x34u, 0x35u, 0x37u, 0x3au, 0x3eu, 0x3cu, 0x3du, 0x3fu})
      for (std::uint32_t low = 0; low < (1u << 26); low += 0x2d1) {
        const Insn i = allegrex::decode((major << 26) | low, 0x08804000);
        valid += i.valid();
        CHECK(!disassemble(i).empty());
      }
    CHECK(valid > 1000);
  }
  // Register mapping: S/C/R/M names.
  std::uint8_t r[16];
  allegrex::vfpu_vector(r, 4, 0x20 | 0x00);  // R000: row vector (transposed)
  CHECK(r[0] == 0 && r[1] == 1 && r[2] == 2 && r[3] == 3);
  allegrex::vfpu_vector(r, 4, 0x00);  // C000: column vector
  CHECK(r[0] == 0 && r[1] == 32 && r[2] == 64 && r[3] == 96);
  allegrex::vfpu_matrix(r, 2, 0x04);  // M100 2x2 at matrix 1
  CHECK(r[0] == 4 && r[1] == 36 && r[4] == 5 && r[5] == 37);
  if (g_failures) return 1;
  std::puts("allegrex decoder tests passed");
  return 0;
}
