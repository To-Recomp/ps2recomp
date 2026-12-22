// SPDX-License-Identifier: GPL-3.0-or-later
// Writes the images of the PlayStation 1 overlay end-to-end test into a directory: e2e.exe, whose text holds a code slot at 0x80010400
// (its initial image), slot2.bin (another image for the same slot) and eng.bin (code at 0x80020000 that calls into the slot).
//   e2e_ps1_overlay_program <out-dir>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "e2e_ps1_asm.hpp"

using namespace ps1asm;

namespace {

constexpr u32 kExe = 0x80010000u, kSlot = 0x80010400u, kEngine = 0x80020000u;
constexpr unsigned kSlotWords = 0x100 / 4;

void jal_to(Asm& a, u32 target) { a.emit(0x0C000000u | ((target >> 2) & 0x03FFFFFFu)); }

// A slot image: a leading count word (the code is entered after it), a function returning `value`, and a data word at the end.
Asm slot_image(unsigned value) {
  Asm a(kSlot);
  a.word(4);
  a.addiu(sp, sp, -8);
  a.addiu(v0, zero, static_cast<int>(value));
  a.addiu(sp, sp, 8);
  a.jr(ra);
  a.nop();
  while (a.here() < kSlot + 4 * (kSlotWords - 1)) a.nop();
  a.word(0xdead0000u + value);
  return a;
}

bool write(const std::filesystem::path& p, const std::vector<std::uint8_t>& b) {
  std::ofstream f(p, std::ios::binary);
  f.write(reinterpret_cast<const char*>(b.data()), static_cast<std::streamsize>(b.size()));
  return static_cast<bool>(f);
}

std::vector<std::uint8_t> words_of(const Asm& a) {
  const std::vector<u32> w = a.finish();
  std::vector<std::uint8_t> b(w.size() * 4);
  std::memcpy(b.data(), w.data(), b.size());
  return b;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::fputs("usage: e2e_ps1_overlay_program <out-dir>\n", stderr);
    return 2;
  }
  const std::filesystem::path dir = argv[1];
  std::filesystem::create_directories(dir);

  Asm exe(kExe);
  exe.label("main");
  exe.addiu(sp, sp, -16);
  exe.sw(ra, sp, 12);
  exe.sw(s7, sp, 8);
  exe.li(s7, 0x80100000u);
  jal_to(exe, kSlot + 4);  // the slot's function, after the count word
  exe.nop();
  exe.sw(v0, s7, 0x400);
  jal_to(exe, kEngine + 4);
  exe.nop();
  exe.sw(v0, s7, 0x404);
  exe.lw(s7, sp, 8);
  exe.lw(ra, sp, 12);
  exe.addiu(sp, sp, 16);
  exe.jr(ra);
  exe.nop();
  while (exe.here() < kSlot) exe.nop();
  for (const u32 w : slot_image(1).finish()) exe.word(w);

  Asm eng(kEngine);  // calls the slot through the dispatcher, adds 100
  eng.word(4);
  eng.addiu(sp, sp, -16);
  eng.sw(ra, sp, 12);
  jal_to(eng, kSlot + 4);
  eng.nop();
  eng.addiu(v0, v0, 100);
  eng.lw(ra, sp, 12);
  eng.addiu(sp, sp, 16);
  eng.jr(ra);
  eng.nop();
  eng.word(0x1234);

  if (!write(dir / "e2e.exe", exe.exe(exe.addr("main"), 0x801fff00u)) || !write(dir / "slot2.bin", words_of(slot_image(2))) ||
      !write(dir / "eng.bin", words_of(eng))) {
    std::fputs("cannot write the images\n", stderr);
    return 1;
  }
  return 0;
}
