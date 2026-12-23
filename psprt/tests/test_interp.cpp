// SPDX-License-Identifier: GPL-3.0-or-later
// The interpreter: code that returns through a rewritten return address must not pile up host stack.
#include "test_util.hpp"
#include "psprt/dispatch.hpp"

using namespace psprt;

namespace {

constexpr u32 kBase = 0x08900000;
constexpr u32 sp = 29, ra = 31, s0 = 16, s1 = 17, v0 = 2;

constexpr u32 addiu(u32 rt, u32 rs, s32 imm) { return 0x24000000u | rs << 21 | rt << 16 | (static_cast<u32>(imm) & 0xffff); }
constexpr u32 lw(u32 rt, u32 base, s32 off) { return 0x8c000000u | base << 21 | rt << 16 | (static_cast<u32>(off) & 0xffff); }
constexpr u32 sw(u32 rt, u32 base, s32 off) { return 0xac000000u | base << 21 | rt << 16 | (static_cast<u32>(off) & 0xffff); }
constexpr u32 jal(u32 addr) { return 0x0c000000u | ((addr >> 2) & 0x03ffffffu); }
constexpr u32 jr(u32 rs) { return 0x00000008u | rs << 21; }
constexpr u32 bgtz(u32 rs, s32 words) { return 0x1c000000u | rs << 21 | (static_cast<u32>(words) & 0xffff); }
constexpr u32 move(u32 rd, u32 rs) { return 0x00000021u | rs << 21 | rd << 11; }
constexpr u32 lui(u32 rt, u32 imm) { return 0x3c000000u | rt << 16 | imm; }
constexpr u32 j(u32 addr) { return 0x08000000u | ((addr >> 2) & 0x03ffffffu); }
constexpr u32 nop = 0;
constexpr u32 t0 = 8, t1 = 9;

// main calls `outer` `n` times. `outer` calls `hook`, which runs outer's epilogue itself and returns to outer's caller (the way a patch hook
// that "returns twice" does): the interpreter frame of the hook then continues in main, and every iteration used to nest one frame deeper.
void test_return_through_rewritten_ra() {
  Env e;
  const u32 outer = kBase + 0x100, hook = kBase + 0x200;
  const u32 main_code[] = {
      addiu(sp, sp, -16), sw(ra, sp, 0), lui(s0, 9),  // 589824 iterations: far more host frames than an 8 MiB stack holds
      /* loop: */ jal(outer), nop, addiu(s1, s1, 1), addiu(s0, s0, -1), bgtz(s0, -5), nop, move(v0, s1), lw(ra, sp, 0), addiu(sp, sp, 16), jr(ra), nop};
  const u32 outer_code[] = {addiu(sp, sp, -16), sw(ra, sp, 0), jal(hook), nop, /* epilogue (not reached through the normal return) */ lw(ra, sp, 0), addiu(sp, sp, 16), jr(ra), nop};
  const u32 hook_code[] = {lw(ra, sp, 0), addiu(sp, sp, 16), jr(ra), nop};
  std::memcpy(e.m.host_ptr(kBase, sizeof main_code), main_code, sizeof main_code);
  std::memcpy(e.m.host_ptr(outer, sizeof outer_code), outer_code, sizeof outer_code);
  std::memcpy(e.m.host_ptr(hook, sizeof hook_code), hook_code, sizeof hook_code);
  constexpr u32 kIterations = 9u << 16;
  e.c.r[sp] = 0x09000000;
  e.c.r[ra] = 0x08000000;
  e.c.r[s1] = 0;
  interpret(e.c, kBase);
  CHECK(e.c.r[v0] == kIterations);
  CHECK(e.c.r[sp] == 0x09000000);
  CHECK(e.c.r[ra] == 0x08000000);
}

// `j stub` is a tail call of an imported function: the HLE function runs (the stub's own code never does) and the caller of the tail-calling
// function gets the result. The same through `jr t9` (a function pointer to an import), with generated code (interpreted code reached from it, the
// translation's patch code) and with --interpret.
void test_tail_call_of_import_stub() {
  static const ImportDesc imports[] = {{kBase + 0x300, "Kernel_Library", 0x092968f8u, "sceKernelCpuSuspendIntr"}};
  static const ModuleDesc md = {"test", kBase, kBase, kBase + 0x400, 0, 0, 0, 0, 0, 0, nullptr, 0, imports, 1};
  for (int via_register = 0; via_register < 4; ++via_register) {
    Options o;
    o.interpret = via_register < 2;
    Env e(o);
    bind_imports(e.m, md);
    const u32 tail = kBase + 0x100;
    const u32 main_code[] = {addiu(sp, sp, -16), sw(ra, sp, 0), jal(tail), nop, lw(ra, sp, 0), addiu(sp, sp, 16), jr(ra), nop};
    const u32 stub_code[] = {jr(ra), nop};  // what the image holds at a stub: must never run
    std::memcpy(e.m.host_ptr(kBase, sizeof main_code), main_code, sizeof main_code);
    std::memcpy(e.m.host_ptr(kBase + 0x300, sizeof stub_code), stub_code, sizeof stub_code);
    if (via_register & 1) {
      const u32 code[] = {lui(8, kBase >> 16), addiu(8, 8, 0x300), jr(8), nop};
      std::memcpy(e.m.host_ptr(tail, sizeof code), code, sizeof code);
    } else {
      const u32 code[] = {j(kBase + 0x300), nop};
      std::memcpy(e.m.host_ptr(tail, sizeof code), code, sizeof code);
    }
    e.c.r[sp] = 0x09000000;
    e.c.r[ra] = 0x08000000;
    interpret(e.c, kBase);
    CHECK(e.m.intr_disabled);   // sceKernelCpuSuspendIntr ran
    CHECK(e.c.r[v0] == 1);      // and returned "interrupts were enabled" to the caller of the tail-calling function
    CHECK(e.c.r[sp] == 0x09000000);
  }
}

// The clock is charged a whole block when control lands at its start, and for nothing else (docs/adr/0007).
void test_clock_charges_whole_blocks() {
  Env e;
  const u32 callee = kBase + 0x100;
  const u32 main_code[] = {
      /* 0 */ addiu(t0, 0, 3), sw(ra, sp, 0),
      /* 2 loop: a jump target in the middle of the block that started at 0 */ addiu(t1, t1, 1), addiu(t0, t0, -1), bgtz(t0, -3), nop,
      /* 6 */ jal(callee), nop,
      /* 8 */ lw(ra, sp, 0), jr(ra), nop};
  const u32 callee_code[] = {jr(ra), nop};
  std::memcpy(e.m.host_ptr(kBase, sizeof main_code), main_code, sizeof main_code);
  std::memcpy(e.m.host_ptr(callee, sizeof callee_code), callee_code, sizeof callee_code);
  e.c.r[sp] = 0x09000000;
  e.c.r[ra] = 0x08000000;
  e.c.r[t1] = 0;
  const u64 before = e.m.clock;
  interpret(e.c, kBase);
  CHECK(e.c.r[t1] == 3);
  // entry block 0..5 (6), the loop taken twice lands at 2 (4 each), the call 6..7 (2), the callee (2), the return lands at 8 (3)
  CHECK(e.m.clock - before == 6 + 4 + 4 + 2 + 2 + 3);
}

}  // namespace

int main() {
  test_tail_call_of_import_stub();
  test_return_through_rewritten_ra();
  test_clock_charges_whole_blocks();
  return finish();
}
