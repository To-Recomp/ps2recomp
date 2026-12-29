// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "ps1rt/state.hpp"
#include "ps1rt/types.hpp"

namespace ps1rt {

class Machine;
struct Cpu;

// High-level emulation of the BIOS the game expects: the state it leaves behind when it starts an executable, the three function tables
// (A0h, B0h, C0h), the exception handler with its interrupt queue, events, the file API of the memory cards ("bu00:"), the heap, C
// library functions, critical sections, and the exception/syscall entry points. No BIOS image is used or needed.
//
// Layout: the retail kernel's (A table at 0x200, C table at 0x674, B table at 0x874, table of tables at 0x100, control blocks in the 8 KiB
// "kernel memory" at 0xe000). Every table entry is a code address in kernel RAM that call() dispatches to the C++ function.
//
// Exceptions: ReturnFromException (B0 0x17) never returns on the real console; here it throws ps1rt::ReturnFromExceptionSignal, which
// interrupt() catches. Generated code between the two must therefore be compiled with exception unwinding enabled (the default) and must
// not catch (...) or sit in a noexcept function. Threads (OpenTh/ChangeTh) are not supported: generated code runs on the host stack.
class Kernel {
public:
  explicit Kernel(Machine& machine);
  ~Kernel();

  // Prepares main RAM and COP0 as the BIOS shell leaves them before jumping to the executable (kernel data below 0x10000, SR, stack pointer
  // and global pointer from the PS-X EXE header, heap bounds).
  void boot(u32 stack_pointer, u32 global_pointer);

  // A BIOS call made through 0xA0, 0xB0 or 0xC0: `table` is 0xA0/0xB0/0xC0, `function` the number from t1. Arguments in a0..a3 and the
  // stack, result in v0, as the real functions. Unimplemented functions are reported once and return 0.
  void bios_call(Cpu& c, u32 table, u32 function);

  void syscall(Cpu& c, u32 pc);             // `syscall` instruction: code in a0 (1 = EnterCriticalSection, 2 = ExitCriticalSection, ...)
  void brk(Cpu& c, u32 pc, u32 code);       // `break` instruction
  // Called by the Machine when an interrupt is pending in I_STAT & I_MASK and COP0 allows it (SR.IE and the IM bit for hardware interrupt
  // 0). Runs the game's registered interrupt handlers (SysEnqIntRP queue, events, callbacks) as the BIOS exception handler would, with
  // the CPU state saved and restored around it.
  void interrupt(Cpu& c);

  // The kernel's own interrupt handlers and exit routines are code addresses in kernel RAM (so chain elements, HookEntryInt structures and
  // BIOS jump tables can name them); the dispatcher reaches them through generated stubs that land here. `id` is internal.
  void hle_internal(Cpu& c, unsigned id);

  // WaitEvent / _card_wait let emulated time pass (service()) until the event fires. A wait longer than `cycles` CPU cycles would hang the
  // real console forever; it is reported and aborts instead. Default 20 seconds.
  void set_wait_limit(u64 cycles);
  // Region letter of the version string the ROM window carries ("System ROM Version 4.5 05/25/00 A" at 0xbfc7ff32): 'J', 'A' or 'E'.
  void set_rom_region(char region);
  // Save state: the kernel's own variables (the rest of the BIOS state lives in main RAM).
  void sync(Ar& ar);

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
