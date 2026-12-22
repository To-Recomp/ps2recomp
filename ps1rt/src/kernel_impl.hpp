// SPDX-License-Identifier: GPL-3.0-or-later
// Private state and helpers of the BIOS high-level emulation, shared by kernel.cpp (tables, events, exceptions, pad, timers, GPU),
// kernel_libc.cpp (heap, memory, string, number and printf functions) and kernel_card.cpp (memory card file system and file API).
#pragma once
#include <string>
#include <vector>

#include "ps1rt/dispatch.hpp"
#include "ps1rt/machine.hpp"

namespace ps1rt {

// Kernel RAM layout (physical addresses; the BIOS owns the first 64 KiB of main RAM, the game never relocates it).
namespace kmem {
constexpr u32 kTables = 0x100;                  // "table of tables": ExCB, PCB, TCB, EvCB, FCB, DCB (address, size)
constexpr u32 kATable = 0x200, kCTable = 0x674, kBTable = 0x874;  // jump tables as the retail kernel places them
constexpr u32 kStubA = 0x1000, kStubB = 0x2000, kStubC = 0x3000, kStubInternal = 0x3800;  // one 16-byte stub per function
constexpr u32 kFcb = 0x5000;                    // 16 file control blocks of 0x2c bytes
constexpr u32 kDcb = 0x5400;                    // 10 device control blocks of 0x50 bytes
constexpr u32 kElems = 0x5800;                  // interrupt chain elements of the kernel's own handlers
constexpr u32 kHookDefault = 0x5900;            // the default exit structure (ResetEntryInt)
constexpr u32 kStrtok = 0x5a00;                 // strtok's private copy of the string (0x100 bytes)
constexpr u32 kNames = 0x5b00;                  // device name strings
constexpr u32 kExcStackTop = 0x7000;
constexpr u32 kKernelHeap = 0xe000, kKernelHeapSize = 0x2000;  // alloc_kernel_memory region
constexpr u32 kKseg0 = 0x80000000u, kKseg1 = 0xa0000000u;
}  // namespace kmem

// Event control block fields and states.
namespace kev {
constexpr u32 kFree = 0, kDisabled = 0x1000, kBusy = 0x2000, kReady = 0x4000;
constexpr u32 kModeCallback = 0x1000, kModeReady = 0x2000;
constexpr u32 kClassCard = 0xf0000011u, kClassCardSw = 0xf4000001u;
constexpr u32 kSpecOk = 0x4, kSpecTimeout = 0x100, kSpecNew = 0x2000, kSpecError = 0x8000;
}  // namespace kev

// Thrown by ReturnFromException to abandon the rest of the exception handler (the real function restores the registers and never returns).
struct ReturnFromExceptionSignal {};

// Internal routines (the kernel's own interrupt handlers, ...) that live at fixed stub addresses so that interrupt chain elements and the
// exit structure can name them like any code address. Numbered; see hle_internal().
enum InternalId : unsigned {
  kIntShellReturn = 0,
  kIntVblankVerify, kIntVblank,
  kIntTimer0Verify, kIntTimer0, kIntTimer1Verify, kIntTimer1, kIntTimer2Verify, kIntTimer2,
  kIntPadCardVerify, kIntPadCard,
  kIntDefaultVerify, kIntDefault,
  kIntCount
};

struct KernelState;
using HleFn = void (*)(KernelState&, Cpu&);

struct CardOp {
  u64 due = 0;
  unsigned kind = 0;  // 1 info, 2 load, 3 read, 4 write, 5/6 file read/write done, 7 format done (addr: the event spec)
  unsigned slot = 0;
  u32 sector = 0, addr = 0;
};

struct KernelState {
  explicit KernelState(Machine& machine);

  Machine& m;

  // ---- function tables -------------------------------------------------------------------------------------------------------------
  struct Entry {
    const char* name = nullptr;
    HleFn fn = nullptr;
    bool reported = false;
  };
  Entry tab[3][0x100];  // 0 = A0, 1 = B0, 2 = C0
  void def(unsigned table, unsigned number, const char* name, HleFn fn);
  void def2(unsigned table_a, unsigned num_a, unsigned table_b, unsigned num_b, const char* name, HleFn fn);
  void call_bios(Cpu& c, u32 table, u32 function);
  void unimplemented(unsigned table, unsigned number, const char* why);

  // ---- boot and memory helpers -----------------------------------------------------------------------------------------------------
  void boot(Cpu& c, u32 sp, u32 gp);
  void install_tables();
  void build_rom();
  void set_chain(unsigned prio, u32 first);
  void init_devices(Cpu& c);
  char rom_region = 'A';
  u64 wait_limit = 20ull * kCpuHz;

  // ---- time ------------------------------------------------------------------------------------------------------------------------
  void spin(Cpu& c);              // lets one device quantum pass (service()), for the waiting functions
  bool pumping = false;
  void pump(Cpu& c);              // completes due memory card operations

  // ---- events ----------------------------------------------------------------------------------------------------------------------
  u32 ev_open(Cpu& c, u32 cls, u32 spec, u32 mode, u32 func);
  void ev_deliver(Cpu& c, u32 cls, u32 spec);
  void ev_undeliver(Cpu& c, u32 cls, u32 spec);
  u32 ev_slot(Cpu& c, u32 handle);  // address of the EvCB, or 0
  u32 ev_wait(Cpu& c, u32 handle);

  // ---- exceptions ------------------------------------------------------------------------------------------------------------------
  u32 hook = 0;
  int exception_depth = 0;
  u32 rcnt_clear[4] = {};
  bool irq_autoack[11] = {};
  bool pad_ack = true;
  void enq_chain(Cpu& c, u32 prio, u32 elem);
  bool deq_chain(Cpu& c, u32 prio, u32 elem);
  void interrupt(Cpu& c);
  void run_chains(Cpu& c);
  void run_hook(Cpu& c);
  void internal(Cpu& c, unsigned id);
  void syscall(Cpu& c);
  void fatal_exception(Cpu& c, const char* what, u32 pc, u32 code);

  // ---- heap ------------------------------------------------------------------------------------------------------------------------
  struct Heap { u32 base = 0, size = 0; };  // base is a virtual address (its segment is kept), size in bytes
  Heap heap, kheap;
  void heap_init(Cpu& c, Heap& h, u32 base, u32 size);
  u32 heap_alloc(Cpu& c, Heap& h, u32 bytes);
  void heap_free(Cpu& c, Heap& h, u32 ptr);
  u32 heap_block_size(Cpu& c, u32 ptr);

  // ---- C library state --------------------------------------------------------------------------------------------------------------
  u32 rand_seed = 1;
  u32 strtok_next = 0;
  void put_text(const std::string& s);
  std::string format_printf(Cpu& c, u32 fmt, unsigned first_arg_reg);

  // ---- pad -------------------------------------------------------------------------------------------------------------------------
  u32 pad_buf[2] = {};
  u32 pad_len[2] = {};
  bool pad_enable = false, pad_started = false;
  u32 pad_button_dest = 0;  // PAD_init2's destination for PAD_dr's value
  u32 pad_dr(Cpu& c);
  void pad_poll(Cpu& c);
  bool pad_read_port(Cpu& c, unsigned port, u8* out, unsigned& count);

  // ---- memory card -----------------------------------------------------------------------------------------------------------------
  u32 errno_ = 0;
  u32 search_fcb = 0;
  std::string search_pattern;
  u32 card_find_mode = 0;
  bool card_auto_format = false;
  bool card_started = false;
  bool card_new[2] = {true, true};     // the card's "changed" flag as the BIOS sees it: set after power-up, cleared by a write
  bool card_ignore_new = false;        // _new_card(): the next read/write ignores the flag
  u32 card_status[2] = {1, 1};
  u32 card_last_slot = 0;
  std::vector<CardOp> card_ops;
  void card_issue(Cpu& c, unsigned kind, u32 port, u32 sector, u32 addr, u32& result);
  void card_complete(Cpu& c, const CardOp& op);
  u8* card_image(unsigned slot);
  void card_dirty(unsigned slot);
  u32 card_fs_open(Cpu& c, u32 fcb, u32 path, u32 mode);
  void register_card();
  void register_libc();
};

// Defined in kernel.cpp; declared here, not at block scope (MSVC declares a block-scope extern in the global namespace).
void register_core(KernelState& k);

// Memory helpers on virtual addresses (cpu.hpp's rd/wr for 8/16/32 bits, plus strings and blocks).
std::string read_cstr(Cpu& c, u32 addr, std::size_t max = 4096);
void write_bytes(Cpu& c, u32 addr, const u8* data, std::size_t len);
void read_bytes(Cpu& c, u32 addr, u8* data, std::size_t len);
void fill_bytes(Cpu& c, u32 addr, u8 value, std::size_t len);
void copy_bytes(Cpu& c, u32 dst, u32 src, std::size_t len);  // memcpy semantics for non-overlapping ranges, memmove-safe

inline u32 kseg0(u32 phys) { return kmem::kKseg0 | phys; }
inline u32 stub_address(unsigned table, unsigned number) {
  return kmem::kKseg0 | ((table == 0 ? kmem::kStubA : table == 1 ? kmem::kStubB : kmem::kStubC) + 16 * number);
}
inline u32 internal_address(unsigned id) { return kmem::kKseg0 | (kmem::kStubInternal + 16 * id); }

}  // namespace ps1rt
