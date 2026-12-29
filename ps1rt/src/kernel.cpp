// SPDX-License-Identifier: GPL-3.0-or-later
// The BIOS high-level emulation: the boot state the shell leaves behind, the A0/B0/C0 function tables, events, the exception handler with its
// priority chains, critical sections, root counters, pad polling and the GPU helper calls. The C library and heap live in kernel_libc.cpp,
// the memory card file system in kernel_card.cpp.
//
// Execution model. Generated code runs on the host stack, so the kernel cannot "return from an exception" by restoring a program counter:
// interrupt() saves the whole CPU state, runs the interrupt chains and the game's exit hook as ordinary calls, and ReturnFromException
// (which the real BIOS never returns from) is a C++ exception that unwinds to interrupt(), which then restores the state. The kernel's own
// handlers are C++ routines at stub addresses in kernel RAM, so chain elements and exit structures can name them like game code.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>

#include "kernel_impl.hpp"

namespace ps1rt {

void register_core(KernelState&);

struct Kernel::Impl : KernelState {
  using KernelState::KernelState;
};

constexpr u32 kPadHidden = 0x5c00;  // the buffers PAD_init2 keeps "somewhere in the BIOS variables"

namespace {

// ---- stubs ---------------------------------------------------------------------------------------------------------------------------
template <unsigned T, unsigned N> void bios_stub(Cpu& c) { c.m.kernel.bios_call(c, T, N); }
template <unsigned Id> void internal_stub(Cpu& c) { c.m.kernel.hle_internal(c, Id); }

template <unsigned T, std::size_t... I>
void add_stubs(std::vector<FuncEntry>& v, std::index_sequence<I...>) {
  const unsigned table = T == 0xa0 ? 0 : T == 0xb0 ? 1 : 2;
  (v.push_back(FuncEntry{stub_address(table, static_cast<unsigned>(I)), &bios_stub<T, static_cast<unsigned>(I)>}), ...);
}
template <std::size_t... I>
void add_internal(std::vector<FuncEntry>& v, std::index_sequence<I...>) {
  (v.push_back(FuncEntry{internal_address(static_cast<unsigned>(I)), &internal_stub<static_cast<unsigned>(I)>}), ...);
}

constexpr unsigned kCountA = 0xb5, kCountB = 0x5e, kCountC = 0x1e;

void register_stubs() {
  static std::vector<FuncEntry> entries;
  if (!entries.empty()) return;  // the function table is process-wide and idempotent
  add_stubs<0xa0>(entries, std::make_index_sequence<kCountA>());
  add_stubs<0xb0>(entries, std::make_index_sequence<kCountB>());
  add_stubs<0xc0>(entries, std::make_index_sequence<kCountC>());
  add_internal(entries, std::make_index_sequence<kIntCount>());
  register_functions(entries.data(), entries.size());
}


u32 irq_event_class(unsigned bit) {
  static const u32 cls[11] = {0xf0000001, 0xf0000002, 0xf0000003, 0xf0000004, 0xf0000005, 0xf0000006,
                              0xf0000006, 0xf0000008, 0xf000000b, 0xf0000009, 0xf000000a};
  return cls[bit];
}

}  // namespace

KernelState::KernelState(Machine& machine) : m(machine) {
  register_stubs();
  register_libc();
  register_card();
  register_core(*this);
}

void KernelState::def(unsigned table, unsigned number, const char* name, HleFn fn) {
  tab[table][number].name = name;
  tab[table][number].fn = fn;
}
void KernelState::def2(unsigned ta, unsigned na, unsigned tb, unsigned nb, const char* name, HleFn fn) {
  def(ta, na, name, fn);
  def(tb, nb, name, fn);
}

void KernelState::unimplemented(unsigned table, unsigned number, const char* why) {
  Entry& e = tab[table][number];
  if (e.reported) return;
  e.reported = true;
  static const char kTab[3] = {'A', 'B', 'C'};
  std::fprintf(stderr, "ps1rt: BIOS function %c0(0x%02x) is not implemented (%s); returning 0\n", kTab[table], number, why);
}

void KernelState::call_bios(Cpu& c, u32 table, u32 function) {
  unsigned t = table == 0xa0 ? 0 : table == 0xb0 ? 1 : 2;
  if (t == 2 && function >= 0x80) {  // C(80h..) mirrors B(00h..)
    t = 1;
    function -= 0x80;
  }
  pump(c);
  static const bool trace = std::getenv("PS1RT_TRACE_BIOS") != nullptr;  // debugging aid: every BIOS call with its arguments
  if (trace) std::fprintf(stderr, "[bios] %c0(0x%02x) a0=%08x a1=%08x a2=%08x a3=%08x ra=%08x\n", "ABC"[t], function, c.r[4], c.r[5], c.r[6], c.r[7], c.r[31]);
  if (function >= 0x100 || !tab[t][function].fn) {
    if (function < 0x100) unimplemented(t, function, "no such function");
    else std::fprintf(stderr, "ps1rt: BIOS call with function number 0x%x out of range; returning 0\n", function);
    c.r[2] = 0;
    return;
  }
  tab[t][function].fn(*this, c);
}

// ---- time ----------------------------------------------------------------------------------------------------------------------------
void KernelState::spin(Cpu& c) {
  c.cycles += 2048;  // one device quantum (Machine::run_events ticks every ~2048 cycles)
  service(c);
}

// ---- events --------------------------------------------------------------------------------------------------------------------------
u32 KernelState::ev_slot(Cpu& c, u32 handle) {
  if ((handle >> 16) != 0xf100) return 0;
  const u32 n = rd32(c, kmem::kTables + 0x24) / 0x1c, idx = handle & 0xffff;
  if (idx >= n) return 0;
  return rd32(c, kmem::kTables + 0x20) + idx * 0x1c;
}

u32 KernelState::ev_open(Cpu& c, u32 cls, u32 spec, u32 mode, u32 func) {
  const u32 n = rd32(c, kmem::kTables + 0x24) / 0x1c, base = rd32(c, kmem::kTables + 0x20);
  for (u32 i = 0; i < n; ++i) {
    const u32 e = base + i * 0x1c;
    if (rd32(c, e + 4) != kev::kFree) continue;
    wr32(c, e, cls);
    wr32(c, e + 4, kev::kDisabled);
    wr32(c, e + 8, spec);
    wr32(c, e + 0xc, mode);
    wr32(c, e + 0x10, func);
    return 0xf1000000u | i;
  }
  return 0xffffffffu;
}

void KernelState::ev_deliver(Cpu& c, u32 cls, u32 spec) {
  const u32 n = rd32(c, kmem::kTables + 0x24) / 0x1c, base = rd32(c, kmem::kTables + 0x20);
  for (u32 i = 0; i < n; ++i) {
    const u32 e = base + i * 0x1c;
    if (rd32(c, e + 4) != kev::kBusy || rd32(c, e) != cls || rd32(c, e + 8) != spec) continue;
    if (rd32(c, e + 0xc) == kev::kModeCallback) {
      if (const u32 fn = rd32(c, e + 0x10)) {
        c.r[4] = cls;  // the callback gets no documented arguments; class/spec are harmless context
        c.r[5] = spec;
        call(c, fn);
      }
    } else {
      wr32(c, e + 4, kev::kReady);
    }
  }
}

void KernelState::ev_undeliver(Cpu& c, u32 cls, u32 spec) {
  const u32 n = rd32(c, kmem::kTables + 0x24) / 0x1c, base = rd32(c, kmem::kTables + 0x20);
  for (u32 i = 0; i < n; ++i) {
    const u32 e = base + i * 0x1c;
    if (rd32(c, e + 4) == kev::kReady && rd32(c, e + 0xc) == kev::kModeReady && rd32(c, e) == cls && rd32(c, e + 8) == spec)
      wr32(c, e + 4, kev::kBusy);
  }
}

u32 KernelState::ev_wait(Cpu& c, u32 handle) {
  const u32 e = ev_slot(c, handle);
  if (!e) return 0;
  u32 st = rd32(c, e + 4);
  if (st == kev::kFree || st == kev::kDisabled) return 0;  // WaitEvent on a disabled event returns 0
  const u64 start = c.cycles;
  while ((st = rd32(c, e + 4)) != kev::kReady) {
    if (st == kev::kFree || st == kev::kDisabled) return 0;  // closed or disabled while waiting
    if (c.cycles - start > wait_limit) {
      std::fprintf(stderr, "ps1rt: WaitEvent(0x%08x) (class 0x%08x, spec 0x%x) never fired; the console would hang here\n", handle,
                   rd32(c, e), rd32(c, e + 8));
      c.m.sio.flush();
      std::abort();
    }
    spin(c);
    pump(c);
  }
  wr32(c, e + 4, kev::kBusy);
  return 1;
}

// ---- interrupt chains ----------------------------------------------------------------------------------------------------------------
void KernelState::enq_chain(Cpu& c, u32 prio, u32 elem) {
  const u32 head = rd32(c, kmem::kTables) + (prio & 3) * 8;
  wr32(c, elem, rd32(c, head));
  wr32(c, head, elem);
}

bool KernelState::deq_chain(Cpu& c, u32 prio, u32 elem) {
  // The retail SysDeqIntRP only reliably removes the first element; removing the element wherever it is is what it is meant to do.
  u32 link = rd32(c, kmem::kTables) + (prio & 3) * 8;
  for (int guard = 0; guard < 256 && rd32(c, link) != 0; ++guard) {
    const u32 cur = rd32(c, link);
    if (cur == elem) {
      wr32(c, link, rd32(c, cur));
      return true;
    }
    link = cur;
  }
  return false;
}

void KernelState::run_chains(Cpu& c) {
  for (u32 prio = 0; prio < 4; ++prio) {
    u32 elem = rd32(c, rd32(c, kmem::kTables) + prio * 8);
    for (int guard = 0; elem != 0 && guard < 1024; ++guard) {
      const u32 next = rd32(c, elem), second = rd32(c, elem + 4), first = rd32(c, elem + 8);
      static const bool trace = std::getenv("PS1RT_TRACE_BIOS") != nullptr;
      if (trace) std::fprintf(stderr, "[irq] chain %u: verifier=%08x handler=%08x\n", prio, first, second);
      if (first) {
        c.r[4] = elem;
        c.r[2] = 0;
        call(c, first);
        const u32 verdict = c.r[2];
        if (verdict != 0 && second) {
          c.r[4] = verdict;
          call(c, second);
        }
      }
      elem = next;
    }
  }
}

void KernelState::run_hook(Cpu& c) {
  if (!hook) return;
  const u32 pc = rd32(c, hook);
  if (pc == 0 || pc == stub_address(1, 0x17)) return;  // the default exit: ReturnFromException
  c.r[2] = 1;  // the hook is entered as a longjmp that "returns" 1 from setjmp
  c.r[29] = rd32(c, hook + 4);
  c.r[30] = rd32(c, hook + 8);
  for (unsigned i = 0; i < 8; ++i) c.r[16 + i] = rd32(c, hook + 0xc + 4 * i);
  c.r[28] = rd32(c, hook + 0x2c);
  c.r[31] = stub_address(1, 0x17);
  call(c, pc);
}

void KernelState::interrupt(Cpu& c) {
  struct Saved {
    u32 r[32], hi, lo, sr, epc, cause;
  } s;
  std::memcpy(s.r, c.r, sizeof s.r);
  s.hi = c.hi;
  s.lo = c.lo;
  s.sr = c.sr();
  s.epc = c.epc();
  s.cause = c.cause();

  ++exception_depth;
  // Exception entry pushes the IE/KU stack: handlers run with interrupts off in kernel mode.
  c.sr() = (s.sr & ~0x3fu) | ((s.sr << 2) & 0x3cu);
  c.cause() = (s.cause & ~0x7cu) | 0x400u;  // ExcCode 0 = interrupt, IP2 pending
  try {
    pump(c);
    run_chains(c);
    run_hook(c);
  } catch (const ReturnFromExceptionSignal&) {
  }
  --exception_depth;

  std::memcpy(c.r, s.r, sizeof s.r);
  c.r[0] = 0;
  c.hi = s.hi;
  c.lo = s.lo;
  c.sr() = s.sr;
  c.epc() = s.epc;
  c.cause() = s.cause;
}

void KernelState::internal(Cpu& c, unsigned id) {
  Machine& mm = c.m;
  auto pending = [&](u32 bit) { return (mm.i_stat & mm.i_mask & bit) != 0; };
  auto timer = [&](unsigned t) {
    ev_deliver(c, 0xf2000000u + t, 2);
    if (rcnt_clear[t]) {  // ChangeClearRCnt(t, 1): acknowledge and leave the exception
      mm.i_stat &= ~(1u << (4 + t));
      throw ReturnFromExceptionSignal{};
    }
  };
  switch (id) {
    case kIntShellReturn:
      std::fprintf(stderr, "ps1rt: the program returned to the BIOS shell (v0 = 0x%08x)\n", c.r[2]);
      mm.sio.flush();
      std::exit(0);
    case kIntVblankVerify: c.r[2] = pending(1); break;
    case kIntVblank:
      ev_deliver(c, 0xf2000003u, 2);
      if (rcnt_clear[3]) {
        mm.i_stat &= ~1u;
        throw ReturnFromExceptionSignal{};
      }
      break;
    case kIntTimer0Verify: c.r[2] = pending(1u << 4); break;
    case kIntTimer0: timer(0); break;
    case kIntTimer1Verify: c.r[2] = pending(1u << 5); break;
    case kIntTimer1: timer(1); break;
    case kIntTimer2Verify: c.r[2] = pending(1u << 6); break;
    case kIntTimer2: timer(2); break;
    case kIntPadCardVerify: c.r[2] = pad_started && pending(1); break;
    case kIntPadCard:
      pad_poll(c);
      if (pad_ack) {  // ChangeClearPAD(1): acknowledge the vertical blank and leave the exception
        mm.i_stat &= ~1u;
        throw ReturnFromExceptionSignal{};
      }
      break;
    case kIntDefaultVerify: c.r[2] = (mm.i_stat & mm.i_mask) != 0; break;
    case kIntDefault: {
      // DefaultInterruptHandler: signals every pending source as a "general interrupt" event (very unstable on the real kernel too); it
      // acknowledges only the sources SetIrqAutoAck enabled.
      const u32 live = mm.i_stat & mm.i_mask;
      for (unsigned bit = 0; bit < 11; ++bit) {
        if (!(live & (1u << bit))) continue;
        ev_deliver(c, irq_event_class(bit), 0x1000);
        if (irq_autoack[bit]) mm.i_stat &= ~(1u << bit);
      }
      break;
    }
    default: break;
  }
}

void KernelState::fatal_exception(Cpu& c, const char* what, u32 pc, u32 code) {
  std::fprintf(stderr, "ps1rt: unresolved exception: %s (code 0x%x) at 0x%08x\n", what, code, pc);
  static const char* const kNames[32] = {"zero", "at", "v0", "v1", "a0", "a1", "a2", "a3", "t0", "t1", "t2", "t3", "t4", "t5", "t6", "t7",
                                         "s0",   "s1", "s2", "s3", "s4", "s5", "s6", "s7", "t8", "t9", "k0", "k1", "gp", "sp", "fp", "ra"};
  for (int i = 0; i < 32; i += 4)
    std::fprintf(stderr, "  %-4s %08x  %-4s %08x  %-4s %08x  %-4s %08x\n", kNames[i], c.r[i], kNames[i + 1], c.r[i + 1], kNames[i + 2], c.r[i + 2], kNames[i + 3], c.r[i + 3]);
  if (const char* dump = std::getenv("PS1RT_CRASH_DUMP")) {  // debugging aid: main RAM at the moment of the fault
    if (std::FILE* f = std::fopen(dump, "wb")) {
      std::fwrite(c.m.ram.data(), 1, c.m.ram.size(), f);
      std::fclose(f);
    }
  }
  ev_deliver(c, 0xf0000010u, 0x1000);  // what the BIOS does before locking up in SystemErrorUnresolvedException
  std::fflush(stderr);
  c.m.sio.flush();
  std::abort();
}

void KernelState::syscall(Cpu& c) {
  static const bool trace = std::getenv("PS1RT_TRACE_BIOS") != nullptr;
  if (trace) std::fprintf(stderr, "[syscall] %u sr=%08x ra=%08x\n", c.r[4], c.sr(), c.r[31]);
  switch (c.r[4]) {
    case 0: break;  // NoFunction
    case 1: {       // EnterCriticalSection: interrupts off, returns whether they were on
      const bool were_on = (c.sr() & 1) && (c.sr() & 0x400);
      c.sr() &= ~0x401u;
      c.r[2] = were_on;
      break;
    }
    case 2: c.sr() |= 0x401u; break;  // ExitCriticalSection
    case 3:
      std::fprintf(stderr, "ps1rt: syscall 3 (ChangeThreadSubFunction) needs a thread switch, which generated code cannot do on the host stack\n");
      c.m.sio.flush();
      std::abort();
    default: ev_deliver(c, 0xf0000010u, 0x4000); break;  // bad syscall number
  }
}

void KernelState::pump(Cpu& c) {
  if (pumping || card_ops.empty()) return;
  pumping = true;
  // A completion may run a game callback (events of mode 0x1000), which clobbers the argument and result registers of the BIOS call this
  // happens in front of: keep v0..t1 (the arguments and the function number) intact.
  u32 saved[8];
  bool have_saved = false;
  for (std::size_t i = 0; i < card_ops.size();) {
    if (c.cycles >= card_ops[i].due) {
      if (!have_saved) {
        std::memcpy(saved, c.r + 2, sizeof saved);
        have_saved = true;
      }
      const CardOp op = card_ops[i];
      card_ops.erase(card_ops.begin() + static_cast<std::ptrdiff_t>(i));
      card_complete(c, op);
    } else {
      ++i;
    }
  }
  if (have_saved) std::memcpy(c.r + 2, saved, sizeof saved);
  pumping = false;
}

// ---- pad -----------------------------------------------------------------------------------------------------------------------------
// The BIOS reads the pads on the vertical blank by driving SIO0 the way a game would: select, send 01 42 00 ..., collect the answer.
bool KernelState::pad_read_port(Cpu& c, unsigned port, u8* out, unsigned& count) {
  constexpr u32 kBase = 0x1f801040;
  auto exchange = [&](u8 tx, u8& rx) {
    wr8(c, kBase, tx);
    for (int i = 0; i < 4096 && !(rd32(c, kBase + 4) & 2); ++i) c.cycles += 16;  // JOY_STAT bit 1: a byte arrived
    rx = static_cast<u8>(rd32(c, kBase));
  };
  wr16(c, kBase + 0xa, 0x40);  // reset
  wr16(c, kBase + 8, 0xd);
  wr16(c, kBase + 0xe, 0x88);
  const u16 ctrl = static_cast<u16>(0x0003 | (port ? 0x2000 : 0));  // TXEN + /DTR, no interrupt enables: the poll runs in the handler
  wr16(c, kBase + 0xa, ctrl);
  u8 rx = 0, id = 0, ack = 0;
  exchange(0x01, rx);
  exchange(0x42, id);
  exchange(0x00, ack);
  count = 0;
  bool ok = id != 0xff && ack == 0x5a;
  if (ok) {
    unsigned n = (id & 0xf) * 2;
    if (n == 0) n = 32;
    for (unsigned i = 0; i < n; ++i) {
      u8 b = 0;
      exchange(0x00, b);
      if (i < 0x20) out[count++] = b;
    }
  }
  wr16(c, kBase + 0xa, 0);  // /DTR high: ends the transaction
  out[0x20] = id;
  return ok;
}

// The pads are read on every vertical blank once StartPAD2 has queued the handler. (pad_enable, the flag InitPAD2 sets and InitCARD2 sets or
// clears, only says whether the card driver also wants pad service; PsyQ games call InitCARD(0) and still expect their pads to work.)
void KernelState::pad_poll(Cpu& c) {
  for (unsigned port = 0; port < 2; ++port) {
    if (!pad_buf[port]) continue;
    u8 data[0x21] = {};
    unsigned count = 0;
    const bool ok = pad_read_port(c, port, data, count);
    u8 frame[0x22] = {};
    frame[0] = ok ? 0x00 : 0xff;
    if (ok) {
      frame[1] = data[0x20];
      for (unsigned i = 0; i < count && 2 + i < sizeof frame; ++i) frame[2 + i] = data[i];
    }
    write_bytes(c, pad_buf[port], frame, sizeof frame);
  }
  if (pad_button_dest) wr32(c, pad_button_dest, pad_dr(c));  // PAD_init2: the hidden buffers' value is stored for the game
}

// PAD_dr: the pad words of the two hidden buffers (first button byte in the upper half of each halfword); only the digital pad (41h) and
// the nonstandard device 23h are understood, everything else reads as "no buttons".
u32 KernelState::pad_dr(Cpu& c) {
  u32 result = 0;
  for (unsigned port = 0; port < 2; ++port) {
    u32 half = 0xffff;
    const u32 buf = kseg0(kPadHidden + 0x22 * port);
    const u8 status = rd8(c, buf), id = rd8(c, buf + 1);
    const u32 word = (static_cast<u32>(rd8(c, buf + 2)) << 8) | rd8(c, buf + 3);
    if (status == 0 && id == 0x41) half = word;
    else if (status == 0 && id == 0x23) half = word | 0x07c7;
    result |= half << (16 * port);
  }
  return result;
}

// ---- boot ----------------------------------------------------------------------------------------------------------------------------
namespace {
void put32(Machine& m, u32 phys, u32 v) { std::memcpy(m.ram.data() + (phys & 0x1fffff), &v, 4); }
u32 get32(Machine& m, u32 phys) {
  u32 v;
  std::memcpy(&v, m.ram.data() + (phys & 0x1fffff), 4);
  return v;
}
void put_string(Machine& m, u32 phys, const char* s) { std::memcpy(m.ram.data() + phys, s, std::strlen(s) + 1); }
}  // namespace

void KernelState::build_rom() {
  std::fill(m.rom.begin(), m.rom.end(), 0);
  auto put = [&](std::size_t at, u32 v) { std::memcpy(m.rom.data() + at, &v, 4); };
  put(0x100, 0x19951204);  // kernel BCD date
  put(0x104, 0);           // console type
  const char* maker = "CEX-3000/1001/1002 by K.S.";
  std::memcpy(m.rom.data() + 0x108, maker, std::strlen(maker) + 1);
  std::string version = "System ROM Version 4.5 05/25/00 ";
  version += rom_region;
  std::memcpy(m.rom.data() + 0x7ff32, version.c_str(), version.size() + 1);
}

void KernelState::install_tables() {
  // Exception vector (the retail kernel's four opcodes jump to the exception handler at 0xc80) and the "garbage area" copy of it that some
  // games read through null pointers.
  const u32 vec[4] = {0x3c1a0000, 0x275a0c80, 0x03400008, 0};
  for (unsigned i = 0; i < 4; ++i) {
    put32(m, 0x80 + 4 * i, vec[i]);
    put32(m, 4 * i, vec[i]);
  }
  put32(m, 0, 3);  // smashed by the BIOS's own delay loops
  put32(m, 0x60, 2);
  put32(m, 0x68, 0xff);
  // The A0/B0/C0 entry vectors: index the jump table with t1 and jump through it.
  const u32 tables[3] = {kmem::kATable, kmem::kBTable, kmem::kCTable};
  for (unsigned t = 0; t < 3; ++t) {
    const u32 vector = 0xa0 + 0x10 * t;
    put32(m, vector, 0x00095080);                          // sll t2,t1,2
    put32(m, vector + 4, 0x8d4a0000 | tables[t]);          // lw t2,table(t2)
    put32(m, vector + 8, 0x01400008);                      // jr t2
    put32(m, vector + 12, 0);
  }
  const unsigned counts[3] = {kCountA, kCountB, kCountC};
  const u32 bases[3] = {0xa0, 0xb0, 0xc0};
  for (unsigned t = 0; t < 3; ++t) {
    for (unsigned n = 0; n < counts[t]; ++n) {
      const u32 stub = stub_address(t, n) & 0x1fffff;
      put32(m, tables[t] + 4 * n, stub_address(t, n));
      put32(m, stub, 0x240a0000 | bases[t]);   // addiu t2,zero,A0|B0|C0
      put32(m, stub + 4, 0x01400008);          // jr t2
      put32(m, stub + 8, 0x24090000 | n);      // addiu t1,zero,n
      put32(m, stub + 12, 0);
    }
  }
  for (unsigned id = 0; id < kIntCount; ++id) {
    const u32 at = (internal_address(id)) & 0x1fffff;
    put32(m, at, 0x03e00008);  // jr ra (the routine itself is C++)
    put32(m, at + 4, 0);
  }
}

void KernelState::set_chain(unsigned prio, u32 first) {
  const u32 head = get32(m, kmem::kTables) + prio * 8;
  put32(m, head & 0x1fffff, first);
}

void KernelState::init_devices(Cpu& c) {
  // Device control blocks: "tty", "cdrom", "bu" with the function addresses of the A(5Bh..6Eh) device functions.
  put_string(m, kmem::kNames, "tty");
  put_string(m, kmem::kNames + 0x10, "cdrom");
  put_string(m, kmem::kNames + 0x20, "bu");
  put_string(m, kmem::kNames + 0x30, "CONSOLE");
  put_string(m, kmem::kNames + 0x40, "CD-ROM");
  put_string(m, kmem::kNames + 0x50, "MEMORY CARD");
  auto dcb = [&](unsigned i, u32 name, u32 flags, u32 sector, u32 longname) {
    const u32 d = kmem::kDcb + 0x50 * i;
    put32(m, d, kseg0(name));
    put32(m, d + 4, flags);
    put32(m, d + 8, sector);
    put32(m, d + 0xc, kseg0(longname));
    return d;
  };
  auto fn = [&](u32 d, u32 off, unsigned a0_number) { put32(m, d + off, stub_address(0, a0_number)); };
  u32 d = dcb(0, kmem::kNames, 1, 1, kmem::kNames + 0x30);  // tty (the dummy console: output goes to stderr)
  fn(d, 0x10, 0x5b);
  fn(d, 0x14, 0x5c);
  fn(d, 0x18, 0x5d);
  fn(d, 0x20, 0x5e);
  d = dcb(1, kmem::kNames + 0x10, 0x14, 0x800, kmem::kNames + 0x40);  // cdrom
  fn(d, 0x14, 0x5f);
  fn(d, 0x24, 0x60);
  fn(d, 0x1c, 0x61);
  fn(d, 0x34, 0x62);
  fn(d, 0x38, 0x63);
  fn(d, 0x40, 0x64);
  d = dcb(2, kmem::kNames + 0x20, 0x14, 0x80, kmem::kNames + 0x50);  // bu
  fn(d, 0x14, 0x65);
  fn(d, 0x24, 0x66);
  fn(d, 0x28, 0x67);
  fn(d, 0x1c, 0x68);
  fn(d, 0x34, 0x69);
  fn(d, 0x38, 0x6a);
  fn(d, 0x2c, 0x6b);
  fn(d, 0x30, 0x6c);
  fn(d, 0x3c, 0x6d);
  fn(d, 0x44, 0x6e);
  for (unsigned i = 0; i < 16; ++i) put32(m, kmem::kFcb + 0x2c * i + 0x28, i);
  // File handles 0 and 1 are the console (std_in, std_out).
  for (unsigned i = 0; i < 2; ++i) {
    const u32 f = kmem::kFcb + 0x2c * i;
    put32(m, f, i == 0 ? 1 : 2);
    put32(m, f + 0x14, 1);
    put32(m, f + 0x1c, kseg0(kmem::kDcb));
  }
  (void)c;
}

void KernelState::boot(Cpu& c, u32 sp, u32 gp) {
  std::memset(m.ram.data(), 0, 0x10000);
  heap = Heap{};
  kheap = Heap{};
  hook = 0;
  exception_depth = 0;
  std::memset(rcnt_clear, 0, sizeof rcnt_clear);
  std::memset(irq_autoack, 0, sizeof irq_autoack);
  pad_ack = true;
  pad_buf[0] = pad_buf[1] = 0;
  pad_enable = pad_started = false;
  pad_button_dest = 0;
  rand_seed = 1;
  strtok_next = 0;
  errno_ = 0;
  search_fcb = 0;
  search_pattern.clear();
  card_find_mode = 0;
  card_auto_format = false;
  card_started = false;
  card_new[0] = card_new[1] = true;
  card_ignore_new = false;
  card_status[0] = card_status[1] = 1;
  card_ops.clear();

  build_rom();
  install_tables();

  // Control blocks live in "kernel memory" (A000E000h, 2000h bytes): ExCBs, PCB, TCBs, EvCBs.
  heap_init(c, kheap, kmem::kKseg1 | kmem::kKernelHeap, kmem::kKernelHeapSize);
  const u32 excb = heap_alloc(c, kheap, 4 * 8);
  const u32 pcb = heap_alloc(c, kheap, 4);
  const u32 tcb = heap_alloc(c, kheap, 4 * 0xc0);
  const u32 evcb = heap_alloc(c, kheap, 16 * 0x1c);
  fill_bytes(c, excb, 0, 4 * 8);
  fill_bytes(c, tcb, 0, 4 * 0xc0);
  fill_bytes(c, evcb, 0, 16 * 0x1c);
  put32(m, kmem::kTables + 0x00, excb);
  put32(m, kmem::kTables + 0x04, 4 * 8);
  put32(m, kmem::kTables + 0x08, pcb);
  put32(m, kmem::kTables + 0x0c, 4);
  put32(m, kmem::kTables + 0x10, tcb);
  put32(m, kmem::kTables + 0x14, 4 * 0xc0);
  put32(m, kmem::kTables + 0x20, evcb);
  put32(m, kmem::kTables + 0x24, 16 * 0x1c);
  put32(m, kmem::kTables + 0x40, kseg0(kmem::kFcb));
  put32(m, kmem::kTables + 0x44, 16 * 0x2c);
  put32(m, kmem::kTables + 0x50, kseg0(kmem::kDcb));
  put32(m, kmem::kTables + 0x54, 10 * 0x50);
  // Thread 0 is the boot executable.
  for (unsigned i = 0; i < 4; ++i) put32(m, (tcb + i * 0xc0) & 0x1fffff, i == 0 ? 0x4000 : 0x1000);
  put32(m, pcb & 0x1fffff, tcb);

  init_devices(c);

  // The exit structure ResetEntryInt returns: ReturnFromException with the kernel's exception stack.
  put32(m, kmem::kHookDefault, stub_address(1, 0x17));
  put32(m, kmem::kHookDefault + 4, kseg0(kmem::kExcStackTop - 4));

  // The kernel's own interrupt handlers (element layout: next, SECOND function, FIRST function, unused).
  auto element = [&](unsigned index, InternalId verify, InternalId handle) {
    const u32 e = kmem::kElems + 16 * index;
    put32(m, e + 4, internal_address(handle));
    put32(m, e + 8, internal_address(verify));
    return kseg0(e);
  };
  const u32 vblank = element(0, kIntVblankVerify, kIntVblank);
  const u32 t0 = element(1, kIntTimer0Verify, kIntTimer0);
  const u32 t1 = element(2, kIntTimer1Verify, kIntTimer1);
  const u32 t2 = element(3, kIntTimer2Verify, kIntTimer2);
  element(4, kIntPadCardVerify, kIntPadCard);  // enqueued by StartPAD2
  const u32 def = element(5, kIntDefaultVerify, kIntDefault);
  enq_chain(c, 1, t0);
  enq_chain(c, 1, t1);
  enq_chain(c, 1, t2);
  enq_chain(c, 1, vblank);
  enq_chain(c, 3, def);

  // CD-ROM events the BIOS keeps open for its own file functions: they use five of the sixteen event slots.
  for (u32 spec : {0x10u, 0x20u, 0x40u, 0x80u, 0x8000u}) {
    const u32 h = ev_open(c, 0xf0000003u, spec, kev::kModeReady, 0);
    if (const u32 e = ev_slot(c, h)) wr32(c, e + 4, kev::kBusy);
  }

  // Hardware the shell leaves configured: memory control, RAM size, DMA priorities, interrupt controller.
  struct Reg { u32 addr, value; };
  static const Reg regs[] = {{0x1f801000, 0x1f000000}, {0x1f801004, 0x1f802000}, {0x1f801008, 0x0013243f}, {0x1f80100c, 0x00003022},
                             {0x1f801010, 0x0013243f}, {0x1f801014, 0x200931e1}, {0x1f801018, 0x00020843}, {0x1f80101c, 0x00070777},
                             {0x1f801020, 0x00031125}, {0x1f801060, 0x00000b88}, {0x1f8010f0, 0x07654321}};
  for (const Reg& r : regs) wr32(c, r.addr, r.value);
  m.i_stat = 0;
  m.i_mask = 0;

  // CPU as the executable finds it: kernel mode, COP2 enabled, interrupts enabled with IM2 set, BEV off. Exec(header, 1, 0) arguments.
  c.sr() = 0x40000401;
  c.cause() = 0;
  c.r[4] = 1;
  c.r[5] = 0;
  c.r[28] = gp;
  c.r[29] = sp;
  c.r[30] = sp;
  c.r[31] = internal_address(kIntShellReturn);
  c.ovl_dirty = true;
}

// ---- the functions ---------------------------------------------------------------------------------------------------------------------
namespace {

void gp_write(Cpu& c, u32 reg, u32 v) { wr32(c, 0x1f801810 + reg, v); }

u32 evh(Cpu& c) { return c.r[4]; }

void def_events(KernelState& k) {
  k.def(1, 0x08, "OpenEvent", [](KernelState& k, Cpu& c) { c.r[2] = k.ev_open(c, c.r[4], c.r[5], c.r[6], c.r[7]); });
  k.def(1, 0x09, "CloseEvent", [](KernelState& k, Cpu& c) {
    if (const u32 e = k.ev_slot(c, evh(c))) wr32(c, e + 4, kev::kFree);
    c.r[2] = 1;
  });
  k.def(1, 0x0a, "WaitEvent", [](KernelState& k, Cpu& c) { c.r[2] = k.ev_wait(c, evh(c)); });
  k.def(1, 0x0b, "TestEvent", [](KernelState& k, Cpu& c) {
    c.r[2] = 0;
    if (const u32 e = k.ev_slot(c, evh(c))) {
      if (rd32(c, e + 4) == kev::kReady) {
        wr32(c, e + 4, kev::kBusy);
        c.r[2] = 1;
      }
    }
  });
  k.def(1, 0x0c, "EnableEvent", [](KernelState& k, Cpu& c) {
    if (const u32 e = k.ev_slot(c, evh(c)))
      if (rd32(c, e + 4) != kev::kFree) wr32(c, e + 4, kev::kBusy);
    c.r[2] = 1;
  });
  k.def(1, 0x0d, "DisableEvent", [](KernelState& k, Cpu& c) {
    if (const u32 e = k.ev_slot(c, evh(c)))
      if (rd32(c, e + 4) != kev::kFree) wr32(c, e + 4, kev::kDisabled);
    c.r[2] = 1;
  });
  k.def(1, 0x07, "DeliverEvent", [](KernelState& k, Cpu& c) { k.ev_deliver(c, c.r[4], c.r[5]); });
  k.def(1, 0x20, "UnDeliverEvent", [](KernelState& k, Cpu& c) { k.ev_undeliver(c, c.r[4], c.r[5]); });
  k.def(2, 0x04, "get_free_EvCB_slot", [](KernelState&, Cpu& c) {
    const u32 n = rd32(c, kmem::kTables + 0x24) / 0x1c, base = rd32(c, kmem::kTables + 0x20);
    c.r[2] = 0xffffffffu;
    for (u32 i = 0; i < n; ++i)
      if (rd32(c, base + i * 0x1c + 4) == kev::kFree) {
        c.r[2] = i;
        break;
      }
  });
}

void def_exceptions(KernelState& k) {
  k.def(2, 0x02, "SysEnqIntRP", [](KernelState& k, Cpu& c) {
    k.enq_chain(c, c.r[4], c.r[5]);
    c.r[2] = 0;
  });
  k.def(2, 0x03, "SysDeqIntRP", [](KernelState& k, Cpu& c) {
    k.deq_chain(c, c.r[4], c.r[5]);
    c.r[2] = 0;
  });
  k.def(2, 0x00, "EnqueueTimerAndVblankIrqs", [](KernelState& k, Cpu& c) {
    // Re-queues the vertical blank and root counter handlers at the given priority (they are queued once at boot).
    const u32 prio = c.r[4];
    for (unsigned i : {1u, 2u, 3u, 0u}) {
      const u32 e = kseg0(kmem::kElems + 16 * i);
      k.deq_chain(c, 1, e);
      k.enq_chain(c, prio, e);
    }
  });
  k.def(2, 0x01, "EnqueueSyscallHandler", [](KernelState&, Cpu&) {});  // syscalls are handled by Kernel::syscall, not by a chain element
  k.def(2, 0x0c, "InitDefInt", [](KernelState& k, Cpu& c) {
    const u32 e = kseg0(kmem::kElems + 16 * 5);
    k.deq_chain(c, 3, e);
    k.enq_chain(c, c.r[4], e);
  });
  k.def(2, 0x0a, "ChangeClearRCnt", [](KernelState& k, Cpu& c) {
    const u32 t = c.r[4] & 3;
    c.r[2] = k.rcnt_clear[t];
    k.rcnt_clear[t] = c.r[5];
  });
  k.def(2, 0x0d, "SetIrqAutoAck", [](KernelState& k, Cpu& c) {
    if (c.r[4] < 11) k.irq_autoack[c.r[4]] = c.r[5] != 0;
  });
  k.def(1, 0x5b, "ChangeClearPAD", [](KernelState& k, Cpu& c) {
    c.r[2] = k.pad_ack;
    k.pad_ack = c.r[4] != 0;
  });
  k.def(1, 0x17, "ReturnFromException", [](KernelState& k, Cpu& c) {
    if (k.exception_depth == 0) {
      std::fprintf(stderr, "ps1rt: ReturnFromException called outside an exception\n");
      c.m.sio.flush();
      std::abort();
    }
    throw ReturnFromExceptionSignal{};
  });
  k.def(1, 0x18, "ResetEntryInt", [](KernelState& k, Cpu& c) {
    k.hook = 0;
    c.r[2] = kseg0(kmem::kHookDefault);
  });
  k.def(1, 0x19, "HookEntryInt", [](KernelState& k, Cpu& c) { k.hook = c.r[4]; });
  k.def(2, 0x06, "ExceptionHandler", [](KernelState& k, Cpu& c) { k.interrupt(c); });
  k.def(2, 0x07, "InstallExceptionHandlers", [](KernelState&, Cpu&) {});  // the vectors are installed by boot()
  k.def(2, 0x08, "SysInitMemory", [](KernelState&, Cpu&) {});             // kernel memory is set up by boot()
  k.def(2, 0x12, "InstallDevices", [](KernelState&, Cpu&) {});            // the device control blocks are set up by boot()
  k.def(2, 0x13, "FlushStdInOutPut", [](KernelState&, Cpu&) {});
  k.def(2, 0x1b, "KernelRedirect", [](KernelState&, Cpu&) {});  // the console is always the stderr TTY
  k.def(2, 0x1c, "AdjustA0Table", [](KernelState&, Cpu&) {});   // the A table already holds the B file functions
  k.def(2, 0x05, "get_free_TCB_slot", [](KernelState&, Cpu& c) {
    const u32 n = rd32(c, kmem::kTables + 0x14) / 0xc0, base = rd32(c, kmem::kTables + 0x10);
    c.r[2] = 0xffffffffu;
    for (u32 i = 0; i < n; ++i)
      if (rd32(c, base + i * 0xc0) == 0x1000) {
        c.r[2] = i;
        break;
      }
  });
  k.def(2, 0x19, "_ioabort", [](KernelState& k, Cpu& c) {
    std::fprintf(stderr, "ps1rt: _ioabort(\"%s\", \"%s\")\n", read_cstr(c, c.r[4], 256).c_str(), read_cstr(c, c.r[5], 256).c_str());
    k.fatal_exception(c, "_ioabort", 0, 0);
  });
  k.def2(0, 0x40, 1, 0x1a, "SystemErrorUnresolvedException", [](KernelState& k, Cpu& c) { k.fatal_exception(c, "SystemErrorUnresolvedException", 0, 0); });
  k.def(0, 0xa1, "SystemError", [](KernelState& k, Cpu& c) {
    std::fprintf(stderr, "ps1rt: SystemError('%c', 0x%x)\n", static_cast<char>(c.r[4] & 0x7f), c.r[5]);
    k.fatal_exception(c, "SystemError", 0, c.r[5]);
  });
  auto exit_fn = [](KernelState&, Cpu& c) {
    std::fprintf(stderr, "ps1rt: the program called exit(%d)\n", static_cast<s32>(c.r[4]));
    c.m.sio.flush();
    std::exit(static_cast<int>(c.r[4]));
  };
  k.def2(0, 0x06, 1, 0x38, "exit", exit_fn);
  k.def(0, 0x3a, "_exit", exit_fn);
  // The kernel queues no CD-ROM interrupt handlers (the games drive the controller themselves), so there is nothing to start or remove.
  for (unsigned n : {0x54u, 0x71u, 0x56u, 0x72u, 0xa2u, 0xa3u}) k.def(0, n, "_96_init/_96_remove/EnqueueCdIntr/DequeueCdIntr", [](KernelState&, Cpu& c) { c.r[2] = 0; });
}

void def_misc(KernelState& k) {
  k.def(0, 0x44, "FlushCache", [](KernelState&, Cpu& c) { c.ovl_dirty = true; });  // code may have been loaded: re-identify the overlay
  k.def(0, 0x9d, "GetConf", [](KernelState&, Cpu& c) {
    wr32(c, c.r[4], rd32(c, kmem::kTables + 0x24) / 0x1c);
    wr32(c, c.r[5], rd32(c, kmem::kTables + 0x14) / 0xc0);
    wr32(c, c.r[6], 0x801fff00);
  });
  k.def(0, 0x9f, "SetMem", [](KernelState&, Cpu& c) {
    wr32(c, 0x60, c.r[4]);
    wr32(c, 0x1f801060, c.r[4] == 2 ? 0x888 : 0xb88);  // 2 or 8 MB in DRAM_CTRL bits 8-10
  });
  k.def(0, 0xb4, "GetSystemInfo", [](KernelState&, Cpu& c) {
    switch (c.r[4]) {
      case 0: c.r[2] = 0x19951204; break;
      case 1: c.r[2] = 3; break;
      case 2: c.r[2] = 0xbfc00108; break;
      case 5: c.r[2] = rd32(c, 0x60) << 10; break;
      case 7: c.r[2] = 0x400; break;
      case 9: c.r[2] = 0x200; break;
      case 12: case 13: case 14: c.r[2] = 1; break;
      default: c.r[2] = 0; break;
    }
  });
  k.def(1, 0x56, "GetC0Table", [](KernelState&, Cpu& c) { c.r[2] = kseg0(kmem::kCTable); });
  k.def(1, 0x57, "GetB0Table", [](KernelState&, Cpu& c) { c.r[2] = kseg0(kmem::kBTable); });
  // Kernel memory (the control block region).
  k.def(1, 0x00, "alloc_kernel_memory", [](KernelState& k, Cpu& c) { c.r[2] = k.heap_alloc(c, k.kheap, c.r[4]); });
  k.def(1, 0x01, "free_kernel_memory", [](KernelState& k, Cpu& c) { k.heap_free(c, k.kheap, c.r[4]); });
  // Root counters through the BIOS's own helpers.
  k.def(1, 0x02, "init_timer", [](KernelState&, Cpu& c) {
    const u32 t = c.r[4], flags = c.r[6];
    if (t > 2) {
      c.r[2] = 0;
      return;
    }
    const u32 reg = 0x1f801100 + t * 16;
    wr16(c, reg + 4, 0);
    wr16(c, reg + 8, static_cast<u16>(c.r[5]));
    u32 mode = (flags & 0x10) ? 0x49 : 0x48;
    if (!(flags & 1)) mode |= 0x100;
    if (flags & 0x1000) mode |= 0x10;
    wr16(c, reg + 4, static_cast<u16>(mode));
    c.r[2] = 1;
  });
  k.def(1, 0x03, "get_timer", [](KernelState&, Cpu& c) { c.r[2] = c.r[4] > 2 ? 0 : rd16(c, 0x1f801100 + c.r[4] * 16); });
  k.def(1, 0x04, "enable_timer_irq", [](KernelState&, Cpu& c) {
    const u32 t = c.r[4];
    c.m.i_mask |= t < 3 ? 1u << (4 + t) : 1u;
    c.r[2] = t < 3;
  });
  k.def(1, 0x05, "disable_timer_irq", [](KernelState&, Cpu& c) {
    const u32 t = c.r[4];
    c.m.i_mask &= ~(t < 3 ? 1u << (4 + t) : 1u);
    c.r[2] = 1;
  });
  k.def(1, 0x06, "restart_timer", [](KernelState&, Cpu& c) {
    if (c.r[4] > 2) {
      c.r[2] = 0;
      return;
    }
    wr16(c, 0x1f801100 + c.r[4] * 16, 0);
    c.r[2] = 1;
  });
  // GPU helpers.
  k.def(0, 0x48, "SendGP1Command", [](KernelState&, Cpu& c) { gp_write(c, 4, c.r[4]); });
  k.def(0, 0x4e, "gpu_sync", [](KernelState&, Cpu& c) { c.r[2] = 0; });  // the GPU model is always ready
  k.def(0, 0x49, "GPU_cw", [](KernelState&, Cpu& c) {
    gp_write(c, 0, c.r[4]);
    c.r[2] = 0;
  });
  k.def(0, 0x4a, "GPU_cwp", [](KernelState&, Cpu& c) {
    for (u32 i = 0; i < c.r[5]; ++i) gp_write(c, 0, rd32(c, c.r[4] + 4 * i));
    c.r[2] = 0;
  });
  k.def(0, 0x4b, "send_gpu_linked_list", [](KernelState&, Cpu& c) {
    gp_write(c, 4, 0x04000002);
    wr32(c, 0x1f8010f4, 0);
    wr32(c, 0x1f8010f0, rd32(c, 0x1f8010f0) | 0x800);
    wr32(c, 0x1f8010a0, c.r[4]);
    wr32(c, 0x1f8010a4, 0);
    wr32(c, 0x1f8010a8, 0x01000401);
  });
  k.def(0, 0x4c, "gpu_abort_dma", [](KernelState&, Cpu& c) {
    wr32(c, 0x1f8010a8, 0x401);
    gp_write(c, 4, 0x04000000);
    gp_write(c, 4, 0x02000000);
    gp_write(c, 4, 0x01000000);
    c.r[2] = 0x1f801814;
  });
  k.def(0, 0x4d, "GetGPUStatus", [](KernelState&, Cpu& c) { c.r[2] = rd32(c, 0x1f801814); });
  k.def(0, 0x46, "GPU_dw", [](KernelState&, Cpu& c) {
    const u32 x = c.r[4], y = c.r[5], w = c.r[6], h = c.r[7], src = rd32(c, c.r[29] + 0x10);
    gp_write(c, 0, 0xa0000000);
    gp_write(c, 0, (y << 16) | (x & 0xffff));
    gp_write(c, 0, (h << 16) | (w & 0xffff));
    const u32 words = w * h / 2;
    for (u32 i = 0; i < words; ++i) gp_write(c, 0, rd32(c, src + 4 * i));
    c.r[2] = 4 * words;
  });
  k.def(0, 0x47, "gpu_send_dma", [](KernelState&, Cpu& c) {
    const u32 x = c.r[4], y = c.r[5], w = c.r[6], h = c.r[7], src = rd32(c, c.r[29] + 0x10);
    gp_write(c, 0, 0xa0000000);
    gp_write(c, 0, (y << 16) | (x & 0xffff));
    gp_write(c, 0, (h << 16) | (w & 0xffff));
    gp_write(c, 4, 0x04000002);
    wr32(c, 0x1f8010f0, rd32(c, 0x1f8010f0) | 0x800);
    wr32(c, 0x1f8010a0, src);
    wr32(c, 0x1f8010a4, (w * h / 32) * 0x10000 + 0x10);
    wr32(c, 0x1f8010a8, 0x01000201);
    c.r[2] = 0x1f801810;
  });
}

void def_pad(KernelState& k) {
  k.def(1, 0x12, "InitPAD2", [](KernelState& k, Cpu& c) {
    k.pad_buf[0] = c.r[4];
    k.pad_len[0] = c.r[5];
    k.pad_buf[1] = c.r[6];
    k.pad_len[1] = c.r[7];
    for (unsigned i = 0; i < 2; ++i)
      if (k.pad_buf[i]) fill_bytes(c, k.pad_buf[i], 0, k.pad_len[i]);
    k.pad_enable = true;
    c.r[2] = 1;
  });
  k.def(1, 0x13, "StartPAD2", [](KernelState& k, Cpu& c) {
    const u32 e = kseg0(kmem::kElems + 16 * 4);
    k.deq_chain(c, 2, e);
    k.enq_chain(c, 2, e);
    k.pad_started = true;
    c.m.i_mask |= 0x81;  // vertical blank (the poll runs on it) and the controller IRQ
    c.r[2] = 1;
  });
  k.def(1, 0x14, "StopPAD2", [](KernelState& k, Cpu& c) {
    k.deq_chain(c, 2, kseg0(kmem::kElems + 16 * 4));
    k.pad_started = false;
    c.r[2] = 1;
  });
}

}  // namespace

void register_core(KernelState& k) {
  def_events(k);
  def_exceptions(k);
  def_misc(k);
  def_pad(k);
  // PAD_init2 / PAD_dr: the restrictive pair that reads the pads into hidden buffers.
  k.def(1, 0x15, "PAD_init2", [](KernelState& k, Cpu& c) {
    if (c.r[4] != 0x20000000 && c.r[4] != 0x20000001) {
      c.r[2] = 0;
      return;
    }
    k.pad_buf[0] = kseg0(kPadHidden);
    k.pad_buf[1] = kseg0(kPadHidden + 0x22);
    k.pad_len[0] = k.pad_len[1] = 0x22;
    fill_bytes(c, k.pad_buf[0], 0, 0x44);
    k.pad_enable = true;
    const u32 e = kseg0(kmem::kElems + 16 * 4);
    k.deq_chain(c, 2, e);
    k.enq_chain(c, 2, e);
    k.pad_started = true;
    k.pad_button_dest = c.r[5];
    c.m.i_mask |= 0x81;
    c.r[2] = 2;
  });
  k.def(1, 0x16, "PAD_dr", [](KernelState& k, Cpu& c) { c.r[2] = k.pad_dr(c); });
}

// ---- the public class ----------------------------------------------------------------------------------------------------------------
void Kernel::sync(Ar& ar) {
  KernelState& k = *impl_;
  ar.tag(0x4b524e31);
  ar(k.hook)(k.exception_depth)(k.rcnt_clear)(k.irq_autoack)(k.pad_ack)(k.heap)(k.kheap)(k.rand_seed)(k.strtok_next)(k.pad_buf)(k.pad_len)(k.pad_enable)(k.pad_started);
  ar(k.pad_button_dest)(k.errno_)(k.search_fcb)(k.search_pattern)(k.card_find_mode)(k.card_auto_format)(k.card_started)(k.card_new)(k.card_ignore_new)(k.card_status);
  ar(k.card_last_slot)(k.card_ops)(k.pumping);
}

Kernel::Kernel(Machine& machine) : impl_(new Impl(machine)) {}
Kernel::~Kernel() { delete impl_; }

void Kernel::boot(u32 stack_pointer, u32 global_pointer) { impl_->boot(impl_->m.cpu, stack_pointer, global_pointer); }
namespace {
// While a BIOS function, a syscall or an interrupt is being served, the host's call stack holds state the machine does not (the C++ locals of the HLE
// function): a save state cannot be taken then (Machine::state_safe).
struct HleScope {
  Machine& m;
  explicit HleScope(Machine& machine) : m(machine) { ++m.hle_depth; }
  ~HleScope() { --m.hle_depth; }
};
}  // namespace

void Kernel::bios_call(Cpu& c, u32 table, u32 function) {
  HleScope scope(c.m);
  impl_->call_bios(c, table, function);
}
void Kernel::syscall(Cpu& c, u32 pc) {
  (void)pc;
  HleScope scope(c.m);
  impl_->syscall(c);
}
void Kernel::brk(Cpu& c, u32 pc, u32 code) {
  const char* what = code == 0x1c00 ? "break: division by zero" : code == 0x1800 ? "break: division overflow" : "break";
  impl_->fatal_exception(c, what, pc, code);
}
void Kernel::interrupt(Cpu& c) {
  HleScope scope(c.m);
  impl_->interrupt(c);
}
void Kernel::hle_internal(Cpu& c, unsigned id) {
  HleScope scope(c.m);
  impl_->internal(c, id);
}
void Kernel::set_wait_limit(u64 cycles) { impl_->wait_limit = cycles; }
void Kernel::set_rom_region(char region) {
  impl_->rom_region = region;
  impl_->build_rom();
}

}  // namespace ps1rt
