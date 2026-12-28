// SPDX-License-Identifier: GPL-3.0-or-later
// Runs the program's own IOP modules (IRX files): an IRX loader (relocation, import patching), a high-level-emulated IOP kernel
// (loadcore, sysmem, intrman, threadman, timrman, vblank, sifman/sifcmd and the C library functions the modules import) in C++,
// and the R3000A of iop_cpu.hpp executing the module code on green threads. The SIF RPC servers the modules register are made
// reachable from the EE through Iop::rpc_bind / Iop::rpc_call.
//
// Kernel entry: every import stub of a module is patched to the trap instruction (opcode 63) with an index into a table of
// (library, ordinal); the stub's own `jr ra` semantics are implemented by the trap handler. Imports of libraries that other
// modules exported (libsd, ...) are patched to a plain jump into the exporting module's code.
//
// Time: 1 instruction = 1 clock of 36.864 MHz (see iop_cpu.hpp); threads switch at blocking calls and when an interrupt or an
// event makes a higher-priority thread ready; there is no time slicing among equal priorities, as on the real kernel.
#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "ps2rt/iop_cpu.hpp"

namespace ps2rt {

class Iop;
class Spu2;

// ---- the IRX file format ------------------------------------------------------------------------------------------------

// One import table of a module image (library name, version, and where its stubs sit; stub k starts at table + 0x14 + 8*k).
struct IrxImport {
  std::string lib;
  u16 version = 0;
  u32 table = 0;                // image offset of the table
  std::vector<u32> ordinals;    // one per stub
};

struct IrxReloc {
  u32 offset;  // image offset
  u32 type;    // R_MIPS_32 = 2, R_MIPS_26 = 4, R_MIPS_HI16 = 5, R_MIPS_LO16 = 6
};

// What the headers of an IRX say about it.
struct IrxInfo {
  std::string name;
  u16 version = 0;
  u32 entry = 0, gp = 0;                 // image offsets (relocated by the load address)
  u32 text_size = 0, data_size = 0, bss_size = 0;
  u32 file_offset = 0, file_size = 0;    // the loadable segment inside the ELF file
  u32 mem_size = 0;                      // memory the image needs (file bytes plus bss)
  std::vector<IrxReloc> relocs;
};

// Parses the ELF (type 0xFF80, the IOP relocatable executable). False with `err` set when it is not one.
bool irx_parse(const u8* elf, std::size_t size, IrxInfo& out, std::string& err);
// Copies the loadable segment to `image` (info.mem_size bytes, zero-filled beyond the file data) and applies the relocations
// for a load address of `base`. Unknown relocation types are reported in `err` (the image is still produced).
bool irx_relocate(const u8* elf, const IrxInfo& info, u32 base, u8* image, std::string& err);
// Finds the import tables in a relocated image.
std::vector<IrxImport> irx_find_imports(const u8* image, u32 size);

// Wraps a Spu2 chip (spu2.hpp) as the Spu2Port the IOP bus uses; null when the chip's header is not part of the build.
std::unique_ptr<Spu2Port> make_spu2_adapter(Spu2* spu);

// ---- the HLE kernel -----------------------------------------------------------------------------------------------------

class IopRuntime;

// The registers of a call into the HLE kernel (o32 convention: a0..a3, then the stack).
struct HleCall {
  IopRuntime& rt;
  IopCpu& cpu;
  u32 ret = 0;
  u32 arg(unsigned i) const;
  void set(s32 v) { ret = static_cast<u32>(v); }
};
using HleFn = void (*)(HleCall&);
struct HleEntry {
  const char* lib;
  u32 ordinal;
  const char* name;
  HleFn fn;
};
const HleEntry* hle_find(const std::string& lib, u32 ordinal);          // null: not implemented
const char* hle_name(const std::string& lib, u32 ordinal);              // name of a known ordinal, even unimplemented ones

class IopRuntime final : public IopCpu::Hooks {
public:
  explicit IopRuntime(Iop& iop);
  ~IopRuntime() override;

  // ---- modules ----
  using LoadDone = std::function<void(s32 id, s32 result)>;
  // Loads and starts the IRX at `elf`. `args` is the block of NUL-separated argument strings the EE passed. `done` runs when the
  // module's start function has returned (with its return value). False with `err` when the image is not a loadable IRX.
  bool load_module(const u8* elf, std::size_t size, const std::string& label, const std::vector<u8>& args, LoadDone done, std::string& err);
  // Modules whose services the native IOP layer already provides: they are not run (loadcore, padman, mcman, ...).
  static bool is_stock_module(const std::string& name);
  // The two halves of load_module: the image is placed, relocated and linked (the module id, or -1 with `err`), then its start function
  // runs on a thread of its own; `done` is called when that has returned.
  s32 load_module_image(const u8* elf, std::size_t size, std::string& err);
  bool start_module(u32 module_id, const std::string& label, const std::vector<u8>& args, LoadDone done);

  // ---- time ----
  // Runs the IOP for `ns` nanoseconds of emulated time (threads, timers, interrupts, SPU2 DMA).
  void run(u64 ns);
  bool busy() const;          // a thread is running or ready: the next call to run() will execute code
  u64 next_wake_ns() const;   // when idle: nanoseconds from now to the next timer/alarm/vblank event (~0 never)
  u64 cycles() const { return cpu_.cycles; }

  // ---- SIF RPC ----
  struct RpcServer {
    u32 sd = 0, sid = 0, func = 0, buf = 0, cfunc = 0, cbuf = 0, qd = 0, gp = 0;
  };
  struct RpcRequest {
    u32 sid = 0, fno = 0, ssize = 0, rsize = 0;
    u64 token = 0;
  };
  const RpcServer* find_rpc_server(u32 sid) const;
  // Queues a call from the EE for the module that registered `sid` and wakes its thread. False if nobody serves `sid`.
  bool rpc_enqueue(const RpcRequest& req);
  std::function<void(u32 sid, u32 buf, u32 cbuf)> on_rpc_registered;
  std::function<void(u64 token, std::vector<u8> reply)> on_rpc_done;
  // A SIF command packet of `size` bytes at IOP address `pkt` whose command id a module registered a handler for
  // (sceSifAddCmdHandler). The handler runs when the IOP next takes interrupts; by then the EE may have sent more commands into the same
  // receive buffer, so the packet is copied first and the handler is given the copy.
  bool sif_command(u32 cid, u32 pkt, u32 size);

  // ---- diagnostics ----
  void set_trace_calls(bool on) { trace_calls_ = on; }  // every kernel call a module makes, to stderr
  std::string describe() const;
  const std::vector<std::string>& unimplemented() const { return unimplemented_; }
  size_t thread_count() const { return threads_.size(); }
  struct ModuleInfo {
    std::string name;
    u32 id = 0, base = 0, size = 0, entry = 0, gp = 0;
    s32 start_result = 0;
    bool started = false;
  };
  const std::vector<ModuleInfo>& modules() const { return modules_; }
  IopCpu& cpu() { return cpu_; }
  IopBus& bus() { return bus_; }
  void set_spu2(Spu2Port* p) { bus_.set_spu2(p); }
  Iop& iop() { return iop_; }

  // ---- kernel state, used by the library implementations (iopcpu_libs.cpp, iopcpu_sif.cpp) ----
  enum class TState { Dormant, Ready, Running, Wait, Suspend, WaitSuspend };
  enum WaitType : int { kWaitNone = 0, kWaitSleep = 1, kWaitDelay = 2, kWaitSema = 3, kWaitEvf = 4, kWaitMbx = 5, kWaitVblank = 8, kWaitModule = 9 };
  struct Cont {  // work to resume when a guest function called on behalf of the kernel returns
    enum Kind { RpcLoop, ExecRequest } kind = RpcLoop;
    u32 saved_ra = 0, saved_gp = 0, qd = 0, sd = 0;
    RpcRequest req;
  };
  struct Thread {
    s32 id = 0;
    std::string name;
    u32 attr = 0, option = 0, entry = 0, stack = 0, stack_size = 0, gp = 0;
    s32 init_prio = 0, prio = 0;
    TState state = TState::Dormant;
    s32 wait_type = 0, wait_id = 0, wakeup_count = 0;
    IopCpu::Context ctx{};
    u32 ie = 1;                 // saved Status.IEc
    u64 delay_event = 0;
    // pending event-flag wait
    u32 evf_bits = 0, evf_mode = 0, evf_res = 0;
    std::vector<Cont> conts;
    u32 rpc_queue = 0;
    LoadDone loader_done;       // set on a module's start thread
    s32 loader_id = 0;
    u64 switches = 0;
  };
  struct Sema {
    s32 id = 0;
    u32 attr = 0, option = 0;
    s32 count = 0, init = 0, max = 0;
    std::deque<s32> waiters;
  };
  struct Evf {
    s32 id = 0;
    u32 attr = 0, option = 0, init = 0, value = 0;
    std::deque<s32> waiters;
  };
  struct Mbx {
    s32 id = 0;
    u32 attr = 0, option = 0;
    std::deque<u32> msgs;
    std::deque<s32> waiters;
    std::map<s32, u32> out;  // where a waiter wants its message
  };
  struct Callback {
    u32 fn = 0, arg = 0, gp = 0;
  };
  struct Alarm {
    u64 due = 0;
    Callback cb;
    u64 event = 0;
  };
  struct HardTimer {
    u32 users = 0, mode = 0, ctrl_config = 0, timeup_flags = 0, overflow_flags = 0, compare = 0;
    Callback timeup, overflow;
    bool has_handler = false;
  };
  struct RpcQueue {
    s32 thread = 0;
    std::deque<RpcRequest> pending;
    std::vector<u32> servers;  // sd addresses
  };
  struct Alloc {
    u32 addr, size;
    bool free;
  };

  Thread* cur() { return cur_; }
  Thread* thread_by_id(s32 id);
  Sema* sema_by_id(s32 id);
  Evf* evf_by_id(s32 id);
  Mbx* mbx_by_id(s32 id);

  // scheduling
  void make_ready(Thread& t, bool front = false);
  void remove_ready(Thread& t);
  void need_resched() { resched_ = true; }
  void reschedule();                      // picks the best ready thread and switches to it when it beats the running one
  void block_current(int wait_type, int wait_id, bool restart_trap = false);  // current thread waits; the call's result is set at wake
  void wake(Thread& t, s32 result);       // leaves Wait state (or WaitSuspend -> Suspend) with `result` as the call's return value
  void cancel_wait_links(Thread& t);      // removes `t` from sema/evf/mbx wait lists
  void thread_exit_current(bool delete_it);
  void kill_thread(Thread& t);
  bool in_interrupt() const { return nest_ > 0; }
  void set_switched() { switched_ = true; }   // the call set the registers itself: do not return to the caller
  void rotate_ready(s32 prio);
  s32 set_alarm(u32 clock, u32 fn, u32 arg);
  void arm_alarm(u64 ticks, const Callback& cb);
  s32 cancel_alarm(u32 fn, u32 arg);
  void dispatch_idle_irqs();

  // events on the emulated timeline
  u64 schedule_event(u64 delay_cycles, std::function<void()> fn);
  void cancel_event(u64 id);

  // guest calls
  u32 call_guest(const Callback& cb, u32 a0 = 0, u32 a1 = 0, u32 a2 = 0);   // runs `cb.fn(a0..)` to completion, interrupt-style
  // Makes the current thread call `fn(a0,a1,a2)` with gp `gp`; when it returns, `cont` is handled (rpc loop / exec request).
  void thread_call(const Callback& cb, u32 a0, u32 a1, u32 a2, const Cont& cont);
  void rpc_loop_step();                   // the current thread, parked in sceSifRpcLoop, serves the next request or sleeps
  void rpc_finish(const Cont& c, u32 result_ptr);

  // memory helpers
  u8* mem(u32 addr, u32 len) { return bus_.ram_at(addr, len); }
  std::string cstr(u32 addr, u32 max = 256);
  u32 sysmem_alloc(u32 size);
  u32 cmd_ring_ = 0, cmd_slot_ = 0;  // copies of SIF command packets waiting for their handler (see sif_command)
  bool sysmem_free(u32 addr);
  u32 sysmem_block_size(u32 addr);

  // library state
  std::map<std::string, std::vector<u32>> exports_;      // library name -> function addresses by ordinal
  std::map<s32, Thread> threads_;
  std::map<s32, Sema> semas_;
  std::map<s32, Evf> evfs_;
  std::map<s32, Mbx> mbxs_;
  s32 next_id_ = 1;
  std::map<u32, Callback> intr_handlers_;                // irq number -> handler
  std::map<u32, RpcServer> servers_;                     // sid -> server
  std::map<u32, RpcQueue> queues_;                       // qd address -> queue
  std::map<u32, Callback> cmd_handlers_;                 // SIF command id -> handler
  std::map<u32, RpcRequest> active_;                     // server data -> request handed out by sceSifGetNextRequest
  u32 sif_dma_id_ = 0;
  std::vector<Alarm> alarms_;
  HardTimer timers_[6];
  struct VblankWaiter {
    s32 thread;
    int kind;  // 0 start, 1 end, 2 "in vblank", 3 "not in vblank"
  };
  std::vector<VblankWaiter> vblank_waiters_;
  std::vector<Callback> vblank_start_handlers_, vblank_end_handlers_;
  bool in_vblank_ = false;
  std::vector<Alloc> allocs_;
  bool dispatch_disabled_ = false;
  u32 ctype_table_ = 0, loadcore_data_ = 0;
  std::vector<std::string> unimplemented_;
  std::vector<std::string> called_;  // unimplemented imports that were actually called (each reported once, with the caller)
  void note_unimplemented(const std::string& lib, u32 ordinal);
  void dispatch_irq(unsigned irq);

  // trap numbers below kFirstImport are internal
  enum : u32 { kTrapCallRet = 1, kTrapThreadExit = 2, kTrapContRet = 3, kTrapRpcLoop = 4, kFirstImport = 16 };
  static constexpr u32 kTrapPage = 0x100;       // addresses of the three trap words in IOP RAM
  static constexpr u32 kCallRetAddr = kTrapPage, kThreadExitAddr = kTrapPage + 4, kContRetAddr = kTrapPage + 8, kRpcLoopAddr = kTrapPage + 12;
  static constexpr u32 kIntrStackTop = 0x2000 - 16;

  struct ImportSlot {
    std::string lib;
    u32 ordinal = 0;
    u32 stub = 0;        // address of the stub in IOP RAM
    const HleEntry* fn = nullptr;
    bool logged = false;
  };

  // IopCpu::Hooks
  void on_trap(IopCpu& cpu, u32 index) override;
  bool on_exception(IopCpu& cpu, u32 code, u32 ipc, bool in_delay_slot) override;

private:
  friend struct RuntimeAccess;
  void init_traps();
  void link_imports(const std::vector<IrxImport>& imports, u32 base);
  bool is_kernel_library(const std::string& lib) const;
  bool resolve_guest_export(const std::string& lib, u32 ordinal, u32& addr) const;
  void process_events();
  void service_interrupts();
  void on_import_trap(u32 slot_index);
  void run_internal_trap(u32 index);
  void vblank_start();
  void vblank_end();
  void setup_vblank();
  Thread* pick_next();
  void switch_to(Thread* t);
  void timer_irq(unsigned irq);

  Iop& iop_;
  IopBus bus_;
  IopCpu cpu_;
  std::vector<ImportSlot> slots_;
  std::vector<ModuleInfo> modules_;
  Thread* cur_ = nullptr;
  std::deque<Thread*> ready_;
  bool resched_ = false;
  bool switched_ = false;     // the running trap changed the current context
  bool nested_done_ = false;
  s32 nest_ = 0;
  u64 total_ns_ = 0;
  std::multimap<u64, std::pair<u64, std::function<void()>>> events_;  // due cycle -> (id, fn)
  u64 next_event_id_ = 1;
  bool vblank_running_ = false;
  bool trace_calls_ = false;
};

}  // namespace ps2rt
