// SPDX-License-Identifier: GPL-3.0-or-later
// The I/O processor as the EE sees it, without running IOP code: its 2 MB of RAM, the SIF registers and DMA, the SIF command
// channel and the RPC servers of the standard IOP modules (loadfile, fileio, iopheap, cdvd, pad, memory card ...) implemented
// natively. The EE-side libraries of the program (sceSifInitRpc, sceSifCallRpc ...) run unchanged: they send SIF packets with
// DMA and this class answers with the packets the real IOP would send, a short time later, through the EE's own command
// buffer and the SIF0 interrupt.
//
// Programs may also upload their own IOP modules (IRX files, MIPS code for the IOP). With the IOP processor enabled
// (set_cpu_enabled, see iop_runtime.hpp) those run on an emulated R3000A and the RPC servers they register are served by their
// code; without it they cannot run, and binding to servers only they would provide never succeeds (reported once).
#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "ps2rt/disc.hpp"
#include "ps2rt/kernel.hpp"

namespace ps2rt {

class IopRuntime;
class Spu2;      // spu2.hpp
class Spu2Port;  // iop_cpu.hpp
class MemCard;   // memcard.hpp

// One RPC from the EE to a server. `send` holds the bytes the EE sent; `recv` is zero-filled to the size the EE asked for and
// is copied back when the call completes `delay_ns` later (a service that moves data on its own writes the EE's memory).
struct RpcCall {
  u32 sid = 0;
  u32 fno = 0;
  std::vector<u8> send;
  std::vector<u8> recv;
  u64 delay_ns = 20000;
  // A service that cannot answer at once sets `deferred` and later calls Iop::finish_rpc(token, reply); `token` identifies the call.
  u64 token = 0;
  bool deferred = false;
};

// What the player holds on the first controller; the window front-end writes it, the pad server publishes it. Buttons are active
// low in the order of the PS2 pad's 16-bit word (select, l3, r3, start, up, right, down, left, l2, r2, l1, r1, triangle, circle,
// cross, square), sticks run 0..255 with 0x80 in the middle.
struct PadInput {
  std::atomic<u16> buttons{0xFFFF};
  std::atomic<u8> right_x{0x80}, right_y{0x80}, left_x{0x80}, left_y{0x80};
};

class Iop {
public:
  using Service = std::function<void(Iop&, RpcCall&)>;

  static constexpr u32 kRamSize = 2u << 20;

  Iop(Memory& ee, Disc* disc);
  ~Iop();
  // Takes over the SIF system calls and the kernel's timeline. Call before Kernel::run.
  void attach(Kernel& kernel);

  // Servers. A service registered twice replaces the first.
  void add_service(u32 sid, Service service);
  // True when the program bound `sid` and nothing answered yet (a module's server registers once its thread runs; the program asks again).
  bool bind_unanswered(u32 sid) const;
  // Runs `fn` after `delay_ns` on the IOP's timeline (with the IOP locked: it must not block, nor call the kernel).
  void schedule(u64 delay_ns, std::function<void()> fn);
  // Sends a command packet (header included, at most 112 bytes of payload) to the EE.
  void post_command(u32 cid, const std::vector<u8>& payload, u32 opt = 0);

  // The memory card in slot 0 of port 0: the image file `path` (a new image is created and, with `format_new`, formatted as the console's
  // browser would before a game sees it; without it the card is unformatted); empty: no card.
  void set_memcard_path(std::string path, bool format_new = true);
  MemCard* memcard() { return memcard_.get(); }

  PadInput& pad_input() { return pad_input_; }
  Memory& ee() { return ee_; }
  Disc* disc() { return disc_; }
  u8* ram(u32 addr, u32 len);  // host pointer into IOP RAM; nullptr when out of range
  // The answer of the loadfile, iopheap and fileio initialisation calls: the SDK release the IOP was built with, as four characters ("3000").
  // A reboot with an image named IOPRPxyz.IMG (Sony names it after the release x.y.z) makes it "xyz0".
  u32 library_version() const { return library_version_; }
  u32& sreg(unsigned i) { return sregs_[i & 31]; }  // software register of sceSifSetSreg/GetSreg
  u32 alloc(u32 size);         // IOP heap, 0 when exhausted
  u32 free_memory() const;     // bytes left in the IOP heap
  u64 now_ns() { return kernel_ ? kernel_->now_ns() : 0; }
  std::string describe();  // queue lengths and the state of the command channel, for diagnostics
  void set_log(bool on) { log_ = on; }
  bool log_enabled() const { return log_; }
  void log(const char* fmt, ...);
  std::mutex& mutex() { return mu_; }
  // The SBUS registers at 0x1000F200.. as the EE reads and writes them directly (offset from 0x1000F200).
  u32 sbus_read(u32 offset);
  void sbus_write(u32 offset, u32 value);

  // ---- the IOP processor (iop_runtime.hpp) ----
  // Enables running the program's own IRX modules. Off by default: modules are then only recorded by name.
  void set_cpu_enabled(bool on) { cpu_enabled_ = on; }
  bool cpu_enabled() const { return cpu_enabled_; }
  void set_cpu_trace(bool on);  // log every kernel call the modules make (stderr)
  // The SPU2 chip the IOP's hardware window and DMA channels talk to (null: registers read 0, DMA completes without effect).
  void set_spu2(Spu2* spu);
  void set_spu2_port(Spu2Port* port);
  IopRuntime* runtime() { return rt_.get(); }
  // Loads the IRX image `elf` (size bytes) and starts it on the IOP processor. Returns false when the module is one whose services
  // this class provides natively (or the image is no IRX): the caller then handles it as before. Otherwise the reply of RPC
  // `token` (module id and start result) is sent when the module's start function returns.
  bool start_cpu_module(const std::string& label, const u8* elf, std::size_t size, const std::vector<u8>& args, u64 token);
  // Completes an RPC that a service deferred (call with the IOP lock held: from services and from the device tick).
  void finish_rpc(u64 token, std::vector<u8> reply, u64 delay_ns = 20000);

  // Module names the program loaded (LoadModule), in order; for diagnostics.
  const std::vector<std::string>& modules() const { return modules_; }
  u32 add_module(const std::string& name) {
    modules_.push_back(name);
    return static_cast<u32>(modules_.size());
  }

private:
  struct Event {
    u64 due;
    u64 seq;
    std::function<void()> fn;
  };
  struct Server {
    u32 sid;
    Service fn;
    u32 buf, cbuf;
    bool cpu = false;  // served by a module running on the IOP processor
  };
  struct PendingRpc {
    u32 rec_id, pkt_addr, rpc_id, cd, recvbuf, rsize, rmode, sd;
  };

  void sif_set_dma(Cpu& c);
  void sif_set_reg(Cpu& c);
  void sif_get_reg(Cpu& c);
  void handle_command(const u8* pkt, u32 size);
  void rpc_bind(const u8* pkt);
  void rpc_call(const u8* pkt);
  void reset(const u8* pkt);
  void ensure_runtime();
  void register_cpu_server(u32 sid, u32 buf, u32 cbuf);
  void complete_rpc(const PendingRpc& pr, std::vector<u8> reply, u64 delay_ns);
  u64 tick(u64 now, std::vector<std::pair<int, u32>>& raised);
  void add_service_locked(u32 sid, Service service);
  Server* find_server(u32 sid);
  Server* server_from_sd(u32 sd);
  u32 sd_of(const Server& s) const;

  Memory& ee_;
  Disc* disc_;
  Kernel* kernel_ = nullptr;
  mutable std::mutex mu_;
  std::vector<u8> ram_;
  u32 heap_next_ = 0;
  u32 regs_[5] = {};      // SIF registers 1..4 (main address, sub address, EE-to-IOP flags, IOP-to-EE flags)
  u32 sysregs_[32] = {};  // software registers with bit 31 set in their number
  u32 library_version_ = 0x30303033;  // "3000"
  u32 sregs_[32] = {};    // sceSifSetSreg/GetSreg: the registers the EE and the IOP's modules share (the EE sets them with a command packet)
  u32 ee_cmdbuf_ = 0;     // where the EE wants IOP command packets
  u32 dma_id_ = 0;
  std::deque<std::vector<u8>> out_;
  std::vector<Event> events_;
  u64 event_seq_ = 0;
  std::vector<Server> servers_;
  std::vector<u32> missing_;  // servers bound by the program that nothing has registered (yet)
  static constexpr u64 kBindGraceNs = 10'000'000'000ull;
  std::vector<std::string> modules_;
  std::unique_ptr<IopRuntime> rt_;
  bool cpu_enabled_ = false;
  Spu2Port* spu_port_ = nullptr;
  std::unique_ptr<Spu2Port> spu_owned_;
  std::map<u64, PendingRpc> pending_;
  std::map<u64, u64> deferred_delay_;
  u64 next_token_ = 1;
  u64 last_run_ns_ = 0;
  u32 cmd_dest_ = 0;  // IOP address the SIF command being handled was DMA'd to
  bool log_ = false;
  bool cpu_trace_ = false;
  bool raise_pending_ = false;
  PadInput pad_input_;
  std::unique_ptr<MemCard> memcard_;
};

// Registers the standard servers (see iop_services.cpp).
void install_default_services(Iop& iop);
void install_pad_services(Iop& iop);

}  // namespace ps2rt
