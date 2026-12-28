// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"
#include "ps2rt/memcard.hpp"

#include <algorithm>
#include <filesystem>
#include <cstdarg>
#include <cctype>
#include <cstdio>
#include <cstring>

namespace ps2rt {

namespace {

constexpr u32 kCmdBuf = 0x0001F000;       // where the EE sends command packets (IOP address)
// The IOP heap. A game checks how much of the IOP's 2 MiB is free after it loaded its modules (Tales of the Abyss wants 512 KiB left for
// its sound engine); native services take none of it, so it starts right after the command area.
constexpr u32 kHeapLo = 0x00040000, kHeapHi = 0x001B0000;
constexpr u32 kServerBuf = 0x001B0000;    // 16 KiB per server: send buffer then the cbuf
constexpr u32 kServerStride = 0x4000;
constexpr u32 kSdBase = 0x0F000000;       // the "server data" pointers handed to the EE

constexpr u32 kSifInit = 0x10000, kCmdInit = 0x20000, kBootEnd = 0x40000;
constexpr u32 kDmaIntO = 0x4;

constexpr u32 kCidChangeSaddr = 0x80000000, kCidSetSreg = 0x80000001, kCidInitCmd = 0x80000002, kCidResetCmd = 0x80000003,
              kCidRpcEnd = 0x80000008, kCidRpcBind = 0x80000009, kCidRpcCall = 0x8000000A, kCidRpcRdata = 0x8000000C;
constexpr unsigned kSif0 = 5;  // DMAC channel of IOP -> EE transfers

u32 rd32(const u8* p, u32 off) {
  u32 v;
  std::memcpy(&v, p + off, 4);
  return v;
}
void put32(std::vector<u8>& v, u32 off, u32 x) {
  if (v.size() < off + 4) v.resize(off + 4);
  std::memcpy(v.data() + off, &x, 4);
}
void ret(Cpu& c, s64 v) { c.r[2].sd[0] = v; }
void put_zero(u8* p) { std::memset(p, 0, 4); }

}  // namespace

Iop::Iop(Memory& ee, Disc* disc) : ee_(ee), disc_(disc), ram_(kRamSize), heap_next_(kHeapLo) {
  regs_[2] = kCmdBuf;
  regs_[4] = kSifInit | kCmdInit | kBootEnd;
  install_default_services(*this);
}

Iop::~Iop() = default;

void Iop::set_memcard_path(std::string path, bool format_new) {
  std::lock_guard<std::mutex> lock(mu_);
  memcard_.reset();
  if (path.empty()) return;
  const bool fresh = !std::filesystem::exists(path);
  auto card = std::make_unique<MemCard>();
  if (card->attach(path)) {
    // A card taken out of its packet is formatted by the console's browser before the first game sees it; a new image gets the same.
    if (fresh && format_new) card->format(0, 0);
    memcard_ = std::move(card);
  } else {
    std::fprintf(stderr, "[iop] memory card image %s: %s; the program sees no card\n", path.c_str(), card->error().c_str());
  }
}

void Iop::log(const char* fmt, ...) {
  if (!log_) return;
  va_list ap;
  va_start(ap, fmt);
  std::fprintf(stderr, "[iop @ %.3f] ", static_cast<double>(now_ns()) / 1e9);
  std::vfprintf(stderr, fmt, ap);
  std::fputc('\n', stderr);
  va_end(ap);
}

std::string Iop::describe() {
  std::lock_guard<std::mutex> g(mu_);
  char line[200];
  std::snprintf(line, sizeof line, "iop: %zu packets waiting for the EE (buffer 0x%08x, first byte %u), %zu events, SMFLAG 0x%x\n", out_.size(), ee_cmdbuf_,
                ee_cmdbuf_ ? ee_.rd<u8>(ee_cmdbuf_) : 0u, events_.size(), regs_[4]);
  std::string out = line;
  if (rt_) {
    out += rt_->describe();
    if (spu_port_) out += "spu2: " + spu_port_->describe() + "\n";
  }
  return out;
}

u8* Iop::ram(u32 addr, u32 len) {
  addr &= kRamSize - 1;
  if (static_cast<u64>(addr) + len > kRamSize) return nullptr;
  return ram_.data() + addr;
}

u32 Iop::alloc(u32 size) {
  size = (size + 63) & ~63u;
  if (heap_next_ + size > kHeapHi) return 0;
  const u32 a = heap_next_;
  heap_next_ += size;
  return a;
}

u32 Iop::free_memory() const { return kHeapHi > heap_next_ ? kHeapHi - heap_next_ : 0; }

void Iop::add_service(u32 sid, Service service) {
  std::lock_guard<std::mutex> g(mu_);
  add_service_locked(sid, std::move(service));
}

bool Iop::bind_unanswered(u32 sid) const {
  std::lock_guard<std::mutex> g(mu_);
  return std::find(missing_.begin(), missing_.end(), sid) != missing_.end();
}

void Iop::add_service_locked(u32 sid, Service service) {
  missing_.erase(std::remove(missing_.begin(), missing_.end(), sid), missing_.end());
  for (auto& s : servers_) {
    if (s.sid == sid) {
      s.fn = std::move(service);
      return;
    }
  }
  const u32 idx = static_cast<u32>(servers_.size());
  servers_.push_back({sid, std::move(service), kServerBuf + idx * kServerStride, kServerBuf + idx * kServerStride + 0x2000});
}

Iop::Server* Iop::find_server(u32 sid) {
  for (auto& s : servers_) {
    if (s.sid == sid) return &s;
  }
  return nullptr;
}
u32 Iop::sd_of(const Server& s) const { return kSdBase + static_cast<u32>(&s - servers_.data()) * 0x100; }
Iop::Server* Iop::server_from_sd(u32 sd) {
  if (sd < kSdBase) return nullptr;
  const u32 i = (sd - kSdBase) / 0x100;
  return i < servers_.size() ? &servers_[i] : nullptr;
}

void Iop::schedule(u64 delay_ns, std::function<void()> fn) {
  events_.push_back({now_ns() + delay_ns, event_seq_++, std::move(fn)});
}

void Iop::post_command(u32 cid, const std::vector<u8>& payload, u32 opt) {
  std::vector<u8> pkt(16 + payload.size());
  std::memcpy(pkt.data() + 16, payload.data(), payload.size());
  const u32 psize = cid == kCidRpcEnd ? 64 : static_cast<u32>(pkt.size());
  if (pkt.size() < psize) pkt.resize(psize);
  put32(pkt, 0, psize);
  put32(pkt, 8, cid);
  put32(pkt, 12, opt);
  out_.push_back(std::move(pkt));
}

void Iop::attach(Kernel& k) {
  kernel_ = &k;
  for (int sign : {1, -1}) {
    k.on_syscall(sign * 118, [this](Cpu& c) { ret(c, -1); });  // SifDmaStat: transfers complete at once
    k.on_syscall(sign * 119, [this](Cpu& c) { sif_set_dma(c); });
    k.on_syscall(sign * 120, [](Cpu& c) { ret(c, 0); });       // SifSetDChain
  }
  k.on_syscall(107, [](Cpu& c) { ret(c, 0); });  // SifStopDma
  k.on_syscall(121, [this](Cpu& c) { sif_set_reg(c); });
  k.on_syscall(122, [this](Cpu& c) { sif_get_reg(c); });
  k.add_device([this](u64 now, std::vector<std::pair<int, u32>>& raised) {
    std::lock_guard<std::mutex> g(mu_);
    return tick(now, raised);
  });
}

u32 Iop::sbus_read(u32 offset) {
  std::lock_guard<std::mutex> g(mu_);
  switch (offset) {
    case 0x00: return regs_[1];
    case 0x10: return regs_[2];
    case 0x20: return regs_[3];
    case 0x30: return regs_[4];
    default: return 0;
  }
}

void Iop::sbus_write(u32 offset, u32 value) {
  std::lock_guard<std::mutex> g(mu_);
  switch (offset) {
    case 0x00: regs_[1] = value; break;
    case 0x10: regs_[2] = value; break;
    case 0x20: regs_[3] |= value; break;
    case 0x30: regs_[4] &= ~value; break;
    default: break;
  }
}

void Iop::sif_set_reg(Cpu& c) {
  const u32 reg = c.r[4].w[0], val = c.r[5].w[0];
  std::lock_guard<std::mutex> g(mu_);
  if (reg & 0x80000000u) {
    sysregs_[reg & 31] = val;
  } else if (reg == 4) {
    regs_[4] &= ~val;  // the EE acknowledges flags the IOP raised
  } else if (reg == 3) {
    regs_[3] |= val;
  } else if (reg >= 1 && reg <= 2) {
    regs_[reg] = val;
  }
  ret(c, 0);
}

void Iop::sif_get_reg(Cpu& c) {
  const u32 reg = c.r[4].w[0];
  std::lock_guard<std::mutex> g(mu_);
  u32 v = 0;
  if (reg & 0x80000000u) v = sysregs_[reg & 31];
  else if (reg >= 1 && reg <= 4) v = regs_[reg];
  ret(c, static_cast<s32>(v));
}

void Iop::sif_set_dma(Cpu& c) {
  const u32 list = c.r[4].w[0];
  const s32 count = static_cast<s32>(c.r[5].w[0]);
  std::lock_guard<std::mutex> g(mu_);
  for (s32 i = 0; i < count; ++i) {
    const u32 src = ee_.rd<u32>(list + 16 * i), dest = ee_.rd<u32>(list + 16 * i + 4);
    const u32 size = ee_.rd<u32>(list + 16 * i + 8), attr = ee_.rd<u32>(list + 16 * i + 12);
    if (size == 0 || size > kRamSize) continue;
    std::vector<u8> data(size);
    std::memcpy(data.data(), ee_.ptr(src, size), size);
    const u32 at = dest & (kRamSize - 1);
    const u32 n = std::min(size, kRamSize - at);
    std::memcpy(ram_.data() + at, data.data(), n);
    cmd_dest_ = at;
    if (attr & kDmaIntO) handle_command(data.data(), size);
  }
  ret(c, ++dma_id_);
}

void Iop::handle_command(const u8* pkt, u32 size) {
  if (size < 16) return;
  const u32 cid = rd32(pkt, 8), opt = rd32(pkt, 12);
  switch (cid) {
    case kCidChangeSaddr:
      ee_cmdbuf_ = rd32(pkt, 16);
      break;
    case kCidInitCmd:
      if (opt == 0) {
        ee_cmdbuf_ = rd32(pkt, 16);
      } else {  // the EE's RPC layer starts: software register 0 tells it the IOP's is ready
        std::vector<u8> p(8);
        put32(p, 0, 0);
        put32(p, 4, 1);
        post_command(kCidSetSreg, p);
      }
      break;
    case kCidSetSreg:  // sceSifSetSreg on the EE: register and value follow the header
      if (size >= 24 && rd32(pkt, 16) < 32) {
        sregs_[rd32(pkt, 16)] = rd32(pkt, 20);
        log("EE sceSifSetSreg(%u) = 0x%x", rd32(pkt, 16), rd32(pkt, 20));
      }
      break;
    case kCidResetCmd:
      reset(pkt);
      break;
    case kCidRpcBind:
      rpc_bind(pkt);
      break;
    case kCidRpcCall:
      rpc_call(pkt);
      break;
    default:
      if (rt_ && rt_->sif_command(cid, cmd_dest_, size)) {  // a handler a module of the program registered
        std::string hex;
        for (u32 i = 16; i < size && i < 16 + 32; ++i) {
          char b[4];
          std::snprintf(b, sizeof b, "%02x", pkt[i]);
          hex += b;
        }
        log("SIF command 0x%08x (%u bytes, opt %u) to a module's handler %s", cid, size, opt, hex.c_str());
        break;
      }
      log("unhandled SIF command 0x%08x (opt %u, %u bytes)", cid, opt, size);
      break;
  }
}

void Iop::reset(const u8* pkt) {
  const u32 len = std::min<u32>(rd32(pkt, 16), 79);
  std::string arg(reinterpret_cast<const char*>(pkt + 24), len);
  log("IOP reset: \"%s\"", arg.c_str());
  library_version_ = 0x30303033;
  if (const std::size_t at = arg.find("IOPRP"); at != std::string::npos && at + 8 <= arg.size() && std::isdigit(static_cast<unsigned char>(arg[at + 5])) &&
                                                  std::isdigit(static_cast<unsigned char>(arg[at + 6])) && std::isdigit(static_cast<unsigned char>(arg[at + 7]))) {
    library_version_ = static_cast<u32>(static_cast<unsigned char>(arg[at + 5])) | static_cast<u32>(static_cast<unsigned char>(arg[at + 6])) << 8 |
                       static_cast<u32>(static_cast<unsigned char>(arg[at + 7])) << 16 | static_cast<u32>('0') << 24;
  }
  ee_cmdbuf_ = 0;
  out_.clear();
  events_.clear();
  modules_.clear();
  // Everything the program's IOP modules did is gone with the IOP's memory; the servers they registered stop answering.
  rt_.reset();
  pending_.clear();
  for (Server& sv : servers_) {
    if (sv.cpu) {
      sv.cpu = false;
      sv.sid = 0xFFFFFFFFu;
      sv.fn = nullptr;
    }
  }
  heap_next_ = kHeapLo;
  std::memset(sregs_, 0, sizeof sregs_);
  last_run_ns_ = 0;
  if (memcard_) memcard_->reinsert();  // mcman starts over: the first operation finds the card "changed"
  regs_[4] = 0;
  schedule(30000000, [this] {
    regs_[2] = kCmdBuf;
    regs_[4] |= kSifInit;
  });
  schedule(60000000, [this] { regs_[4] |= kCmdInit; });
  schedule(120000000, [this] { regs_[4] |= kBootEnd; });
}

void Iop::rpc_bind(const u8* pkt) {
  const u32 sid = rd32(pkt, 32);
  Server* s = find_server(sid);
  if (!s && !cpu_enabled_ && (sid >> 16) != 0x8000) {  // Sony's servers are 0x8000xxxx; the rest belong to the program's own IOP modules, which cannot run: they answer with zeros
    std::fprintf(stderr, "[iop] the program binds 0x%08x, a server of its own IOP modules: calls to it are logged and answered with zeros\n", sid);
    add_service_locked(sid, [handles = u32(0)](Iop& iop, RpcCall& c) mutable {
      u32 w[4] = {};
      // The libraries of CRI's middleware (DTX, SJ) take the first word of an answer for a handle or a success flag: a counter.
      if (c.recv.size() >= 4) {
        const u32 h = ++handles;
        std::memcpy(c.recv.data(), &h, 4);
      }
      std::memcpy(w, c.send.data(), std::min<std::size_t>(c.send.size(), sizeof w));
      iop.log("custom server 0x%08x fno %u, %zu bytes sent (%08x %08x %08x %08x), %zu expected back", c.sid, c.fno, c.send.size(), w[0], w[1],
              w[2], w[3], c.recv.size());
    });
    s = find_server(sid);
  }
  if (!s && std::find(missing_.begin(), missing_.end(), sid) == missing_.end()) {
    missing_.push_back(sid);
    const auto complain = [sid] { std::fprintf(stderr, "[iop] the program binds SIF RPC server 0x%08x, which is not implemented\n", sid); };
    if ((sid >> 16) == 0x8000 || !cpu_enabled_) {
      complain();
    } else {
      // A server of the program's own IOP modules registers when its module's thread gets there (CRI's ADX driver: after sceSdInit, a few
      // hundred binds in): the EE keeps asking until it answers. Only a server still missing after the grace period is reported.
      schedule(kBindGraceNs, [this, sid, complain] {
        if (std::find(missing_.begin(), missing_.end(), sid) != missing_.end()) complain();
      });
    }
  }
  std::vector<u8> p(48);
  put32(p, 0, rd32(pkt, 16));
  put32(p, 4, rd32(pkt, 20));
  put32(p, 8, rd32(pkt, 24));
  put32(p, 12, rd32(pkt, 28));
  put32(p, 16, kCidRpcBind);
  put32(p, 20, s ? sd_of(*s) : 0);
  put32(p, 24, s ? s->buf : 0);
  put32(p, 28, s ? s->cbuf : 0);
  log("bind 0x%08x -> %s (client 0x%08x)", sid, s ? "ok" : "none", rd32(pkt, 28));
  schedule(20000, [this, p] { post_command(kCidRpcEnd, p); });
}

void Iop::rpc_call(const u8* pkt) {
  const u32 rec_id = rd32(pkt, 16), pkt_addr = rd32(pkt, 20), rpc_id = rd32(pkt, 24), cd = rd32(pkt, 28);
  RpcCall call;
  call.fno = rd32(pkt, 32);
  const u32 ssize = rd32(pkt, 36), recvbuf = rd32(pkt, 40), rsize = rd32(pkt, 44), rmode = rd32(pkt, 48);
  Server* s = server_from_sd(rd32(pkt, 52));
  PendingRpc pr{rec_id, pkt_addr, rpc_id, cd, recvbuf, rsize, rmode, s ? sd_of(*s) : 0};
  call.token = next_token_++;
  if (s && s->cpu && rt_) {  // the module's own thread runs the server function; the answer comes through finish_rpc
    pending_[call.token] = pr;
    log("rpc call (module): server 0x%08x fno %u ssize %u rsize %u rmode %u", s->sid, call.fno, ssize, rsize, rmode);
    IopRuntime::RpcRequest req;
    req.sid = s->sid;
    req.fno = call.fno;
    req.ssize = ssize;
    req.rsize = rsize;
    req.token = call.token;
    if (!rt_->rpc_enqueue(req)) finish_rpc(call.token, std::vector<u8>(rsize, 0));
    return;
  }
  if (s) {
    call.sid = s->sid;
    if (const u8* in = ram(s->buf, std::min(ssize, kServerStride))) call.send.assign(in, in + std::min(ssize, kServerStride));
  }
  call.recv.assign(rsize, 0);
  if (s) {
    s->fn(*this, call);
  } else {
    log("call %u on an unbound server (client 0x%08x, sd 0x%08x, %u bytes sent, %u expected)", call.fno, cd, rd32(pkt, 52), ssize, rsize);
  }
  log("rpc call: server 0x%08x fno %u ssize %u rsize %u rmode %u recvbuf 0x%08x cd 0x%08x", call.sid, call.fno, ssize, rsize, rmode, recvbuf, cd);
  if (call.deferred) {
    pending_[call.token] = pr;
    deferred_delay_[call.token] = call.delay_ns;
    return;
  }
  complete_rpc(pr, std::move(call.recv), call.delay_ns);
}

void Iop::complete_rpc(const PendingRpc& pr, std::vector<u8> reply, u64 delay_ns) {
  std::vector<u8> end(48);
  put32(end, 0, pr.rec_id);
  put32(end, 4, pr.pkt_addr);
  put32(end, 8, pr.rpc_id);
  put32(end, 12, pr.cd);
  put32(end, 16, kCidRpcCall);
  put32(end, 20, pr.sd);
  const u32 recvbuf = pr.recvbuf, pkt_addr = pr.pkt_addr, rmode = pr.rmode;
  schedule(delay_ns, [this, reply = std::move(reply), recvbuf, pkt_addr, rmode, end] {
    if (!reply.empty() && recvbuf) std::memcpy(ee_.wptr(recvbuf, static_cast<std::size_t>(reply.size()), "RPC reply"), reply.data(), reply.size());
    if (rmode) {
      post_command(kCidRpcEnd, end);
    } else {  // no completion callback: the EE polls its packet, which the IOP overwrites with a free one
      u8* at = ee_.ptr(pkt_addr, 64);
      put_zero(at + 16);
      put_zero(at + 24);
    }
  });
}

void Iop::finish_rpc(u64 token, std::vector<u8> reply, u64 delay_ns) {
  auto it = pending_.find(token);
  if (it == pending_.end()) return;
  const PendingRpc pr = it->second;
  pending_.erase(it);
  auto d = deferred_delay_.find(token);
  if (d != deferred_delay_.end()) {
    delay_ns = d->second;
    deferred_delay_.erase(d);
  }
  reply.resize(pr.rsize, 0);
  complete_rpc(pr, std::move(reply), delay_ns);
}

// ---- the IOP processor ----------------------------------------------------------------------------------------------------

void Iop::ensure_runtime() {
  if (rt_) return;
  rt_ = std::make_unique<IopRuntime>(*this);
  rt_->on_rpc_registered = [this](u32 sid, u32 buf, u32 cbuf) { register_cpu_server(sid, buf, cbuf); };
  rt_->on_rpc_done = [this](u64 token, std::vector<u8> reply) { finish_rpc(token, std::move(reply)); };
  if (spu_port_) rt_->set_spu2(spu_port_);
  rt_->set_trace_calls(cpu_trace_);
  last_run_ns_ = now_ns();
}

void Iop::register_cpu_server(u32 sid, u32 buf, u32 cbuf) {
  missing_.erase(std::remove(missing_.begin(), missing_.end(), sid), missing_.end());
  Server* s = find_server(sid);
  if (!s) {
    servers_.push_back({sid, nullptr, buf, cbuf, true});
    s = &servers_.back();
  }
  s->fn = nullptr;
  s->buf = buf;
  s->cbuf = cbuf;
  s->cpu = true;
  log("module registered SIF RPC server 0x%08x (buffer 0x%08x)", sid, buf);
}

void Iop::set_cpu_trace(bool on) {
  cpu_trace_ = on;
  if (rt_) rt_->set_trace_calls(on);
}

void Iop::set_spu2(Spu2* spu) {
  spu_owned_ = make_spu2_adapter(spu);
  set_spu2_port(spu_owned_.get());
}

void Iop::set_spu2_port(Spu2Port* port) {
  spu_port_ = port;
  if (rt_) rt_->set_spu2(port);
}

bool Iop::start_cpu_module(const std::string& label, const u8* elf, std::size_t size, const std::vector<u8>& args, u64 token) {
  if (!cpu_enabled_) return false;
  IrxInfo info;
  std::string err;
  if (!irx_parse(elf, size, info, err)) return false;
  if (IopRuntime::is_stock_module(info.name)) {
    log("module %s is provided natively; not run", info.name.c_str());
    return false;
  }
  ensure_runtime();
  const bool ok = rt_->load_module(elf, size, label, args, [this, token](s32 id, s32 result) {
    std::vector<u8> reply(8);
    put32(reply, 0, static_cast<u32>(id));
    put32(reply, 4, static_cast<u32>(result));
    finish_rpc(token, std::move(reply));
  }, err);
  if (!ok) std::fprintf(stderr, "[iop] cannot load module %s: %s\n", info.name.c_str(), err.c_str());
  return ok;
}

u64 Iop::tick(u64 now, std::vector<std::pair<int, u32>>& raised) {
  u64 cpu_wake = ~0ull;
  if (cpu_enabled_ && (rt_ || spu_port_)) {
    // Emulated IOP time follows the timeline (capped, so a long stall of the EE does not turn into minutes of emulation).
    const u64 elapsed = now > last_run_ns_ ? std::min<u64>(now - last_run_ns_, 50000000) : 0;
    last_run_ns_ = now;
    if (elapsed) {
      if (rt_) rt_->run(elapsed);
      if (spu_port_) spu_port_->run(elapsed);
    }
    if (rt_ && rt_->busy()) cpu_wake = now + 1000000;
    else if (rt_) cpu_wake = std::min<u64>(rt_->next_wake_ns() == ~0ull ? ~0ull : now + rt_->next_wake_ns(), now + 4000000);
    else cpu_wake = now + 4000000;
  }
  for (;;) {
    auto it = std::min_element(events_.begin(), events_.end(), [](const Event& a, const Event& b) {
      return a.due != b.due ? a.due < b.due : a.seq < b.seq;
    });
    if (it == events_.end() || it->due > now) break;
    std::function<void()> fn = std::move(it->fn);
    events_.erase(it);
    fn();
  }
  u64 next = cpu_wake;
  for (const auto& e : events_) next = std::min(next, e.due);
  if (!out_.empty() && ee_cmdbuf_) {
    const u8 busy = ee_.rd<u8>(ee_cmdbuf_);
    if (busy == 0) {
      const std::vector<u8>& pkt = out_.front();
      std::memcpy(ee_.ptr(ee_cmdbuf_ + 4, static_cast<std::size_t>(pkt.size()) - 4), pkt.data() + 4, pkt.size() - 4);
      std::memcpy(ee_.ptr(ee_cmdbuf_, 4), pkt.data(), 4);
      if (log_) {
        const u32 cid = rd32(pkt.data(), 8);
        std::string hex;  // a program's own command: its first payload bytes tell what it carries
        for (std::size_t i = 16; (cid & 0x80000000u) == 0 && i < pkt.size() && i < 16 + 32; ++i) {
          char b[4];
          std::snprintf(b, sizeof b, "%02x", pkt[i]);
          hex += b;
        }
        log("deliver command 0x%08x (%zu bytes)%s%s", cid, pkt.size(), hex.empty() ? "" : " ", hex.c_str());
      }
      out_.pop_front();
      raised.push_back({1, kSif0});
    }
    if (!out_.empty()) next = std::min(next, now + 50000);  // the EE has not consumed the previous packet yet
  }
  return next;
}

}  // namespace ps2rt
