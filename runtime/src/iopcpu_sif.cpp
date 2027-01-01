// SPDX-License-Identifier: GPL-3.0-or-later
// sifman and sifcmd as the IOP modules call them: DMA to the EE, command packets, and the RPC server side (sceSifRegisterRpc,
// sceSifSetRpcQueue, sceSifRpcLoop ...). The EE-facing half of the protocol lives in Iop (iop.cpp); a registered server is announced
// there through IopRuntime::on_rpc_registered and requests come back through rpc_enqueue.
//
// Structure layouts follow ps2sdk's sifrpc-common.h: SifRpcServerData { sid 0, func 4, buf 8, size 12, cfunc 16, cbuf 20, size2 24,
// client 28, pkt_addr 32, rpc_number 36, recvbuf 40, rsize 44, rmode 48, rid 52, link 56, next 60, base 64 },
// SifRpcDataQueue { thread_id 0, active 4, link 8, start 12, end 16, next 20 }.
#include <algorithm>
#include <cstring>

#include "ps2rt/iop.hpp"
#include "ps2rt/iop_runtime.hpp"
#include "ps2rt/runtime.hpp"

namespace ps2rt {

namespace {

#define HLE [](HleCall & c)

constexpr u32 kSifCmdSetSreg = 0x80000001;

void copy_to_ee(HleCall& c, u32 src, u32 dest, u32 size) {
  if (!size) return;
  const u8* from = c.rt.mem(src, size);
  if (!from) return;
  std::memcpy(c.rt.iop().ee().wptr(dest, size, "IOP SIF DMA"), from, size);
  invalidate_overlays(dest, dest + size);
}

void send_cmd(HleCall& c) {
  const u32 cid = c.arg(0), packet = c.arg(1), psize = c.arg(2), src = c.arg(3), dest = c.arg(4), size = c.arg(5);
  std::vector<u8> payload;
  if (psize > 16 && psize <= 16 + 112) {
    payload.resize(psize - 16);
    if (const u8* p = c.rt.mem(packet + 16, psize - 16)) std::memcpy(payload.data(), p, psize - 16);
  }
  c.rt.iop().post_command(cid, payload, c.cpu.load32(packet + 12));
  copy_to_ee(c, src, dest, size);
  c.set(1);
}

const HleEntry kTable[] = {
    // ---- sifman ----
    {"sifman", 4, "sceSifDma2Init", HLE { c.set(0); }},
    {"sifman", 5, "sceSifInit", HLE { c.set(0); }},
    {"sifman", 6, "sceSifSetDChain", HLE { c.set(0); }},
    {"sifman", 7, "sceSifSetDma", HLE {  // list of {src (IOP), dest (EE), size, attr}: IOP -> EE
       const u32 list = c.arg(0);
       const s32 count = static_cast<s32>(c.arg(1));
       for (s32 i = 0; i < count; ++i) {
         copy_to_ee(c, c.cpu.load32(list + 16 * static_cast<u32>(i)), c.cpu.load32(list + 16 * static_cast<u32>(i) + 4),
                    c.cpu.load32(list + 16 * static_cast<u32>(i) + 8));
       }
       c.set(static_cast<s32>(++c.rt.sif_dma_id_));
     }},
    {"sifman", 8, "sceSifDmaStat", HLE { c.set(-1); }},  // nothing is ever in flight: transfers complete at once
    {"sifman", 29, "sceSifCheckInit", HLE { c.set(1); }},
    {"sifman", 30, "sceSifSetDmaIntrHandler", HLE { c.set(0); }},
    {"sifman", 31, "sceSifResetDmaIntrHandler", HLE { c.set(0); }},
    {"sifman", 32, "sceSifSetDmaIntr", HLE { c.set(0); }},

    // ---- sifcmd ----
    {"sifcmd", 4, "sceSifInitCmd", HLE { c.set(0); }},
    {"sifcmd", 5, "sceSifExitCmd", HLE { c.set(0); }},
    {"sifcmd", 6, "sceSifGetSreg", HLE { c.ret = c.arg(0) < 32 ? c.rt.iop().sreg(c.arg(0)) : 0; }},
    {"sifcmd", 7, "sceSifSetSreg", HLE {  // the register lives on the EE side: tell it
       if (c.arg(0) < 32) c.rt.iop().sreg(c.arg(0)) = c.arg(1);
       std::vector<u8> p(8);
       const u32 idx = c.arg(0), val = c.arg(1);
       std::memcpy(p.data(), &idx, 4);
       std::memcpy(p.data() + 4, &val, 4);
       c.rt.iop().post_command(kSifCmdSetSreg, p);
       c.set(0);
     }},
    {"sifcmd", 8, "sceSifSetCmdBuffer", HLE { c.set(0); }},
    {"sifcmd", 9, "sceSifSetSysCmdBuffer", HLE { c.set(0); }},
    {"sifcmd", 10, "sceSifAddCmdHandler", HLE {
       c.rt.cmd_handlers_[c.arg(0)] = {c.arg(1), c.arg(2), c.cpu.r[28]};
       c.rt.iop().log("module registered SIF command handler 0x%08x (function 0x%08x, data 0x%08x, from 0x%08x)", c.arg(0), c.arg(1), c.arg(2), c.cpu.r[31]);
       c.set(0);
     }},
    {"sifcmd", 11, "sceSifRemoveCmdHandler", HLE {
       c.rt.cmd_handlers_.erase(c.arg(0));
       c.set(0);
     }},
    {"sifcmd", 12, "sceSifSendCmd", HLE { send_cmd(c); }},
    {"sifcmd", 13, "isceSifSendCmd", HLE { send_cmd(c); }},
    {"sifcmd", 28, "sceSifSendCmdIntr", HLE {  // as sceSifSendCmd; the completion callback(data) runs once the packet is on its way
       send_cmd(c);
       const IopRuntime::Callback done{c.arg(6), c.arg(7), c.cpu.r[28]};
       if (done.fn) c.rt.schedule_event(1, [rt = &c.rt, done] { rt->call_guest(done, done.arg); });
     }},
    {"sifcmd", 14, "sceSifInitRpc", HLE { c.set(0); }},
    {"sifcmd", 18, "sceSifCheckStatRpc", HLE { c.set(0); }},
    {"sifcmd", 17, "sceSifRegisterRpc", HLE {
       const u32 sd = c.arg(0), sid = c.arg(1), func = c.arg(2), buf = c.arg(3), cfunc = c.arg(4), cbuf = c.arg(5), qd = c.arg(6);
       c.cpu.store32(sd + 0, sid);
       c.cpu.store32(sd + 4, func);
       c.cpu.store32(sd + 8, buf);
       c.cpu.store32(sd + 16, cfunc);
       c.cpu.store32(sd + 20, cbuf);
       c.cpu.store32(sd + 64, qd);
       IopRuntime::RpcServer s;
       s.sd = sd;
       s.sid = sid;
       s.func = func;
       s.buf = buf;
       s.cfunc = cfunc;
       s.cbuf = cbuf;
       s.qd = qd;
       s.gp = c.cpu.r[28];
       c.rt.servers_[sid] = s;
       c.rt.queues_[qd].servers.push_back(sd);
       if (c.rt.on_rpc_registered) c.rt.on_rpc_registered(sid, buf, cbuf);
       c.set(0);
     }},
    {"sifcmd", 19, "sceSifSetRpcQueue", HLE {
       const u32 qd = c.arg(0);
       c.cpu.store32(qd, c.arg(1));
       c.rt.queues_[qd].thread = static_cast<s32>(c.arg(1));
       c.set(0);
     }},
    {"sifcmd", 20, "sceSifGetNextRequest", HLE {
       auto it = c.rt.queues_.find(c.arg(0));
       if (it == c.rt.queues_.end() || it->second.pending.empty()) {
         c.set(0);
         return;
       }
       const IopRuntime::RpcRequest req = it->second.pending.front();
       it->second.pending.pop_front();
       auto sit = c.rt.servers_.find(req.sid);
       if (sit == c.rt.servers_.end()) {
         c.set(0);
         return;
       }
       const u32 sd = sit->second.sd;
       c.cpu.store32(sd + 36, req.fno);
       c.cpu.store32(sd + 12, req.ssize);
       c.cpu.store32(sd + 44, req.rsize);
       c.rt.active_[sd] = req;
       c.ret = sd;
     }},
    {"sifcmd", 21, "sceSifExecRequest", HLE {
       const u32 sd = c.arg(0);
       auto it = c.rt.active_.find(sd);
       if (it == c.rt.active_.end()) {
         c.set(0);
         return;
       }
       const IopRuntime::RpcRequest req = it->second;
       c.rt.active_.erase(it);
       auto sit = c.rt.servers_.find(req.sid);
       if (sit == c.rt.servers_.end()) {
         c.set(0);
         return;
       }
       IopRuntime::Cont cont;
       cont.kind = IopRuntime::Cont::ExecRequest;
       cont.sd = sd;
       cont.req = req;
       const IopRuntime::RpcServer& s = sit->second;
       c.rt.thread_call({s.func, 0, s.gp}, req.fno, s.buf, req.ssize, cont);
     }},
    {"sifcmd", 22, "sceSifRpcLoop", HLE {
       if (!c.rt.cur() || c.rt.in_interrupt()) {
         c.set(0);
         return;
       }
       c.rt.cur()->rpc_queue = c.arg(0);
       c.rt.queues_[c.arg(0)];  // make sure the queue exists
       c.rt.rpc_loop_step();
     }},
    {"sifcmd", 23, "sceSifGetOtherData", HLE {  // EE memory -> IOP memory
       const u32 src = c.arg(1), dest = c.arg(2), size = c.arg(3);
       if (size) {
         if (u8* d = c.rt.mem(dest, size)) std::memcpy(d, c.rt.iop().ee().ptr(src, size), size);
       }
       c.set(0);
     }},
    {"sifcmd", 24, "sceSifRemoveRpc", HLE {
       const u32 sd = c.arg(0);
       for (auto it = c.rt.servers_.begin(); it != c.rt.servers_.end(); ++it) {
         if (it->second.sd == sd) {
           c.rt.servers_.erase(it);
           break;
         }
       }
       c.ret = sd;
     }},
    {"sifcmd", 25, "sceSifRemoveRpcQueue", HLE {
       c.rt.queues_.erase(c.arg(0));
       c.ret = c.arg(0);
     }},
};

}  // namespace

const HleEntry* hle_find_sif(const std::string& lib, u32 ordinal) {
  for (const HleEntry& e : kTable) {
    if (e.ordinal == ordinal && lib == e.lib) return &e;
  }
  return nullptr;
}

}  // namespace ps2rt
