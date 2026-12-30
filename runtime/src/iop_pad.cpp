// SPDX-License-Identifier: GPL-3.0-or-later
// padman (0x80000100, 0x80000101): the controllers. libpad opens a port with an EE buffer; the IOP then keeps that buffer up to date
// (one 128-byte record per frame, two records, the lib reads the newer) with the state of the controller.
#include <cstring>
#include <memory>

#include "ps2rt/iop.hpp"

namespace ps2rt {

namespace {

constexpr u64 kFramePeriodNs = 16683000;
constexpr u32 kRecord = 128;
// Offsets inside a record (struct pad_data_new of libpad).
constexpr u32 kOffData = 0, kOffModeTable = 80, kOffFrame = 88, kOffLength = 96, kOffModeConfig = 100, kOffModeCurId = 101, kOffModel = 102,
              kOffReady = 103, kOffNrModes = 104, kOffModeCurOffs = 105, kOffNrAct = 106, kOffNumActComb = 107, kOffMode = 109,
              kOffState = 112, kOffReqState = 113, kOffCurrentTask = 114;

struct PadPort {
  u32 area = 0;       // EE buffer, 0 when closed
  u32 frame = 0;
  bool dualshock = true;
};

class PadServer {
public:
  struct Shared {
    PadPort ports[2];
    bool running = false;
  };
  PadServer() : s_(std::make_shared<Shared>()) {}

  void operator()(Iop& iop, RpcCall& c) {
    if (c.fno != 1) return;
    auto rd = [&](u32 off) {
      u32 v = 0;
      if (off + 4 <= c.send.size()) std::memcpy(&v, c.send.data() + off, 4);
      return v;
    };
    auto wr = [&](u32 off, u32 v) {
      if (off + 4 <= c.recv.size()) std::memcpy(c.recv.data() + off, &v, 4);
    };
    const u32 cmd = rd(0), port = rd(4);
    switch (cmd) {
      case 0x10:  // init
        wr(12, 1);
        break;
      case 0x01: {  // open(port, slot, area)
        if (port < 2 && rd(8) == 0) {
          s_->ports[port].area = rd(16);
          s_->ports[port].frame = 0;
          iop.log("pad open port %u area 0x%08x", port, rd(16));
          start(iop);
        }
        wr(12, 1);
        wr(20, 0x1F0000);
        break;
      }
      case 0x0E:  // close(port, slot)
        if (port < 2) s_->ports[port].area = 0;
        wr(12, 1);
        break;
      case 0x0F:  // end
        wr(12, 1);
        break;
      case 0x0C:  // number of ports
        wr(12, 2);
        break;
      case 0x0D:  // slots on a port
        wr(12, 1);
        break;
      case 0x12:  // module version
        wr(12, 0x0403);
        break;
      case 0x06:  // set main mode(port, slot, mode, lock)
        if (port < 2) s_->ports[port].dualshock = rd(12) == 1;
        wr(20, 1);
        break;
      case 0x07:  // vibration direct
      case 0x08:  // vibration alignment
        wr(20, 1);
        break;
      case 0x09:  // button mask
        wr(12, 0xFFFF);
        break;
      case 0x0A:  // button info
        wr(16, 1);
        break;
      default:
        iop.log("pad command %u", cmd);
        wr(12, 1);
        wr(20, 1);
        break;
    }
  }

private:
  static void update(Iop& iop, const std::shared_ptr<Shared>& s) {
    PadInput& in = iop.pad_input();
    for (int p = 0; p < 2; ++p) {
      PadPort& port = s->ports[p];
      if (!port.area) continue;
      u8 rec[kRecord] = {};
      u8* d = rec + kOffData;
      std::memset(d, 0, 32);
      const u16 b = in.buttons.load();
      d[0] = 0;                                   // the controller answered
      d[1] = port.dualshock ? 0x73 : 0x41;       // analog mode, 3 words / digital
      std::memcpy(d + 2, &b, 2);
      d[4] = in.right_x; d[5] = in.right_y; d[6] = in.left_x; d[7] = in.left_y;
      const u32 len = port.dualshock ? 32 : 32;
      std::memcpy(rec + kOffLength, &len, 4);
      ++port.frame;
      std::memcpy(rec + kOffFrame, &port.frame, 4);
      const u16 modes[4] = {4, 7, 0, 0};
      std::memcpy(rec + kOffModeTable, modes, 8);
      rec[kOffModeConfig] = port.dualshock ? 2 : 1;  // libpad: scePadInfoAct answers 0 below 2 (no actuators), and a value equal to currentTask (1) means "no config mode"
      rec[kOffModeCurId] = port.dualshock ? 0x70 : 0x40;
      rec[kOffModel] = 2;
      rec[kOffReady] = 1;
      rec[kOffNrModes] = 2;
      rec[kOffModeCurOffs] = port.dualshock ? 1 : 0;
      rec[kOffNrAct] = 2;
      rec[kOffNumActComb] = 1;
      rec[kOffMode] = port.dualshock ? 1 : 0;
      rec[kOffState] = 6;     // stable
      rec[kOffReqState] = 0;  // the last request is complete
      rec[kOffCurrentTask] = 1;
      for (int i = 0; i < 2; ++i) std::memcpy(iop.ee().ptr(port.area + i * kRecord, kRecord), rec, kRecord);
    }
  }
  void start(Iop& iop) {
    if (s_->running) return;
    s_->running = true;
    std::shared_ptr<Shared> s = s_;
    struct Tick {
      static void run(Iop& iop, std::shared_ptr<Shared> s) {
        update(iop, s);
        if (!s->ports[0].area && !s->ports[1].area) {
          s->running = false;
          return;
        }
        iop.schedule(kFramePeriodNs, [&iop, s] { run(iop, s); });
      }
    };
    iop.schedule(kFramePeriodNs, [&iop, s] { Tick::run(iop, s); });
  }
  std::shared_ptr<Shared> s_;
};

}  // namespace

void install_pad_services(Iop& iop) {
  iop.add_service(0x80000100, PadServer());
  iop.add_service(0x80000101, [](Iop&, RpcCall&) {});
}

}  // namespace ps2rt
