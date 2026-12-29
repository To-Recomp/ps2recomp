// SPDX-License-Identifier: GPL-3.0-or-later
// SIO0: the controller / memory card port. Byte exchange is modelled as: a byte written to JOY_TX takes 8 * baud * factor CPU cycles
// to shift, lands in the RX FIFO, and (unless it was the last byte of the transaction) the selected device pulls /ACK a short while
// later, which sets JOY_STAT.9 and raises Irq::Pad when enabled. The addressed device decides its answer when the byte starts.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>

#include "ps1rt/machine.hpp"

namespace ps1rt {

namespace {

constexpr u32 kCardSize = 128 * 1024;
constexpr u64 kAckDelay = 400;        // cycles from the end of a byte to /ACK (a byte+ack is ~1500 cycles at the usual baud)
constexpr u64 kAckWidth = 96;         // cycles /ACK stays low (JOY_STAT.7)
constexpr u64 kCardReadDelay = 31000; // original Sony cards are slow to ack the 7th byte of a read command

enum Ctrl : u32 { kTxEn = 1, kDtr = 2, kRxEn = 4, kAckClr = 0x10, kReset = 0x40, kTxIrq = 0x400, kRxIrq = 0x800, kAckIrq = 0x1000, kSlot = 0x2000 };

struct PadState {
  bool present = false, analog_cap = false;
  u16 buttons = 0xFFFF;
  u8 sticks[4] = {128, 128, 128, 128};  // right x, right y, left x, left y
  bool mode_analog = false, config = false, locked = false;
  u8 rumble_small = 0, rumble_large = 0;
  u8 map[6] = {0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF};  // command 0x4D motor mapping
};

struct CardState {
  bool present = false, dirty = false;
  std::string path;
  std::vector<u8> image;
  u8 flag = 0x08;  // bit3: directory not yet written since power-up; bit2: last write failed
};

enum class Dev { None, Pad, Card };

// Progress of one transaction (from /DTR low to the next /DTR low) on one port.
struct Txn {
  Dev dev = Dev::None;
  unsigned step = 0;
  bool started = false, cfg = false;
  u8 cmd = 0, n = 0, sel = 0;
  u16 buttons = 0xFFFF;
  u8 sticks[4] = {};
  // memory card
  u16 sector = 0;
  bool bad_sector = false;
  u8 chk = 0, prev = 0, end = 0x47;
  u8 buf[128] = {};
};

void format_card(std::vector<u8>& img) {
  img.assign(kCardSize, 0);
  auto frame = [&](unsigned f) { return img.data() + f * 128; };
  auto sum = [&](unsigned f) {
    u8 x = 0;
    for (int i = 0; i < 127; i++) x ^= frame(f)[i];
    frame(f)[127] = x;
  };
  frame(0)[0] = 'M'; frame(0)[1] = 'C'; sum(0);
  for (unsigned f = 1; f <= 15; f++) {  // free directory entries
    frame(f)[0] = 0xA0;
    frame(f)[8] = frame(f)[9] = 0xFF;
    sum(f);
  }
  for (unsigned f = 16; f <= 35; f++) {  // no broken sectors
    std::memset(frame(f), 0xFF, 4);
    frame(f)[8] = frame(f)[9] = 0xFF;
    sum(f);
  }
  for (unsigned f = 36; f <= 62; f++) std::memset(frame(f), 0xFF, 128);
  frame(63)[0] = 'M'; frame(63)[1] = 'C'; sum(63);
}

}  // namespace

struct Sio::Impl {
  Machine& m;
  std::mutex mu;  // guards pads and cards against the front-end thread
  PadState pad[2];
  CardState card[2];
  Txn txn[2];

  u16 mode = 0xC, ctrl = 0, baud = 0;
  std::vector<u8> rx;  // FIFO, front = oldest (max 8)
  bool busy = false, queued = false, ack_pending = false;
  u8 queued_tx = 0, rx_byte = 0;
  u64 rx_at = 0, ack_at = 0, ack_end = 0;
  bool irq = false;

  explicit Impl(Machine& machine) : m(machine) {}

  unsigned port() const { return (ctrl & kSlot) ? 1 : 0; }

  void set_irq() {
    if (!irq) {
      irq = true;
      m.raise(Irq::Pad);
    }
  }

  u64 byte_cycles() const {
    static const u64 factor[4] = {1, 1, 16, 64};
    return 8ull * std::max<u64>(baud, 1) * factor[mode & 3];
  }

  // ---- devices ---------------------------------------------------------------------------------------------------------------

  bool pad_byte(unsigned p, Txn& t, u8 tx, u8& rx) {
    PadState& pd = pad[p];
    unsigned k = t.step;
    if (k == 0) {
      if (tx != 0x01 || !pd.present) { t.dev = Dev::None; rx = 0xFF; return false; }
      t.buttons = pd.buttons;
      std::memcpy(t.sticks, pd.sticks, 4);
      rx = 0xFF;
      return true;
    }
    bool cap = pd.analog_cap;
    if (k == 1) {
      t.cmd = tx;
      t.cfg = pd.config;
      if (!cap) t.cmd = 0x42;  // a digital pad has no other commands: it keeps answering the poll layout
      bool wide = cap && (pd.config || pd.mode_analog);
      t.n = wide ? 6 : 2;
      rx = pd.config ? 0xF3 : (wide ? 0x73 : 0x41);
      return true;
    }
    if (k == 2) { rx = 0x5A; return true; }
    if (k > 2u + t.n) { t.dev = Dev::None; rx = 0xFF; return false; }
    unsigned j = k - 3;
    auto poll = [&](unsigned i) -> u8 {
      if (i == 0) return u8(t.buttons);
      if (i == 1) return u8(t.buttons >> 8);
      return t.sticks[i - 2];
    };
    rx = 0;
    if (t.cfg && t.cmd != 0x42) {
      static const u8 c46[2][6] = {{0, 0, 1, 2, 0, 0x0A}, {0, 0, 1, 1, 1, 0x14}};
      static const u8 c4c[2][6] = {{0, 0, 0, 4, 0, 0}, {0, 0, 0, 7, 0, 0}};
      switch (t.cmd) {
        case 0x43:
          if (j == 0) pd.config = tx == 1;
          break;
        case 0x44:
          if (j == 0) pd.mode_analog = tx == 1;
          if (j == 1) pd.locked = tx == 3;
          break;
        case 0x45: { const u8 r[6] = {0x01, 0x02, u8(pd.mode_analog ? 1 : 0), 0x02, 0x01, 0x00}; rx = r[j]; break; }
        case 0x46:
          if (j == 0) t.sel = tx & 1;
          rx = c46[t.sel][j];
          break;
        case 0x47: { const u8 r[6] = {0, 0, 2, 0, 1, 0}; rx = r[j]; break; }
        case 0x4C:
          if (j == 0) t.sel = tx & 1;
          rx = c4c[t.sel][j];
          break;
        case 0x4D:
          rx = pd.map[j];
          pd.map[j] = tx;
          break;
        default: break;
      }
    } else if (t.cmd == 0x43) {
      rx = poll(j);
      if (j == 0 && tx == 1) pd.config = true;
    } else {
      rx = poll(j);
      if (cap && t.cmd == 0x42) {  // rumble data follows the poll command
        if (j == 0) pd.rumble_small = tx & 1;
        if (j == 1) pd.rumble_large = tx;
      }
    }
    return k != 2u + t.n;
  }

  bool card_byte(unsigned p, Txn& t, u8 tx, u8& rx, u64& extra) {
    CardState& c = card[p];
    unsigned i = t.step;
    rx = 0xFF;
    if (i == 0) {
      if (tx != 0x81 || !c.present) t.dev = Dev::None;
      return t.dev == Dev::Card;
    }
    if (i == 1) {
      t.cmd = tx;
      rx = c.flag;
      if (tx != 'R' && tx != 'W' && tx != 'S') { t.dev = Dev::None; return false; }
      return true;
    }
    if (i == 2) { rx = 0x5A; return true; }
    if (i == 3) { rx = 0x5D; return true; }
    u8* img = c.image.data();
    if (t.cmd == 'S') {
      static const u8 r[] = {0x5C, 0x5D, 0x04, 0x00, 0x00, 0x80};
      if (i - 4 >= sizeof r) { t.dev = Dev::None; return false; }
      rx = r[i - 4];
      return i - 4 != sizeof r - 1;
    }
    if (t.cmd == 'R') {
      switch (i) {
        case 4: rx = 0; t.sector = u16(tx << 8); return true;
        case 5:
          rx = u8(t.sector >> 8);
          t.sector |= tx;
          t.bad_sector = t.sector > 0x3FF;
          t.chk = u8(t.sector >> 8) ^ u8(t.sector);
          if (!t.bad_sector) std::memcpy(t.buf, img + t.sector * 128, 128);
          return true;
        case 6: rx = 0x5C; extra = kCardReadDelay; return true;
        case 7: rx = 0x5D; return true;
        case 8: rx = t.bad_sector ? 0xFF : u8(t.sector >> 8); return true;
        case 9:
          rx = t.bad_sector ? 0xFF : u8(t.sector);
          if (t.bad_sector) t.dev = Dev::None;
          return !t.bad_sector;  // Sony cards abort on a bad sector number
        default: break;
      }
      if (i < 138) {
        rx = t.buf[i - 10];
        t.chk ^= rx;
        return true;
      }
      if (i == 138) { rx = t.chk; return true; }
      if (i == 139) { rx = 0x47; return false; }
      t.dev = Dev::None;
      rx = 0xFF;
      return false;
    }
    // 'W'
    switch (i) {
      case 4: rx = 0; t.sector = u16(tx << 8); t.prev = tx; return true;
      case 5:
        rx = t.prev;
        t.sector |= tx;
        t.prev = tx;
        t.bad_sector = t.sector > 0x3FF;
        t.chk = u8(t.sector >> 8) ^ u8(t.sector);
        return true;
      default: break;
    }
    if (i < 134) {
      rx = t.prev;
      t.prev = tx;
      t.buf[i - 6] = tx;
      t.chk ^= tx;
      return true;
    }
    if (i == 134) {
      rx = t.prev;
      if (t.bad_sector) {
        t.end = 0xFF;
      } else if (tx != t.chk) {
        t.end = 0x4E;
      } else {
        t.end = 0x47;
        std::memcpy(img + t.sector * 128, t.buf, 128);
        c.dirty = true;
      }
      if (t.end == 0x47) c.flag &= ~0x0C; else c.flag |= 0x04;
      return true;
    }
    if (i == 135) { rx = 0x5C; return true; }
    if (i == 136) { rx = 0x5D; return true; }
    if (i == 137) { rx = t.end; return false; }
    t.dev = Dev::None;
    return false;
  }

  // ---- shifting ------------------------------------------------------------------------------------------------------------

  void start_byte(u64 at, u8 tx) {
    if (ack_pending) {  // the previous /ACK has not fired yet: it fires before the next byte goes out
      ack_pending = false;
      ack_end = ack_at + kAckWidth;
      if (ctrl & kAckIrq) set_irq();
    }
    busy = true;
    rx_at = at + byte_cycles();
    unsigned p = port();
    Txn& t = txn[p];
    u8 r = 0xFF;
    bool ack = false;
    u64 extra = 0;
    if (ctrl & kDtr) {
      std::lock_guard<std::mutex> lk(mu);
      if (!t.started) {
        t.started = true;
        t.dev = tx == 0x01 ? Dev::Pad : (tx == 0x81 ? Dev::Card : Dev::None);
      }
      if (t.dev == Dev::Pad) ack = pad_byte(p, t, tx, r);
      else if (t.dev == Dev::Card) ack = card_byte(p, t, tx, r, extra);
      if (t.dev != Dev::None) t.step++;
    }
    rx_byte = r;
    ack_pending = ack;
    ack_at = rx_at + kAckDelay + extra;
  }

  void advance(u64 now) {
    for (;;) {
      bool do_rx = busy && rx_at <= now;
      bool do_ack = ack_pending && ack_at <= now && (!do_rx || ack_at < rx_at);
      if (do_ack) {
        ack_pending = false;
        ack_end = ack_at + kAckWidth;
        if (ctrl & kAckIrq) set_irq();
      } else if (do_rx) {
        busy = false;
        if (rx.size() < 8) rx.push_back(rx_byte);
        unsigned thresh = 1u << ((ctrl >> 8) & 3);
        if ((ctrl & kRxIrq) && rx.size() >= thresh) set_irq();
        if (queued && (ctrl & kTxEn)) {
          queued = false;
          start_byte(rx_at, queued_tx);
        } else if (ctrl & kTxIrq) {
          set_irq();
        }
      } else {
        break;
      }
    }
  }

  void reset_txns() {
    txn[0] = Txn{};
    txn[1] = Txn{};
  }

  // ---- registers -----------------------------------------------------------------------------------------------------------

  u32 word(u32 off) {
    u64 now = m.cpu.cycles;
    advance(now);
    switch (off & ~3u) {
      case 0: {
        if (rx.empty()) return 0xFF;
        u8 v = rx.front();
        rx.erase(rx.begin());
        return v;
      }
      case 4: {
        u32 s = (queued ? 0 : 1) | (rx.empty() ? 0 : 2) | ((busy || queued) ? 0 : 4);
        if (ack_end > now || (ack_pending && ack_at <= now)) s |= 0x80;
        if (irq) s |= 0x200;
        return s;
      }
      case 8: return mode | (u32(ctrl) << 16);
      case 12: return u32(baud) << 16;
      default: return 0;
    }
  }

  void put_ctrl(u16 v) {
    if (v & kReset) {
      rx.clear();
      busy = queued = ack_pending = false;
      irq = false;
      ctrl = 0;
      mode = 0xC;
      ack_end = 0;
      reset_txns();
      return;
    }
    if (v & kAckClr) irq = false;
    u16 old = ctrl;
    ctrl = v & ~(kAckClr | kReset);
    // Dropping /DTR (or switching slot) ends the transaction on the port that was selected.
    if (!(ctrl & kDtr) || ((old ^ ctrl) & kSlot)) txn[(old & kSlot) ? 1 : 0] = Txn{};
    if (!(ctrl & kDtr)) txn[port()] = Txn{};
    if ((ctrl & kTxEn) && queued && !busy) {
      queued = false;
      start_byte(m.cpu.cycles, queued_tx);
    }
  }

  void put_tx(u8 v) {
    advance(m.cpu.cycles);
    if (busy || queued || !(ctrl & kTxEn)) {
      queued = true;
      queued_tx = v;
    } else {
      start_byte(m.cpu.cycles, v);
    }
  }

  void store(u32 off, unsigned size, u32 value) {
    advance(m.cpu.cycles);
    if (off < 4) {
      put_tx(u8(value));
      return;
    }
    // 16-bit registers: MODE at 8, CTRL at 0xA, BAUD at 0xE; sub-word writes merge with the stored value.
    auto merge = [&](u32 reg, u16 cur) -> u16 {
      u32 lo = std::max(off, reg), hi = std::min(off + size, reg + 2);
      if (lo >= hi) return cur;
      u32 v = cur;
      for (u32 b = lo; b < hi; b++) {
        u32 sh = (b - reg) * 8;
        v = (v & ~(0xFFu << sh)) | (((value >> ((b - off) * 8)) & 0xFF) << sh);
      }
      return u16(v);
    };
    bool touches_ctrl = off < 0xC && off + size > 0xA;
    if (off < 0xA && off + size > 8) mode = merge(8, mode);
    if (touches_ctrl) put_ctrl(merge(0xA, ctrl));
    if (off < 0x10 && off + size > 0xE) baud = merge(0xE, baud);
  }
};

void Sio::sync(Ar& ar) {
  Impl& s = *impl_;
  std::lock_guard<std::mutex> lk(s.mu);
  ar.tag(0x53494f31);
  // The memory cards' contents are not part of a state: loading one must never take back what the player saved since.
  ar(s.pad)(s.card[0].flag)(s.card[1].flag)(s.txn)(s.mode)(s.ctrl)(s.baud)(s.rx)(s.busy)(s.queued)(s.ack_pending)(s.queued_tx)(s.rx_byte)(s.rx_at)(s.ack_at)(s.ack_end)(s.irq);
}

Sio::Sio(Machine& machine) : impl_(new Impl(machine)) {}
Sio::~Sio() {
  flush();
  delete impl_;
}

u32 Sio::read(u32 offset, unsigned size) {
  if (offset >= 0x10) return 0;
  u32 w = impl_->word(offset);
  if (size >= 4) return w;
  u32 v = w >> ((offset & 3) * 8);
  return size == 1 ? (v & 0xFF) : (v & 0xFFFF);
}

void Sio::write(u32 offset, unsigned size, u32 value) {
  if (offset >= 0x10) return;
  impl_->store(offset, size, value);
}

void Sio::tick(u64 now) { impl_->advance(now); }

void Sio::set_pad(unsigned port, u16 buttons, u8 rx, u8 ry, u8 lx, u8 ly, bool analog) {
  if (port > 1) return;
  std::lock_guard<std::mutex> lk(impl_->mu);
  PadState& p = impl_->pad[port];
  p.present = true;
  // A DualShock powers up in digital mode (id 0x41, analog LED off) like on the console: only a game that sends the configuration commands
  // (0x43/0x44) switches it to analog. A library written for the digital pad (PsyQ before the DualShock) recognises nothing else.
  if (!analog) { p.mode_analog = false; p.config = false; }
  p.analog_cap = analog;
  p.buttons = buttons;
  p.sticks[0] = rx; p.sticks[1] = ry; p.sticks[2] = lx; p.sticks[3] = ly;
}

bool Sio::pad_rumble(unsigned port, u8& small_motor, u8& large_motor) const {
  if (port > 1) return false;
  std::lock_guard<std::mutex> lk(impl_->mu);
  const PadState& p = impl_->pad[port];
  small_motor = p.rumble_small;
  large_motor = p.rumble_large;
  return p.present && p.analog_cap;
}

namespace {
bool write_file(const std::string& path, const std::vector<u8>& img) {
  std::string tmp = path + ".tmp";
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(reinterpret_cast<const char*>(img.data()), std::streamsize(img.size()));
    if (!f) return false;
  }
  std::error_code ec;
  std::filesystem::rename(tmp, path, ec);
  return !ec;
}
}  // namespace

bool Sio::set_memcard(unsigned port, const std::string& path) {
  if (port > 1) return false;
  flush();
  std::lock_guard<std::mutex> lk(impl_->mu);
  CardState& c = impl_->card[port];
  c = CardState{};
  if (path.empty()) return true;
  std::error_code ec;
  if (std::filesystem::exists(path, ec)) {
    std::ifstream f(path, std::ios::binary);
    std::vector<u8> img((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (!f.eof() && !f.good()) return false;
    if (img.size() != kCardSize) return false;
    c.image = std::move(img);
  } else {
    format_card(c.image);
    c.dirty = !write_file(path, c.image);  // stays dirty (retried by flush) when the location is not writable yet
  }
  c.path = path;
  c.present = true;
  return true;
}

u8* Sio::memcard_image(unsigned port) {
  if (port > 1 || !impl_->card[port].present) return nullptr;
  return impl_->card[port].image.data();
}

void Sio::memcard_dirty(unsigned port) {
  if (port <= 1) impl_->card[port].dirty = true;
}

void Sio::flush() {
  std::lock_guard<std::mutex> lk(impl_->mu);
  for (CardState& c : impl_->card) {
    if (c.present && c.dirty && write_file(c.path, c.image)) c.dirty = false;
  }
}

}  // namespace ps1rt
