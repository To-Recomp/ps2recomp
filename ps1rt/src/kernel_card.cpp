// SPDX-License-Identifier: GPL-3.0-or-later
// Memory cards and the file API. The BIOS file functions (open/read/write/close/lseek/firstfile2/nextfile/erase/undelete/format/rename)
// dispatch through the device control blocks to the device functions A(5Bh..6Eh) exactly as the retail kernel does, so a game that hooks
// a DCB entry (some patch firstfile2) still works. The "bu" device works directly on Machine::sio.memcard_image() with the real card
// layout: header frame, 15 directory frames, broken sector list, and files as chains of 8 KiB blocks.
//
// The card functions (_card_info/_card_load/_card_read/_card_write) are asynchronous: they return at once and complete one video frame
// later by delivering the events a game opened: _card_info and _card_load the software ones (class 0xF4000001: EvSwIOE, EvSwERROR,
// EvSwTIMOUT, EvSwNEW), _card_read and _card_write the sector level ones (class 0xF0000011: EvSpIOE, ...). The completion runs when kernel
// code next sees the clock pass the deadline (interrupts, BIOS calls, the waiting functions).
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "kernel_impl.hpp"

namespace ps1rt {

namespace {

constexpr u32 kCardBytes = 128 * 1024, kFrame = 128, kBlock = 0x2000;
constexpr u64 kCardLatency = kCyclesPerFrame60;  // the BIOS handles one sector per video frame at best
constexpr u64 kCardFormatLatency = 240 * kCyclesPerFrame60;  // a format of the whole card takes about four seconds

enum Errno : u32 { kErrNotFound = 2, kErrBadHandle = 9, kErrGeneral = 0x10, kErrExists = 0x11, kErrOtherDevice = 0x12, kErrNoDevice = 0x13,
                   kErrAlign = 0x16, kErrNoHandle = 0x18, kErrNoBlocks = 0x1c };

// ---- card layout -----------------------------------------------------------------------------------------------------------------------
u8* frame_at(u8* img, unsigned f) { return img + f * kFrame; }

void seal(u8* fr) {
  u8 x = 0;
  for (unsigned i = 0; i < 127; ++i) x ^= fr[i];
  fr[127] = x;
}

u32 get_le32(const u8* p) {
  u32 v;
  std::memcpy(&v, p, 4);
  return v;
}
void put_le32(u8* p, u32 v) { std::memcpy(p, &v, 4); }
u16 get_le16(const u8* p) { return static_cast<u16>(p[0] | (p[1] << 8)); }
void put_le16(u8* p, u16 v) {
  p[0] = static_cast<u8>(v);
  p[1] = static_cast<u8>(v >> 8);
}

bool is_formatted(const u8* img) { return img[0] == 'M' && img[1] == 'C'; }

// What the BIOS writes when it formats a card: the header frame, 15 free directory frames, an empty broken sector list, the (unused)
// replacement frames and the write test frame.
void format_card(u8* img) {
  std::memset(img, 0, kBlock);
  img[0] = 'M';
  img[1] = 'C';
  seal(img);
  for (unsigned f = 1; f <= 15; ++f) {
    u8* fr = frame_at(img, f);
    put_le32(fr, 0xa0);
    put_le16(fr + 8, 0xffff);
    seal(fr);
  }
  for (unsigned f = 16; f <= 35; ++f) {
    u8* fr = frame_at(img, f);
    std::memset(fr, 0xff, 4);
    put_le16(fr + 8, 0xffff);
    seal(fr);
  }
  for (unsigned f = 36; f <= 62; ++f) std::memset(frame_at(img, f), 0xff, kFrame);
  u8* test = frame_at(img, 63);
  test[0] = 'M';
  test[1] = 'C';
  seal(test);
}

// A file name pattern: '?' matches one character, '*' ends the comparison (everything after it is ignored), and, as the retail kernel
// does, a '?' that meets the end of the stored name ends the comparison too.
bool name_matches(const u8* stored, const std::string& pattern) {
  for (unsigned i = 0; i < 20; ++i) {
    const char p = i < pattern.size() ? pattern[i] : '\0';
    if (p == '*') return true;
    if (p == '?') {
      if (stored[i] == 0) return true;
      continue;
    }
    if (static_cast<u8>(p) != stored[i]) return false;
    if (!p) return true;
  }
  return true;
}

std::vector<unsigned> block_chain(const u8* img, unsigned first) {
  std::vector<unsigned> chain;
  unsigned b = first;
  while (b >= 1 && b <= 15 && chain.size() < 15) {
    chain.push_back(b);
    const u16 next = get_le16(img + b * kFrame + 8);
    if (next == 0xffff) break;
    b = static_cast<unsigned>(next) + 1u;
  }
  return chain;
}

bool is_free_state(u32 state) { return (state & 0xf0) == 0xa0; }

// First directory frame holding a file (state 0x51, or also a deleted one, 0xA1, in "find deleted" mode) that matches `pattern`,
// starting the scan at frame `from`; 0 when there is none.
unsigned find_entry(const u8* img, const std::string& pattern, unsigned from, bool include_deleted) {
  for (unsigned f = std::max(from, 1u); f <= 15; ++f) {
    const u8* fr = img + f * kFrame;
    const u32 state = get_le32(fr);
    if ((state == 0x51 || (include_deleted && state == 0xa1)) && name_matches(fr + 0x0a, pattern)) return f;
  }
  return 0;
}

std::string path_name(const std::string& path) {
  std::string s = path;
  while (!s.empty() && (s[0] == '\\' || s[0] == '/')) s.erase(0, 1);
  return s;
}

struct Device {
  std::string name;
  u32 port = 0;
  std::size_t colon = 0;
  bool ok = false;
};

// "bu00:" -> device "bu", port 0x00: the device name is followed by a hexadecimal port number.
Device parse_device(const std::string& s) {
  Device d;
  const std::size_t colon = s.find(':');
  if (colon == std::string::npos) return d;
  std::string head = s.substr(0, colon);
  std::size_t digits = 0;
  while (digits < head.size() && std::isxdigit(static_cast<unsigned char>(head[head.size() - 1 - digits]))) ++digits;
  digits = std::min<std::size_t>(digits, 8);
  // The device name must keep at least its first character ("bu" in "bu00"); "cdrom" ends in a non-hex letter.
  if (digits >= head.size()) digits = head.size() - 1;
  d.name = head.substr(0, head.size() - digits);
  d.port = digits ? static_cast<u32>(std::strtoul(head.substr(head.size() - digits).c_str(), nullptr, 16)) : 0;
  d.colon = colon;
  d.ok = !d.name.empty();
  return d;
}

constexpr u32 kFcbSize = 0x2c, kDcbSize = 0x50;
u32 fcb_base() { return kmem::kKseg0 | kmem::kFcb; }
u32 dcb_base() { return kmem::kKseg0 | kmem::kDcb; }

u32 find_dcb(Cpu& c, const std::string& name) {
  for (unsigned i = 0; i < 10; ++i) {
    const u32 d = dcb_base() + i * kDcbSize;
    if (const u32 n = rd32(c, d))
      if (read_cstr(c, n, 32) == name) return d;
  }
  return 0;
}

u32 free_fcb(Cpu& c) {
  for (unsigned i = 2; i < 16; ++i)
    if (rd32(c, fcb_base() + i * kFcbSize) == 0) return fcb_base() + i * kFcbSize;
  return 0;
}

u32 fcb_of(Cpu& c, u32 fd) {
  if (fd >= 16) return 0;
  const u32 f = fcb_base() + fd * kFcbSize;
  return rd32(c, f) ? f : 0;
}

}  // namespace

u8* KernelState::card_image(unsigned slot) { return m.sio.memcard_image(slot); }
void KernelState::card_dirty(unsigned slot) { m.sio.memcard_dirty(slot); }

// ---- low level card operations -----------------------------------------------------------------------------------------------------
void KernelState::card_issue(Cpu& c, unsigned kind, u32 port, u32 sector, u32 addr, u32& result) {
  const unsigned slot = (port >> 4) & 1;
  if ((kind == 3 || kind == 4) && sector > 0x400) {  // the retail check accepts 0x400, which is beyond the card: that completes in error
    result = 0;
    return;
  }
  card_ops.erase(std::remove_if(card_ops.begin(), card_ops.end(), [&](const CardOp& o) { return o.slot == slot && o.kind <= 4; }), card_ops.end());
  CardOp op;
  op.due = c.cycles + kCardLatency;
  op.kind = kind;
  op.slot = slot;
  op.sector = sector;
  op.addr = addr;
  card_ops.push_back(op);
  card_status[slot] = kind == 3 ? 2 : kind == 4 ? 4 : 8;
  card_last_slot = slot;
  result = 1;
}

void KernelState::card_complete(Cpu& c, const CardOp& op) {
  const unsigned slot = op.slot;
  if (op.kind == 7) {  // format finished: the sector writes of the BIOS's own format signal the hardware events a game has open
    ev_deliver(c, kev::kClassCard, op.addr);
    return;
  }
  if (op.kind == 5 || op.kind == 6) {  // asynchronous file read/write finished (the data was moved when the call was made)
    const u32 spec = op.kind == 5 ? kev::kSpecOk : kev::kSpecError;
    ev_deliver(c, op.sector, spec);  // "card file handle (x = fd)"
    ev_deliver(c, kev::kClassCardSw, spec);
    return;
  }
  u8* img = card_image(slot);
  // _card_info and _card_load report through the "software" card events (class F4000001, what libcard's EvSw* open); the sector level
  // _card_read and _card_write through the hardware ones (class F0000011, EvSp*).
  const bool software = op.kind == 1 || op.kind == 2;
  u32 spec = kev::kSpecOk;
  u32 status = 1;
  if (!img) {
    spec = kev::kSpecTimeout;
    status = 0x11;
  } else if (op.kind == 2) {
    // _card_load reads the "MC" id with the changed flag ignored; an unformatted card is reported as "new".
    if (!is_formatted(img)) {
      spec = kev::kSpecNew;
      status = 0x21;
    }
  } else if (op.kind == 1) {
    if (card_new[slot]) {
      spec = kev::kSpecNew;
      status = 0x21;
    }
  } else {
    const bool ignore = card_ignore_new;
    card_ignore_new = false;
    if (card_new[slot] && !ignore) {
      spec = kev::kSpecNew;
      status = 0x21;
    } else if (op.sector >= kCardBytes / kFrame) {
      spec = kev::kSpecError;
      status = 0x21;
    } else if (op.kind == 3) {
      write_bytes(c, op.addr, img + op.sector * kFrame, kFrame);
    } else {
      // The "write test" the BIOS uses to clear the changed flag (sector 0x3f, no source) leaves the test frame as it is.
      if (!(op.sector == 0x3f && op.addr == 0)) {
        read_bytes(c, op.addr, img + op.sector * kFrame, kFrame);
        card_dirty(slot);
      }
      card_new[slot] = false;
    }
  }
  card_status[slot] = status;
  ev_deliver(c, software ? kev::kClassCardSw : kev::kClassCard, spec);
}

// ---- file system --------------------------------------------------------------------------------------------------------------------
namespace {

// Creates a file of `blocks` blocks; returns its first block (directory frame) or 0 with *err set.
unsigned create_file(u8* img, const std::string& name, unsigned blocks, u32* err) {
  if (blocks < 1 || blocks > 15) {
    *err = kErrNoBlocks;
    return 0;
  }
  if (find_entry(img, name, 1, false)) {
    *err = kErrExists;
    return 0;
  }
  std::vector<unsigned> free_blocks;
  for (unsigned f = 1; f <= 15 && free_blocks.size() < blocks; ++f)
    if (is_free_state(get_le32(frame_at(img, f)))) free_blocks.push_back(f);
  if (free_blocks.size() < blocks) {
    *err = kErrNoBlocks;
    return 0;
  }
  for (unsigned i = 0; i < blocks; ++i) {
    u8* fr = frame_at(img, free_blocks[i]);
    std::memset(fr, 0, kFrame);
    put_le32(fr, blocks == 1 ? 0x51 : i == 0 ? 0x51 : i + 1 == blocks ? 0x53 : 0x52);
    put_le16(fr + 8, i + 1 < blocks ? static_cast<u16>(free_blocks[i + 1] - 1) : 0xffff);
    if (i == 0) {
      put_le32(fr + 4, blocks * kBlock);
      std::strncpy(reinterpret_cast<char*>(fr + 0x0a), name.c_str(), 20);
    }
    seal(fr);
  }
  return free_blocks[0];
}

void delete_file(u8* img, unsigned first) {
  for (unsigned b : block_chain(img, first)) {
    u8* fr = frame_at(img, b);
    put_le32(fr, (get_le32(fr) & ~0xf0u) | 0xa0u);  // 0x51/52/53 -> 0xA1/A2/A3
    seal(fr);
  }
}

bool undelete_file(u8* img, unsigned first) {
  const std::vector<unsigned> chain = block_chain(img, first);
  for (unsigned i = 0; i < chain.size(); ++i) {
    const u32 want = chain.size() == 1 ? 0xa1 : i == 0 ? 0xa1 : i + 1 == chain.size() ? 0xa3 : 0xa2;
    if (get_le32(frame_at(img, chain[i])) != want) return false;  // a block was reused by another file
  }
  for (unsigned i = 0; i < chain.size(); ++i) {
    u8* fr = frame_at(img, chain[i]);
    put_le32(fr, chain.size() == 1 ? 0x51 : i == 0 ? 0x51 : i + 1 == chain.size() ? 0x53 : 0x52);
    seal(fr);
  }
  return true;
}

// Fills a 0x28-byte direntry from directory frame `f`.
void fill_direntry(Cpu& c, u32 dst, const u8* img, unsigned f) {
  const u8* fr = img + f * kFrame;
  u8 e[0x28] = {};
  std::memcpy(e, fr + 0x0a, 20);
  e[0x13] = 0;
  put_le32(e + 0x14, get_le32(fr) & 0xf0);
  put_le32(e + 0x18, get_le32(fr + 4));
  put_le32(e + 0x20, f);
  write_bytes(c, dst, e, sizeof e);
}

}  // namespace

u32 KernelState::card_fs_open(Cpu& c, u32 fcb, u32 path, u32 mode) {
  const u32 port = rd32(c, fcb + 4);
  const unsigned slot = (port >> 4) & 1;
  u8* img = (port & 0xf) ? nullptr : card_image(slot);
  if (!img || !is_formatted(img)) {
    wr32(c, fcb + 0x18, kErrGeneral);
    return 0;
  }
  const std::string name = path_name(read_cstr(c, path, 64));
  if (mode & 0x200) {  // create
    u32 err = 0;
    const unsigned first = create_file(img, name, mode >> 16, &err);
    if (!first) {
      wr32(c, fcb + 0x18, err);
      return 0;
    }
    card_dirty(slot);
    wr32(c, fcb + 0x20, (mode >> 16) * kBlock);
    wr32(c, fcb + 0x24, first);
  } else {
    const unsigned first = find_entry(img, name, 1, false);
    if (!first) {
      wr32(c, fcb + 0x18, kErrNotFound);
      return 0;
    }
    wr32(c, fcb + 0x20, get_le32(frame_at(img, first) + 4));
    wr32(c, fcb + 0x24, first);
  }
  wr32(c, fcb + 0x10, 0);
  return 1;
}

namespace {

// The device functions A(65h..6Eh) of the memory card device. Arguments as in the DCB documentation.
void card_open(KernelState& k, Cpu& c) { c.r[2] = k.card_fs_open(c, c.r[4], c.r[5], c.r[6]); }

bool transfer_ok(Cpu& c, u32 fcb, u32 len, u32 pos, u32 size) {
  if ((len & 0x7f) || (pos & 0x7f) || pos >= size) {
    wr32(c, fcb + 0x18, kErrAlign);
    return false;
  }
  return true;
}

void card_rw(KernelState& k, Cpu& c, bool write) {
  const u32 fcb = c.r[4], buf = c.r[5], len = c.r[6];
  const u32 pos = rd32(c, fcb + 0x10), size = rd32(c, fcb + 0x20), first = rd32(c, fcb + 0x24);
  const u32 port = rd32(c, fcb + 4);
  const unsigned slot = (port >> 4) & 1;
  const bool async = (rd32(c, fcb) & 0x8000) != 0;
  const u32 fd = rd32(c, fcb + 0x28);
  u8* img = (port & 0xf) ? nullptr : k.card_image(slot);
  auto fail = [&](u32 err) {
    wr32(c, fcb + 0x18, err);
    if (async) {
      CardOp op;
      op.due = c.cycles + kCardLatency;
      op.kind = 6;
      op.slot = slot;
      op.sector = fd;
      k.card_ops.push_back(op);
    }
    c.r[2] = 0xffffffffu;
  };
  if (!img || !is_formatted(img)) return fail(kErrGeneral);
  if (!transfer_ok(c, fcb, len, pos, size)) return fail(kErrAlign);
  const std::vector<unsigned> chain = block_chain(img, first);
  const u32 n = std::min(len, size - pos);
  for (u32 off = 0; off < n; off += kFrame) {
    const u32 p = pos + off, index = p / kBlock;
    if (index >= chain.size()) return fail(kErrGeneral);
    u8* src = img + chain[index] * kBlock + (p % kBlock);
    if (write) {
      read_bytes(c, buf + off, src, kFrame);
    } else {
      write_bytes(c, buf + off, src, kFrame);
    }
  }
  if (write) {
    k.card_dirty(slot);
    k.card_new[slot] = false;  // a successful sector write clears the card's changed flag
  }
  wr32(c, fcb + 0x10, pos + n);
  if (async) {
    CardOp op;
    op.due = c.cycles + kCardLatency;
    op.kind = 5;
    op.slot = slot;
    op.sector = fd;
    k.card_ops.push_back(op);
  }
  c.r[2] = n;
}

void card_firstfile(KernelState& k, Cpu& c) {
  const u32 fcb = c.r[4], direntry = c.r[6];
  const u32 port = rd32(c, fcb + 4);
  u8* img = (port & 0xf) ? nullptr : k.card_image((port >> 4) & 1);
  if (!img || !is_formatted(img)) {
    wr32(c, fcb + 0x18, kErrGeneral);
    c.r[2] = 0;
    return;
  }
  k.search_pattern = path_name(read_cstr(c, c.r[5], 64));
  if (k.search_pattern.empty()) k.search_pattern = "*";
  wr32(c, fcb + 0x10, 1);
  const unsigned f = find_entry(img, k.search_pattern, 1, k.card_find_mode != 0);
  if (!f) {
    c.r[2] = 0;
    return;
  }
  wr32(c, fcb + 0x10, f + 1);
  fill_direntry(c, direntry, img, f);
  c.r[2] = direntry;
}

void card_nextfile(KernelState& k, Cpu& c) {
  const u32 fcb = c.r[4], direntry = c.r[5];
  const u32 port = rd32(c, fcb + 4);
  u8* img = (port & 0xf) ? nullptr : k.card_image((port >> 4) & 1);
  c.r[2] = 0;
  if (!img || !is_formatted(img)) return;
  const unsigned f = find_entry(img, k.search_pattern, rd32(c, fcb + 0x10), k.card_find_mode != 0);
  if (!f) {
    wr32(c, fcb + 0x10, 16);
    return;
  }
  wr32(c, fcb + 0x10, f + 1);
  fill_direntry(c, direntry, img, f);
  c.r[2] = direntry;
}

void card_erase(KernelState& k, Cpu& c, bool undelete) {
  const u32 fcb = c.r[4];
  const u32 port = rd32(c, fcb + 4);
  const unsigned slot = (port >> 4) & 1;
  u8* img = (port & 0xf) ? nullptr : k.card_image(slot);
  c.r[2] = 0;
  if (!img || !is_formatted(img)) {
    wr32(c, fcb + 0x18, kErrGeneral);
    return;
  }
  const std::string name = path_name(read_cstr(c, c.r[5], 64));
  if (undelete) {
    for (unsigned f = 1; f <= 15; ++f) {
      const u8* fr = frame_at(img, f);
      if (get_le32(fr) == 0xa1 && name_matches(fr + 0x0a, name)) {
        if (!undelete_file(img, f)) {
          wr32(c, fcb + 0x18, kErrNoBlocks);
          return;
        }
        k.card_dirty(slot);
        c.r[2] = 1;
        return;
      }
    }
    wr32(c, fcb + 0x18, kErrNotFound);
    return;
  }
  const unsigned f = find_entry(img, name, 1, false);
  if (!f) {
    wr32(c, fcb + 0x18, kErrNotFound);
    return;
  }
  delete_file(img, f);
  k.card_dirty(slot);
  c.r[2] = 1;
}

void card_rename(KernelState& k, Cpu& c) {
  const u32 fcb = c.r[4];
  const u32 port = rd32(c, fcb + 4);
  const unsigned slot = (port >> 4) & 1;
  u8* img = (port & 0xf) ? nullptr : k.card_image(slot);
  c.r[2] = 0;
  if (!img || !is_formatted(img)) {
    wr32(c, fcb + 0x18, kErrGeneral);
    return;
  }
  const std::string from = path_name(read_cstr(c, c.r[5], 64)), to = path_name(read_cstr(c, c.r[7], 64));
  const unsigned f = find_entry(img, from, 1, false);
  if (!f) {
    wr32(c, fcb + 0x18, kErrNotFound);
    return;
  }
  if (find_entry(img, to, 1, false)) {
    wr32(c, fcb + 0x18, kErrExists);
    return;
  }
  u8* fr = frame_at(img, f);
  std::memset(fr + 0x0a, 0, 21);
  std::strncpy(reinterpret_cast<char*>(fr + 0x0a), to.c_str(), 20);
  seal(fr);
  k.card_dirty(slot);
  c.r[2] = 1;
}

void card_format(KernelState& k, Cpu& c) {
  const u32 fcb = c.r[4];
  const u32 port = rd32(c, fcb + 4);
  const unsigned slot = (port >> 4) & 1;
  u8* img = (port & 0xf) ? nullptr : k.card_image(slot);
  // The retail format writes every sector of the card through the card interrupt, which signals the hardware events (class F0000011) as
  // each completes; a game that formats and then waits for EvSpIOE / EvSpTIMOUT (Tales of Phantasia does) hangs when none arrives. The
  // data is in place at once, the event follows after the time the BIOS needs for the card (a few seconds).
  CardOp op;
  op.kind = 7;
  op.slot = slot;
  if (!img) {
    wr32(c, fcb + 0x18, kErrGeneral);
    c.r[2] = 0;
    op.due = c.cycles + kCardLatency;
    op.addr = kev::kSpecTimeout;
    k.card_ops.push_back(op);
    return;
  }
  format_card(img);
  k.card_dirty(slot);
  k.card_new[slot] = false;
  c.r[2] = 1;
  op.due = c.cycles + kCardFormatLatency;
  op.addr = kev::kSpecOk;
  k.card_ops.push_back(op);
}

// Generic file functions: resolve device and handle, then call the device function through its DCB entry.
struct Resolved {
  u32 dcb = 0, port = 0, path = 0;
};

bool resolve(KernelState& k, Cpu& c, u32 name_addr, Resolved& r) {
  const std::string s = read_cstr(c, name_addr, 128);
  const Device d = parse_device(s);
  if (!d.ok) {
    k.errno_ = kErrNoDevice;
    return false;
  }
  r.dcb = find_dcb(c, d.name);
  if (!r.dcb) {
    k.errno_ = kErrNoDevice;
    return false;
  }
  r.port = d.port;
  r.path = name_addr + static_cast<u32>(d.colon) + 1;
  return true;
}

void setup_fcb(Cpu& c, u32 fcb, u32 index_or_zero, const Resolved& r, u32 mode) {
  wr32(c, fcb, mode);
  wr32(c, fcb + 4, r.port);
  wr32(c, fcb + 8, 0);
  wr32(c, fcb + 0xc, 0);
  wr32(c, fcb + 0x10, 0);
  wr32(c, fcb + 0x14, rd32(c, r.dcb + 4));
  wr32(c, fcb + 0x18, 0);
  wr32(c, fcb + 0x1c, r.dcb);
  wr32(c, fcb + 0x20, 0);
  wr32(c, fcb + 0x24, 0);
  (void)index_or_zero;
}

void call_device(Cpu& c, u32 dcb, u32 slot, u32 a0, u32 a1, u32 a2, u32 a3) {
  c.r[4] = a0;
  c.r[5] = a1;
  c.r[6] = a2;
  c.r[7] = a3;
  const u32 fn = rd32(c, dcb + slot);
  call(c, fn);
}

// Runs `slot` of the device named by `name_addr` on a temporary file control block (erase, undelete, format, cd, ...).
u32 with_temp_fcb(KernelState& k, Cpu& c, u32 name_addr, u32 dcb_slot, u32 a2_extra, bool pass_path) {
  Resolved r;
  if (!resolve(k, c, name_addr, r)) return 0;
  const u32 fn = rd32(c, r.dcb + dcb_slot);
  if (!fn) {
    k.errno_ = kErrNoDevice;
    return 0;
  }
  const u32 fcb = free_fcb(c);
  if (!fcb) {
    k.errno_ = kErrNoHandle;
    return 0;
  }
  setup_fcb(c, fcb, 0, r, 1);
  call_device(c, r.dcb, dcb_slot, fcb, pass_path ? r.path : 0, a2_extra, 0);
  const u32 result = c.r[2];
  if (!result) k.errno_ = rd32(c, fcb + 0x18);
  wr32(c, fcb, 0);
  return result;
}

void def_file_api(KernelState& k) {
  // open(name, mode)
  k.def2(0, 0x00, 1, 0x32, "open", [](KernelState& k, Cpu& c) {
    Resolved r;
    const u32 mode = c.r[5];
    if (!resolve(k, c, c.r[4], r)) {
      c.r[2] = 0xffffffffu;
      return;
    }
    u32 fcb = 0, fd = 0;
    for (unsigned i = 2; i < 16 && !fcb; ++i) {
      const u32 f = fcb_base() + i * kFcbSize;
      if (rd32(c, f) == 0) {
        fcb = f;
        fd = i;
      }
    }
    if (!fcb) {
      k.errno_ = kErrNoHandle;
      c.r[2] = 0xffffffffu;
      return;
    }
    setup_fcb(c, fcb, fd, r, mode ? mode : 1);
    call_device(c, r.dcb, 0x14, fcb, r.path, mode, 0);
    if (c.r[2] == 0) {
      k.errno_ = rd32(c, fcb + 0x18);
      wr32(c, fcb, 0);
      c.r[2] = 0xffffffffu;
      return;
    }
    c.r[2] = fd;
  });
  k.def2(0, 0x01, 1, 0x33, "lseek", [](KernelState& k, Cpu& c) {
    const u32 fcb = fcb_of(c, c.r[4]);
    if (!fcb) {
      k.errno_ = kErrBadHandle;
      c.r[2] = 0xffffffffu;
      return;
    }
    const s32 off = static_cast<s32>(c.r[5]);
    u32 pos = rd32(c, fcb + 0x10);
    switch (c.r[6]) {
      case 0: pos = static_cast<u32>(off); break;
      case 1: pos += static_cast<u32>(off); break;
      case 2: pos = rd32(c, fcb + 0x20) + static_cast<u32>(off); break;  // the retail kernel gets this wrong; the intended meaning is used
      default:
        k.errno_ = kErrAlign;
        c.r[2] = 0xffffffffu;
        return;
    }
    wr32(c, fcb + 0x10, pos);
    c.r[2] = pos;
  });
  auto io = [](bool write) {
    return write ? +[](KernelState& k, Cpu& c) {
      const u32 fd = c.r[4], fcb = fcb_of(c, fd);
      if (!fcb) {
        k.errno_ = kErrBadHandle;
        c.r[2] = 0xffffffffu;
        return;
      }
      const u32 dcb = rd32(c, fcb + 0x1c);
      if (fd == 1 || !rd32(c, dcb + 0x28)) {  // the console: text goes to stderr
        std::string s;
        for (u32 i = 0; i < c.r[6] && i < 0x10000; ++i) s.push_back(static_cast<char>(rd8(c, c.r[5] + i)));
        k.put_text(s);
        c.r[2] = c.r[6];
        return;
      }
      call_device(c, dcb, 0x28, fcb, c.r[5], c.r[6], 0);
      if (static_cast<s32>(c.r[2]) < 0) k.errno_ = rd32(c, fcb + 0x18);
    } : +[](KernelState& k, Cpu& c) {
      const u32 fd = c.r[4], fcb = fcb_of(c, fd);
      if (!fcb) {
        k.errno_ = kErrBadHandle;
        c.r[2] = 0xffffffffu;
        return;
      }
      const u32 dcb = rd32(c, fcb + 0x1c);
      if (!rd32(c, dcb + 0x24)) {  // the console has no input
        c.r[2] = 0;
        return;
      }
      call_device(c, dcb, 0x24, fcb, c.r[5], c.r[6], 0);
      if (static_cast<s32>(c.r[2]) < 0) k.errno_ = rd32(c, fcb + 0x18);
    };
  };
  k.def2(0, 0x02, 1, 0x34, "read", io(false));
  k.def2(0, 0x03, 1, 0x35, "write", io(true));
  k.def2(0, 0x04, 1, 0x36, "close", [](KernelState& k, Cpu& c) {
    const u32 fd = c.r[4], fcb = fcb_of(c, fd);
    if (!fcb) {
      k.errno_ = kErrBadHandle;
      c.r[2] = 0xffffffffu;
      return;
    }
    const u32 dcb = rd32(c, fcb + 0x1c);
    if (dcb && rd32(c, dcb + 0x1c)) call_device(c, dcb, 0x1c, fcb, 0, 0, 0);
    wr32(c, fcb, 0);
    c.r[2] = fd;
  });
  k.def2(0, 0x05, 1, 0x37, "ioctl", [](KernelState& k, Cpu& c) {  // only the console has ioctl commands
    k.errno_ = kErrAlign;
    c.r[2] = 0xffffffffu;
  });
  k.def2(0, 0x07, 1, 0x39, "isatty", [](KernelState&, Cpu& c) {
    const u32 fcb = fcb_of(c, c.r[4]);
    c.r[2] = fcb ? (rd32(c, fcb + 0x14) >> 1) & 1 : 0;
  });
  k.def2(0, 0x08, 1, 0x3a, "getc", [](KernelState& k, Cpu& c) {
    const u32 sp = c.r[29] - 8;
    c.r[5] = sp;
    c.r[6] = 1;
    const u32 fd = c.r[4];
    k.tab[1][0x34].fn(k, c);
    c.r[2] = c.r[2] == 1 ? static_cast<u32>(static_cast<s8>(rd8(c, sp))) : 0xffffffffu;
    (void)fd;
  });
  k.def2(0, 0x09, 1, 0x3b, "putc", [](KernelState& k, Cpu& c) {
    const u32 sp = c.r[29] - 8, ch = c.r[4];
    wr8(c, sp, static_cast<u8>(ch));
    c.r[4] = c.r[5];
    c.r[5] = sp;
    c.r[6] = 1;
    k.tab[1][0x35].fn(k, c);
  });
  k.def(1, 0x40, "cd", [](KernelState& k, Cpu& c) { c.r[2] = with_temp_fcb(k, c, c.r[4], 0x40, 0, true); });
  k.def(1, 0x41, "format", [](KernelState& k, Cpu& c) { c.r[2] = with_temp_fcb(k, c, c.r[4], 0x3c, 0, false); });
  k.def(1, 0x45, "erase", [](KernelState& k, Cpu& c) { c.r[2] = with_temp_fcb(k, c, c.r[4], 0x2c, 0, true); });
  k.def(1, 0x46, "undelete", [](KernelState& k, Cpu& c) { c.r[2] = with_temp_fcb(k, c, c.r[4], 0x30, 0, true); });
  k.def(1, 0x44, "rename", [](KernelState& k, Cpu& c) {
    Resolved a, b;
    const u32 old_name = c.r[4], new_name = c.r[5];
    if (!resolve(k, c, old_name, a) || !resolve(k, c, new_name, b)) {
      c.r[2] = 0;
      return;
    }
    if (a.dcb != b.dcb || a.port != b.port) {
      k.errno_ = kErrOtherDevice;
      c.r[2] = 0;
      return;
    }
    const u32 fcb = free_fcb(c);
    if (!fcb) {
      k.errno_ = kErrNoHandle;
      c.r[2] = 0;
      return;
    }
    setup_fcb(c, fcb, 0, a, 1);
    call_device(c, a.dcb, 0x44, fcb, a.path, fcb, b.path);
    if (!c.r[2]) k.errno_ = rd32(c, fcb + 0x18);
    wr32(c, fcb, 0);
  });
  k.def(1, 0x42, "firstfile2", [](KernelState& k, Cpu& c) {
    Resolved r;
    const u32 direntry = c.r[5];
    if (!resolve(k, c, c.r[4], r)) {
      c.r[2] = 0;
      return;
    }
    // The retail kernel keeps one "search FCB": picked at the first call and reused afterwards without being marked as allocated.
    if (!k.search_fcb) k.search_fcb = free_fcb(c);
    if (!k.search_fcb) {
      k.errno_ = kErrNoHandle;
      c.r[2] = 0;
      return;
    }
    const u32 fcb = k.search_fcb;
    const u32 status = rd32(c, fcb);
    setup_fcb(c, fcb, 0, r, status);
    if (!rd32(c, r.dcb + 0x34)) {
      c.r[2] = 0;
      return;
    }
    call_device(c, r.dcb, 0x34, fcb, r.path, direntry, 0);
  });
  k.def(1, 0x43, "nextfile", [](KernelState& k, Cpu& c) {
    const u32 direntry = c.r[4], fcb = k.search_fcb;
    if (!fcb) {
      c.r[2] = 0;
      return;
    }
    const u32 dcb = rd32(c, fcb + 0x1c);
    if (!dcb || !rd32(c, dcb + 0x38)) {
      c.r[2] = 0;
      return;
    }
    call_device(c, dcb, 0x38, fcb, direntry, 0, 0);
  });
  k.def(1, 0x54, "_get_errno", [](KernelState& k, Cpu& c) { c.r[2] = k.errno_; });
  k.def(1, 0x55, "_get_error", [](KernelState&, Cpu& c) {
    const u32 fcb = fcb_of(c, c.r[4]);
    c.r[2] = fcb ? rd32(c, fcb + 0x18) : 0xffffffffu;
  });
  k.def(1, 0x59, "testdevice", [](KernelState& k, Cpu& c) {
    Resolved r;
    c.r[2] = resolve(k, c, c.r[4], r) ? 1 : 0;
  });
  k.def(2, 0x1a, "set_card_find_mode", [](KernelState& k, Cpu& c) { k.card_find_mode = c.r[4]; });
  k.def(2, 0x1d, "get_card_find_mode", [](KernelState& k, Cpu& c) { c.r[2] = k.card_find_mode; });

  // Device control functions A(5Bh..6Fh): the memory card device and the console.
  k.def(0, 0x5b, "dev_tty_init", [](KernelState&, Cpu& c) { c.r[2] = 0; });
  k.def(0, 0x5c, "dev_tty_open", [](KernelState&, Cpu& c) { c.r[2] = 1; });
  k.def(0, 0x5d, "dev_tty_in_out", [](KernelState&, Cpu& c) { c.r[2] = 0; });
  k.def(0, 0x5e, "dev_tty_ioctl", [](KernelState&, Cpu& c) { c.r[2] = 0; });
  k.def(0, 0x65, "dev_card_open", card_open);
  k.def(0, 0x66, "dev_card_read", [](KernelState& k, Cpu& c) { card_rw(k, c, false); });
  k.def(0, 0x67, "dev_card_write", [](KernelState& k, Cpu& c) { card_rw(k, c, true); });
  k.def(0, 0x68, "dev_card_close", [](KernelState&, Cpu& c) { c.r[2] = rd32(c, c.r[4] + 0x28); });
  k.def(0, 0x69, "dev_card_firstfile", card_firstfile);
  k.def(0, 0x6a, "dev_card_nextfile", card_nextfile);
  k.def(0, 0x6b, "dev_card_erase", [](KernelState& k, Cpu& c) { card_erase(k, c, false); });
  k.def(0, 0x6c, "dev_card_undelete", [](KernelState& k, Cpu& c) { card_erase(k, c, true); });
  k.def(0, 0x6d, "dev_card_format", card_format);
  k.def(0, 0x6e, "dev_card_rename", card_rename);
  k.def(0, 0x6f, "card_clear_error", [](KernelState&, Cpu& c) { wr32(c, c.r[4] + 0x18, 0); });

  // Device table management.
  k.def(1, 0x47, "AddDrv", [](KernelState&, Cpu& c) {
    for (unsigned i = 0; i < 10; ++i) {
      const u32 d = dcb_base() + i * kDcbSize;
      if (rd32(c, d) == 0) {
        copy_bytes(c, d, c.r[4], kDcbSize);
        c.r[2] = 1;
        return;
      }
    }
    c.r[2] = 0;
  });
  k.def(1, 0x48, "DelDrv", [](KernelState&, Cpu& c) {
    const std::string name = read_cstr(c, c.r[4], 32);
    c.r[2] = 0;
    if (const u32 d = find_dcb(c, name)) {
      fill_bytes(c, d, 0, kDcbSize);
      c.r[2] = 1;
    }
  });
  k.def(1, 0x49, "PrintInstalledDevices", [](KernelState& k, Cpu& c) {
    for (unsigned i = 0; i < 10; ++i) {
      const u32 d = dcb_base() + i * kDcbSize;
      if (const u32 n = rd32(c, d)) k.put_text(read_cstr(c, n, 32) + "\t" + read_cstr(c, rd32(c, d + 0xc), 32) + "\n");
    }
  });
}

void def_card_api(KernelState& k) {
  // Low level, asynchronous. The port is 0x00 (slot 1) or 0x10 (slot 2).
  k.def(0, 0xab, "_card_info", [](KernelState& k, Cpu& c) {
    u32 r;
    k.card_issue(c, 1, c.r[4], 0, 0, r);
    c.r[2] = r;
  });
  k.def(1, 0x4d, "_card_info_subfunc", [](KernelState& k, Cpu& c) {
    u32 r;
    k.card_issue(c, 1, c.r[4], 0, 0, r);
    c.r[2] = r;
  });
  k.def(0, 0xac, "_card_load", [](KernelState& k, Cpu& c) {
    u32 r;
    k.card_issue(c, 2, c.r[4], 0, 0, r);
    c.r[2] = r;
  });
  k.def(1, 0x4e, "_card_write", [](KernelState& k, Cpu& c) {
    u32 r;
    k.card_issue(c, 4, c.r[4], c.r[5], c.r[6], r);
    c.r[2] = r;
  });
  k.def(1, 0x4f, "_card_read", [](KernelState& k, Cpu& c) {
    u32 r;
    k.card_issue(c, 3, c.r[4], c.r[5], c.r[6], r);
    c.r[2] = r;
  });
  k.def(0, 0xaf, "card_write_test", [](KernelState& k, Cpu& c) {
    u32 r;
    k.card_ignore_new = true;
    k.card_issue(c, 4, c.r[4], 0x3f, 0, r);
    c.r[2] = r;
  });
  k.def(1, 0x50, "_new_card", [](KernelState& k, Cpu& c) {
    k.card_ignore_new = true;
    c.r[2] = 1;
  });
  k.def(1, 0x5c, "_card_status", [](KernelState& k, Cpu& c) {
    k.pump(c);
    c.r[2] = k.card_status[c.r[4] & 1];
  });
  k.def(1, 0x5d, "_card_wait", [](KernelState& k, Cpu& c) {
    const unsigned slot = c.r[4] & 1;
    const u64 start = c.cycles;
    for (;;) {
      k.pump(c);
      const u32 st = k.card_status[slot];
      if (st != 2 && st != 4 && st != 8) {
        c.r[2] = st;
        return;
      }
      if (c.cycles - start > k.wait_limit) {
        std::fprintf(stderr, "ps1rt: _card_wait(%u) never completed; the console would hang here\n", slot);
        c.m.sio.flush();
        std::abort();
      }
      k.spin(c);
    }
  });
  k.def(1, 0x58, "_card_chan", [](KernelState& k, Cpu& c) { c.r[2] = k.card_last_slot; });
  k.def(0, 0xad, "_card_auto", [](KernelState& k, Cpu& c) {
    k.card_auto_format = c.r[4] != 0;
    c.r[2] = 1;
  });
  k.def2(0, 0x55, 0, 0x70, "_bu_init", [](KernelState& k, Cpu& c) {
    k.card_auto_format = false;  // the retail _bu_init starts with auto format off
    c.r[2] = 0;
  });
  k.def(1, 0x4a, "InitCARD2", [](KernelState& k, Cpu& c) {
    k.pad_enable = c.r[4] != 0;
    k.card_started = false;
    c.r[2] = 1;
  });
  k.def(1, 0x4b, "StartCARD2", [](KernelState& k, Cpu& c) {
    k.card_started = true;
    c.r[2] = 1;
  });
  k.def(1, 0x4c, "StopCARD2", [](KernelState& k, Cpu& c) {
    k.card_started = false;
    c.r[2] = 1;
  });
}

}  // namespace

void KernelState::register_card() {
  def_file_api(*this);
  def_card_api(*this);
}

}  // namespace ps1rt
