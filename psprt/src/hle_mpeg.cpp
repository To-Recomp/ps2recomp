// SPDX-License-Identifier: GPL-3.0-or-later
// sceMpeg: the movie player of the PSP's libmpeg. The game reads a .pmf from the disc into a ring buffer of 2048 byte packets through a
// callback that sceMpegRingbufferPut invokes; the HLE demuxes the packets as they arrive (mpeg_player.cpp), hands out access units
// (sceMpegGetAvcAu / GetAtracAu) and decodes them (sceMpegAvcDecode into the game's frame buffer in the pixel format of
// sceMpegAvcDecodeMode, sceMpegAtracDecode to 2048 stereo samples). Struct layouts and error codes follow libmpeg as PPSSPP documents it.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>

#include "mpeg_player.hpp"
#include "psprt/machine.hpp"

namespace psprt {

namespace {

constexpr u32 kErrNoData = 0x80610087, kErrInvalidValue = 0x806101fe, kErrNoMemory = 0x80618001, kErrAlreadyInit = 0x80618005;
constexpr u32 kMpegMemSize = 0x10000;
constexpr u32 kAtracEsSize = 2112, kAvcEsBufSize = 0x10000;

// SceMpegRingBuffer (guest layout)
enum : u32 {
  kRbPackets = 0, kRbRead = 4, kRbWritten = 8, kRbFree = 12, kRbPacketSize = 16, kRbData = 20, kRbCallback = 24, kRbCbParam = 28,
  kRbUpper = 32, kRbSema = 36, kRbMpeg = 40
};
// SceMpegAu
enum : u32 { kAuPts = 0, kAuDts = 8, kAuEsBuffer = 16, kAuEsSize = 20 };

struct Ctx {
  bool inited = false, created = false;
  u32 ring = 0;
  u32 handle = 0;
  MpegPlayer player;
  std::deque<Psmf::AccessUnit> video;  // fetched with GetAvcAu, waiting for AvcDecode
  std::deque<Psmf::AudioUnit> audio;
  bool avc_reg = false, atrac_reg = false;
  u32 pixel_format = 3;
  u32 es_buf[2] = {};
  bool es_used[2] = {};
  u32 next_uid = 0;
  u64 pictures = 0, packets_put = 0;
};
Ctx g;

// Guest access in the shape the HLE below was written for.
inline u32 arg(Cpu& c, unsigned n) { return c.r[4 + n]; }
inline void ret(Cpu& c, u32 v) { c.r[2] = v; }
// nullptr when [a, a+len) is not entirely in RAM / VRAM (a picture is then written as far as its rows fit).
inline u8* guest_ptr(Cpu&, u32 a, u32 len) { return g_machine->host_ptr(a, len); }
inline u32 call_guest(Cpu& c, u32 addr, u32 a0, u32 a1, u32 a2, u32 a3) {
  g_machine->call_guest(c, addr, a0, a1, a2, a3);
  return c.r[2];
}
inline u32 guest_alloc(u32 size, u32 align, bool top) { return g_machine->alloc(size, align, top, "sceMpeg"); }

void wr64(Cpu& c, u32 a, s64 v) {
  wr32(c, a, static_cast<u32>(v));
  wr32(c, a + 4, static_cast<u32>(static_cast<u64>(v) >> 32));
}

void refresh_ring(Cpu& c) {
  if (!g.ring) return;
  const u32 packets = rd32(c, g.ring + kRbPackets);
  const u32 written = rd32(c, g.ring + kRbWritten);
  const u32 read = static_cast<u32>(std::min<size_t>(g.player.packets_consumed(), written));
  wr32(c, g.ring + kRbRead, read);
  wr32(c, g.ring + kRbFree, packets > written - read ? packets - (written - read) : 0);
}

void MpegInit(Cpu& c) {
  ret(c, 0);
}
void MpegFinish(Cpu& c) {
  ret(c, 0);
}
void MpegQueryMemSize(Cpu& c) { ret(c, kMpegMemSize); }

void MpegCreate(Cpu& c) {
  const u32 mpeg = arg(c, 0), data = arg(c, 1), size = arg(c, 2), ring = arg(c, 3);
  if (size < kMpegMemSize) return ret(c, kErrNoMemory);
  g.player.reset();
  g.video.clear();
  g.audio.clear();
  g.avc_reg = g.atrac_reg = false;
  g.es_used[0] = g.es_used[1] = false;
  g.pixel_format = 3;
  g.created = true;
  g.handle = data + 0x30;
  wr32(c, mpeg, g.handle);
  if (u8* p = guest_ptr(c, g.handle, 16)) {
    std::memcpy(p, "LIBMPEG\0", 8);
    std::memcpy(p + 8, "001\0", 4);
    wr32(c, g.handle + 12, 0xffffffffu);
  }
  if (ring) {
    g.ring = ring;
    wr32(c, g.handle + 16, ring);
    wr32(c, g.handle + 20, rd32(c, ring + kRbUpper));
    wr32(c, ring + kRbMpeg, g.handle);
  }
  ret(c, 0);
}
void MpegDelete(Cpu& c) {
  g.created = false;
  ret(c, 0);
}

void RingbufferQueryMemSize(Cpu& c) { ret(c, arg(c, 0) * (104 + kMpegPacketSize)); }

void RingbufferConstruct(Cpu& c) {
  const u32 ring = arg(c, 0), packets = arg(c, 1), data = arg(c, 2), size = arg(c, 3), cb = arg(c, 4), param = arg(c, 5);
  if (!guest_ptr(c, ring, 44)) return ret(c, kErrInvalidValue);
  if (size < packets * kMpegPacketSize) return ret(c, kErrNoMemory);
  wr32(c, ring + kRbPackets, packets);
  wr32(c, ring + kRbRead, 0);
  wr32(c, ring + kRbWritten, 0);
  wr32(c, ring + kRbFree, packets);
  wr32(c, ring + kRbPacketSize, kMpegPacketSize);
  wr32(c, ring + kRbData, data);
  wr32(c, ring + kRbCallback, cb);
  wr32(c, ring + kRbCbParam, param);
  wr32(c, ring + kRbUpper, data + packets * kMpegPacketSize);
  wr32(c, ring + kRbSema, 0xffffffffu);
  wr32(c, ring + kRbMpeg, 0);
  g.ring = ring;
  g.player.reset();
  g.video.clear();
  g.audio.clear();
  g.packets_put = 0;
  ret(c, 0);
}
void RingbufferDestruct(Cpu& c) {
  ret(c, 0);
}

void RingbufferAvailableSize(Cpu& c) {
  const u32 ring = arg(c, 0);
  if (!guest_ptr(c, ring, 44)) return ret(c, kErrInvalidValue);
  g.ring = ring;
  refresh_ring(c);
  ret(c, rd32(c, ring + kRbFree));
}

void RingbufferPut(Cpu& c) {
  const u32 ring = arg(c, 0);
  s32 want = static_cast<s32>(arg(c, 1));
  const s32 avail = static_cast<s32>(arg(c, 2));
  if (!guest_ptr(c, ring, 44)) return ret(c, kErrInvalidValue);
  g.ring = ring;
  want = std::min(want, avail);
  const u32 packets = rd32(c, ring + kRbPackets), data = rd32(c, ring + kRbData), cb = rd32(c, ring + kRbCallback),
            param = rd32(c, ring + kRbCbParam);
  s32 total = 0;
  while (want > 0 && packets) {
    u32 written = rd32(c, ring + kRbWritten);
    const u32 pos = written % packets;
    const s32 chunk = std::min<s32>(want, static_cast<s32>(packets - pos));
    const u32 addr = data + pos * kMpegPacketSize;
    const s32 got = static_cast<s32>(call_guest(c, cb, addr, static_cast<u32>(chunk), param, 0));
    if (got < 0) {
      if (total == 0) return ret(c, static_cast<u32>(got));
      break;
    }
    if (got == 0) {
      g.player.end_of_data();
      break;
    }
    if (const u8* p = guest_ptr(c, addr, static_cast<u32>(got) * kMpegPacketSize)) g.player.feed(p, static_cast<size_t>(got) * kMpegPacketSize);
    wr32(c, ring + kRbWritten, written + static_cast<u32>(got));
    total += got;
    want -= got;
    g.packets_put += static_cast<u32>(got);
    if (got < chunk) {  // a short read: the file ends here
      g.player.end_of_data();
      break;
    }
  }
  refresh_ring(c);
  ret(c, static_cast<u32>(total));
}

void QueryStreamOffset(Cpu& c) {
  const u32 buf = arg(c, 1), out = arg(c, 2);
  const u8* h = guest_ptr(c, buf, 16);
  if (!h || std::memcmp(h, "PSMF", 4) != 0) return ret(c, kErrInvalidValue);
  u32 off;
  std::memcpy(&off, h + 8, 4);
  off = bswap32(off);
  if (off & 2047) return ret(c, kErrInvalidValue);
  if (const u8* full = guest_ptr(c, buf, std::min<u32>(off, 0x1000))) g.player.remember_header(full, std::min<u32>(off, 0x1000));
  wr32(c, out, off);
  ret(c, 0);
}
void QueryStreamSize(Cpu& c) {
  const u32 buf = arg(c, 0), out = arg(c, 1);
  const u8* h = guest_ptr(c, buf, 16);
  if (!h || std::memcmp(h, "PSMF", 4) != 0) return ret(c, kErrInvalidValue);
  u32 size;
  std::memcpy(&size, h + 12, 4);
  size = bswap32(size);
  if (size & 2047) return ret(c, kErrInvalidValue);
  wr32(c, out, size);
  ret(c, 0);
}

void RegistStream(Cpu& c) {
  const u32 type = arg(c, 1);
  const u32 uid = 0x100 + ++g.next_uid;
  if (type == 0) {
    g.avc_reg = true;
  } else if (type == 1) {
    g.atrac_reg = true;
  }
  g.player.select(g.avc_reg, g.atrac_reg);
  ret(c, uid);
}
void UnRegistStream(Cpu& c) { ret(c, 0); }

void MallocAvcEsBuf(Cpu& c) {
  for (int i = 0; i < 2; ++i)
    if (!g.es_used[i]) {
      if (!g.es_buf[i]) g.es_buf[i] = guest_alloc(kAvcEsBufSize, 64, false);
      if (!g.es_buf[i]) return ret(c, 0);
      g.es_used[i] = true;
      return ret(c, g.es_buf[i]);
    }
  ret(c, 0);
}
void FreeAvcEsBuf(Cpu& c) {
  for (int i = 0; i < 2; ++i)
    if (g.es_buf[i] == arg(c, 1)) g.es_used[i] = false;
  ret(c, 0);
}
void QueryAtracEsSize(Cpu& c) {
  if (arg(c, 1)) wr32(c, arg(c, 1), kAtracEsSize);
  if (arg(c, 2)) wr32(c, arg(c, 2), kMpegAtracOutBytes);
  ret(c, 0);
}

void InitAu(Cpu& c) {
  const u32 es = arg(c, 1), au = arg(c, 2);
  if (!guest_ptr(c, au, 24)) return ret(c, kErrInvalidValue);
  wr64(c, au + kAuPts, -1);
  wr64(c, au + kAuDts, -1);
  wr32(c, au + kAuEsBuffer, es);
  wr32(c, au + kAuEsSize, 0);
  ret(c, 0);
}

void GetAvcAu(Cpu& c) {
  const u32 au = arg(c, 2), attr = arg(c, 3);
  Psmf::AccessUnit a;
  if (!g.player.next_video(a)) {
    refresh_ring(c);
    return ret(c, kErrNoData);
  }
  wr64(c, au + kAuPts, a.pts);
  wr64(c, au + kAuDts, a.dts);
  wr32(c, au + kAuEsSize, static_cast<u32>(a.data.size()));
  if (attr) wr32(c, attr, 1);
  g.video.push_back(std::move(a));
  refresh_ring(c);
  ret(c, 0);
}

void GetAtracAu(Cpu& c) {
  const u32 au = arg(c, 2), attr = arg(c, 3);
  Psmf::AudioUnit a;
  if (!g.player.next_audio(a)) {
    refresh_ring(c);
    return ret(c, kErrNoData);
  }
  wr64(c, au + kAuPts, a.pts);
  wr64(c, au + kAuDts, -1);
  wr32(c, au + kAuEsSize, static_cast<u32>(a.data.size()));
  if (const u32 es = rd32(c, au + kAuEsBuffer))
    if (u8* p = guest_ptr(c, es, static_cast<u32>(a.data.size()))) std::memcpy(p, a.data.data(), a.data.size());
  if (attr) wr32(c, attr, 0);
  g.audio.push_back(std::move(a));
  refresh_ring(c);
  ret(c, 0);
}

void AvcDecodeMode(Cpu& c) {
  const u32 mode = arg(c, 1);
  if (!guest_ptr(c, mode, 8)) return ret(c, kErrInvalidValue);
  const u32 fmt = rd32(c, mode + 4);
  if (fmt > 3) return ret(c, kErrInvalidValue);
  g.pixel_format = fmt;
  ret(c, 0);
}

void AvcDecode(Cpu& c) {
  const u32 width = arg(c, 2), pbuf = arg(c, 3), init = arg(c, 4);
  u32 stride = width ? width : 480;
  if (g.video.empty()) {
    if (init) wr32(c, init, 0);
    return ret(c, 0);
  }
  Psmf::AccessUnit au = std::move(g.video.front());
  g.video.pop_front();
  h264::Frame f;
  const bool got = g.player.decode_video(au, f);
  if (got) {
    const u32 buf = rd32(c, pbuf), bpp = MpegPlayer::bytes_per_pixel(g.pixel_format);
    std::vector<u8> rgba(static_cast<size_t>(f.w) * f.h * 4);
    h264::yuv420_to_rgba(f, rgba.data(), static_cast<size_t>(f.w) * 4);
    for (int y = 0; y < f.h; ++y) {
      if (u8* d = guest_ptr(c, buf + static_cast<u32>(y) * stride * bpp, static_cast<u32>(f.w) * bpp)) {
        MpegPlayer::convert_row(&rgba[static_cast<size_t>(y) * f.w * 4], f.w, g.pixel_format, d);
      }
    }
    ++g.pictures;
  }
  if (init) wr32(c, init, got ? 1 : 0);
  ret(c, 0);
}

void AvcDecodeStop(Cpu& c) {
  if (arg(c, 3)) wr32(c, arg(c, 3), 0);
  ret(c, 0);
}

// ---- the YCbCr path (Narikiri Dungeon X and others): AvcDecodeYCbCr leaves the picture as planes in a game buffer, AvcCsc converts it ----
// Buffer layout (ours; the game treats it as opaque): width, height, then Y (w*h), Cb and Cr (w/2*h/2 each) at offset 128.
constexpr u32 kYcbcrHeader = 128;

void AvcQueryYCbCrSize(Cpu& c) {
  const u32 w = arg(c, 2), h = arg(c, 3), out = arg(c, 4);
  if ((w & 15) || (h & 15) || w > 480 || h > 272 || !w || !h) return ret(c, kErrInvalidValue);
  wr32(c, out, (w / 2) * (h / 2) * 6 + kYcbcrHeader);
  ret(c, 0);
}

void AvcInitYCbCr(Cpu& c) {
  const u32 w = arg(c, 2), h = arg(c, 3), buf = arg(c, 4);
  if ((w & 15) || (h & 15) || w > 480 || h > 272 || !w || !h) return ret(c, kErrInvalidValue);
  if (u8* p = guest_ptr(c, buf, kYcbcrHeader)) std::memset(p, 0, kYcbcrHeader);
  ret(c, 0);
}

void AvcDecodeYCbCr(Cpu& c) {
  const u32 buf = arg(c, 2), init = arg(c, 3);
  if (g.video.empty()) {
    if (init) wr32(c, init, 0);
    return ret(c, 0);
  }
  Psmf::AccessUnit au = std::move(g.video.front());
  g.video.pop_front();
  h264::Frame f;
  const bool got = g.player.decode_video(au, f);
  if (got) {
    const u32 cw = static_cast<u32>((f.w + 1) / 2), ch = static_cast<u32>((f.h + 1) / 2), yb = static_cast<u32>(f.w) * static_cast<u32>(f.h);
    if (u8* p = guest_ptr(c, buf, kYcbcrHeader + yb + 2 * cw * ch)) {
      const u32 hdr[2] = {static_cast<u32>(f.w), static_cast<u32>(f.h)};
      std::memset(p, 0, kYcbcrHeader);
      std::memcpy(p, hdr, 8);
      std::memcpy(p + kYcbcrHeader, f.y.data(), yb);
      std::memcpy(p + kYcbcrHeader + yb, f.u.data(), cw * ch);
      std::memcpy(p + kYcbcrHeader + yb + cw * ch, f.v.data(), cw * ch);
    }
    ++g.pictures;
  }
  if (init) wr32(c, init, got ? 1 : 0);
  ret(c, 0);
}

void AvcDecodeStopYCbCr(Cpu& c) {
  if (arg(c, 2)) wr32(c, arg(c, 2), 0);
  ret(c, 0);
}

// sceMpegAvcCsc(mpeg, source, range*, frameWidth, dest): the rectangle {x, y, w, h} of the picture goes to the top left of `dest`, rows of
// `frameWidth` pixels, in the pixel format of AvcDecodeMode.
void AvcCsc(Cpu& c) {
  const u32 src = arg(c, 1), range = arg(c, 2), stride = arg(c, 3), dest = arg(c, 4);
  const u8* h = guest_ptr(c, src, kYcbcrHeader);
  if (!h || !guest_ptr(c, range, 16)) return ret(c, kErrInvalidValue);
  u32 dim[2];
  std::memcpy(dim, h, 8);
  const int w = static_cast<int>(dim[0]), ht = static_cast<int>(dim[1]);
  const s32 rx = static_cast<s32>(rd32(c, range)), ry = static_cast<s32>(rd32(c, range + 4)), rw = static_cast<s32>(rd32(c, range + 8)),
            rh = static_cast<s32>(rd32(c, range + 12));
  const u32 cw = static_cast<u32>((w + 1) / 2), ch = static_cast<u32>((ht + 1) / 2), yb = dim[0] * dim[1];
  const u8* planes = guest_ptr(c, src, kYcbcrHeader + yb + 2 * cw * ch);
  if (!planes || w <= 0 || ht <= 0 || rx < 0 || ry < 0 || rw < 0 || rh < 0 || rx + rw > w || ry + rh > ht) return ret(c, kErrInvalidValue);
  h264::Frame f;
  f.w = w;
  f.h = ht;
  f.y.assign(planes + kYcbcrHeader, planes + kYcbcrHeader + yb);
  f.u.assign(planes + kYcbcrHeader + yb, planes + kYcbcrHeader + yb + cw * ch);
  f.v.assign(planes + kYcbcrHeader + yb + cw * ch, planes + kYcbcrHeader + yb + 2 * cw * ch);
  std::vector<u8> rgba(static_cast<size_t>(w) * ht * 4);
  h264::yuv420_to_rgba(f, rgba.data(), static_cast<size_t>(w) * 4);
  const u32 bpp = MpegPlayer::bytes_per_pixel(g.pixel_format);
  for (int y = 0; y < rh; ++y)
    if (u8* d = guest_ptr(c, dest + static_cast<u32>(y) * stride * bpp, static_cast<u32>(rw) * bpp))
      MpegPlayer::convert_row(&rgba[(static_cast<size_t>(ry + y) * w + rx) * 4], rw, g.pixel_format, d);
  ret(c, 0);
}

void AtracDecode(Cpu& c) {
  const u32 buf = arg(c, 2);
  s16 pcm[kMpegAtracOutBytes / 2] = {};
  if (!g.audio.empty()) {
    Psmf::AudioUnit a = std::move(g.audio.front());
    g.audio.pop_front();
    g.player.decode_audio(a, pcm);
  }
  if (u8* p = guest_ptr(c, buf, kMpegAtracOutBytes)) std::memcpy(p, pcm, kMpegAtracOutBytes);
  ret(c, 0);
}

const HleEntry kTable[] = {
    {"sceMpeg", "sceMpegInit", MpegInit},
    {"sceMpeg", "sceMpegFinish", MpegFinish},
    {"sceMpeg", "sceMpegQueryMemSize", MpegQueryMemSize},
    {"sceMpeg", "sceMpegCreate", MpegCreate},
    {"sceMpeg", "sceMpegDelete", MpegDelete},
    {"sceMpeg", "sceMpegRingbufferQueryMemSize", RingbufferQueryMemSize},
    {"sceMpeg", "sceMpegRingbufferConstruct", RingbufferConstruct},
    {"sceMpeg", "sceMpegRingbufferDestruct", RingbufferDestruct},
    {"sceMpeg", "sceMpegRingbufferPut", RingbufferPut},
    {"sceMpeg", "sceMpegRingbufferAvailableSize", RingbufferAvailableSize},
    {"sceMpeg", "sceMpegQueryStreamOffset", QueryStreamOffset},
    {"sceMpeg", "sceMpegQueryStreamSize", QueryStreamSize},
    {"sceMpeg", "sceMpegRegistStream", RegistStream},
    {"sceMpeg", "sceMpegUnRegistStream", UnRegistStream},
    {"sceMpeg", "sceMpegMallocAvcEsBuf", MallocAvcEsBuf},
    {"sceMpeg", "sceMpegFreeAvcEsBuf", FreeAvcEsBuf},
    {"sceMpeg", "sceMpegQueryAtracEsSize", QueryAtracEsSize},
    {"sceMpeg", "sceMpegInitAu", InitAu},
    {"sceMpeg", "sceMpegGetAvcAu", GetAvcAu},
    {"sceMpeg", "sceMpegGetAtracAu", GetAtracAu},
    {"sceMpeg", "sceMpegAvcDecode", AvcDecode},
    {"sceMpeg", "sceMpegAvcDecodeMode", AvcDecodeMode},
    {"sceMpeg", "sceMpegAvcDecodeStop", AvcDecodeStop},
    {"sceMpeg", "sceMpegAtracDecode", AtracDecode},
    {"sceMpeg", "sceMpegAvcQueryYCbCrSize", AvcQueryYCbCrSize},
    {"sceMpeg", "sceMpegAvcInitYCbCr", AvcInitYCbCr},
    {"sceMpeg", "sceMpegAvcDecodeYCbCr", AvcDecodeYCbCr},
    {"sceMpeg", "sceMpegAvcDecodeStopYCbCr", AvcDecodeStopYCbCr},
    {"sceMpeg", "sceMpegAvcCsc", AvcCsc},
};

}  // namespace

void hle_init_mpeg() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
