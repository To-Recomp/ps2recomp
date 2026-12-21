// SPDX-License-Identifier: GPL-3.0-or-later
// The BIOS's C library: heap (malloc/free/realloc/calloc/InitHeap), memory and string functions, number conversion, rand, qsort/bsearch,
// setjmp, and the TTY output functions (printf/puts/putchar go to stderr). The documented quirks of the retail functions (strpbrk,
// memcmp, memmove, strstr, strtol prefixes, ...) are kept: games were written and tested against them.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "kernel_impl.hpp"

namespace ps1rt {

// ---- memory helpers ------------------------------------------------------------------------------------------------------------------
namespace {
bool ram_range(u32 addr, std::size_t len) {
  const u32 p = addr & 0x1fffffffu;
  return p < 0x800000 && len <= 0x200000 && (p & 0x1fffff) + len <= 0x200000;
}
}  // namespace

std::string read_cstr(Cpu& c, u32 addr, std::size_t max) {
  std::string s;
  for (std::size_t i = 0; i < max; ++i) {
    const u8 b = rd8(c, addr + static_cast<u32>(i));
    if (!b) break;
    s.push_back(static_cast<char>(b));
  }
  return s;
}

void write_bytes(Cpu& c, u32 addr, const u8* data, std::size_t len) {
  if (ram_range(addr, len)) {
    std::memcpy(c.ram + (addr & 0x1fffff), data, len);
    c.m.ram_written(addr, static_cast<u32>(len));
    return;
  }
  for (std::size_t i = 0; i < len; ++i) wr8(c, addr + static_cast<u32>(i), data[i]);
}

void read_bytes(Cpu& c, u32 addr, u8* data, std::size_t len) {
  if (ram_range(addr, len)) {
    std::memcpy(data, c.ram + (addr & 0x1fffff), len);
    return;
  }
  for (std::size_t i = 0; i < len; ++i) data[i] = rd8(c, addr + static_cast<u32>(i));
}

void fill_bytes(Cpu& c, u32 addr, u8 value, std::size_t len) {
  if (ram_range(addr, len)) {
    std::memset(c.ram + (addr & 0x1fffff), value, len);
    c.m.ram_written(addr, static_cast<u32>(len));
    return;
  }
  for (std::size_t i = 0; i < len; ++i) wr8(c, addr + static_cast<u32>(i), value);
}

void copy_bytes(Cpu& c, u32 dst, u32 src, std::size_t len) {
  if (ram_range(dst, len) && ram_range(src, len)) {
    std::memmove(c.ram + (dst & 0x1fffff), c.ram + (src & 0x1fffff), len);
    c.m.ram_written(dst, static_cast<u32>(len));
    return;
  }
  if (dst <= src) {
    for (std::size_t i = 0; i < len; ++i) wr8(c, dst + static_cast<u32>(i), rd8(c, src + static_cast<u32>(i)));
  } else {
    for (std::size_t i = len; i-- > 0;) wr8(c, dst + static_cast<u32>(i), rd8(c, src + static_cast<u32>(i)));
  }
}

// ---- heap ----------------------------------------------------------------------------------------------------------------------------
// Chunks of (header word, payload): the header holds the chunk size in bytes (header included, multiple of 4) with bit 0 set while the
// chunk is free, so free() is the documented "[buf-4] |= 1". Adjacent free chunks are merged when malloc walks over them.
void KernelState::heap_init(Cpu& c, Heap& h, u32 base, u32 size) {
  const u32 aligned = (base + 3) & ~3u;
  size -= aligned - base;
  size &= ~3u;
  h.base = aligned;
  h.size = size >= 8 ? size : 0;
  if (h.size) wr32(c, h.base, h.size | 1);
}

u32 KernelState::heap_alloc(Cpu& c, Heap& h, u32 bytes) {
  if (!h.size || bytes > 0x7fffffffu) return 0;
  const u32 need = ((bytes + 3) & ~3u) + 4;
  for (u32 off = 0; off + 4 <= h.size;) {
    u32 hdr = rd32(c, h.base + off);
    u32 size = hdr & ~1u;
    if (size < 4 || off + size > h.size) return 0;  // corrupted heap
    if (hdr & 1) {
      for (u32 next = off + size; next + 4 <= h.size;) {  // merge with the free chunks that follow
        const u32 nh = rd32(c, h.base + next);
        if (!(nh & 1) || (nh & ~1u) < 4) break;
        size += nh & ~1u;
        next = off + size;
      }
      if (size >= need) {
        if (size - need >= 8) {
          wr32(c, h.base + off, need);
          wr32(c, h.base + off + need, (size - need) | 1);
        } else {
          wr32(c, h.base + off, size);
        }
        return h.base + off + 4;
      }
      wr32(c, h.base + off, size | 1);
    }
    off += size;
  }
  return 0;
}

void KernelState::heap_free(Cpu& c, Heap&, u32 ptr) {
  if (!ptr) return;
  wr32(c, ptr - 4, rd32(c, ptr - 4) | 1);
}

u32 KernelState::heap_block_size(Cpu& c, u32 ptr) { return (rd32(c, ptr - 4) & ~1u) - 4; }

// ---- printf --------------------------------------------------------------------------------------------------------------------------
void KernelState::put_text(const std::string& s) {
  std::fwrite(s.data(), 1, s.size(), stderr);
}

std::string KernelState::format_printf(Cpu& c, u32 fmt, unsigned first_arg_reg) {
  unsigned argn = 0;
  auto next_arg = [&]() -> u32 {
    const unsigned i = argn++;
    if (first_arg_reg + i <= 7) return c.r[first_arg_reg + i];
    return rd32(c, c.r[29] + 0x10 + 4 * (first_arg_reg + i - 8));
  };
  std::string out;
  auto number = [&](u64 v, unsigned base, bool upper) {
    std::string s;
    const char* digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    do {
      s.insert(s.begin(), digits[v % base]);
      v /= base;
    } while (v);
    return s;
  };
  for (u32 p = fmt; rd8(c, p);) {
    const char ch = static_cast<char>(rd8(c, p++));
    if (ch != '%') {
      out.push_back(ch);
      continue;
    }
    bool plus = false, space = false, left = false, alt = false, zero = false, has_prec = false;
    int width = 0, prec = 0;
    bool half = false;
    for (;; ++p) {
      const char f = static_cast<char>(rd8(c, p));
      if (f == '+') plus = true;
      else if (f == ' ') space = true;
      else if (f == '-') left = true;
      else if (f == '#') alt = true;
      else if (f == '0') zero = true;
      else break;
    }
    if (rd8(c, p) == '*') {
      ++p;
      width = static_cast<s32>(next_arg());
      if (width < 0) {
        left = true;
        width = -width;
      }
    } else {
      while (rd8(c, p) >= '0' && rd8(c, p) <= '9') width = width * 10 + (rd8(c, p++) - '0');
    }
    if (rd8(c, p) == '.') {
      ++p;
      has_prec = true;
      if (rd8(c, p) == '*') {
        ++p;
        prec = static_cast<s32>(next_arg());
      } else {
        while (rd8(c, p) >= '0' && rd8(c, p) <= '9') prec = prec * 10 + (rd8(c, p++) - '0');
      }
    }
    for (;; ++p) {
      const char m = static_cast<char>(rd8(c, p));
      if (m == 'h') half = true;
      else if (m == 'l' || m == 'L') half = false;
      else break;
    }
    const char conv = static_cast<char>(rd8(c, p));
    if (!conv) break;
    ++p;
    std::string body, prefix;
    switch (conv) {
      case '%': body = "%"; break;
      case 'c': body.push_back(static_cast<char>(next_arg())); break;
      case 's': {
        const u32 sp = next_arg();
        body = sp ? read_cstr(c, sp, has_prec ? static_cast<std::size_t>(std::max(prec, 0)) : 4096) : "<NULL>";
        break;
      }
      case 'd': case 'i': case 'D': {
        s32 v = static_cast<s32>(next_arg());
        if (half && conv != 'D') v = static_cast<s16>(v);
        const bool neg = v < 0;
        body = number(neg ? static_cast<u64>(-static_cast<s64>(v)) : static_cast<u64>(v), 10, false);
        prefix = neg ? "-" : plus ? "+" : space ? " " : "";
        break;
      }
      case 'u': case 'U': body = number(next_arg(), 10, false); break;
      case 'o': case 'O':
        body = number(next_arg(), 8, false);
        if (alt && body[0] != '0') body.insert(body.begin(), '0');
        break;
      case 'x': case 'p': case 'X': {
        const u32 v = next_arg();
        body = number(v, 16, conv == 'X');
        if (alt && v) prefix = conv == 'X' ? "0X" : "0x";
        break;
      }
      case 'n': {
        const u32 dst = next_arg();
        if (half) wr16(c, dst, static_cast<u16>(out.size()));
        else wr32(c, dst, static_cast<u32>(out.size()));
        continue;
      }
      default: body = std::string("%") + conv; break;
    }
    if (has_prec && conv != 's' && conv != 'c' && static_cast<int>(body.size()) < prec) body.insert(0, static_cast<std::size_t>(prec) - body.size(), '0');
    const int len = static_cast<int>(prefix.size() + body.size());
    if (len >= width) {
      out += prefix + body;
    } else if (left) {
      out += prefix + body + std::string(static_cast<std::size_t>(width - len), ' ');
    } else if (zero && conv != 's' && conv != 'c' && !has_prec) {
      out += prefix + std::string(static_cast<std::size_t>(width - len), '0') + body;
    } else {
      out += std::string(static_cast<std::size_t>(width - len), ' ') + prefix + body;
    }
  }
  return out;
}

// ---- number parsing ------------------------------------------------------------------------------------------------------------------
namespace {

struct Parsed {
  u32 value;
  u32 end;
};

bool is_blank(u8 b) { return (b >= 9 && b <= 13) || b == 0x20; }

int digit_value(u8 b) {
  if (b >= '0' && b <= '9') return b - '0';
  if (b >= 'a' && b <= 'z') return b - 'a' + 10;
  if (b >= 'A' && b <= 'Z') return b - 'A' + 10;
  return 99;
}

// strtol / strtoul / atoi share the parser: blanks, an optional '-', then the "0b", "0x" or "o" prefixes that override the base (even for
// bases where those letters are digits: the documented bug). atoi additionally treats a leading zero as an octal prefix.
Parsed parse_number(Cpu& c, u32 src, u32 base, bool allow_minus, bool zero_is_octal) {
  u32 p = src;
  while (is_blank(rd8(c, p))) ++p;
  bool neg = false;
  if (allow_minus && rd8(c, p) == '-') {
    neg = true;
    ++p;
  }
  const u8 first = rd8(c, p), second = rd8(c, p + 1);
  if (first == '0' && (second | 0x20) == 'x') {
    base = 16;
    p += 2;
  } else if (first == '0' && (second | 0x20) == 'b') {
    base = 2;
    p += 2;
  } else if ((first | 0x20) == 'o') {
    base = 8;
    p += 1;
  } else if (zero_is_octal && first == '0') {
    base = 8;
    p += 1;
  }
  if (base < 2 || base > 36) base = 10;
  u32 value = 0;
  for (;; ++p) {
    const int d = digit_value(rd8(c, p));
    if (d >= static_cast<int>(base)) break;
    value = value * base + static_cast<u32>(d);
  }
  return {neg ? 0u - value : value, p};
}

int sx8(u8 b) { return static_cast<s8>(b); }

}  // namespace

// ---- registration ----------------------------------------------------------------------------------------------------------------------
void KernelState::register_libc() {
  // Heap.
  def(0, 0x39, "InitHeap", [](KernelState& k, Cpu& c) { k.heap_init(c, k.heap, c.r[4], c.r[5]); });
  def(0, 0x33, "malloc", [](KernelState& k, Cpu& c) { c.r[2] = k.heap_alloc(c, k.heap, c.r[4]); });
  def(0, 0x34, "free", [](KernelState& k, Cpu& c) { k.heap_free(c, k.heap, c.r[4]); });
  def(0, 0x37, "calloc", [](KernelState& k, Cpu& c) {
    const u64 bytes = static_cast<u64>(c.r[4]) * c.r[5];
    const u32 p = bytes > 0x7fffffffu ? 0 : k.heap_alloc(c, k.heap, static_cast<u32>(bytes));
    if (p) fill_bytes(c, p, 0, static_cast<std::size_t>(bytes));
    c.r[2] = p;
  });
  def(0, 0x38, "realloc", [](KernelState& k, Cpu& c) {
    const u32 old = c.r[4], size = c.r[5];
    if (!old) {
      c.r[2] = k.heap_alloc(c, k.heap, size);
      return;
    }
    if (!size) {
      k.heap_free(c, k.heap, old);
      c.r[2] = 0;
      return;
    }
    const u32 p = k.heap_alloc(c, k.heap, size);
    if (p) {
      copy_bytes(c, p, old, std::min(size, k.heap_block_size(c, old)));
      k.heap_free(c, k.heap, old);
    }
    c.r[2] = p;
  });

  // Memory.
  def(0, 0x2a, "memcpy", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], src = c.r[5], len = c.r[6];
    if (dst && len <= 0x7fffffffu) copy_bytes(c, dst, src, len);
    c.r[2] = dst;
  });
  def(0, 0x27, "bcopy", [](KernelState&, Cpu& c) {
    const u32 src = c.r[4], dst = c.r[5], len = c.r[6];
    if (src && len <= 0x7fffffffu) copy_bytes(c, dst, src, len);
    c.r[2] = src;
  });
  def(0, 0x2b, "memset", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], len = c.r[6];
    if (dst && len && len <= 0x7fffffffu) {
      fill_bytes(c, dst, static_cast<u8>(c.r[5]), len);
      c.r[2] = dst;
    } else {
      c.r[2] = 0;
    }
  });
  def(0, 0x28, "bzero", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], len = c.r[5];
    if (dst && len && len <= 0x7fffffffu) {
      fill_bytes(c, dst, 0, len);
      c.r[2] = dst;
    } else {
      c.r[2] = 0;
    }
  });
  def(0, 0x2c, "memmove", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], src = c.r[5], len = c.r[6];
    if (dst && len <= 0x7fffffffu) {
      // Retail quirk: the backward variant (src < dst, regions disjoint) moves len+1 bytes.
      const bool backward = src < dst && dst >= src + len;
      copy_bytes(c, dst, src, backward ? static_cast<std::size_t>(len) + 1 : len);
    }
    c.r[2] = dst;
  });
  auto memcmp_fn = [](KernelState&, Cpu& c) {
    const u32 a = c.r[4], b = c.r[5], len = c.r[6];
    c.r[2] = 0;
    if (!a || !b) return;
    for (u32 i = 0; i < len; ++i) {
      if (rd8(c, a + i) != rd8(c, b + i)) {  // retail bug: the bytes after the mismatch are compared
        c.r[2] = static_cast<u32>(sx8(rd8(c, a + i + 1)) - sx8(rd8(c, b + i + 1)));
        return;
      }
    }
  };
  def(0, 0x2d, "memcmp", memcmp_fn);
  def(0, 0x29, "bcmp", memcmp_fn);
  def(0, 0x2e, "memchr", [](KernelState&, Cpu& c) {
    const u32 src = c.r[4], len = c.r[6];
    c.r[2] = 0;
    if (!src || len > 0x7fffffffu) return;
    for (u32 i = 0; i < len; ++i)
      if (rd8(c, src + i) == static_cast<u8>(c.r[5])) {
        c.r[2] = src + i;
        return;
      }
  });

  // Strings.
  def(0, 0x1b, "strlen", [](KernelState&, Cpu& c) {
    u32 n = 0;
    if (c.r[4])
      while (rd8(c, c.r[4] + n)) ++n;
    c.r[2] = n;
  });
  def(0, 0x19, "strcpy", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], src = c.r[5];
    if (!dst || !src) {
      c.r[2] = 0;
      return;
    }
    u32 i = 0;
    for (u8 b; (b = rd8(c, src + i), wr8(c, dst + i, b), b); ++i) {}
    c.r[2] = dst;
  });
  def(0, 0x1a, "strncpy", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], src = c.r[5], max = c.r[6];
    if (!dst || !src) {
      c.r[2] = 0;
      return;
    }
    u32 i = 0;
    for (; i < max; ++i) {
      const u8 b = rd8(c, src + i);
      wr8(c, dst + i, b);
      if (!b) break;
    }
    for (; i < max; ++i) wr8(c, dst + i, 0);
    c.r[2] = dst;
  });
  def(0, 0x15, "strcat", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], src = c.r[5];
    if (!dst || !src) {
      c.r[2] = 0;
      return;
    }
    u32 end = dst;
    while (rd8(c, end)) ++end;
    for (u32 i = 0;; ++i) {
      const u8 b = rd8(c, src + i);
      wr8(c, end + i, b);
      if (!b) break;
    }
    c.r[2] = dst;
  });
  def(0, 0x16, "strncat", [](KernelState&, Cpu& c) {
    const u32 dst = c.r[4], src = c.r[5], max = c.r[6];
    if (!dst || !src) {
      c.r[2] = 0;
      return;
    }
    u32 end = dst;
    while (rd8(c, end)) ++end;
    u32 i = 0;
    for (; i < max; ++i) {
      const u8 b = rd8(c, src + i);
      if (!b) break;
      wr8(c, end + i, b);
    }
    wr8(c, end + i, 0);
    c.r[2] = dst;
  });
  def(0, 0x17, "strcmp", [](KernelState&, Cpu& c) {
    const u32 a = c.r[4], b = c.r[5];
    if (!a || !b) {
      c.r[2] = (!a && !b) ? 0 : !a ? 0xffffffffu : 1;
      return;
    }
    for (u32 i = 0;; ++i) {
      const u8 x = rd8(c, a + i), y = rd8(c, b + i);
      if (x != y || !x) {
        c.r[2] = static_cast<u32>(sx8(x) - sx8(y));
        return;
      }
    }
  });
  def(0, 0x18, "strncmp", [](KernelState&, Cpu& c) {
    const u32 a = c.r[4], b = c.r[5], max = c.r[6];
    c.r[2] = 0;
    if (!a || !b) {
      c.r[2] = (!a && !b) ? 0 : !a ? 0xffffffffu : 1;
      return;
    }
    for (u32 i = 0; i < max; ++i) {
      const u8 x = rd8(c, a + i), y = rd8(c, b + i);
      if (x != y || !x) {
        c.r[2] = static_cast<u32>(sx8(x) - sx8(y));
        return;
      }
    }
  });
  auto index_fn = [](KernelState&, Cpu& c) {
    const u32 s = c.r[4];
    c.r[2] = 0;
    if (!s) return;
    for (u32 i = 0;; ++i) {
      const u8 b = rd8(c, s + i);
      if (b == static_cast<u8>(c.r[5])) {
        c.r[2] = s + i;
        return;
      }
      if (!b) return;
    }
  };
  auto rindex_fn = [](KernelState&, Cpu& c) {
    const u32 s = c.r[4];
    c.r[2] = 0;
    if (!s) return;
    for (u32 i = 0;; ++i) {
      const u8 b = rd8(c, s + i);
      if (b == static_cast<u8>(c.r[5])) c.r[2] = s + i;
      if (!b) return;
    }
  };
  def(0, 0x1c, "index", index_fn);
  def(0, 0x1e, "strchr", index_fn);
  def(0, 0x1d, "rindex", rindex_fn);
  def(0, 0x1f, "strrchr", rindex_fn);
  def(0, 0x20, "strpbrk", [](KernelState&, Cpu& c) {
    const u32 s = c.r[4], list = c.r[5];
    c.r[2] = 0;
    if (!s || !list) return;
    for (u32 i = 0;; ++i) {
      const u8 b = rd8(c, s + i);
      if (!b) break;
      for (u32 j = 0; rd8(c, list + j); ++j)
        if (rd8(c, list + j) == b) {
          c.r[2] = s + i;
          return;
        }
    }
    c.r[2] = rd8(c, s) ? s : 0;  // retail bug: a miss returns src unless the string is empty
  });
  // As documented for the retail kernel, strspn stops at the first character that IS in the list, strcspn at the first that is not.
  auto span_fn = [](bool stop_when_in_list) {
    return stop_when_in_list ? +[](KernelState&, Cpu& c) {
      const u32 s = c.r[4], list = c.r[5];
      u32 i = 0;
      for (; rd8(c, s + i); ++i) {
        bool in = false;
        for (u32 j = 0; rd8(c, list + j); ++j) in |= rd8(c, list + j) == rd8(c, s + i);
        if (in) break;
      }
      c.r[2] = i;
    } : +[](KernelState&, Cpu& c) {
      const u32 s = c.r[4], list = c.r[5];
      u32 i = 0;
      for (; rd8(c, s + i); ++i) {
        bool in = false;
        for (u32 j = 0; rd8(c, list + j); ++j) in |= rd8(c, list + j) == rd8(c, s + i);
        if (!in) break;
      }
      c.r[2] = i;
    };
  };
  def(0, 0x21, "strspn", span_fn(true));
  def(0, 0x22, "strcspn", span_fn(false));
  def(0, 0x23, "strtok", [](KernelState& k, Cpu& c) {
    const u32 list = c.r[5];
    if (c.r[4]) {  // first call: private copy of the string
      u32 i = 0;
      for (; i < 0xff; ++i) {
        const u8 b = rd8(c, c.r[4] + i);
        wr8(c, kseg0(kmem::kStrtok) + i, b);
        if (!b) break;
      }
      wr8(c, kseg0(kmem::kStrtok) + i, 0);
      k.strtok_next = kseg0(kmem::kStrtok);
    }
    const u32 start = k.strtok_next;
    if (!start || (!rd8(c, start) && start != kseg0(kmem::kStrtok))) {
      c.r[2] = 0;
      k.strtok_next = 0;
      return;
    }
    auto is_sep = [&](u8 b) {
      for (u32 j = 0; rd8(c, list + j); ++j)
        if (rd8(c, list + j) == b) return true;
      return false;
    };
    u32 q = start;
    while (rd8(c, q) && !is_sep(rd8(c, q))) ++q;
    if (!rd8(c, q)) {  // last fragment
      k.strtok_next = 0;
      c.r[2] = rd8(c, start) || start == kseg0(kmem::kStrtok) ? start : 0;
      return;
    }
    const u8 sep = rd8(c, q);
    wr8(c, q, 0);
    ++q;
    // Retail bug: runs of separators are skipped only when the list holds a single character.
    if (rd8(c, list) && !rd8(c, list + 1))
      while (rd8(c, q) == sep) ++q;
    k.strtok_next = q;
    c.r[2] = start;
  });
  def(0, 0x24, "strstr", [](KernelState&, Cpu& c) {
    u32 str = c.r[4];
    const u32 sub = c.r[5];
    c.r[2] = 0;
    if (!str || !sub) return;
    if (!rd8(c, sub)) {
      c.r[2] = str;
      return;
    }
    for (;;) {
      u32 s = str, t = sub;
      while (rd8(c, t) && rd8(c, s) == rd8(c, t)) {
        ++s;
        ++t;
      }
      if (!rd8(c, t)) {
        c.r[2] = str;
        return;
      }
      if (!rd8(c, s)) return;
      str = s == str ? s + 1 : s;  // retail bug: resumes at the mismatch, not one past the old start
    }
  });

  // Character and number conversion.
  def(0, 0x0a, "todigit", [](KernelState&, Cpu& c) {
    const u8 b = static_cast<u8>(c.r[4]);
    c.r[2] = (b >= '0' && b <= '9') ? b - '0' : ((b | 0x20) >= 'a' && (b | 0x20) <= 'z') ? (b | 0x20) - 'a' + 10 : 0x98967f;
  });
  def(0, 0x25, "toupper", [](KernelState&, Cpu& c) {
    const u8 b = static_cast<u8>(c.r[4]);
    c.r[2] = (b >= 'a' && b <= 'z') ? b - 0x20 : b;
  });
  def(0, 0x26, "tolower", [](KernelState&, Cpu& c) {
    const u8 b = static_cast<u8>(c.r[4]);
    c.r[2] = (b >= 'A' && b <= 'Z') ? b + 0x20 : b;
  });
  auto abs_fn = [](KernelState&, Cpu& c) { c.r[2] = static_cast<s32>(c.r[4]) < 0 ? 0u - c.r[4] : c.r[4]; };
  def(0, 0x0e, "abs", abs_fn);
  def(0, 0x0f, "labs", abs_fn);
  def(0, 0x0d, "strtol", [](KernelState&, Cpu& c) {
    if (!c.r[4]) {
      c.r[2] = 0;
      return;
    }
    const Parsed r = parse_number(c, c.r[4], c.r[6], true, false);
    if (c.r[5]) wr32(c, c.r[5], r.end);
    c.r[2] = r.value;
  });
  def(0, 0x0c, "strtoul", [](KernelState&, Cpu& c) {
    if (!c.r[4]) {
      c.r[2] = 0;
      return;
    }
    const Parsed r = parse_number(c, c.r[4], c.r[6], false, false);
    if (c.r[5]) wr32(c, c.r[5], r.end);
    c.r[2] = r.value;
  });
  auto atoi_fn = [](KernelState&, Cpu& c) { c.r[2] = c.r[4] ? parse_number(c, c.r[4], 10, true, true).value : 0; };
  def(0, 0x10, "atoi", atoi_fn);
  def(0, 0x11, "atol", atoi_fn);
  def(0, 0x12, "atob", [](KernelState&, Cpu& c) {
    const Parsed r = parse_number(c, c.r[4], 10, true, false);
    wr32(c, c.r[5], r.value);
    c.r[2] = r.end;
  });
  auto fpu_fn = [](KernelState& k, Cpu& c) { k.fatal_exception(c, "coprocessor unusable (atof/strtod use the absent FPU)", 0, 0); };
  def(0, 0x0b, "atof", fpu_fn);
  def(0, 0x32, "strtod", fpu_fn);
  def(0, 0x2f, "rand", [](KernelState& k, Cpu& c) {
    k.rand_seed = k.rand_seed * 0x41c64e6du + 0x3039;
    c.r[2] = (k.rand_seed >> 16) & 0x7fff;
  });
  def(0, 0x30, "srand", [](KernelState& k, Cpu& c) { k.rand_seed = c.r[4]; });

  // Searching and sorting with game callbacks.
  def(0, 0x31, "qsort", [](KernelState&, Cpu& c) {
    const u32 base = c.r[4], n = c.r[5], width = c.r[6], cmp = c.r[7];
    if (n < 2 || !width) return;
    auto compare = [&](u32 i, u32 j) {
      c.r[4] = base + i * width;
      c.r[5] = base + j * width;
      call(c, cmp);
      return static_cast<s32>(c.r[2]);
    };
    std::vector<u8> a(width), b(width);
    auto swap_elems = [&](u32 i, u32 j) {
      if (i == j) return;
      read_bytes(c, base + i * width, a.data(), width);
      read_bytes(c, base + j * width, b.data(), width);
      write_bytes(c, base + i * width, b.data(), width);
      write_bytes(c, base + j * width, a.data(), width);
    };
    // Heapsort: in place, no recursion, no quadratic worst case, only compare and swap.
    auto sift = [&](u32 root, u32 end) {
      for (;;) {
        u32 child = 2 * root + 1;
        if (child >= end) return;
        if (child + 1 < end && compare(child, child + 1) < 0) ++child;
        if (compare(root, child) >= 0) return;
        swap_elems(root, child);
        root = child;
      }
    };
    for (u32 i = n / 2; i-- > 0;) sift(i, n);
    for (u32 end = n - 1; end > 0; --end) {
      swap_elems(0, end);
      sift(0, end);
    }
  });
  def(0, 0x35, "lsearch", [](KernelState&, Cpu& c) {
    const u32 key = c.r[4], base = c.r[5], n = c.r[6], width = c.r[7], cmp = rd32(c, c.r[29] + 0x10);
    for (u32 i = 0; i < n; ++i) {
      c.r[4] = key;
      c.r[5] = base + i * width;
      call(c, cmp);
      if (c.r[2] == 0) {
        c.r[2] = base + i * width;
        return;
      }
    }
    c.r[2] = 0;
  });
  def(0, 0x36, "bsearch", [](KernelState&, Cpu& c) {
    const u32 key = c.r[4], base = c.r[5], width = c.r[7], cmp = rd32(c, c.r[29] + 0x10);
    u32 lo = 0, hi = c.r[6];
    while (lo < hi) {
      const u32 mid = lo + (hi - lo) / 2;
      c.r[4] = key;
      c.r[5] = base + mid * width;
      call(c, cmp);
      const s32 r = static_cast<s32>(c.r[2]);
      if (r == 0) {
        c.r[2] = base + mid * width;
        return;
      }
      if (r < 0) hi = mid;
      else lo = mid + 1;
    }
    c.r[2] = 0;
  });

  // setjmp stores the ABI-saved registers; a longjmp would have to resume a different host call stack, which generated code cannot do.
  def(0, 0x13, "setjmp", [](KernelState&, Cpu& c) {
    const u32 buf = c.r[4];
    wr32(c, buf, c.r[31]);
    wr32(c, buf + 4, c.r[29]);
    wr32(c, buf + 8, c.r[30]);
    for (unsigned i = 0; i < 8; ++i) wr32(c, buf + 0xc + 4 * i, c.r[16 + i]);
    wr32(c, buf + 0x2c, c.r[28]);
    c.r[2] = 0;
  });
  def(0, 0x14, "longjmp", [](KernelState& k, Cpu& c) { k.fatal_exception(c, "longjmp: cannot resume a different host call stack", c.r[31], 0); });

  // TTY output: the console is the process's stderr.
  def(0, 0x3f, "printf", [](KernelState& k, Cpu& c) {
    const std::string s = k.format_printf(c, c.r[4], 5);
    k.put_text(s);
    c.r[2] = static_cast<u32>(s.size());
  });
  def2(0, 0x3e, 1, 0x3f, "puts", [](KernelState& k, Cpu& c) {
    k.put_text(c.r[4] ? read_cstr(c, c.r[4]) + "\n" : "<NULL>");
    c.r[2] = 0;
  });
  def2(0, 0x3c, 1, 0x3d, "putchar", [](KernelState& k, Cpu& c) {
    k.put_text(std::string(1, static_cast<char>(c.r[4])));
    c.r[2] = c.r[4] & 0xff;
  });
  def2(0, 0x3b, 1, 0x3c, "getchar", [](KernelState&, Cpu& c) { c.r[2] = 0xffffffffu; });  // the TTY has no input
  def2(0, 0x3d, 1, 0x3e, "gets", [](KernelState&, Cpu& c) {
    if (c.r[4]) wr8(c, c.r[4], 0);
    c.r[2] = c.r[4];
  });
}

}  // namespace ps1rt
