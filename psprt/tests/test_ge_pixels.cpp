// SPDX-License-Identifier: GPL-3.0-or-later
// The pixel arithmetic of the software GE (psprt/src/ge_pixels.hpp): the division-free 8-bit multiply against the division for every pair, and the
// SIMD row kernel against a per-pixel reference written from the pipeline's definition, over random operations, buffers and row lengths.
#include <cstring>
#include <vector>

#include "ge_pixels.hpp"
#include "test_util.hpp"

using namespace psprt;

namespace {

struct Rng {
  u64 s = 0x9e3779b97f4a7c15ull;
  u32 next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<u32>(s >> 16);
  }
  u32 below(u32 n) { return next() % n; }
};

bool passes(u32 func, int a, int b) {
  switch (func) {
    case 0: return false;
    case 1: return true;
    case 2: return a == b;
    case 3: return a != b;
    case 4: return a < b;
    case 5: return a <= b;
    case 6: return a > b;
    default: return a >= b;
  }
}

u32 packed(int fmt, u32 c) {
  switch (fmt) {
    case 0: return pix::pack_rgb<0>(c);
    case 1: return pix::pack_rgb<1>(c);
    default: return pix::pack_rgb<2>(c);
  }
}

// What one pixel becomes, by the book: the colour and alpha of the fragment, the tests, the alpha field and the write mask.
u32 reference_pixel(const pix::PlainOp& o, u32 texel, u32 old) {
  const u32 col = o.tex ? texel & 0x00ffffffu : o.flat & 0x00ffffffu;
  const int ca = o.alpha_from_texel ? static_cast<int>(texel >> 24) : o.a;
  bool write = true;
  if (o.atest && !passes(o.afunc, ca & o.amask, o.aref)) write = false;
  if (o.ctest) {
    const bool eq = ((col ^ o.cref) & o.cmask) == 0;
    if (o.cfunc == 0 || (o.cfunc == 2 && !eq) || (o.cfunc == 3 && eq)) write = false;
  }
  if (!write) return old;
  if (o.fmt == 3) {
    const u32 n = col | o.alpha_set | (old & o.keep_alpha);
    return (old & o.wmask) | (n & ~o.wmask);
  }
  const u32 n = (packed(o.fmt, col) | o.alpha_set | (old & o.keep_alpha)) & 0xffffu;
  return ((old & o.wmask) | (n & ~o.wmask)) & 0xffffu;
}

}  // namespace

int main() {
  // mul255: (a * b + 127) / 255 for every pair of bytes.
  for (int a = 0; a < 256; a++)
    for (int b = 0; b < 256; b++)
      if (pix::mul255(a, b) != (a * b + 127) / 255) {
        CHECK(pix::mul255(a, b) == (a * b + 127) / 255);
        return 1;
      }

  Rng rng;
  int kernel_pixels = 0;
  for (int iter = 0; iter < 4000; iter++) {
    pix::PlainOp o;
    o.fmt = static_cast<int>(rng.below(4));
    o.tex = rng.below(4) != 0;
    o.alpha_from_texel = o.tex && rng.below(2);
    o.flat = rng.next() & 0x00ffffffu;
    o.a = static_cast<int>(rng.below(256));
    o.atest = rng.below(2);
    o.afunc = rng.below(8);
    o.amask = rng.below(2) ? 255 : static_cast<int>(rng.below(256));
    o.aref = static_cast<int>(rng.below(256));
    o.ctest = rng.below(2);
    o.cfunc = rng.below(4);
    o.cmask = rng.below(2) ? 0x00ffffffu : rng.next() & 0x00ffffffu;
    o.cref = rng.below(3) == 0 ? o.flat : rng.next() & 0x00ffffffu;
    const u32 amask16 = o.fmt == 1 ? 0x8000u : o.fmt == 2 ? 0xf000u : 0u;
    switch (rng.below(3)) {
      case 0: o.keep_alpha = o.fmt == 3 ? 0xff000000u : amask16; break;
      case 1: o.alpha_set = o.fmt == 3 ? rng.below(256) << 24 : (rng.next() & amask16); break;
      default: break;
    }
    o.wmask = rng.below(3) == 0 ? (o.fmt == 3 ? rng.next() : rng.next() & 0xffffu) : 0u;
    const int n = static_cast<int>(rng.below(40));
    const int bpp = o.fmt == 3 ? 4 : 2;
    std::vector<u32> texels(static_cast<size_t>(n) + 8);
    for (u32& t : texels) {
      t = rng.next();
      if (rng.below(3) == 0) t = (t & 0xff000000u) | (o.cref & 0x00ffffffu);  // colour test hits
      if (rng.below(4) == 0) t = (t & 0x00ffffffu) | (static_cast<u32>(o.aref) << 24);  // alpha test hits
    }
    std::vector<u8> buf(static_cast<size_t>(n) * bpp + 16), want;
    for (u8& b : buf) b = static_cast<u8>(rng.next());
    want = buf;
    const int done = pix::plain_row(o, buf.data() + 2, texels.data(), n);
    kernel_pixels += done;
    CHECK(done >= 0 && done <= n && (done == 0 || done >= n - 7));
    for (int i = 0; i < done; i++) {
      u8* p = want.data() + 2 + i * bpp;
      u32 old = 0;
      std::memcpy(&old, p, static_cast<size_t>(bpp));
      const u32 res = reference_pixel(o, texels[static_cast<size_t>(i)], old);
      std::memcpy(p, &res, static_cast<size_t>(bpp));
    }
    if (buf != want) {
      std::fprintf(stderr, "iteration %d: fmt %d n %d done %d differs\n", iter, o.fmt, n, done);
      CHECK(buf == want);
      break;
    }
  }
#ifdef PSPRT_GE_SSE2
  if (pix::simd_enabled()) CHECK(kernel_pixels > 20000);  // the kernel really ran
#endif
  return g_failures ? 1 : 0;
}
