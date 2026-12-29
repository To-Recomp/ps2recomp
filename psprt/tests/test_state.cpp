// SPDX-License-Identifier: GPL-3.0-or-later
// The byte stream of save states: plain data, vectors, strings and sparse blocks round-trip; a short or mismatching stream is refused, never read past its end.
#include <cstdio>
#include <string>
#include <vector>

#include "psprt/state.hpp"

using namespace psprt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

int main() {
  struct P { u32 a; u16 b; };
  std::vector<u8> bytes;
  {
    Ar w(bytes);
    u32 x = 0xdeadbeef;
    P p{7, 9};
    std::vector<u32> v{1, 2, 3};
    std::string s = "hello";
    std::vector<u8> big(3 * 4096 + 100, 0);
    big[5000] = 42;
    big[big.size() - 1] = 7;
    w.tag(0x1234);
    w(x)(p)(v)(s);
    w.sparse(big);
  }
  CHECK(bytes.size() < 3 * 4096);  // the zero pages cost a flag each
  {
    Ar r(bytes.data(), bytes.size());
    u32 x = 0;
    P p{};
    std::vector<u32> v;
    std::string s;
    std::vector<u8> big(3 * 4096 + 100, 0xff);
    r.tag(0x1234);
    r(x)(p)(v)(s);
    r.sparse(big);
    CHECK(r.ok() && r.left() == 0);
    CHECK(x == 0xdeadbeef && p.a == 7 && p.b == 9 && v.size() == 3 && v[2] == 3 && s == "hello");
    CHECK(big[5000] == 42 && big[big.size() - 1] == 7 && big[0] == 0 && big[4096] == 0 && big[8192 + 4095] == 0);
  }
  {  // a block of another size is another machine; a wrong marker or a short stream fails
    Ar r(bytes.data(), bytes.size());
    r.tag(0x9999);
    CHECK(!r.ok());
    Ar r2(bytes.data(), bytes.size() / 2);
    u32 x = 0;
    P p{};
    std::vector<u32> v;
    std::string s;
    std::vector<u8> big(3 * 4096 + 100);
    r2.tag(0x1234);
    r2(x)(p)(v)(s);
    r2.sparse(big);
    CHECK(!r2.ok());
    Ar r3(bytes.data(), bytes.size());
    r3.tag(0x1234);
    r3(x)(p)(v)(s);
    std::vector<u8> other(4096);
    r3.sparse(other);
    CHECK(!r3.ok());
  }
  if (g_failures) return 1;
  std::puts("psprt state tests passed");
  return 0;
}
