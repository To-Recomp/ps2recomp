// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/vu0.hpp"
#include "vu0_impl.hpp"

namespace ps2rt::vu0 {

using namespace detail;

namespace {
constexpr int kFsLane[3] = {1, 2, 0};
constexpr int kFtLane[3] = {2, 0, 1};

double product(const Cpu& c, unsigned fs, unsigned ft, int i) {
  return din(c.vu.vf[fs].f[kFsLane[i]]) * din(c.vu.vf[ft].f[kFtLane[i]]);
}
}  // namespace

void exec_opmula(Cpu& c, u32 raw) {
  const u32 dest = (raw >> 21) & 0xE;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31;
  Out o;
  for (int i = 0; i < 3; ++i) {
    if (lane(dest, i)) o.v[i] = lane_out(o, i, product(c, fs, ft, i));
  }
  write_acc(c, dest, o);
}

void exec_opmsub(Cpu& c, u32 raw) {
  const u32 dest = (raw >> 21) & 0xE;
  const unsigned ft = (raw >> 16) & 31, fs = (raw >> 11) & 31, fd = (raw >> 6) & 31;
  Out o;
  for (int i = 0; i < 3; ++i) {
    if (lane(dest, i)) o.v[i] = lane_out(o, i, din(c.vu.acc[i]) - product(c, fs, ft, i));
  }
  write(c, fd, dest, o);
}

}  // namespace ps2rt::vu0
