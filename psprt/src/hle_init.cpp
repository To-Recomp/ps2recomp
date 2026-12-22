// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/machine.hpp"

namespace psprt {

void hle_init_kernel();
void hle_init_io();
void hle_init_display();
void hle_init_misc();
void hle_init_mpeg();
void hle_init_audio();
void hle_init_sas();
void hle_init_atrac();
void hle_init_extra();
void hle_init_sdk();

void hle_init_all() {
  static bool done = false;
  if (done) return;
  done = true;
  hle_init_kernel();
  hle_init_io();
  hle_init_display();
  hle_init_misc();
  hle_init_mpeg();
  hle_init_audio();
  hle_init_sas();
  hle_init_atrac();
  hle_init_extra();
  hle_init_sdk();
}

}  // namespace psprt
