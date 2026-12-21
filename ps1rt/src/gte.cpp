// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the GTE implementation.
#include "ps1rt/gte.hpp"
namespace ps1rt {
u32 Gte::mfc2(unsigned r) const { return data[r & 31]; }
void Gte::mtc2(unsigned r, u32 v) { data[r & 31] = v; }
u32 Gte::cfc2(unsigned r) const { return ctrl[r & 31]; }
void Gte::ctc2(unsigned r, u32 v) { ctrl[r & 31] = v; }
void Gte::command(u32) {}
}  // namespace ps1rt
