// SPDX-License-Identifier: GPL-3.0-or-later
// PLACEHOLDER: replaced by the R3000A interpreter.
#include <cstdio>
#include <cstdlib>
#include "ps1rt/dispatch.hpp"
namespace ps1rt {
void interpret(Cpu&, u32 entry) { std::fprintf(stderr, "ps1rt: no code at 0x%08x\n", entry); std::abort(); }
}  // namespace ps1rt
