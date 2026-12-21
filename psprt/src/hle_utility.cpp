// SPDX-License-Identifier: GPL-3.0-or-later
// HLE of sceUtility: the message dialog (answered at once with "yes"/"ok") and the savedata dialog (see hle_savedata.cpp).
#include "kernel_internal.hpp"
#include "psprt/dispatch.hpp"
#include "psprt/ops.hpp"

namespace psprt {

namespace {

// pspUtilityDialogCommon: size, language, buttonSwap, graphicsThread, accessThread, fontThread, soundThread, result (0x1c), reserved[4].
struct Dialog {
  int status = 0;  // 0 none, 1 initialize, 2 visible, 3 quit, 4 finished
  int updates = 0;
  u32 param = 0;
};

Dialog g_msg;

void MsgDialogInitStart(Cpu& c) {
  g_msg = Dialog{};
  g_msg.status = 1;
  g_msg.param = arg(c, 0);
  ret(c, 0);
}
void MsgDialogUpdate(Cpu& c) {
  if (g_msg.status == 2 && ++g_msg.updates >= 3) {
    const u32 p = g_msg.param;
    wr32(c, p + 0x1c, 0);                                  // result: ok
    const u32 options = rd32(c, p + 0x238);
    wr32(c, p + 0x23c, (options & 0x10) ? 1u : 0u);       // buttonPressed: "yes" when the dialog has yes/no buttons
    g_msg.status = 3;
  }
  ret(c, 0);
}
void MsgDialogGetStatus(Cpu& c) {
  const int s = g_msg.status;
  if (s == 1) g_msg.status = 2;
  else if (s == 4) g_msg.status = 0;
  ret(c, static_cast<u32>(s));
}
void MsgDialogShutdownStart(Cpu& c) {
  if (g_msg.status == 3) g_msg.status = 4;
  ret(c, 0);
}

}  // namespace

void register_hle_utility() {
  register_hle("sceUtilityMsgDialogInitStart", MsgDialogInitStart);
  register_hle("sceUtilityMsgDialogUpdate", MsgDialogUpdate);
  register_hle("sceUtilityMsgDialogGetStatus", MsgDialogGetStatus);
  register_hle("sceUtilityMsgDialogShutdownStart", MsgDialogShutdownStart);
}

}  // namespace psprt
