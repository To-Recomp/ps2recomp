// SPDX-License-Identifier: GPL-3.0-or-later
// The GIF: turns the packet streams of its three paths into register writes and image data for the GS.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "ps2rt/gs.hpp"

namespace ps2rt {

class Gif {
public:
  // With `pipelined` the GIF parses the stream itself, on the thread that submits it, and hands the register writes and image data to
  // a worker thread that does the drawing, so the EE (and the VU1 it runs) goes on while the GS draws, as on the hardware. What the
  // program can see of the GS does not depend on how far the worker has got: SIGNAL, FINISH and LABEL take effect when the stream
  // reaches them (as they do when the GS draws in step), a DMA transfer into the GIF is over after its modelled time, and anything
  // that reads the drawing's results (local memory, a RESET) waits for the worker first. The same program therefore runs the same on
  // either setting. The queue is bounded: the producer waits when the GS falls far behind.
  explicit Gif(Gs& gs, bool pipelined = false);
  ~Gif();
  Gif(const Gif&) = delete;
  Gif& operator=(const Gif&) = delete;

  // Feeds `qwords` quadwords (16 bytes each) of a packet stream that arrives over `path` (1: VU1 XGKICK, 2: VIF1 DIRECT/DIRECTHL,
  // 3: DMA channel 2). The stream may be cut at any quadword boundary between calls: tag state is kept per path. Tags are GIF tags
  // (NLOOP, EOP, PRE/PRIM, FLG PACKED/REGLIST/IMAGE/disabled, NREG, REGS). PACKED data goes through the register-specific packed
  // formats (PRIM, RGBAQ, ST, UV, XYZF2, XYZ2, TEX0, CLAMP, FOG, XYZF3, XYZ3, A+D, NOP).
  void submit(int path, const std::uint8_t* data, std::size_t qwords);

  // PATH3 behind a mask. While MSKPATH3 (VIF1) or GIF_MODE.M3R holds PATH3 back, what DMA channel 2 sends is kept here, unparsed; the
  // VIF decoder takes whole GIF packets out (up to the tag with EOP) when the program lifts the mask, and puts them into the stream
  // that feeds paths 1 and 2 at that point. A program that opens the mask for a moment between draws (Tales of the Abyss does, with
  // a FLUSHE before, once per packet of a texture upload that overwrites what the draws before it used) so gets the packets and the
  // draws in the order it gave them.
  void hold_path3(const std::uint8_t* data, std::size_t qwords);
  // Moves the next packet (all: everything held) to `out`, as many whole GIF tags as the held data allows; a packet that is only partly
  // here is moved as far as it goes and the rest follows with the next call. False when nothing was held.
  bool take_path3(std::vector<std::uint8_t>& out, bool all);
  bool path3_held() const;

  // Waits until everything submitted so far has been drawn (and, with set_upstream_wait, until the stage that feeds paths 1 and 2 has
  // handed over everything the program gave it).
  void flush();

  // SIGNAL, FINISH and LABEL writes (GS registers 0x60-0x62) found in a stream. By default the GIF applies them to the GS the moment
  // the stream reaches them; a thread that registered a vector with capture_events() collects them there instead and the owner of
  // the vector applies them later, in order, with apply_event() (the VU1 thread does: the machine sees them at a point of the
  // program's own choosing, not when the host's threads happen to get there).
  struct Event {
    std::uint8_t reg = 0;
    std::uint64_t value = 0;
  };
  static void capture_events(std::vector<Event>* into);  // for the calling thread; nullptr stops
  void apply_event(const Event& e);

  // Something upstream of the GIF (the VU1 thread) works asynchronously on paths 1 and 2 and `wait` brings it up to date: called
  // before a PATH3 packet is taken (the paths keep the order the program gave them) and by flush(). Never called from the thread
  // that submits on paths 1 and 2. nullptr removes it.
  void set_upstream_wait(std::function<void()> wait);
  bool pipelined() const { return worker_ != nullptr; }
  // "GIF: 1200 batches of 31 ops on average ..." for the speed summary (empty when the GIF draws in step).
  std::string stats() const;

private:
  struct Impl;
  struct Worker;
  void hand_over();
  Impl* impl_;
  Gs* gs_;
  Worker* worker_ = nullptr;
  std::function<void()> upstream_wait_;
  struct Hold {
    mutable std::mutex mu;
    std::vector<std::uint8_t> bytes;
    std::size_t head = 0;       // first unread byte of `bytes`
    std::uint64_t remain = 0;   // data quadwords still to come of the tag being taken
    bool eop = true;            // that tag ends its packet
  };
  Hold hold_;
};

}  // namespace ps2rt
