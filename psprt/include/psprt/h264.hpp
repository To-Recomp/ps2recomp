// SPDX-License-Identifier: GPL-3.0-or-later
// Software H.264/AVC video decoder for the movies of PSP games (PSMF): Baseline and Main profile, 8-bit 4:2:0, progressive frames,
// I/P/B slices, CAVLC and CABAC, intra 4x4/16x16/PCM, quarter-pel inter prediction with several reference frames, explicit and implicit
// weighted prediction, spatial and temporal direct prediction, scaling matrices, the in-loop deblocking filter and DPB output order.
// Not supported (such pictures are dropped and counted as errors): field and MBAFF coding, slice groups (FMO), SP/SI slices, data
// partitioning, the 8x8 transform (High profile) and other chroma formats or bit depths.
// Corrupt or truncated input never crashes the decoder: the damaged macroblocks are concealed and the next picture decodes normally.
#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "psprt/types.hpp"

namespace psprt::h264 {

// One decoded picture in display order (cropped to the visible area). y has w*h bytes, u and v have ((w+1)/2)*((h+1)/2) each.
struct Frame {
  int w = 0;
  int h = 0;
  std::vector<u8> y, u, v;
  s64 pts = 0;  // the time stamp given with the access unit the picture came from
};

class Decoder {
public:
  Decoder();
  ~Decoder();
  Decoder(const Decoder&) = delete;
  Decoder& operator=(const Decoder&) = delete;

  // Forgets everything (parameter sets, reference pictures, queued output).
  void reset();

  // Decodes one access unit: annex-B NAL units (start code prefixed), usually an AUD, parameter sets, SEI and one coded picture. The
  // picture is complete after the call; `pts` goes with the picture. Returns the number of problems met (damaged or unsupported
  // NAL units, concealed macroblocks); 0 means a clean decode.
  int decode(const u8* data, std::size_t size, s64 pts);

  // The next picture in display order, or false when none is ready. Pictures come out as soon as the DPB rules allow (immediately when
  // the stream does not reorder).
  bool next_frame(Frame& out);

  // End of the stream: releases every picture still waiting for output (in display order).
  void flush();

  // Size of the pictures of the active sequence (0 before the first sequence parameter set).
  int width() const;
  int height() const;
  // Totals since construction or reset().
  std::size_t pictures_decoded() const;
  std::size_t errors() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

// Converts a picture to RGBA8888 (R in the lowest byte), BT.601 limited range ("studio swing": Y 16..235, Cb/Cr 16..240). `stride` is
// the byte distance between rows of `rgba` (at least 4*w). Alpha is 255.
void yuv420_to_rgba(const Frame& f, u8* rgba, std::size_t stride);

}  // namespace psprt::h264
