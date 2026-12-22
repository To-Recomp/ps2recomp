// SPDX-License-Identifier: GPL-3.0-or-later
// ATRAC3plus audio decoder (the codec of the PSP's .at3 files and PMF movie soundtracks).
//
// A frame holds 2048 samples per channel and occupies one block (the RIFF block-align, 376 bytes at 64 kbit/s
// stereo 44.1 kHz). The bitstream is read MSB first; a frame starts with a zero bit followed by channel units
// (mono / stereo) each introduced by a 2-bit type, closed by the terminator type 3.
#pragma once

#include <cstddef>
#include <memory>

#include "psprt/types.hpp"

namespace psprt {

class Atrac3plusDecoder {
public:
    static constexpr unsigned kSamplesPerFrame = 2048;  // per channel
    static constexpr int kErrNotInitialised = -1;
    static constexpr int kErrBitstream = -2;

    Atrac3plusDecoder();
    ~Atrac3plusDecoder();
    Atrac3plusDecoder(const Atrac3plusDecoder&) = delete;
    Atrac3plusDecoder& operator=(const Atrac3plusDecoder&) = delete;

    // channels 1..8 (1 and 2 are what the PSP uses), block_align = bytes per frame.
    bool init(unsigned channels, unsigned block_align);
    // Forgets all inter-frame state (as after a seek); parameters are kept.
    void reset();
    unsigned channels() const;

    // Decodes one frame of `len` bytes (at most block_align are used) into 2048 interleaved s16 samples per
    // channel. Returns the number of samples per channel (2048), or a negative kErr* code on a bitstream
    // error (the output is then undefined and the caller should emit silence). The decoder keeps the overlap
    // state of the previous frame, so frames must be fed in order.
    int decode_frame(const u8* frame, size_t len, s16* out_interleaved);

    // Same, producing floating point output (full scale = +-1.0) in one plane per channel (2048 floats each).
    int decode_frame_f32(const u8* frame, size_t len, float* const* planes);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace psprt
