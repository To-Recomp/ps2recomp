// SPDX-License-Identifier: GPL-3.0-or-later
// Parser of the RIFF/WAVE container of PSP ATRAC3plus files (.at3): WAVE_FORMAT_EXTENSIBLE (0xFFFE) with the
// ATRAC3plus sub-format GUID, a `fact` chunk with the sample count, an optional `smpl` chunk with loop points
// and the `data` chunk made of fixed-size frames (one frame = block-align bytes = 2048 samples per channel).
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "psprt/types.hpp"

namespace psprt {

struct At3Loop {
    u32 start = 0;       // first sample of the loop
    u32 end = 0;         // last sample of the loop (inclusive, as stored in the file)
    u32 play_count = 0;  // 0 = forever
};

struct At3File {
    static constexpr u32 kSamplesPerFrame = 2048;
    // Samples the codec adds in front of the signal, on top of the `fact` start offset (the value the PSP
    // firmware / PPSSPP use for ATRAC3plus; it cannot be derived from the stream itself).
    static constexpr u32 kCodecDelay = 0x170;

    unsigned channels = 0;
    unsigned sample_rate = 0;
    unsigned avg_bytes_per_sec = 0;
    unsigned block_align = 0;    // bytes per frame
    unsigned codec_params = 0;   // ATRAC3plus parameter word (bits 0-9: (block_align-8)/8, bits 10-12: channels)

    u32 total_samples = 0;       // `fact` sample count per channel (includes the start offset)
    u32 start_offset = 0;        // `fact` second field: samples to skip at the start of the decoded signal

    std::vector<At3Loop> loops;  // `smpl` loops (usually none or one)

    size_t data_offset = 0;      // file offset of the first frame
    size_t data_size = 0;        // bytes of whole frames available in the file
    u32 frame_count = 0;         // data_size / block_align

    std::string error;           // set by a failed parse()

    // Samples to discard from the beginning of the decoded stream.
    u32 skip_samples() const { return start_offset + kCodecDelay; }
    bool has_loop() const { return !loops.empty(); }
    size_t frame_offset(u32 n) const { return data_offset + size_t(n) * block_align; }
    // Frame holding the given decoded sample position (before skipping).
    u32 frame_of_sample(u64 sample) const { return static_cast<u32>(sample / kSamplesPerFrame); }

    bool parse(const u8* data, size_t size);
    bool parse(const std::vector<u8>& file) { return parse(file.data(), file.size()); }
};

}  // namespace psprt
