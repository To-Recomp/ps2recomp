// SPDX-License-Identifier: GPL-3.0-or-later
#include "psprt/at3.hpp"

#include <cstring>

namespace psprt {

namespace {

u16 rd16(const u8* p) { return static_cast<u16>(p[0] | (p[1] << 8)); }
u32 rd32(const u8* p) { return static_cast<u32>(p[0]) | (static_cast<u32>(p[1]) << 8) | (static_cast<u32>(p[2]) << 16) | (static_cast<u32>(p[3]) << 24); }

// bfaa23e9-58cb-7144-a119-fffa01e4ce62 in file byte order.
const u8 kAtrac3plusGuid[16] = {0xbf, 0xaa, 0x23, 0xe9, 0x58, 0xcb, 0x71, 0x44,
                                0xa1, 0x19, 0xff, 0xfa, 0x01, 0xe4, 0xce, 0x62};

}  // namespace

bool At3File::parse(const u8* data, size_t size) {
    *this = At3File{};
    auto fail = [&](const char* msg) {
        error = msg;
        return false;
    };

    if (size < 12 || std::memcmp(data, "RIFF", 4) != 0 || std::memcmp(data + 8, "WAVE", 4) != 0)
        return fail("not a RIFF/WAVE file");

    bool have_fmt = false, have_data = false;
    size_t pos = 12;
    while (pos + 8 <= size) {
        const u8* ck = data + pos;
        size_t csize = rd32(ck + 4);
        size_t body = pos + 8;
        size_t avail = size - body;
        size_t usable = csize < avail ? csize : avail;  // a truncated last chunk (data) is tolerated

        if (!std::memcmp(ck, "fmt ", 4)) {
            if (usable < 16) return fail("fmt chunk too short");
            const u8* f = data + body;
            u16 tag = rd16(f);
            channels = rd16(f + 2);
            sample_rate = rd32(f + 4);
            avg_bytes_per_sec = rd32(f + 8);
            block_align = rd16(f + 12);
            if (tag != 0xFFFE) return fail("not WAVE_FORMAT_EXTENSIBLE (not ATRAC3plus)");
            if (usable < 40) return fail("fmt chunk too short for the extensible header");
            if (std::memcmp(f + 24, kAtrac3plusGuid, 16) != 0) return fail("sub-format is not ATRAC3plus");
            // After the GUID: u16 version (1) and the big-endian parameter word.
            if (usable >= 44) codec_params = static_cast<unsigned>((f[42] << 8) | f[43]);
            have_fmt = true;
        } else if (!std::memcmp(ck, "fact", 4)) {
            if (usable >= 4) total_samples = rd32(data + body);
            if (usable >= 8) start_offset = rd32(data + body + 4);
        } else if (!std::memcmp(ck, "smpl", 4)) {
            if (usable >= 36) {
                const u8* s = data + body;
                u32 n = rd32(s + 28);
                for (u32 i = 0; i < n && 36 + size_t(i + 1) * 24 <= usable; ++i) {
                    const u8* l = s + 36 + size_t(i) * 24;
                    At3Loop loop;
                    loop.start = rd32(l + 8);
                    loop.end = rd32(l + 12);
                    loop.play_count = rd32(l + 20);
                    loops.push_back(loop);
                }
            }
        } else if (!std::memcmp(ck, "data", 4)) {
            data_offset = body;
            data_size = usable;
            have_data = true;
        }
        pos = body + csize + (csize & 1);
    }

    if (!have_fmt) return fail("missing fmt chunk");
    if (!have_data) return fail("missing data chunk");
    if (!channels || !sample_rate || !block_align) return fail("invalid fmt fields");

    frame_count = static_cast<u32>(data_size / block_align);
    data_size = size_t(frame_count) * block_align;
    return true;
}

}  // namespace psprt
