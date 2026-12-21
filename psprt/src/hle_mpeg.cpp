// SPDX-License-Identifier: GPL-3.0-or-later
// sceMpeg: movie playback. Not implemented yet: every call reports an error code the game can react to.
#include "psprt/machine.hpp"

namespace psprt {

namespace {
void fail(Cpu& c) { RETV(0x80618001u); }
const HleEntry kTable[] = {
    {"sceMpeg", "sceMpegInit", fail},
    {"sceMpeg", "sceMpegQueryMemSize", fail},
    {"sceMpeg", "sceMpegCreate", fail},
    {"sceMpeg", "sceMpegRingbufferQueryMemSize", fail},
    {"sceMpeg", "sceMpegRingbufferConstruct", fail},
    {"sceMpeg", "sceMpegRingbufferDestruct", fail},
    {"sceMpeg", "sceMpegRingbufferPut", fail},
    {"sceMpeg", "sceMpegRingbufferAvailableSize", fail},
    {"sceMpeg", "sceMpegInitAu", fail},
    {"sceMpeg", "sceMpegAvcQueryYCbCrSize", fail},
    {"sceMpeg", "sceMpegQueryStreamOffset", fail},
    {"sceMpeg", "sceMpegQueryStreamSize", fail},
    {"sceMpeg", "sceMpegAvcCsc", fail},
    {"sceMpeg", "sceMpegRegistStream", fail},
    {"sceMpeg", "sceMpegUnRegistStream", fail},
    {"sceMpeg", "sceMpegDelete", fail},
    {"sceMpeg", "sceMpegAvcInitYCbCr", fail},
    {"sceMpeg", "sceMpegAtracDecode", fail},
    {"sceMpeg", "sceMpegFinish", fail},
    {"sceMpeg", "sceMpegAvcDecodeMode", fail},
    {"sceMpeg", "sceMpegMallocAvcEsBuf", fail},
    {"sceMpeg", "sceMpegFreeAvcEsBuf", fail},
    {"sceMpeg", "sceMpegGetAtracAu", fail},
    {"sceMpeg", "sceMpegAvcDecodeYCbCr", fail},
    {"sceMpeg", "sceMpegAvcDecodeStopYCbCr", fail},
    {"sceMpeg", "sceMpegQueryAtracEsSize", fail},
    {"sceMpeg", "sceMpegGetAvcAu", fail},
};
}  // namespace

void hle_init_mpeg() { hle_register_table(kTable, sizeof kTable / sizeof kTable[0]); }

}  // namespace psprt
