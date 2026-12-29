// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <string>

#include "ps1rt/device.hpp"
#include "ps1rt/state.hpp"

namespace ps1rt {

class Machine;

// The CD-ROM controller (0x1f801800..0x1f801803, device base 0x1f801800) reading the player's own disc image (.cue with .bin tracks, 2352-byte
// raw sectors; data track and audio tracks). Commands with their interrupts and timing (Getstat, Setloc, ReadN/ReadS, SeekL/SeekP, Pause,
// Stop, Init, Mute/Demute, Setfilter, Setmode, GetID, GetTN/GetTD, GetlocL/P, Play, Test, ...), the parameter/response/data FIFOs and
// INT1..5, Irq::Cdrom. XA-ADPCM sectors (filter by file/channel) are decoded and played, CDDA tracks are played; both reach the SPU
// through Spu::cd_audio. Data sectors reach the CPU by DMA channel 3 (dma_read) or by the data register.
class Cdrom : public Device {
public:
  explicit Cdrom(Machine& machine);
  ~Cdrom() override;
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;
  void tick(u64 now) override;
  void sync(Ar& ar);  // save state: the registers, the memory and the progress of whatever the device is doing

  // Opens `path` (.cue or a single .bin/.iso). False with a message in `error` when it cannot be read.
  bool open(const std::string& path, std::string* error = nullptr);
  bool has_disc() const;
  // Disc change, as the player does it: open_lid() stops the motor and removes the disc (every command that needs a disc then fails with
  // "no disc"); close_lid() inserts another image, spins it up and leaves the "shell was opened" status bit set until the next Getstat, which
  // is how games notice a swap. The two calls are separated by the caller (a few seconds on the console).
  void open_lid();
  bool close_lid(const std::string& path, std::string* error = nullptr);

  void dma_read(u32* out, u32 count);  // DMA channel 3: words of the sector data buffer

  // One stereo frame of CD audio at 44100 Hz (CDDA or the XA channel being played), false when silent.
  bool audio_frame(s16& left, s16& right);

  // Absolute sector reads for tools and the runtime (user data of a data sector: 2048 bytes at +24 for Mode 2 Form 1).
  bool read_user_sectors(u32 lba, u32 count, u8* out);

  // Last logical block that the controller read into RAM by DMA 3 and the RAM address (the dispatcher uses it to recognise overlays).
  struct DmaNote { u32 lba = 0, count = 0, ram_addr = 0; };
  // The sector(s) the last DMA 3 transfer took: lba (logical block, 0 = 00:02:00) of the sector it began with and how many it covered.
  // ram_addr is left 0: the DMA controller does not tell the device where the words go.
  const DmaNote& last_dma() const;

  // Region of the licensed disc ('I' Japan, 'A' America, 'E' Europe) read from the licence sectors at the start of the disc; 0 when the
  // disc is missing, unlicensed or an audio disc. The controller accepts the disc of any region (GetID returns this disc's own SCEx).
  char disc_region() const;

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
