// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <functional>

#include "ps1rt/device.hpp"
#include "ps1rt/state.hpp"

namespace ps1rt {

class Machine;

// The SPU: registers at 0x1f801c00..0x1f801e7f (device base 0x1f801c00): 24 voices (volume, pitch, start address, ADSR, repeat address),
// main/reverb volume, key on/off, noise, pitch modulation, reverb work area and parameters, the sound RAM transfer registers
// (address, FIFO, control, status), CD audio and external volume. 512 KiB of sound RAM with SPU-ADPCM decoding (including loop flags),
// the reverb, and an IRQ (Irq::Spu) when the IRQ address is read.
class Spu : public Device {
public:
  explicit Spu(Machine& machine);
  ~Spu() override;
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;
  void tick(u64 now) override;
  void sync(Ar& ar);  // save state: the registers, the memory and the progress of whatever the device is doing

  // DMA channel 4: main RAM <-> sound RAM at the transfer address.
  void dma_write(const u32* words, u32 count);
  void dma_read(u32* out, u32 count);

  // `speed` > 1 is fast-forward: each output frame is the average of `speed` consecutive frames of the queue (the sound plays `speed` times faster at the
  // pitch that goes with it, and the queue is drained as fast as the game fills it); frames the game has not produced yet leave silence instead of being
  // generated ahead of the emulated time.
  // Mixes `frames` stereo frames at 44100 Hz into `out` (interleaved signed 16-bit L,R). Thread-safe against register writes (the audio
  // device calls it from its own thread). The mix is also driven from tick() so that voices end and IRQs fire when nothing is listening.
  void render(s16* out, u32 frames, u32 speed = 1);
  // The frames queued (made by the emulation, not yet played), and dropping the newest ones down to `frames`: sound a paused game made while it ran on is not heard later.
  u32 queued();
  void trim_queue(u32 frames);
  // CD audio (CDDA and XA-ADPCM): called once per 44100 Hz frame while the CD controller is playing; returns false when there is none.
  std::function<bool(s16& left, s16& right)> cd_audio;
  // External audio (expansion port, I2SB): same contract as cd_audio, mixed with the BVOL registers when ATTR.bit1 is set.
  std::function<bool(s16& left, s16& right)> ext_audio;

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
