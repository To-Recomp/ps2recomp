// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <string>

#include "ps1rt/device.hpp"
#include "ps1rt/state.hpp"

namespace ps1rt {

class Machine;

// The controller and memory card port (SIO0, 0x1f801040..0x1f80105f, device base 0x1f801040): TX/RX data, status, mode, control, baud,
// the /ACK interrupt (Irq::Pad) after every transferred byte. Devices: digital pad (id 0x41), analog pad "DualShock" (id 0x73, with rumble
// bytes accepted), and the 128 KiB memory card (commands 'R', 'W', 'S' with the frame checksum, the "new card" flag in the status byte).
// Two ports, selected by control bit 13.
class Sio : public Device {
public:
  explicit Sio(Machine& machine);
  ~Sio() override;
  u32 read(u32 offset, unsigned size) override;
  void write(u32 offset, unsigned size, u32 value) override;
  void tick(u64 now) override;
  void sync(Ar& ar);  // save state: the registers, the memory and the progress of whatever the device is doing

  // Input from the front-end. `buttons` is the hardware word, active low (bit 0 select, 1 L3, 2 R3, 3 start, 4 up, 5 right, 6 down, 7 left,
  // 8 L2, 9 R2, 10 L1, 11 R1, 12 triangle, 13 circle, 14 cross, 15 square) with 1 = released; sticks are 0..255 centred on 128.
  void set_pad(unsigned port, u16 buttons, u8 right_x = 128, u8 right_y = 128, u8 left_x = 128, u8 left_y = 128, bool analog = false);
  // Rumble motors as last commanded by the game on a DualShock (small: on/off, large: 0..255); false when no analog pad is attached.
  bool pad_rumble(unsigned port, u8& small_motor, u8& large_motor) const;
  // Memory card images (128 KiB raw files, created formatted when missing). Empty path = no card in the slot.
  bool set_memcard(unsigned port, const std::string& path);
  // Direct access for the BIOS high-level emulation (the card file API works on the image, not through the serial protocol): the 128 KiB
  // image of the card in `port`, or nullptr without a card; call memcard_dirty() after changing it.
  u8* memcard_image(unsigned port);
  void memcard_dirty(unsigned port);
  // Writes dirty memory card data to its file.
  void flush();

private:
  struct Impl;
  Impl* impl_;
};

}  // namespace ps1rt
