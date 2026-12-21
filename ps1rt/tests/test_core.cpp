// SPDX-License-Identifier: GPL-3.0-or-later
// The machine core: bus decoding, interrupt controller, DMA controller.
#include <cstdio>

#include "ps1rt/machine.hpp"

using namespace ps1rt;

static int g_failures = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++g_failures;                                                                 \
    }                                                                               \
  } while (0)

static void test_i_stat_acknowledge() {
  Machine m;
  m.i_stat = 0x0c;  // CD-ROM and DMA pending
  m.io_write(0x1f801070, 2, 0xfffb);  // acknowledge the CD-ROM bit with a halfword store, as PsyQ does
  CHECK(m.i_stat == 0x08);
  m.io_write(0x1f801070, 4, 0);
  CHECK(m.i_stat == 0);
  m.io_write(0x1f801074, 4, 0xffffffff);
  CHECK(m.i_mask == 0x7ff);
}

static void test_dma_ordering_table_and_irq() {
  Machine m;
  m.io_write(0x1f8010f0, 4, 0x0b000000 | 0x07654321);  // DPCR: channel 6 enabled (bit 27)
  m.io_write(0x1f8010e0, 4, 0x1000);                    // MADR of channel 6: last entry of the table
  m.io_write(0x1f8010e4, 4, 4);                         // four entries
  m.io_write(0x1f8010e8, 4, 0x11000002);                // start, trigger, backwards
  CHECK(rd32(m.cpu, 0x1000) == 0x0ffc);
  CHECK(rd32(m.cpu, 0x0ffc) == 0x0ff8);
  CHECK(rd32(m.cpu, 0x0ff8) == 0x0ff4);
  CHECK(rd32(m.cpu, 0x0ff4) == 0x00ffffff);  // the terminator
  CHECK(!(m.io_read(0x1f8010e8, 4) & (1u << 24)));  // not busy any more
}

// libcd's interrupt controller handling: enable a channel's IRQ and the master enable with BYTE stores into DICR, start a transfer, and
// touch another byte of DICR before the handler runs. A byte store must not acknowledge the flag in another lane.
static void test_dicr_byte_lanes_keep_the_flags() {
  Machine m;
  m.io_write(0x1f8010f0, 4, 0x0b000000 | 0x07654321);
  m.io_write(0x1f8010f6, 1, 0x80 | 0x40);  // master enable + channel 6 enable (bits 23 and 22)
  m.io_write(0x1f8010e0, 4, 0x1000);
  m.io_write(0x1f8010e4, 4, 2);
  m.io_write(0x1f8010e8, 4, 0x11000002);
  CHECK(m.i_stat & (1u << 3));                         // IRQ 3 (DMA) raised
  CHECK(m.io_read(0x1f8010f4, 4) & (1u << 30));        // channel 6 flag
  CHECK(m.io_read(0x1f8010f4, 4) & 0x80000000u);       // master flag
  m.io_write(0x1f8010f6, 1, 0x80 | 0x40);              // the same byte again: flags in byte 3 stay
  CHECK(m.io_read(0x1f8010f4, 4) & (1u << 30));
  m.io_write(0x1f8010f7, 1, 0x40);                     // writing 1 to the flag in its own lane acknowledges it
  CHECK(!(m.io_read(0x1f8010f4, 4) & (1u << 30)));
  CHECK(!(m.io_read(0x1f8010f4, 4) & 0x80000000u));
}

// PsyQ reads DICR byte-wise (read byte 2, change one channel's bit, write it back): the read must return that byte, not 0.
static void test_dicr_dpcr_sub_word_reads() {
  Machine m;
  m.io_write(0x1f8010f4, 4, 0x00900000);
  CHECK(m.io_read(0x1f8010f6, 1) == 0x90);
  CHECK(m.io_read(0x1f8010f4, 2) == 0);
  CHECK(m.io_read(0x1f8010f6, 2) == 0x0090);
  m.io_write(0x1f8010f0, 4, 0x07654321);
  CHECK(m.io_read(0x1f8010f3, 1) == 0x07);
  CHECK(m.io_read(0x1f8010f1, 1) == 0x43);
}

int main() {
  test_dicr_dpcr_sub_word_reads();
  test_i_stat_acknowledge();
  test_dma_ordering_table_and_irq();
  test_dicr_byte_lanes_keep_the_flags();
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::puts("ps1rt core tests passed");
  return 0;
}
