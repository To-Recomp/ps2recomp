// SPDX-License-Identifier: GPL-3.0-or-later
// ps2-memcard: looks after the virtual memory card images the runner keeps (--memcard FILE).
//   ps2-memcard format FILE     erase the card and write an empty PS2 file system
//   ps2-memcard ls FILE [DIR]   list a directory (default: the root)
//   ps2-memcard free FILE       free clusters
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "ps2rt/memcard.hpp"

int main(int argc, char** argv) {
  if (argc < 3) {
    std::fputs("usage: ps2-memcard format FILE | ls FILE [DIR] | free FILE\n", stderr);
    return 2;
  }
  const std::string cmd = argv[1];
  ps2rt::MemCard card;
  if (!card.attach(argv[2])) {
    std::fprintf(stderr, "%s: %s\n", argv[2], card.error().c_str());
    return 1;
  }
  card.detect(0, 0);  // the first operation reports a changed card
  if (cmd == "format") {
    const int r = card.format(0, 0);
    std::printf(r == 0 ? "formatted\n" : "format failed (%d)\n", r);
    return r == 0 ? 0 : 1;
  }
  if (cmd == "free") {
    if (card.detect(0, 0) != 0) {
      std::fputs("the card is not formatted\n", stderr);
      return 1;
    }
    std::printf("%d free clusters\n", card.free_clusters(0, 0));
    return 0;
  }
  if (cmd == "ls") {
    if (card.detect(0, 0) != 0) {
      std::fputs("the card is not formatted\n", stderr);
      return 1;
    }
    const std::string dir = argc > 3 ? argv[3] : "/*";
    std::vector<ps2rt::MemCard::DirEntry> out;
    const int n = card.get_dir(0, 0, dir, 0, 1024, out);
    if (n < 0) {
      std::fprintf(stderr, "cannot list %s (%d)\n", dir.c_str(), n);
      return 1;
    }
    for (const auto& e : out) std::printf("%c %8u  %s\n", (e.attr & 0x20) ? 'd' : '-', e.size, e.name);
    return 0;
  }
  std::fprintf(stderr, "unknown command %s\n", cmd.c_str());
  return 2;
}
