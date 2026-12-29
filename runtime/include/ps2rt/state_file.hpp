// SPDX-License-Identifier: GPL-3.0-or-later
// Save state files of the PlayStation and PSP players: <data>/states/<console>-slot<N>.state, written whole and renamed into place (a crash never leaves a
// half state), checked on load (the game, the format, a checksum) so that a state of another game or build is refused with a message, never loaded.
// Nothing here knows what the payload is; the console runtime produces and consumes it.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace ps2rt {

struct StateSlotStat {
  bool used = false;
  std::int64_t when = 0;  // seconds since 1970 (UTC) when the state was written
};

enum class StateRead { Ok, Missing, OtherGame, OtherVersion, Corrupt };

enum class StateMessage { Saved, Loaded, Empty, OtherGame, OtherVersion, Corrupt, WriteFailed, NotNow, Unavailable };

class StateFiles {
public:
  // `dir`: the player's data folder (states go to its `states/`; empty = no states). `console`: "ps1" or "psp". `key`: what identifies the game and its
  // build (a hash of the executable); `version`: the layout of the payload, which the console bumps whenever it changes.
  StateFiles(std::string dir, std::string console, std::uint64_t key, std::uint32_t version);
  bool available() const { return !dir_.empty(); }
  bool write(int slot, const std::vector<std::uint8_t>& payload, std::string& error) const;
  StateRead read(int slot, std::vector<std::uint8_t>& payload) const;
  StateSlotStat stat(int slot) const;
  std::string path(int slot) const;

private:
  std::string dir_, console_;
  std::uint64_t key_;
  std::uint32_t version_;
};

// "Dec 29 2026, 9:04 PM" / "29 déc. 2026, 21:04" for the slot's line in the overlay (local time).
std::string state_time_text(std::int64_t when, bool french);
// The sentence the overlay shows (English or French).
std::string state_message_text(StateMessage m, int slot, bool french);

}  // namespace ps2rt
